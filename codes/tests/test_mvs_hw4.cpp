#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include "ibmr/mvs/depth_estimation.hpp"
#include "ibmr/mvs/fusion.hpp"

TEST(MvsHw4, AutoDepthRangeEstimatedFromBaselines) {
  ibmr::mvs::MvsView ref;
  ref.view_id = 0;
  ref.k << 800.0, 0.0, 320.0, 0.0, 800.0, 240.0, 0.0, 0.0, 1.0;
  ref.r_world_to_cam = Eigen::Matrix3d::Identity();
  ref.t_world_to_cam = Eigen::Vector3d::Zero();
  ref.width = 640;
  ref.height = 480;

  ibmr::mvs::MvsView src1 = ref;
  src1.view_id = 1;
  src1.t_world_to_cam = Eigen::Vector3d(-0.1, 0.0, 0.0);

  ibmr::mvs::MvsView src2 = ref;
  src2.view_id = 2;
  src2.t_world_to_cam = Eigen::Vector3d(-0.25, 0.0, 0.0);

  ibmr::mvs::DepthEstimationOptions opt;
  opt.min_depth = -1.0;
  opt.max_depth = -1.0;
  opt.auto_min_depth_floor = 0.2;
  opt.auto_max_depth_ceiling = 120.0;
  opt.auto_min_disparity_px = 1.5;

  double min_depth = 0.0;
  double max_depth = 0.0;
  std::string error;
  ASSERT_TRUE(ibmr::mvs::EstimateDepthRangeFromViews(ref, {src1, src2}, opt,
                                                     &min_depth, &max_depth, &error))
      << error;
  EXPECT_GT(min_depth, 0.0);
  EXPECT_GT(max_depth, min_depth);
  EXPECT_GE(min_depth, opt.auto_min_depth_floor);
  EXPECT_LE(max_depth, opt.auto_max_depth_ceiling);
}

TEST(MvsHw4, DepthMapHandlesMissingSourceImagesSafely) {
  namespace fs = std::filesystem;
  const fs::path tmp_dir = fs::temp_directory_path() / "ibmr_mvs_test";
  std::error_code ec;
  fs::create_directories(tmp_dir, ec);
  const fs::path ref_path = tmp_dir / "ref.pgm";
  {
    std::ofstream out(ref_path.string(), std::ios::binary);
    out << "P5\n4 4\n255\n";
    const unsigned char pix[16] = {100, 120, 130, 90,  80, 110, 140, 100,
                                   70,  100, 150, 120, 60, 90,  130, 110};
    out.write(reinterpret_cast<const char*>(pix), 16);
  }

  ibmr::mvs::MvsView ref;
  ref.view_id = 0;
  ref.image_path = ref_path.string();
  ref.k << 800.0, 0.0, 2.0, 0.0, 800.0, 2.0, 0.0, 0.0, 1.0;
  ref.r_world_to_cam = Eigen::Matrix3d::Identity();
  ref.t_world_to_cam = Eigen::Vector3d::Zero();
  ref.width = 4;
  ref.height = 4;

  ibmr::mvs::MvsView src_ok = ref;
  src_ok.view_id = 1;
  src_ok.image_path = ref_path.string();
  src_ok.t_world_to_cam = Eigen::Vector3d(-0.1, 0.0, 0.0);

  ibmr::mvs::MvsView src_missing = ref;
  src_missing.view_id = 2;
  src_missing.image_path = (tmp_dir / "missing.pgm").string();
  src_missing.t_world_to_cam = Eigen::Vector3d(0.1, 0.0, 0.0);

  ibmr::mvs::DepthEstimationOptions opt;
  opt.patch_radius = 0;
  opt.pixel_step = 1;
  opt.depth_samples = 8;
  opt.min_depth = 0.5;
  opt.max_depth = 2.0;
  opt.min_ncc_score = -1.0;

  ibmr::mvs::DepthMap dm;
  std::string err;
  EXPECT_TRUE(ibmr::mvs::EstimateDepthMap(ref, {src_ok, src_missing}, opt, &dm, &err))
      << err;
  EXPECT_EQ(dm.width, 4);
  EXPECT_EQ(dm.height, 4);
}

TEST(MvsHw4, FusionAcceptsConsistentPeripheralPixels) {
  namespace fs = std::filesystem;
  const fs::path tmp_dir = fs::temp_directory_path() / "ibmr_mvs_test";
  std::error_code ec;
  fs::create_directories(tmp_dir, ec);
  constexpr int kW = 64;
  constexpr int kH = 64;
  const fs::path img_path = tmp_dir / "fusion_periph.pgm";
  {
    std::ofstream out(img_path.string(), std::ios::binary);
    out << "P5\n" << kW << " " << kH << "\n255\n";
    std::vector<unsigned char> pix(kW * kH, 128);
    out.write(reinterpret_cast<const char*>(pix.data()), kW * kH);
  }

  ibmr::mvs::MvsView v0;
  v0.view_id = 0;
  v0.image_path = img_path.string();
  v0.k << 50.0, 0.0, 32.0, 0.0, 50.0, 32.0, 0.0, 0.0, 1.0;
  v0.r_world_to_cam = Eigen::Matrix3d::Identity();
  v0.t_world_to_cam = Eigen::Vector3d::Zero();
  v0.width = kW;
  v0.height = kH;

  ibmr::mvs::MvsView v1 = v0;
  v1.view_id = 1;
  v1.r_world_to_cam = Eigen::Matrix3d::Identity();
  v1.t_world_to_cam = Eigen::Vector3d(-0.05, 0.0, 0.0);

  const double true_depth = 5.0;
  ibmr::mvs::DepthMap d0;
  d0.width = kW;
  d0.height = kH;
  d0.depth.assign(kW * kH, 0.0F);
  d0.confidence.assign(kW * kH, 1.0F);
  ibmr::mvs::DepthMap d1 = d0;

  auto pixel_to_world = [](const ibmr::mvs::MvsView& view, double x, double y,
                            double depth) -> Eigen::Vector3d {
    const Eigen::Vector3d ray =
        view.r_world_to_cam.transpose() *
        (view.k.inverse() * Eigen::Vector3d(x, y, 1.0));
    const Eigen::Vector3d C =
        -view.r_world_to_cam.transpose() * view.t_world_to_cam;
    return C + depth * ray.normalized();
  };

  const Eigen::Vector3d C1 = -v1.r_world_to_cam.transpose() * v1.t_world_to_cam;
  for (int y = 0; y < kH; ++y) {
    for (int x = 0; x < kW; ++x) {
      d0.depth[y * kW + x] = static_cast<float>(true_depth);
      const Eigen::Vector3d world = pixel_to_world(v0, x, y, true_depth);
      d1.depth[y * kW + x] = static_cast<float>((world - C1).norm());
    }
  }

  ibmr::mvs::FusionOptions opt;
  opt.min_confidence = 0.5F;
  opt.pixel_step = 1;
  opt.min_consistent_views = 1;
  opt.max_depth_error_abs = 0.05;
  opt.max_depth_error_ratio = 0.01;

  std::vector<ibmr::mvs::ColoredPoint> fused;
  std::string err;
  EXPECT_TRUE(ibmr::mvs::FuseDepthMaps({v0, v1}, {d0, d1}, opt, &fused, &err))
      << err;
  EXPECT_GE(static_cast<int>(fused.size()), kW * kH / 2)
      << "Peripheral pixels should pass consistency with correct depth convention";
}

TEST(MvsHw4, FusionReprojectionConsistencyRejectsInconsistentDepth) {
  namespace fs = std::filesystem;
  const fs::path tmp_dir = fs::temp_directory_path() / "ibmr_mvs_test";
  std::error_code ec;
  fs::create_directories(tmp_dir, ec);
  const fs::path img_path = tmp_dir / "fusion_ref.pgm";
  {
    std::ofstream out(img_path.string(), std::ios::binary);
    out << "P5\n4 4\n255\n";
    const unsigned char pix[16] = {100, 120, 130, 90,  80, 110, 140, 100,
                                   70,  100, 150, 120, 60, 90,  130, 110};
    out.write(reinterpret_cast<const char*>(pix), 16);
  }
  ibmr::mvs::MvsView v0;
  v0.view_id = 0;
  v0.image_path = img_path.string();
  v0.k << 100.0, 0.0, 1.5, 0.0, 100.0, 1.5, 0.0, 0.0, 1.0;
  v0.r_world_to_cam = Eigen::Matrix3d::Identity();
  v0.t_world_to_cam = Eigen::Vector3d::Zero();
  v0.width = 4;
  v0.height = 4;

  ibmr::mvs::MvsView v1 = v0;
  v1.view_id = 1;
  v1.image_path = img_path.string();
  v1.t_world_to_cam = Eigen::Vector3d(-0.1, 0.0, 0.0);

  ibmr::mvs::DepthMap d0;
  d0.width = 4;
  d0.height = 4;
  d0.depth.assign(16, 2.0F);
  d0.confidence.assign(16, 1.0F);
  ibmr::mvs::DepthMap d1 = d0;
  d1.depth.assign(16, 20.0F);  // intentionally inconsistent

  ibmr::mvs::FusionOptions opt;
  opt.min_confidence = 0.5F;
  opt.pixel_step = 1;
  opt.min_consistent_views = 1;
  opt.max_depth_error_abs = 0.05;
  opt.max_depth_error_ratio = 0.01;

  std::vector<ibmr::mvs::ColoredPoint> fused;
  std::string err;
  EXPECT_TRUE(ibmr::mvs::FuseDepthMaps({v0, v1}, {d0, d1}, opt, &fused, &err)) << err;
  EXPECT_LT(fused.size(), 4u);
}
