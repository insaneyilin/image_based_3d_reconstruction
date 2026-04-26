#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <random>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "ibmr_paths.h"
#include "ibmr/geometry/camera.hpp"
#include "ibmr/sfm/export_reconstruction.hpp"
#include "ibmr/sfm/incremental_sfm.hpp"
#include "ibmr/sfm/track.hpp"

namespace {

void PrintUsage() {
  std::cout
      << "Usage: demo_hw3 [--config path] [--out prefix]\n"
      << "  Synthetic four-view incremental SfM: tracks, two-view seed, PnP "
         "registration, point-only BA, PLY + camera JSON export.\n"
      << "  Default config: <codes>/configs/hw3_incremental.json\n"
      << "  Default output prefix: <codes>/build/hw3_demo (writes *_points.ply "
         "and *_cameras.json).\n";
}

struct Hw3DemoConfig {
  ibmr::sfm::IncrementalSfMOptions sfm{};
  int num_world_points = 48;
  double pixel_noise_std = 0.0;
};

bool LoadConfig(const std::string& path, Hw3DemoConfig* cfg) {
  std::ifstream in(path);
  if (!in) {
    std::cerr << "Failed to open config: " << path << std::endl;
    return false;
  }
  nlohmann::json j;
  in >> j;
  auto& o = cfg->sfm;
  o.fundamental_ransac_max_iterations =
      j.value("fundamental_ransac_max_iterations", o.fundamental_ransac_max_iterations);
  o.fundamental_sampson_threshold =
      j.value("fundamental_sampson_threshold", o.fundamental_sampson_threshold);
  o.min_fundamental_inliers =
      j.value("min_fundamental_inliers", o.min_fundamental_inliers);
  o.min_median_pixel_disparity =
      j.value("min_median_pixel_disparity", o.min_median_pixel_disparity);
  o.min_triangulated_points_after_init =
      j.value("min_triangulated_points_after_init", o.min_triangulated_points_after_init);
  o.pnp_ransac_max_iterations =
      j.value("pnp_ransac_max_iterations", o.pnp_ransac_max_iterations);
  o.pnp_reprojection_inlier_threshold_px =
      j.value("pnp_reprojection_inlier_threshold_px", o.pnp_reprojection_inlier_threshold_px);
  o.pnp_refine_gauss_newton_iterations =
      j.value("pnp_refine_gauss_newton_iterations", o.pnp_refine_gauss_newton_iterations);
  o.bundle_adjustment_max_iterations =
      j.value("bundle_adjustment_max_iterations", o.bundle_adjustment_max_iterations);
  o.ba_every_new_cameras = j.value("ba_every_new_cameras", o.ba_every_new_cameras);
  o.use_joint_ba = j.value("use_joint_ba", o.use_joint_ba);
  o.joint_ba_lambda = j.value("joint_ba_lambda", o.joint_ba_lambda);
  o.joint_ba_fix_second_camera =
      j.value("joint_ba_fix_second_camera", o.joint_ba_fix_second_camera);
  o.random_seed = j.value("random_seed", o.random_seed);
  cfg->num_world_points = j.value("num_world_points", cfg->num_world_points);
  cfg->pixel_noise_std = j.value("pixel_noise_std", cfg->pixel_noise_std);
  return true;
}

Eigen::Matrix3d RandomRotation(std::mt19937_64* rng) {
  std::normal_distribution<double> gauss(0.0, 1.0);
  Eigen::Quaterniond q(gauss(*rng), gauss(*rng), gauss(*rng), gauss(*rng));
  q.normalize();
  if (q.w() < 0.0) {
    q.coeffs() *= -1.0;
  }
  return q.toRotationMatrix();
}

bool SceneAccepted(const std::vector<Eigen::Matrix3d>& R,
                   const std::vector<Eigen::Vector3d>& t,
                   const std::vector<Eigen::Vector3d>& points) {
  for (const auto& X : points) {
    for (size_t v = 0; v < R.size(); ++v) {
      const Eigen::Vector3d Xc = R[v] * X + t[v];
      if (Xc(2) <= 1e-3) {
        return false;
      }
    }
  }
  return true;
}

}  // namespace

int main(int argc, char** argv) {
  std::string config_path = std::string(IBMR_CODES_DIR) + "/configs/hw3_incremental.json";
  std::string out_prefix = std::string(IBMR_CODES_DIR) + "/build/hw3_demo";
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    if (a == "-h" || a == "--help") {
      PrintUsage();
      return 0;
    }
    if (a == "--config" && i + 1 < argc) {
      config_path = argv[++i];
    } else if (a == "--out" && i + 1 < argc) {
      out_prefix = argv[++i];
    } else {
      std::cerr << "Unknown argument: " << a << std::endl;
      PrintUsage();
      return 2;
    }
  }

  Hw3DemoConfig demo_cfg;
  if (!LoadConfig(config_path, &demo_cfg)) {
    return 1;
  }

  ibmr::geometry::CameraIntrinsics cam;
  cam.k << 800.0, 0.0, 320.0, 0.0, 800.0, 240.0, 0.0, 0.0, 1.0;

  std::mt19937_64 rng(demo_cfg.sfm.random_seed);
  constexpr int kNumViews = 4;
  std::vector<Eigen::Matrix3d> R_gt(kNumViews, Eigen::Matrix3d::Identity());
  std::vector<Eigen::Vector3d> t_gt(kNumViews, Eigen::Vector3d::Zero());

  std::uniform_real_distribution<double> ux(0.2, 0.8);
  std::uniform_real_distribution<double> uy(0.2, 0.8);
  std::uniform_real_distribution<double> uz(4.0, 8.5);
  std::normal_distribution<double> noise(0.0, demo_cfg.pixel_noise_std);

  std::vector<Eigen::Vector3d> world_points;
  world_points.reserve(static_cast<size_t>(demo_cfg.num_world_points));

  bool scene_ok = false;
  for (int attempt = 0; attempt < 512; ++attempt) {
    (void)attempt;
    R_gt.assign(kNumViews, Eigen::Matrix3d::Identity());
    t_gt.assign(kNumViews, Eigen::Vector3d::Zero());
    R_gt[1] = RandomRotation(&rng);
    t_gt[1] = Eigen::Vector3d(0.11, -0.07, 0.04);
    t_gt[1].normalize();
    R_gt[2] = RandomRotation(&rng);
    t_gt[2] = Eigen::Vector3d(-0.05, 0.09, 0.06);
    t_gt[2].normalize();
    R_gt[3] = RandomRotation(&rng);
    t_gt[3] = Eigen::Vector3d(0.08, 0.05, -0.07);
    t_gt[3].normalize();

    world_points.clear();
    for (int i = 0; i < demo_cfg.num_world_points; ++i) {
      world_points.push_back(Eigen::Vector3d(ux(rng), uy(rng), uz(rng)));
    }
    if (SceneAccepted(R_gt, t_gt, world_points)) {
      scene_ok = true;
      break;
    }
  }
  if (!scene_ok) {
    std::cerr << "Failed to sample an all-in-front four-view scene after many tries."
              << std::endl;
    return 3;
  }

  std::vector<ibmr::sfm::Track> tracks;
  tracks.resize(world_points.size());
  for (size_t pi = 0; pi < world_points.size(); ++pi) {
    for (int v = 0; v < kNumViews; ++v) {
      const Eigen::Vector3d Xc = R_gt[static_cast<size_t>(v)] * world_points[pi] +
                                  t_gt[static_cast<size_t>(v)];
      Eigen::Vector3d h = cam.k * Xc;
      Eigen::Vector2d uv = h.head<2>() / h(2);
      uv += Eigen::Vector2d(noise(rng), noise(rng));
      ibmr::sfm::Observation o;
      o.view_id = v;
      o.feature_index = static_cast<int>(pi);
      o.uv = uv;
      tracks[pi].observations.push_back(o);
    }
  }

  ibmr::sfm::IncrementalSfMResult result;
  const bool ok = ibmr::sfm::RunIncrementalSfM(tracks, kNumViews, cam, demo_cfg.sfm, &result);
  if (!ok) {
    std::cerr << "Incremental SfM failed: " << result.message << std::endl;
    return 4;
  }

  std::cout << "Incremental SfM succeeded.\n"
            << "  Seed pair: views " << result.initial_view_a << " and "
            << result.initial_view_b << "\n"
            << "  Final RMS reprojection (pixels): " << result.final_rms_reprojection_px
            << "\n"
            << "  GN BA iterations (accumulated): " << result.bundle_adjustment_iterations
            << "\n";

  int solved = 0;
  for (unsigned char c : result.track_has_point) {
    if (c) {
      ++solved;
    }
  }
  std::cout << "  Triangulated tracks: " << solved << " / " << tracks.size() << "\n";

  std::vector<Eigen::Vector3d> export_pts;
  export_pts.reserve(result.world_points.size());
  for (size_t i = 0; i < result.world_points.size(); ++i) {
    if (i < result.track_has_point.size() && result.track_has_point[i]) {
      export_pts.push_back(result.world_points[i]);
    }
  }
  const std::string ply_path = out_prefix + "_points.ply";
  const std::string json_path = out_prefix + "_cameras.json";
  std::string err;
  if (!ibmr::sfm::WriteSparsePointsPly(ply_path, export_pts, &err)) {
    std::cerr << "PLY export failed: " << err << std::endl;
    return 5;
  }
  if (!ibmr::sfm::WriteCamerasJson(json_path, result.R_world_to_cam, result.t_world_to_cam,
                                 &err)) {
    std::cerr << "JSON export failed: " << err << std::endl;
    return 6;
  }
  std::cout << "  Wrote: " << ply_path << "\n  Wrote: " << json_path << std::endl;
  return 0;
}
