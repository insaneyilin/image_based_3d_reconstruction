#include <gtest/gtest.h>

#include <random>
#include <string>

#include "ibmr/geometry/camera.hpp"
#include "ibmr/geometry/triangulation.hpp"
#include "ibmr/sfm/build_tracks.hpp"
#include "ibmr/sfm/bundle_adjustment.hpp"
#include "ibmr/sfm/incremental_sfm.hpp"
#include "ibmr/sfm/track.hpp"

namespace {

Eigen::Matrix3d RandomRotation(std::mt19937_64* rng) {
  std::normal_distribution<double> gauss(0.0, 1.0);
  Eigen::Quaterniond q(gauss(*rng), gauss(*rng), gauss(*rng), gauss(*rng));
  q.normalize();
  if (q.w() < 0.0) {
    q.coeffs() *= -1.0;
  }
  return q.toRotationMatrix();
}

}  // namespace

TEST(BuildTracks, PairwiseMergesToMultiViewTracks) {
  ibmr::sfm::PairwiseMatches m01;
  m01.view_a = 0;
  m01.view_b = 1;
  for (int i = 0; i < 10; ++i) {
    m01.feature_index_a.push_back(i);
    m01.feature_index_b.push_back(i);
    m01.uv_a.push_back(Eigen::Vector2d(static_cast<double>(i), 1.0));
    m01.uv_b.push_back(Eigen::Vector2d(static_cast<double>(i), 2.0));
  }
  ibmr::sfm::PairwiseMatches m12;
  m12.view_a = 1;
  m12.view_b = 2;
  for (int i = 0; i < 10; ++i) {
    m12.feature_index_a.push_back(i);
    m12.feature_index_b.push_back(i);
    m12.uv_a.push_back(Eigen::Vector2d(static_cast<double>(i), 2.0));
    m12.uv_b.push_back(Eigen::Vector2d(static_cast<double>(i), 3.0));
  }
  std::vector<ibmr::sfm::PairwiseMatches> pairs = {m01, m12};
  std::vector<ibmr::sfm::Track> tracks;
  std::string diag;
  ibmr::sfm::BuildTracksFromPairwiseMatches(pairs, 3, &tracks, &diag);
  EXPECT_EQ(tracks.size(), 10u);
  for (const auto& tr : tracks) {
    EXPECT_EQ(tr.observations.size(), 3u);
  }
  EXPECT_FALSE(diag.empty());
}

TEST(BuildTracks, ConflictingComponentsAreDropped) {
  ibmr::sfm::PairwiseMatches m01;
  m01.view_a = 0;
  m01.view_b = 1;
  m01.feature_index_a = {0, 1};
  m01.feature_index_b = {0, 0};  // conflict: two features in view 0 map to same in view 1
  m01.uv_a = {Eigen::Vector2d(10.0, 10.0), Eigen::Vector2d(20.0, 10.0)};
  m01.uv_b = {Eigen::Vector2d(11.0, 10.0), Eigen::Vector2d(11.0, 10.0)};

  std::vector<ibmr::sfm::Track> tracks;
  std::string diag;
  ibmr::sfm::BuildTracksFromPairwiseMatches({m01}, 2, &tracks, &diag);
  EXPECT_EQ(tracks.size(), 0u);
  EXPECT_NE(diag.find("dropped"), std::string::npos);
}

TEST(IncrementalSfM, FourViewNoiselessConverges) {
  ibmr::geometry::CameraIntrinsics cam;
  cam.k << 800.0, 0.0, 320.0, 0.0, 800.0, 240.0, 0.0, 0.0, 1.0;

  constexpr int kViews = 4;
  std::mt19937_64 rng(9001);
  std::uniform_real_distribution<double> ux(0.2, 0.8);
  std::uniform_real_distribution<double> uy(0.2, 0.8);
  std::uniform_real_distribution<double> uz(4.0, 8.0);

  const int npt = 40;
  std::vector<Eigen::Vector3d> Xw(static_cast<size_t>(npt));
  std::vector<Eigen::Matrix3d> R(kViews, Eigen::Matrix3d::Identity());
  std::vector<Eigen::Vector3d> t(kViews, Eigen::Vector3d::Zero());
  bool scene_ok = false;
  for (int attempt = 0; attempt < 512; ++attempt) {
    (void)attempt;
    R.assign(kViews, Eigen::Matrix3d::Identity());
    t.assign(kViews, Eigen::Vector3d::Zero());
    R[1] = RandomRotation(&rng);
    t[1] = Eigen::Vector3d(0.1, -0.06, 0.03);
    t[1].normalize();
    R[2] = RandomRotation(&rng);
    t[2] = Eigen::Vector3d(-0.04, 0.08, 0.05);
    t[2].normalize();
    R[3] = RandomRotation(&rng);
    t[3] = Eigen::Vector3d(0.07, 0.04, -0.06);
    t[3].normalize();
    for (int i = 0; i < npt; ++i) {
      Xw[static_cast<size_t>(i)] = Eigen::Vector3d(ux(rng), uy(rng), uz(rng));
    }
    bool ok = true;
    for (const auto& X : Xw) {
      for (int v = 0; v < kViews; ++v) {
        const Eigen::Vector3d Xc =
            R[static_cast<size_t>(v)] * X + t[static_cast<size_t>(v)];
        if (Xc(2) <= 1e-3) {
          ok = false;
          break;
        }
      }
      if (!ok) {
        break;
      }
    }
    if (ok) {
      scene_ok = true;
      break;
    }
  }
  ASSERT_TRUE(scene_ok);

  std::vector<ibmr::sfm::Track> tracks(static_cast<size_t>(npt));
  for (int i = 0; i < npt; ++i) {
    for (int v = 0; v < kViews; ++v) {
      const Eigen::Vector3d Xc = R[static_cast<size_t>(v)] * Xw[static_cast<size_t>(i)] +
                                  t[static_cast<size_t>(v)];
      const Eigen::Vector3d h = cam.k * Xc;
      const Eigen::Vector2d uv = h.head<2>() / h(2);
      ibmr::sfm::Observation o;
      o.view_id = v;
      o.feature_index = i;
      o.uv = uv;
      tracks[static_cast<size_t>(i)].observations.push_back(o);
    }
  }

  ibmr::sfm::IncrementalSfMOptions opt;
  opt.random_seed = 123;
  opt.min_fundamental_inliers = 20;
  opt.min_triangulated_points_after_init = 12;
  opt.min_median_pixel_disparity = 1.0;
  opt.bundle_adjustment_max_iterations = 20;

  ibmr::sfm::IncrementalSfMResult res;
  ASSERT_TRUE(ibmr::sfm::RunIncrementalSfM(tracks, kViews, cam, opt, &res));
  EXPECT_LT(res.final_rms_reprojection_px, 0.8);
  int solved = 0;
  for (char c : res.track_has_point) {
    if (c) {
      ++solved;
    }
  }
  EXPECT_GE(solved, npt - 2);
}

TEST(IncrementalSfM, RejectsLowParallaxInitialization) {
  ibmr::geometry::CameraIntrinsics cam;
  cam.k << 800.0, 0.0, 320.0, 0.0, 800.0, 240.0, 0.0, 0.0, 1.0;

  std::vector<ibmr::sfm::Track> tracks(20);
  for (int i = 0; i < 20; ++i) {
    const Eigen::Vector2d uv(320.0 + i * 0.1, 240.0 + i * 0.1);
    tracks[static_cast<size_t>(i)].observations.push_back({0, i, uv});
    tracks[static_cast<size_t>(i)].observations.push_back({1, i, uv});
  }

  ibmr::sfm::IncrementalSfMOptions opt;
  opt.min_median_pixel_disparity = 2.0;
  ibmr::sfm::IncrementalSfMResult res;
  EXPECT_FALSE(ibmr::sfm::RunIncrementalSfM(tracks, 2, cam, opt, &res));
  EXPECT_NE(res.message.find("Failed to initialize"), std::string::npos);
}

TEST(BundleAdjustment, NViewPointsLowersRmsOnThreeCameras) {
  ibmr::geometry::CameraIntrinsics cam;
  cam.k << 800.0, 0.0, 320.0, 0.0, 800.0, 240.0, 0.0, 0.0, 1.0;

  const Eigen::Matrix3d R0 = Eigen::Matrix3d::Identity();
  const Eigen::Vector3d t0 = Eigen::Vector3d::Zero();
  std::mt19937_64 rng(404);
  const Eigen::Matrix3d R1 = RandomRotation(&rng);
  Eigen::Vector3d t1(0.1, -0.05, 0.02);
  t1.normalize();
  const Eigen::Matrix3d R2 = RandomRotation(&rng);
  Eigen::Vector3d t2(-0.03, 0.07, 0.04);
  t2.normalize();

  std::vector<Eigen::Matrix3d> R = {R0, R1, R2};
  std::vector<Eigen::Vector3d> t = {t0, t1, t2};

  Eigen::Matrix<double, 3, 4> P0;
  P0.block<3, 3>(0, 0) = cam.k * R0;
  P0.col(3) = cam.k * t0;
  Eigen::Matrix<double, 3, 4> P1;
  P1.block<3, 3>(0, 0) = cam.k * R1;
  P1.col(3) = cam.k * t1;
  Eigen::Matrix<double, 3, 4> P2;
  P2.block<3, 3>(0, 0) = cam.k * R2;
  P2.col(3) = cam.k * t2;

  std::uniform_real_distribution<double> ux(0.2, 0.8);
  std::uniform_real_distribution<double> uy(0.2, 0.8);
  std::uniform_real_distribution<double> uz(4.0, 8.0);
  std::normal_distribution<double> n(0.0, 0.35);

  constexpr int npt = 14;
  std::vector<Eigen::Vector3d> X_gt(static_cast<size_t>(npt));
  std::vector<ibmr::sfm::Observation2D> obs;
  std::vector<Eigen::Vector3d> X_init(static_cast<size_t>(npt));
  for (int i = 0; i < npt; ++i) {
    X_gt[static_cast<size_t>(i)] =
        Eigen::Vector3d(ux(rng), uy(rng), uz(rng));
    Eigen::Vector2d uv0;
    Eigen::Vector2d uv1;
    Eigen::Vector2d uv2;
    for (int v = 0; v < 3; ++v) {
      const Eigen::Matrix3d Rv = R[static_cast<size_t>(v)];
      const Eigen::Vector3d tv = t[static_cast<size_t>(v)];
      const Eigen::Vector3d Xc = Rv * X_gt[static_cast<size_t>(i)] + tv;
      Eigen::Vector2d uv = (cam.k * Xc).head<2>() / (cam.k * Xc)(2);
      uv += Eigen::Vector2d(n(rng), n(rng));
      if (v == 0) {
        uv0 = uv;
      } else if (v == 1) {
        uv1 = uv;
      } else {
        uv2 = uv;
      }
      ibmr::sfm::Observation2D o;
      o.view_id = v;
      o.track_id = i;
      o.uv = uv;
      obs.push_back(o);
    }
    Eigen::Vector4d xh;
    ibmr::geometry::TriangulateHomogeneousDlt(P0, P1, uv0, uv1, &xh);
    ASSERT_TRUE(ibmr::geometry::DehomogenizeWorldPoint(
        xh, &X_init[static_cast<size_t>(i)]));
  }

  const double r0 =
      ibmr::sfm::RmsReprojectionNView(cam, R, t, obs, X_init);
  const auto stats = ibmr::sfm::RunBundleAdjustmentNViewPointsOnly(
      cam, R, t, obs, npt, 25, &X_init);
  EXPECT_LT(stats.final_rms, stats.initial_rms);
  EXPECT_GT(stats.iterations, 0);
  const double r1 = ibmr::sfm::RmsReprojectionNView(cam, R, t, obs, X_init);
  EXPECT_LE(r1, r0);
}

TEST(BundleAdjustment, JointNViewConvergesWithLargeTranslation) {
  ibmr::geometry::CameraIntrinsics cam;
  cam.k << 800.0, 0.0, 320.0, 0.0, 800.0, 240.0, 0.0, 0.0, 1.0;

  std::mt19937_64 rng(707);
  std::vector<Eigen::Matrix3d> R_gt(3, Eigen::Matrix3d::Identity());
  std::vector<Eigen::Vector3d> t_gt(3, Eigen::Vector3d::Zero());
  R_gt[1] = RandomRotation(&rng);
  t_gt[1] = Eigen::Vector3d(2.0, -1.5, 0.8);
  R_gt[2] = RandomRotation(&rng);
  t_gt[2] = Eigen::Vector3d(-1.0, 3.0, 1.2);

  std::uniform_real_distribution<double> ux(-1.0, 1.0);
  std::uniform_real_distribution<double> uy(-1.0, 1.0);
  std::uniform_real_distribution<double> uz(8.0, 15.0);
  std::normal_distribution<double> noise(0.0, 0.5);

  constexpr int npt = 30;
  std::vector<Eigen::Vector3d> X_gt(static_cast<size_t>(npt));
  for (int i = 0; i < npt; ++i) {
    X_gt[static_cast<size_t>(i)] = Eigen::Vector3d(ux(rng), uy(rng), uz(rng));
  }
  bool ok = true;
  for (const auto& X : X_gt) {
    for (int v = 0; v < 3; ++v) {
      if ((R_gt[v] * X + t_gt[v])(2) <= 0.5) {
        ok = false;
      }
    }
  }
  ASSERT_TRUE(ok);

  std::vector<ibmr::sfm::Observation2D> obs;
  for (int i = 0; i < npt; ++i) {
    for (int v = 0; v < 3; ++v) {
      const Eigen::Vector3d Xc = R_gt[v] * X_gt[i] + t_gt[v];
      Eigen::Vector2d uv = (cam.k * Xc).head<2>() / (cam.k * Xc)(2);
      uv += Eigen::Vector2d(noise(rng), noise(rng));
      obs.push_back(ibmr::sfm::Observation2D{v, i, uv});
    }
  }

  std::vector<ibmr::sfm::CameraState> cams(3);
  for (int v = 0; v < 3; ++v) {
    cams[v].R_world_to_cam = R_gt[v];
    cams[v].t_world_to_cam = t_gt[v];
    cams[v].fixed = false;
  }
  std::vector<Eigen::Vector3d> X_init = X_gt;
  for (int v = 1; v < 3; ++v) {
    Eigen::Vector3d axis(0.01, -0.005, 0.008);
    double a = axis.norm();
    Eigen::Matrix3d dR = Eigen::Matrix3d::Identity();
    if (a > 1e-12) {
      Eigen::Matrix3d W;
      W << 0, -axis(2)/a, axis(1)/a, axis(2)/a, 0, -axis(0)/a, -axis(1)/a, axis(0)/a, 0;
      dR = Eigen::Matrix3d::Identity() + std::sin(a) * W + (1.0 - std::cos(a)) * W * W;
    }
    cams[v].R_world_to_cam = dR * cams[v].R_world_to_cam;
    cams[v].t_world_to_cam += Eigen::Vector3d(0.05, -0.03, 0.04);
  }
  for (auto& X : X_init) {
    X += Eigen::Vector3d(0.04, -0.03, 0.02);
  }

  ibmr::sfm::JointBaOptions opt;
  opt.max_iterations = 40;
  opt.lambda = 1e-4;
  opt.fix_first_camera = true;
  opt.fix_second_camera = false;
  const auto stats = ibmr::sfm::RunBundleAdjustmentNViewJoint(
      cam, obs, npt, opt, &cams, &X_init);
  EXPECT_GT(stats.iterations, 0);
  EXPECT_LT(stats.final_rms, stats.initial_rms);
  EXPECT_LT(stats.final_rms, 1.5);
}

TEST(BundleAdjustment, JointNViewLowersRmsWithPoseAndPointPerturbation) {
  ibmr::geometry::CameraIntrinsics cam;
  cam.k << 800.0, 0.0, 320.0, 0.0, 800.0, 240.0, 0.0, 0.0, 1.0;

  std::mt19937_64 rng(505);
  std::vector<Eigen::Matrix3d> R_gt(3, Eigen::Matrix3d::Identity());
  std::vector<Eigen::Vector3d> t_gt(3, Eigen::Vector3d::Zero());

  std::uniform_real_distribution<double> ux(0.2, 0.8);
  std::uniform_real_distribution<double> uy(0.2, 0.8);
  std::uniform_real_distribution<double> uz(4.0, 8.0);
  std::normal_distribution<double> n(0.0, 0.3);

  constexpr int npt = 20;
  std::vector<Eigen::Vector3d> X_gt(static_cast<size_t>(npt));
  bool scene_ok = false;
  for (int attempt = 0; attempt < 512; ++attempt) {
    R_gt.assign(3, Eigen::Matrix3d::Identity());
    t_gt.assign(3, Eigen::Vector3d::Zero());
    R_gt[1] = RandomRotation(&rng);
    t_gt[1] = Eigen::Vector3d(0.1, -0.05, 0.03).normalized();
    R_gt[2] = RandomRotation(&rng);
    t_gt[2] = Eigen::Vector3d(-0.06, 0.08, 0.04).normalized();
    for (int i = 0; i < npt; ++i) {
      X_gt[static_cast<size_t>(i)] = Eigen::Vector3d(ux(rng), uy(rng), uz(rng));
    }
    bool ok = true;
    for (const auto& X : X_gt) {
      for (int v = 0; v < 3; ++v) {
        const Eigen::Vector3d Xc =
            R_gt[static_cast<size_t>(v)] * X + t_gt[static_cast<size_t>(v)];
        if (Xc(2) <= 1e-3) {
          ok = false;
          break;
        }
      }
      if (!ok) {
        break;
      }
    }
    if (ok) {
      scene_ok = true;
      break;
    }
  }
  ASSERT_TRUE(scene_ok);

  std::vector<ibmr::sfm::Observation2D> obs;
  for (int i = 0; i < npt; ++i) {
    for (int v = 0; v < 3; ++v) {
      const Eigen::Vector3d Xc =
          R_gt[static_cast<size_t>(v)] * X_gt[static_cast<size_t>(i)] +
          t_gt[static_cast<size_t>(v)];
      Eigen::Vector2d uv = (cam.k * Xc).head<2>() / (cam.k * Xc)(2);
      uv += Eigen::Vector2d(n(rng), n(rng));
      obs.push_back(ibmr::sfm::Observation2D{v, i, uv});
    }
  }

  std::vector<ibmr::sfm::CameraState> cams(3);
  for (int v = 0; v < 3; ++v) {
    cams[static_cast<size_t>(v)].R_world_to_cam = R_gt[static_cast<size_t>(v)];
    cams[static_cast<size_t>(v)].t_world_to_cam = t_gt[static_cast<size_t>(v)];
    cams[static_cast<size_t>(v)].fixed = false;
  }
  std::vector<Eigen::Vector3d> X_init = X_gt;
  for (int v = 1; v < 3; ++v) {
    cams[static_cast<size_t>(v)].R_world_to_cam =
        RandomRotation(&rng) * cams[static_cast<size_t>(v)].R_world_to_cam;
    cams[static_cast<size_t>(v)].t_world_to_cam +=
        Eigen::Vector3d(0.02, -0.01, 0.015);
  }
  for (auto& X : X_init) {
    X += Eigen::Vector3d(0.03, -0.02, 0.015);
  }

  std::vector<Eigen::Matrix3d> R_init(3);
  std::vector<Eigen::Vector3d> t_init(3);
  for (int v = 0; v < 3; ++v) {
    R_init[static_cast<size_t>(v)] = cams[static_cast<size_t>(v)].R_world_to_cam;
    t_init[static_cast<size_t>(v)] = cams[static_cast<size_t>(v)].t_world_to_cam;
  }
  const double rms_before = ibmr::sfm::RmsReprojectionNView(cam, R_init, t_init, obs, X_init);

  ibmr::sfm::JointBaOptions opt;
  opt.max_iterations = 20;
  opt.lambda = 1e-4;
  opt.fix_first_camera = true;
  opt.fix_second_camera = true;
  const auto stats = ibmr::sfm::RunBundleAdjustmentNViewJoint(
      cam, obs, npt, opt, &cams, &X_init);
  EXPECT_GT(stats.iterations, 0);
  EXPECT_LT(stats.final_rms, stats.initial_rms);

  std::vector<Eigen::Matrix3d> R_final(3);
  std::vector<Eigen::Vector3d> t_final(3);
  for (int v = 0; v < 3; ++v) {
    R_final[static_cast<size_t>(v)] = cams[static_cast<size_t>(v)].R_world_to_cam;
    t_final[static_cast<size_t>(v)] = cams[static_cast<size_t>(v)].t_world_to_cam;
  }
  const double rms_after = ibmr::sfm::RmsReprojectionNView(cam, R_final, t_final, obs, X_init);
  EXPECT_LT(rms_after, rms_before);
}
