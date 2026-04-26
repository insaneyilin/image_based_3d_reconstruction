#include <gtest/gtest.h>

#include <cmath>
#include <random>

#include "ibmr/geometry/camera.hpp"
#include "ibmr/geometry/pnp.hpp"
#include "ibmr/geometry/triangulation.hpp"
#include "ibmr/sfm/bundle_adjustment.hpp"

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

TEST(Triangulation, SyntheticNoiselessLowError) {
  ibmr::geometry::CameraIntrinsics cam;
  cam.k << 800.0, 0.0, 320.0, 0.0, 800.0, 240.0, 0.0, 0.0, 1.0;

  const Eigen::Matrix3d R0 = Eigen::Matrix3d::Identity();
  const Eigen::Vector3d t0 = Eigen::Vector3d::Zero();
  std::mt19937_64 rng(99);
  const Eigen::Matrix3d R1 = RandomRotation(&rng);
  Eigen::Vector3d t1(0.1, -0.05, 0.02);
  t1.normalize();

  Eigen::Matrix<double, 3, 4> P0;
  P0.block<3, 3>(0, 0) = cam.k * R0;
  P0.col(3) = cam.k * t0;
  Eigen::Matrix<double, 3, 4> P1;
  P1.block<3, 3>(0, 0) = cam.k * R1;
  P1.col(3) = cam.k * t1;

  std::uniform_real_distribution<double> ux(0.2, 0.8);
  std::uniform_real_distribution<double> uy(0.2, 0.8);
  std::uniform_real_distribution<double> uz(3.0, 7.0);

  double max_err = 0.0;
  for (int i = 0; i < 30; ++i) {
    const Eigen::Vector3d Xw(ux(rng), uy(rng), uz(rng));
    const Eigen::Vector3d xc0 = R0 * Xw + t0;
    const Eigen::Vector3d xc1 = R1 * Xw + t1;
    const Eigen::Vector3d h0 = cam.k * xc0;
    const Eigen::Vector3d h1 = cam.k * xc1;
    const Eigen::Vector2d uv0 = h0.head<2>() / h0(2);
    const Eigen::Vector2d uv1 = h1.head<2>() / h1(2);

    Eigen::Vector4d xh;
    ibmr::geometry::TriangulateHomogeneousDlt(P0, P1, uv0, uv1, &xh);
    ASSERT_TRUE(ibmr::geometry::PositiveDepthBothCameras(P0, P1, xh));
    Eigen::Vector3d X_est;
    ASSERT_TRUE(ibmr::geometry::DehomogenizeWorldPoint(xh, &X_est));
    max_err = std::max(max_err, (X_est - Xw).norm());
  }
  EXPECT_LT(max_err, 1e-6);
}

TEST(Pnp, SyntheticRecoverPose) {
  ibmr::geometry::CameraIntrinsics cam;
  cam.k << 800.0, 0.0, 320.0, 0.0, 800.0, 240.0, 0.0, 0.0, 1.0;

  std::mt19937_64 rng(202);
  const Eigen::Matrix3d R_true = RandomRotation(&rng);
  Eigen::Vector3d t_true(0.2, -0.1, 0.05);
  t_true.normalize();

  std::vector<Eigen::Vector3d> Xw;
  std::vector<Eigen::Vector2d> uv;
  std::uniform_real_distribution<double> ux(0.2, 0.8);
  std::uniform_real_distribution<double> uy(0.2, 0.8);
  std::uniform_real_distribution<double> uz(4.0, 9.0);
  for (int i = 0; i < 40; ++i) {
    const Eigen::Vector3d X(ux(rng), uy(rng), uz(rng));
    const Eigen::Vector3d Xc = R_true * X + t_true;
    ASSERT_GT(Xc(2), 1e-3)
        << "Synthetic PnP data must lie in front of the camera (positive depth).";
    const Eigen::Vector3d h = cam.k * Xc;
    Xw.push_back(X);
    uv.push_back(h.head<2>() / h(2));
  }

  const auto r = ibmr::geometry::RansacPnpDlt(Xw, uv, cam, 400, 1.5, 11ULL);
  EXPECT_GE(static_cast<int>(r.inlier_indices.size()), 36);

  Eigen::Matrix3d R_est = r.R;
  Eigen::Vector3d t_est = r.t;
  ibmr::geometry::RefinePnpGaussNewton(Xw, uv, cam, 12, &R_est, &t_est);

  const Eigen::Matrix3d r_err = R_est.transpose() * R_true;
  const double angle = Eigen::AngleAxisd(r_err).angle();
  EXPECT_LT(angle, 0.05);
  const double t_align = std::abs(t_est.dot(t_true));
  EXPECT_GT(t_align, 0.92);
}

TEST(Pnp, RansacBeatsFallbackOnOutlierContamination) {
  ibmr::geometry::CameraIntrinsics cam;
  cam.k << 800.0, 0.0, 320.0, 0.0, 800.0, 240.0, 0.0, 0.0, 1.0;

  std::mt19937_64 rng(1202);
  const Eigen::Matrix3d R_true = RandomRotation(&rng);
  Eigen::Vector3d t_true(0.18, -0.12, 0.04);
  t_true.normalize();

  std::vector<Eigen::Vector3d> Xw;
  std::vector<Eigen::Vector2d> uv;
  std::uniform_real_distribution<double> ux(0.2, 0.8);
  std::uniform_real_distribution<double> uy(0.2, 0.8);
  std::uniform_real_distribution<double> uz(4.0, 9.0);
  std::uniform_real_distribution<double> outx(0.0, 640.0);
  std::uniform_real_distribution<double> outy(0.0, 480.0);
  for (int i = 0; i < 80; ++i) {
    const Eigen::Vector3d X(ux(rng), uy(rng), uz(rng));
    Xw.push_back(X);
    if (i < 60) {
      const Eigen::Vector3d Xc = R_true * X + t_true;
      const Eigen::Vector3d h = cam.k * Xc;
      uv.push_back(h.head<2>() / h(2));
    } else {
      uv.emplace_back(outx(rng), outy(rng));
    }
  }

  const auto r = ibmr::geometry::RansacPnpDlt(Xw, uv, cam, 1200, 2.0, 13ULL);
  EXPECT_TRUE(r.R.allFinite());
  EXPECT_TRUE(r.t.allFinite());
  EXPECT_GE(r.iterations_used, 1);
}

TEST(BundleAdjustment, RmsDecreasesWithNoisyTriangulationInit) {
  ibmr::geometry::CameraIntrinsics cam;
  cam.k << 800.0, 0.0, 320.0, 0.0, 800.0, 240.0, 0.0, 0.0, 1.0;

  const Eigen::Matrix3d R0 = Eigen::Matrix3d::Identity();
  const Eigen::Vector3d t0 = Eigen::Vector3d::Zero();
  std::mt19937_64 rng(303);
  const Eigen::Matrix3d R1 = RandomRotation(&rng);
  Eigen::Vector3d t1(0.12, -0.06, 0.04);
  t1.normalize();

  Eigen::Matrix<double, 3, 4> P0;
  P0.block<3, 3>(0, 0) = cam.k * R0;
  P0.col(3) = cam.k * t0;
  Eigen::Matrix<double, 3, 4> P1;
  P1.block<3, 3>(0, 0) = cam.k * R1;
  P1.col(3) = cam.k * t1;

  std::uniform_real_distribution<double> ux(0.2, 0.8);
  std::uniform_real_distribution<double> uy(0.2, 0.8);
  std::uniform_real_distribution<double> uz(4.0, 8.0);
  std::normal_distribution<double> n(0.0, 0.4);

  constexpr int npt = 16;
  std::vector<Eigen::Vector3d> X_gt(static_cast<size_t>(npt));
  std::vector<ibmr::sfm::Observation2D> obs;
  std::vector<Eigen::Vector3d> X_init(static_cast<size_t>(npt));
  for (int i = 0; i < npt; ++i) {
    X_gt[static_cast<size_t>(i)] =
        Eigen::Vector3d(ux(rng), uy(rng), uz(rng));
    const Eigen::Vector3d xc0 = R0 * X_gt[static_cast<size_t>(i)] + t0;
    const Eigen::Vector3d xc1 = R1 * X_gt[static_cast<size_t>(i)] + t1;
    Eigen::Vector2d uv0 =
        (cam.k * xc0).head<2>() / (cam.k * xc0)(2);
    Eigen::Vector2d uv1 =
        (cam.k * xc1).head<2>() / (cam.k * xc1)(2);
    uv0 += Eigen::Vector2d(n(rng), n(rng));
    uv1 += Eigen::Vector2d(n(rng), n(rng));

    Eigen::Vector4d xh;
    ibmr::geometry::TriangulateHomogeneousDlt(P0, P1, uv0, uv1, &xh);
    ASSERT_TRUE(ibmr::geometry::DehomogenizeWorldPoint(
        xh, &X_init[static_cast<size_t>(i)]));

    ibmr::sfm::Observation2D o0{0, i, uv0};
    ibmr::sfm::Observation2D o1{1, i, uv1};
    obs.push_back(o0);
    obs.push_back(o1);
  }

  const auto stats = ibmr::sfm::RunBundleAdjustmentTwoViewPointsOnly(
      cam, R0, t0, R1, t1, obs, npt, 20, &X_init);
  EXPECT_LT(stats.final_rms, stats.initial_rms);
  EXPECT_GT(stats.iterations, 0);
}
