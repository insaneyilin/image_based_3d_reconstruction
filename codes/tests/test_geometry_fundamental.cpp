#include <gtest/gtest.h>

#include <cmath>
#include <random>

#include "ibmr/geometry/camera.hpp"
#include "ibmr/geometry/fundamental.hpp"
#include "ibmr/geometry/pose_from_fundamental.hpp"
#include "ibmr/geometry/ransac_fundamental.hpp"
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

Eigen::MatrixXd SyntheticCorrespondences(const Eigen::Matrix3d& k,
                                         const Eigen::Matrix3d& r_true,
                                         const Eigen::Vector3d& t_true, int n,
                                         std::mt19937_64* rng) {
  std::uniform_real_distribution<double> ux(0.2, 0.8);
  std::uniform_real_distribution<double> uy(0.2, 0.8);
  std::uniform_real_distribution<double> uz(2.0, 6.0);

  Eigen::MatrixXd pts(4, n);
  for (int i = 0; i < n; ++i) {
    const Eigen::Vector3d Xw(ux(*rng), uy(*rng), uz(*rng));
    const Eigen::Vector3d Xc2 = r_true * Xw + t_true;

    const Eigen::Vector3d x1h = k * Xw;
    const Eigen::Vector3d x2h = k * Xc2;
    const Eigen::Vector2d x1 = x1h.head<2>() / x1h(2);
    const Eigen::Vector2d x2 = x2h.head<2>() / x2h(2);

    pts(0, i) = x1(0);
    pts(1, i) = x1(1);
    pts(2, i) = x2(0);
    pts(3, i) = x2(1);
  }
  return pts;
}

}  // namespace

TEST(Fundamental, SyntheticHighInlierRate) {
  std::mt19937_64 rng(123);
  Eigen::Matrix3d k;
  k << 800.0, 0.0, 320.0, 0.0, 800.0, 240.0, 0.0, 0.0, 1.0;

  const Eigen::Matrix3d r_true = RandomRotation(&rng);
  Eigen::Vector3d t_true(0.25, -0.05, 0.1);
  t_true.normalize();

  const int n = 60;
  Eigen::MatrixXd pts = SyntheticCorrespondences(k, r_true, t_true, n, &rng);

  const auto ransac = ibmr::geometry::RansacFundamental(pts, 800, 1e-4, 7ULL);
  const double inlier_ratio =
      static_cast<double>(ransac.inlier_indices.size()) /
      static_cast<double>(n);
  EXPECT_GT(inlier_ratio, 0.85);

  ibmr::geometry::CameraIntrinsics cam;
  cam.k = k;
  const ibmr::geometry::RelativePose pose =
      ibmr::geometry::RecoverPoseFromFundamental(pts, cam, ransac.f);

  const Eigen::Matrix3d r_err = pose.R.transpose() * r_true;
  const double angle = Eigen::AngleAxisd(r_err).angle();
  EXPECT_LT(angle, 0.15);

  const double t_align = std::abs(pose.t.dot(t_true));
  EXPECT_GT(t_align, 0.85);
}

TEST(Fundamental, RansacRejectsHighOutlierRatio) {
  std::mt19937_64 rng(321);
  Eigen::Matrix3d k;
  k << 800.0, 0.0, 320.0, 0.0, 800.0, 240.0, 0.0, 0.0, 1.0;
  const Eigen::Matrix3d r_true = RandomRotation(&rng);
  Eigen::Vector3d t_true(0.3, -0.1, 0.05);
  t_true.normalize();

  Eigen::MatrixXd inliers = SyntheticCorrespondences(k, r_true, t_true, 40, &rng);
  Eigen::MatrixXd pts(4, 80);
  pts.leftCols(40) = inliers;
  std::uniform_real_distribution<double> ux(0.0, 640.0);
  std::uniform_real_distribution<double> uy(0.0, 480.0);
  for (int i = 40; i < 80; ++i) {
    pts(0, i) = ux(rng);
    pts(1, i) = uy(rng);
    pts(2, i) = ux(rng);
    pts(3, i) = uy(rng);
  }

  const auto ransac = ibmr::geometry::RansacFundamental(pts, 2500, 2.0, 99ULL);
  EXPECT_GE(static_cast<int>(ransac.inlier_indices.size()), 28);
}
