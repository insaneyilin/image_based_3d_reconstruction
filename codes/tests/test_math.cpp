#include <gtest/gtest.h>

#include "ibmr/math/normalize_points.hpp"
#include "ibmr/math/skew.hpp"
#include "ibmr/math/types.hpp"

TEST(SkewSymmetric, CrossEquivalence) {
  const ibmr::math::Vec3 v(1.0, -2.0, 3.5);
  const ibmr::math::Vec3 w(0.25, 9.0, -1.0);
  const ibmr::math::Vec3 a = ibmr::math::SkewSymmetric(v) * w;
  const ibmr::math::Vec3 b = v.cross(w);
  EXPECT_NEAR((a - b).norm(), 0.0, 1e-12);
}

TEST(NormalizePoints2d, MeanDistanceScaling) {
  Eigen::MatrixXd pts(2, 4);
  pts << 0.0, 2.0, 0.0, -2.0, 0.0, 0.0, 2.0, -2.0;
  Eigen::Matrix3d t;
  Eigen::MatrixXd pts_n;
  ibmr::math::NormalizePoints2d(pts, &t, &pts_n);
  ASSERT_EQ(pts_n.rows(), 3);
  ASSERT_EQ(pts_n.cols(), 4);
  Eigen::RowVector2d mean(0.0, 0.0);
  double mean_dist = 0.0;
  for (int i = 0; i < pts_n.cols(); ++i) {
    mean += pts_n.col(i).head<2>().transpose();
    mean_dist += pts_n.col(i).head<2>().norm();
  }
  mean /= static_cast<double>(pts_n.cols());
  mean_dist /= static_cast<double>(pts_n.cols());
  EXPECT_NEAR(mean.norm(), 0.0, 1e-9);
  EXPECT_NEAR(mean_dist, std::sqrt(2.0), 1e-9);
}
