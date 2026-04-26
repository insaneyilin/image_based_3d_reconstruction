#pragma once

#include <cmath>

#include <Eigen/Dense>

#include "ibmr/math/types.hpp"

namespace ibmr {
namespace math {

// Hartley normalization for 2D points (last row of homogeneous coords should be 1).
// Returns T (3x3) and normalized points (3xN), each column homogeneous [x,y,1]^T.
inline void NormalizePoints2d(const Eigen::MatrixXd& pts_xy,
                              Eigen::Matrix3d* t_out,
                              Eigen::MatrixXd* pts_norm_out) {
  const int n = static_cast<int>(pts_xy.cols());
  Eigen::RowVector2d centroid(0.0, 0.0);
  for (int i = 0; i < n; ++i) {
    centroid += pts_xy.col(i).head<2>().transpose();
  }
  if (n > 0) {
    centroid /= static_cast<double>(n);
  }
  double mean_dist = 0.0;
  for (int i = 0; i < n; ++i) {
    Vec2 d = pts_xy.col(i).head<2>() - centroid.transpose();
    mean_dist += d.norm();
  }
  if (n > 0) {
    mean_dist /= static_cast<double>(n);
  }
  const double scale =
      (mean_dist > 1e-12) ? (std::sqrt(2.0) / mean_dist) : 1.0;

  Eigen::Matrix3d t = Eigen::Matrix3d::Identity();
  t(0, 0) = scale;
  t(1, 1) = scale;
  t(0, 2) = -scale * centroid.x();
  t(1, 2) = -scale * centroid.y();

  Eigen::MatrixXd hom = Eigen::MatrixXd::Ones(3, n);
  hom.topRows<2>() = pts_xy.topRows(2);

  Eigen::MatrixXd pts_norm = t * hom;
  *t_out = t;
  *pts_norm_out = pts_norm;
}

}  // namespace math
}  // namespace ibmr
