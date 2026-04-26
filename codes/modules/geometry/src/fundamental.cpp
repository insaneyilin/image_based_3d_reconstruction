#include "ibmr/geometry/fundamental.hpp"

#include "ibmr/math/normalize_points.hpp"

namespace ibmr {
namespace geometry {

namespace {

Eigen::Matrix3d FundamentalFrom9Vector(const Eigen::Matrix<double, 9, 1>& f) {
  Eigen::Matrix3d fn;
  fn << f(0), f(1), f(2), f(3), f(4), f(5), f(6), f(7), f(8);
  return fn;
}

}  // namespace

Eigen::Matrix3d EstimateFundamental8Point(
    const Eigen::MatrixXd& pts, const std::vector<int>& column_indices) {
  if (pts.rows() != 4) {
    return Eigen::Matrix3d::Zero();
  }
  if (column_indices.size() < 8) {
    return Eigen::Matrix3d::Zero();
  }

  Eigen::MatrixXd p1(2, 8);
  Eigen::MatrixXd p2(2, 8);
  for (int i = 0; i < 8; ++i) {
    const int c = column_indices[static_cast<std::size_t>(i)];
    p1(0, i) = pts(0, c);
    p1(1, i) = pts(1, c);
    p2(0, i) = pts(2, c);
    p2(1, i) = pts(3, c);
  }

  Eigen::Matrix3d norm_t1 = Eigen::Matrix3d::Identity();
  Eigen::Matrix3d norm_t2 = Eigen::Matrix3d::Identity();
  Eigen::MatrixXd p1n;
  Eigen::MatrixXd p2n;
  ibmr::math::NormalizePoints2d(p1, &norm_t1, &p1n);
  ibmr::math::NormalizePoints2d(p2, &norm_t2, &p2n);

  Eigen::Matrix<double, 8, 9> a;
  for (int i = 0; i < 8; ++i) {
    const Eigen::Vector3d x1(p1n(0, i), p1n(1, i), p1n(2, i));
    const Eigen::Vector3d x2(p2n(0, i), p2n(1, i), p2n(2, i));
    a.row(i) << x2(0) * x1(0), x2(0) * x1(1), x2(0) * x1(2), x2(1) * x1(0),
        x2(1) * x1(1), x2(1) * x1(2), x2(2) * x1(0), x2(2) * x1(1),
        x2(2) * x1(2);
  }

  Eigen::JacobiSVD<Eigen::Matrix<double, 8, 9>> svd(a, Eigen::ComputeFullV);
  const Eigen::Matrix<double, 9, 1> f = svd.matrixV().col(8);
  Eigen::Matrix3d fn = FundamentalFrom9Vector(f);
  EnforceFundamentalRank2(&fn);
  return norm_t2.transpose() * fn * norm_t1;
}

void EnforceFundamentalRank2(Eigen::Matrix3d* f) {
  if (f == nullptr) {
    return;
  }
  Eigen::JacobiSVD<Eigen::Matrix3d> svd(
      *f, Eigen::ComputeFullU | Eigen::ComputeFullV);
  Eigen::Vector3d s = svd.singularValues();
  s(2) = 0.0;
  *f = svd.matrixU() * s.asDiagonal() * svd.matrixV().transpose();
}

double SampsonDistanceFundamental(const Eigen::Vector3d& x1_hom,
                                  const Eigen::Vector3d& x2_hom,
                                  const Eigen::Matrix3d& f) {
  const double r = x2_hom.transpose() * f * x1_hom;
  const Eigen::Vector3d fx1 = f * x1_hom;
  const Eigen::Vector3d ftx2 = f.transpose() * x2_hom;
  const double denom =
      fx1(0) * fx1(0) + fx1(1) * fx1(1) + ftx2(0) * ftx2(0) + ftx2(1) * ftx2(1);
  if (denom < 1e-18) {
    return 1e9;
  }
  return (r * r) / denom;
}

int CountInliersFundamental(const Eigen::MatrixXd& pts,
                            const Eigen::Matrix3d& f,
                            double sampson_threshold) {
  if (pts.rows() != 4) {
    return 0;
  }
  int inliers = 0;
  const int n = static_cast<int>(pts.cols());
  for (int i = 0; i < n; ++i) {
    const Eigen::Vector3d x1(pts(0, i), pts(1, i), 1.0);
    const Eigen::Vector3d x2(pts(2, i), pts(3, i), 1.0);
    if (SampsonDistanceFundamental(x1, x2, f) <= sampson_threshold) {
      ++inliers;
    }
  }
  return inliers;
}

}  // namespace geometry
}  // namespace ibmr
