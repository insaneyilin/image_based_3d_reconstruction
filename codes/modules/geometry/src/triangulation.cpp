#include "ibmr/geometry/triangulation.hpp"

#include <cmath>

namespace ibmr {
namespace geometry {

void TriangulateHomogeneousDlt(const Eigen::Matrix<double, 3, 4>& p1,
                               const Eigen::Matrix<double, 3, 4>& p2,
                               const Eigen::Vector2d& x1,
                               const Eigen::Vector2d& x2,
                               Eigen::Vector4d* x_hom) {
  Eigen::Matrix4d a;
  a.row(0) = x1(0) * p1.row(2) - p1.row(0);
  a.row(1) = x1(1) * p1.row(2) - p1.row(1);
  a.row(2) = x2(0) * p2.row(2) - p2.row(0);
  a.row(3) = x2(1) * p2.row(2) - p2.row(1);
  Eigen::JacobiSVD<Eigen::Matrix4d> svd(a, Eigen::ComputeFullV);
  *x_hom = svd.matrixV().col(3);
}

bool PositiveDepthBothCameras(const Eigen::Matrix<double, 3, 4>& p1,
                              const Eigen::Matrix<double, 3, 4>& p2,
                              const Eigen::Vector4d& x_hom) {
  const Eigen::Vector3d xh1 = p1 * x_hom;
  const Eigen::Vector3d xh2 = p2 * x_hom;
  const double w = x_hom(3);
  if (std::abs(w) < 1e-12) {
    return false;
  }
  return (xh1(2) * w > 0.0) && (xh2(2) * w > 0.0);
}

bool DehomogenizeWorldPoint(const Eigen::Vector4d& x_hom,
                            Eigen::Vector3d* x_euclid) {
  const double w = x_hom(3);
  if (std::abs(w) < 1e-12) {
    return false;
  }
  *x_euclid = x_hom.head<3>() / w;
  return true;
}

}  // namespace geometry
}  // namespace ibmr
