#pragma once

#include <Eigen/Dense>

#include "ibmr/geometry/camera.hpp"

namespace ibmr {
namespace sfm {

// World-to-camera mapping X_c = R * X_w + t, then pinhole projection with K.
inline Eigen::Vector2d ProjectWorldPoint(const ibmr::geometry::CameraIntrinsics& cam,
                                          const Eigen::Matrix3d& R_wc,
                                          const Eigen::Vector3d& t_wc,
                                          const Eigen::Vector3d& Xw) {
  const Eigen::Vector3d Xc = R_wc * Xw + t_wc;
  const Eigen::Vector3d xh = cam.k * Xc;
  return xh.head<2>() / xh(2);
}

inline double ReprojectionErrorSquared(
    const ibmr::geometry::CameraIntrinsics& cam, const Eigen::Matrix3d& R_wc,
    const Eigen::Vector3d& t_wc, const Eigen::Vector3d& Xw,
    const Eigen::Vector2d& uv) {
  const Eigen::Vector2d pred = ProjectWorldPoint(cam, R_wc, t_wc, Xw);
  return (uv - pred).squaredNorm();
}

}  // namespace sfm
}  // namespace ibmr
