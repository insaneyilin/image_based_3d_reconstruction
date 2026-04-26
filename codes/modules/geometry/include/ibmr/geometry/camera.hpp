#pragma once

#include <Eigen/Dense>

namespace ibmr {
namespace geometry {

// Pinhole intrinsics (no distortion applied; see UndistortNormalized stub).
struct CameraIntrinsics {
  Eigen::Matrix3d k = Eigen::Matrix3d::Identity();
};

// Pixel (u,v) -> normalized image plane (xn, yn, 1).
inline Eigen::Vector3d PixelToNormalized(const CameraIntrinsics& cam,
                                         const Eigen::Vector2d& uv) {
  Eigen::Vector3d p_hom(uv(0), uv(1), 1.0);
  return cam.k.inverse() * p_hom;
}

// Normalized (xn, yn) -> pixel (u, v).
inline Eigen::Vector2d NormalizedToPixel(const CameraIntrinsics& cam,
                                         const Eigen::Vector2d& xn) {
  Eigen::Vector3d p_hom(xn(0), xn(1), 1.0);
  Eigen::Vector3d uv_hom = cam.k * p_hom;
  return uv_hom.head<2>() / uv_hom(2);
}

// TODO: radial-tangential distortion model and undistortion iteration.
inline Eigen::Vector2d UndistortNormalized(const CameraIntrinsics& /*cam*/,
                                           const Eigen::Vector2d& xn) {
  return xn;
}

}  // namespace geometry
}  // namespace ibmr
