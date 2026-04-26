#pragma once

#include <Eigen/Dense>

namespace ibmr {
namespace geometry {

// DLT triangulation: homogeneous 4-vector X (world) from two projection
// matrices P_i (3x4) and pixel observations x_i = (u,v) in the same frame as P
// (typically P = K [R | t]).
void TriangulateHomogeneousDlt(const Eigen::Matrix<double, 3, 4>& p1,
                                 const Eigen::Matrix<double, 3, 4>& p2,
                                 const Eigen::Vector2d& x1,
                                 const Eigen::Vector2d& x2,
                                 Eigen::Vector4d* x_hom);

// True if the homogeneous point has positive depth in both cameras
// (z * w > 0 for projected homogeneous coordinates).
bool PositiveDepthBothCameras(const Eigen::Matrix<double, 3, 4>& p1,
                              const Eigen::Matrix<double, 3, 4>& p2,
                              const Eigen::Vector4d& x_hom);

// Euclidean world point from homogeneous DLT output; returns false if w ~ 0.
bool DehomogenizeWorldPoint(const Eigen::Vector4d& x_hom,
                            Eigen::Vector3d* x_euclid);

}  // namespace geometry
}  // namespace ibmr
