#pragma once

#include <cstdint>
#include <vector>

#include <Eigen/Dense>

#include "ibmr/geometry/camera.hpp"

namespace ibmr {
namespace geometry {

struct PnpRansacResult {
  Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
  Eigen::Vector3d t = Eigen::Vector3d::Zero();
  std::vector<int> inlier_indices;
  int iterations_used = 0;
};

// Direct linear transform PnP in normalized coordinates (expects at least 6
// correspondences). Returns false if the linear system is degenerate.
bool SolvePnpDlt(const std::vector<Eigen::Vector3d>& world_points,
                 const std::vector<Eigen::Vector2d>& pixels,
                 const CameraIntrinsics& cam, Eigen::Matrix3d* R,
                 Eigen::Vector3d* t);

// RANSAC around DLT PnP; `pixels` and `world_points` must have the same size.
PnpRansacResult RansacPnpDlt(const std::vector<Eigen::Vector3d>& world_points,
                             const std::vector<Eigen::Vector2d>& pixels,
                             const CameraIntrinsics& cam, int max_iterations,
                             double reproj_threshold_px, std::uint64_t seed);

// Gauss–Newton refinement of (R, t) minimizing reprojection error in pixels.
// Uses a small axis-angle increment on R and additive update on t.
void RefinePnpGaussNewton(const std::vector<Eigen::Vector3d>& world_points,
                          const std::vector<Eigen::Vector2d>& pixels,
                          const CameraIntrinsics& cam, int max_iterations,
                          Eigen::Matrix3d* R, Eigen::Vector3d* t);

}  // namespace geometry
}  // namespace ibmr
