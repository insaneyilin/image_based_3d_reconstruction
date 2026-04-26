#pragma once

#include <Eigen/Dense>

#include "ibmr/geometry/camera.hpp"

namespace ibmr {
namespace geometry {

struct RelativePose {
  Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
  Eigen::Vector3d t = Eigen::Vector3d::UnitZ();
};

// Given pixel correspondences and shared intrinsics, recover relative pose
// (R, t) for P2 = K [R | t] with P1 = K [I | 0], using cheirality on `pts`
// (same 4 x N layout as fundamental estimation).
RelativePose RecoverPoseFromFundamental(const Eigen::MatrixXd& pts,
                                        const CameraIntrinsics& cam,
                                        const Eigen::Matrix3d& f);

}  // namespace geometry
}  // namespace ibmr
