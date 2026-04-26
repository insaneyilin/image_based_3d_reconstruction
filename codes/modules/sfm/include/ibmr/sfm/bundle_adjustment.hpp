#pragma once

#include <vector>

#include <Eigen/Dense>

#include "ibmr/geometry/camera.hpp"

namespace ibmr {
namespace sfm {

// Sparse observation: which view, which track (world point index), pixel.
struct Observation2D {
  int view_id = 0;
  int track_id = 0;
  Eigen::Vector2d uv = Eigen::Vector2d::Zero();
};

struct BundleAdjustmentTwoViewStats {
  double initial_rms = 0.0;
  double final_rms = 0.0;
  int iterations = 0;
};

struct CameraState {
  Eigen::Matrix3d R_world_to_cam = Eigen::Matrix3d::Identity();
  Eigen::Vector3d t_world_to_cam = Eigen::Vector3d::Zero();
  bool fixed = false;
};

struct JointBaOptions {
  int max_iterations = 15;
  double lambda = 1e-4;
  bool fix_first_camera = true;
  bool fix_second_camera = true;
};

// RMS reprojection over all observations (pixels); skips points behind a camera.
double RmsReprojectionTwoView(const ibmr::geometry::CameraIntrinsics& cam,
                              const Eigen::Matrix3d& R0,
                              const Eigen::Vector3d& t0,
                              const Eigen::Matrix3d& R1,
                              const Eigen::Vector3d& t1,
                              const std::vector<Observation2D>& observations,
                              const std::vector<Eigen::Vector3d>& world_points);

// Gauss–Newton on world points only (extrinsics fixed). Each track must appear
// in at least one observation; typical two-view setup uses two observations per
// track (view 0 and view 1).
BundleAdjustmentTwoViewStats RunBundleAdjustmentTwoViewPointsOnly(
    const ibmr::geometry::CameraIntrinsics& cam, const Eigen::Matrix3d& R0,
    const Eigen::Vector3d& t0, const Eigen::Matrix3d& R1,
    const Eigen::Vector3d& t1, const std::vector<Observation2D>& observations,
    int num_tracks, int max_iterations, std::vector<Eigen::Vector3d>* world_points);

// N-view extension: `R[v]`, `t[v]` are world-to-camera transforms for each
// `view_id` referenced by observations. Extrinsics stay fixed; only world
// points are optimized.
double RmsReprojectionNView(const ibmr::geometry::CameraIntrinsics& cam,
                            const std::vector<Eigen::Matrix3d>& R,
                            const std::vector<Eigen::Vector3d>& t,
                            const std::vector<Observation2D>& observations,
                            const std::vector<Eigen::Vector3d>& world_points);

BundleAdjustmentTwoViewStats RunBundleAdjustmentNViewPointsOnly(
    const ibmr::geometry::CameraIntrinsics& cam,
    const std::vector<Eigen::Matrix3d>& R,
    const std::vector<Eigen::Vector3d>& t,
    const std::vector<Observation2D>& observations, int num_tracks,
    int max_iterations, std::vector<Eigen::Vector3d>* world_points);

// Joint BA on camera poses and world points. Cameras marked as `fixed` (and
// optional first/second-camera fixing from options) are not optimized.
BundleAdjustmentTwoViewStats RunBundleAdjustmentNViewJoint(
    const ibmr::geometry::CameraIntrinsics& cam,
    const std::vector<Observation2D>& observations, int num_tracks,
    const JointBaOptions& options, std::vector<CameraState>* cameras,
    std::vector<Eigen::Vector3d>* world_points);

}  // namespace sfm
}  // namespace ibmr
