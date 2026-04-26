#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include <Eigen/Dense>

#include "ibmr/geometry/camera.hpp"
#include "ibmr/sfm/track.hpp"

namespace ibmr {
namespace sfm {

struct IncrementalSfMOptions {
  int fundamental_ransac_max_iterations = 800;
  double fundamental_sampson_threshold = 1e-3;
  int min_fundamental_inliers = 24;
  double min_median_pixel_disparity = 2.0;
  int min_triangulated_points_after_init = 12;
  int pnp_ransac_max_iterations = 400;
  double pnp_reprojection_inlier_threshold_px = 2.0;
  int pnp_refine_gauss_newton_iterations = 12;
  std::uint64_t random_seed = 1;
  int bundle_adjustment_max_iterations = 15;
  // Run point-only BA after every `ba_every_new_cameras` new cameras (1 =
  // after each registration). Set 0 to run BA only once at the end.
  int ba_every_new_cameras = 1;
  bool use_joint_ba = false;
  double joint_ba_lambda = 1e-4;
  bool joint_ba_fix_second_camera = true;
};

struct IncrementalSfMResult {
  bool ok = false;
  std::string message;
  int initial_view_a = -1;
  int initial_view_b = -1;
  std::vector<Eigen::Matrix3d> R_world_to_cam;
  std::vector<Eigen::Vector3d> t_world_to_cam;
  std::vector<Eigen::Vector3d> world_points;
  std::vector<char> track_has_point;
  double final_rms_reprojection_px = 0.0;
  int bundle_adjustment_iterations = 0;
};

// `tracks[k]` uses `Observation::view_id` in [0, num_views). World points are
// indexed by track index; only a subset may be triangulated. Extrinsics use
// the same world-to-camera convention as `ibmr::geometry` PnP / triangulation.
bool RunIncrementalSfM(const std::vector<Track>& tracks, int num_views,
                       const ibmr::geometry::CameraIntrinsics& cam,
                       const IncrementalSfMOptions& options,
                       IncrementalSfMResult* result);

}  // namespace sfm
}  // namespace ibmr
