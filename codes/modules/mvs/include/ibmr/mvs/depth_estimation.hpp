#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include <Eigen/Dense>

namespace ibmr {
namespace mvs {

struct MvsView {
  int view_id = -1;
  std::string image_path;
  Eigen::Matrix3d k = Eigen::Matrix3d::Identity();
  Eigen::Matrix3d r_world_to_cam = Eigen::Matrix3d::Identity();
  Eigen::Vector3d t_world_to_cam = Eigen::Vector3d::Zero();
  int width = 0;
  int height = 0;
};

struct DepthEstimationOptions {
  int max_neighbors = 4;
  int patch_radius = 3;
  int pixel_step = 2;
  int depth_samples = 64;
  // If min_depth <= 0 or max_depth <= min_depth, range is auto-estimated.
  double min_depth = -1.0;
  double max_depth = -1.0;
  double auto_min_depth_floor = 0.2;
  double auto_max_depth_ceiling = 200.0;
  double auto_min_disparity_px = 1.5;
  double auto_max_disparity_px = -1.0;
  double min_ncc_score = 0.3;
  int min_consistent_sources = 1;

  int pm_iterations = 3;
  int pm_num_random_init_samples = 5;
  double pm_perturbation_decay = 0.5;
  double pm_initial_perturbation_ratio = 0.5;
  std::uint64_t pm_random_seed = 42;
};

struct DepthMap {
  int width = 0;
  int height = 0;
  std::vector<float> depth;
  std::vector<float> confidence;
};

bool EstimateDepthMap(const MvsView& reference_view,
                      const std::vector<MvsView>& source_views,
                      const DepthEstimationOptions& options, DepthMap* out_map,
                      std::string* error_message);

bool EstimateDepthRangeFromViews(const MvsView& reference_view,
                                 const std::vector<MvsView>& source_views,
                                 const DepthEstimationOptions& options,
                                 double* out_min_depth, double* out_max_depth,
                                 std::string* error_message);

bool WriteDepthMapText(const std::string& path, const DepthMap& map,
                       std::string* error_message);

}  // namespace mvs
}  // namespace ibmr
