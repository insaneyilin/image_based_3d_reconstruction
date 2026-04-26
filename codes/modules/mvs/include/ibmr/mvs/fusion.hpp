#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include <Eigen/Dense>

#include "ibmr/mvs/depth_estimation.hpp"

namespace ibmr {
namespace mvs {

struct FusionOptions {
  float min_confidence = 0.25F;
  int pixel_step = 2;
  double max_reprojection_error_px = 2.5;
  double max_depth_error_abs = 0.1;
  double max_depth_error_ratio = 0.03;
  int min_consistent_views = 1;
};

struct ColoredPoint {
  Eigen::Vector3d xyz = Eigen::Vector3d::Zero();
  std::uint8_t r = 0;
  std::uint8_t g = 0;
  std::uint8_t b = 0;
};

bool FuseDepthMaps(const std::vector<MvsView>& views,
                   const std::vector<DepthMap>& depth_maps,
                   const FusionOptions& options,
                   std::vector<ColoredPoint>* fused_points,
                   std::string* error_message);

bool WriteColoredPointsPly(const std::string& path,
                           const std::vector<ColoredPoint>& points,
                           std::string* error_message);

}  // namespace mvs
}  // namespace ibmr
