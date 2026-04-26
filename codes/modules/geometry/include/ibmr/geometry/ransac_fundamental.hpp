#pragma once

#include <Eigen/Dense>
#include <cstdint>
#include <vector>

namespace ibmr {
namespace geometry {

struct RansacFundamentalResult {
  Eigen::Matrix3d f = Eigen::Matrix3d::Zero();
  std::vector<int> inlier_indices;
  int iterations_used = 0;
};

RansacFundamentalResult RansacFundamental(const Eigen::MatrixXd& pts,
                                          int max_iterations,
                                          double sampson_threshold,
                                          std::uint64_t random_seed);

}  // namespace geometry
}  // namespace ibmr
