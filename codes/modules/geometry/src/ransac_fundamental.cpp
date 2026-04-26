#include "ibmr/geometry/ransac_fundamental.hpp"

#include <algorithm>
#include <random>
#include <set>
#include <vector>

#include "ibmr/geometry/fundamental.hpp"

namespace ibmr {
namespace geometry {

RansacFundamentalResult RansacFundamental(const Eigen::MatrixXd& pts,
                                          int max_iterations,
                                          double sampson_threshold,
                                          std::uint64_t random_seed) {
  RansacFundamentalResult out;
  if (pts.rows() != 4 || pts.cols() < 8 || max_iterations <= 0) {
    return out;
  }

  const int n = static_cast<int>(pts.cols());
  std::mt19937_64 rng(random_seed);
  std::uniform_int_distribution<int> dist(0, n - 1);

  int best_inlier_count = -1;
  Eigen::Matrix3d best_f = Eigen::Matrix3d::Zero();
  std::vector<int> best_inliers;

  for (int it = 0; it < max_iterations; ++it) {
    std::set<int> chosen;
    while (chosen.size() < 8) {
      chosen.insert(dist(rng));
    }
    std::vector<int> idx(chosen.begin(), chosen.end());

    const Eigen::Matrix3d f_est = EstimateFundamental8Point(pts, idx);
    if (!f_est.allFinite()) {
      continue;
    }

    std::vector<int> inliers;
    inliers.reserve(static_cast<std::size_t>(n));
    for (int i = 0; i < n; ++i) {
      const Eigen::Vector3d x1(pts(0, i), pts(1, i), 1.0);
      const Eigen::Vector3d x2(pts(2, i), pts(3, i), 1.0);
      if (SampsonDistanceFundamental(x1, x2, f_est) <= sampson_threshold) {
        inliers.push_back(i);
      }
    }

    if (static_cast<int>(inliers.size()) > best_inlier_count) {
      best_inlier_count = static_cast<int>(inliers.size());
      best_f = f_est;
      best_inliers = std::move(inliers);
    }
  }

  out.f = best_f;
  out.inlier_indices = std::move(best_inliers);
  out.iterations_used = max_iterations;
  return out;
}

}  // namespace geometry
}  // namespace ibmr
