#pragma once

#include <Eigen/Dense>
#include <string>
#include <vector>

#include "ibmr/sfm/track.hpp"

namespace ibmr {
namespace sfm {

// One pairwise block: matches connect local feature indices between `view_a`
// and `view_b`. UV arrays must have the same length as the index arrays.
struct PairwiseMatches {
  int view_a = 0;
  int view_b = 0;
  std::vector<int> feature_index_a;
  std::vector<int> feature_index_b;
  std::vector<Eigen::Vector2d> uv_a;
  std::vector<Eigen::Vector2d> uv_b;
};

// Merge pairwise correspondences into multi-view tracks with union-find.
// Tracks with conflicting UV in the same view (duplicate assignment) are
// dropped. Empty `out_tracks` on unrecoverable input.
void BuildTracksFromPairwiseMatches(const std::vector<PairwiseMatches>& pairs,
                                    int min_observations_per_track,
                                    std::vector<Track>* out_tracks,
                                    std::string* diagnostic_message);

}  // namespace sfm
}  // namespace ibmr
