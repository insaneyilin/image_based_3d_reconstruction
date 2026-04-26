#pragma once

#include <vector>

#include <Eigen/Dense>

namespace ibmr {
namespace sfm {

// A single 2D measurement associated with a view and a local feature index.
struct Observation {
  int view_id = 0;
  int feature_index = 0;
  Eigen::Vector2d uv = Eigen::Vector2d::Zero();
};

// Correspondence chain for one world point across multiple views.
struct Track {
  std::vector<Observation> observations;
};

}  // namespace sfm
}  // namespace ibmr
