#pragma once

#include <Eigen/Dense>

#include <string>
#include <vector>

namespace ibmr {
namespace io {

struct OrbFrameFeatures {
  std::vector<Eigen::Vector2d> keypoints_uv;
  // Binary ORB descriptors flattened row-major [num_keypoints * descriptor_len].
  std::vector<unsigned char> descriptors;
  int descriptor_len = 0;
};

struct PairwiseFeatureMatches {
  int view_a = -1;
  int view_b = -1;
  std::vector<int> feature_index_a;
  std::vector<int> feature_index_b;
  std::vector<Eigen::Vector2d> uv_a;
  std::vector<Eigen::Vector2d> uv_b;
};

struct OrbMatcherOptions {
  int max_features = 1200;
  double lowe_ratio = 0.8;
  bool cross_check = false;
  bool mutual_check = false;
};

// Returns false with an English error message when OpenCV is unavailable or
// image loading / ORB extraction fails.
bool ExtractOrbFeatures(const std::string& image_path,
                        const OrbMatcherOptions& options,
                        OrbFrameFeatures* out_features,
                        std::string* error_message);

// Match two ORB feature sets with Hamming + Lowe ratio.
bool MatchOrbPair(const OrbFrameFeatures& a, const OrbFrameFeatures& b,
                  const OrbMatcherOptions& options,
                  std::vector<std::pair<int, int>>* out_index_pairs,
                  std::string* error_message);

}  // namespace io
}  // namespace ibmr
