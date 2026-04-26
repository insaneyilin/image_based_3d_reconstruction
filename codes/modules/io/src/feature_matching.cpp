#include "ibmr/io/feature_matching.hpp"

#include <algorithm>
#include <set>

#if defined(IBMR_IO_HAS_OPENCV)
#include <opencv2/core.hpp>
#include <opencv2/features2d.hpp>
#include <opencv2/imgcodecs.hpp>
#endif

namespace ibmr {
namespace io {

namespace {

bool ValidateDescriptor(const OrbFrameFeatures& f, std::string* error_message) {
  if (f.descriptor_len <= 0) {
    if (error_message != nullptr) {
      *error_message = "Invalid ORB descriptor length.";
    }
    return false;
  }
  if (f.keypoints_uv.empty()) {
    if (error_message != nullptr) {
      *error_message = "No keypoints in ORB feature set.";
    }
    return false;
  }
  if (f.descriptors.size() !=
      static_cast<size_t>(f.descriptor_len * static_cast<int>(f.keypoints_uv.size()))) {
    if (error_message != nullptr) {
      *error_message = "Descriptor buffer size does not match keypoint count.";
    }
    return false;
  }
  return true;
}

}  // namespace

bool ExtractOrbFeatures(const std::string& image_path,
                        const OrbMatcherOptions& options,
                        OrbFrameFeatures* out_features,
                        std::string* error_message) {
  if (out_features == nullptr) {
    return false;
  }
  out_features->keypoints_uv.clear();
  out_features->descriptors.clear();
  out_features->descriptor_len = 0;
#if !defined(IBMR_IO_HAS_OPENCV)
  (void)image_path;
  (void)options;
  if (error_message != nullptr) {
    *error_message =
        "OpenCV is not enabled. Reconfigure with -DIBMR_WITH_OPENCV=ON.";
  }
  return false;
#else
  cv::Mat image = cv::imread(image_path, cv::IMREAD_GRAYSCALE);
  if (image.empty()) {
    if (error_message != nullptr) {
      *error_message = "Failed to read image for ORB extraction.";
    }
    return false;
  }
  const int max_features = std::max(32, options.max_features);
  cv::Ptr<cv::ORB> orb = cv::ORB::create(max_features);

  std::vector<cv::KeyPoint> kps;
  cv::Mat descriptors;
  orb->detectAndCompute(image, cv::noArray(), kps, descriptors);
  if (kps.empty() || descriptors.empty()) {
    if (error_message != nullptr) {
      *error_message = "ORB extraction returned no descriptors.";
    }
    return false;
  }
  out_features->descriptor_len = descriptors.cols;
  out_features->keypoints_uv.reserve(kps.size());
  out_features->descriptors.resize(
      static_cast<size_t>(descriptors.rows * descriptors.cols));
  for (const auto& kp : kps) {
    out_features->keypoints_uv.emplace_back(kp.pt.x, kp.pt.y);
  }
  for (int r = 0; r < descriptors.rows; ++r) {
    for (int c = 0; c < descriptors.cols; ++c) {
      out_features->descriptors[static_cast<size_t>(r * descriptors.cols + c)] =
          descriptors.at<unsigned char>(r, c);
    }
  }
  return true;
#endif
}

bool MatchOrbPair(const OrbFrameFeatures& a, const OrbFrameFeatures& b,
                  const OrbMatcherOptions& options,
                  std::vector<std::pair<int, int>>* out_index_pairs,
                  std::string* error_message) {
  if (out_index_pairs == nullptr) {
    return false;
  }
  out_index_pairs->clear();
#if !defined(IBMR_IO_HAS_OPENCV)
  (void)a;
  (void)b;
  (void)options;
  if (error_message != nullptr) {
    *error_message =
        "OpenCV is not enabled. Reconfigure with -DIBMR_WITH_OPENCV=ON.";
  }
  return false;
#else
  if (!ValidateDescriptor(a, error_message) || !ValidateDescriptor(b, error_message)) {
    return false;
  }
  if (a.descriptor_len != b.descriptor_len) {
    if (error_message != nullptr) {
      *error_message = "Descriptor length mismatch between two views.";
    }
    return false;
  }
  cv::Mat da(static_cast<int>(a.keypoints_uv.size()), a.descriptor_len, CV_8U);
  cv::Mat db(static_cast<int>(b.keypoints_uv.size()), b.descriptor_len, CV_8U);
  for (int r = 0; r < da.rows; ++r) {
    for (int c = 0; c < da.cols; ++c) {
      da.at<unsigned char>(r, c) =
          a.descriptors[static_cast<size_t>(r * da.cols + c)];
    }
  }
  for (int r = 0; r < db.rows; ++r) {
    for (int c = 0; c < db.cols; ++c) {
      db.at<unsigned char>(r, c) =
          b.descriptors[static_cast<size_t>(r * db.cols + c)];
    }
  }

  const double ratio_th = std::min(0.99, std::max(0.1, options.lowe_ratio));
  auto ratio_match = [&](const cv::Mat& left, const cv::Mat& right,
                         std::vector<std::pair<int, int>>* out) {
    out->clear();
    cv::BFMatcher matcher(cv::NORM_HAMMING, options.cross_check);
    std::vector<std::vector<cv::DMatch>> knn;
    matcher.knnMatch(left, right, knn, 2);
    out->reserve(knn.size());
    for (const auto& m : knn) {
      if (m.size() < 2) {
        continue;
      }
      const double ratio = static_cast<double>(m[0].distance) /
                           static_cast<double>(m[1].distance + 1e-9);
      if (ratio < ratio_th) {
        out->emplace_back(m[0].queryIdx, m[0].trainIdx);
      }
    }
  };

  std::vector<std::pair<int, int>> ab;
  ratio_match(da, db, &ab);
  if (!options.mutual_check) {
    *out_index_pairs = std::move(ab);
    return true;
  }

  std::vector<std::pair<int, int>> ba;
  ratio_match(db, da, &ba);
  std::set<std::pair<int, int>> ba_reversed;
  for (const auto& m : ba) {
    ba_reversed.emplace(m.second, m.first);
  }
  out_index_pairs->reserve(ab.size());
  for (const auto& m : ab) {
    if (ba_reversed.find(m) != ba_reversed.end()) {
      out_index_pairs->push_back(m);
    }
  }
  return true;
#endif
}

}  // namespace io
}  // namespace ibmr
