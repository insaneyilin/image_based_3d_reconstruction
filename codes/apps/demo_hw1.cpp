#include <cstdlib>
#include <fstream>
#include <iostream>
#include <nlohmann/json.hpp>
#include <string>
#include <vector>

#if defined(IBMR_HAS_OPENCV)
#include <filesystem>
#endif

#include "ibmr_paths.h"
#include "ibmr/geometry/camera.hpp"
#include "ibmr/geometry/fundamental.hpp"
#include "ibmr/geometry/pose_from_fundamental.hpp"
#include "ibmr/geometry/ransac_fundamental.hpp"
#include "ibmr/io/correspondences.hpp"

#if defined(IBMR_HAS_OPENCV)
#include <algorithm>
#include <opencv2/features2d.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#endif

namespace {

void PrintUsage() {
  std::cout
      << "Usage:\n"
      << "  demo_hw1 fundamental [--config path] correspondences.txt\n"
      << "  demo_hw1 match [--ratio 0.8] [--out path.png] img1.png img2.png\n"
      << "\n"
      << "Notes:\n"
      << "  - Correspondence file format: each line 'x1 y1 x2 y2' (whitespace "
         "separated).\n"
      << "  - Default config: <codes>/configs/hw1_ransac.json (absolute path "
         "from build)\n"
#if defined(IBMR_HAS_OPENCV)
      << "  - match: Lowe-ratio inliers drawn to a PNG (default filename "
         "match_<img1_stem>_vs_<img2_stem>.png; --out overrides; per-match "
         "HSV colors for points and lines; at most 500 correspondences drawn "
         "if there are more inliers).\n"
#endif
#if !defined(IBMR_HAS_OPENCV)
      << "  - 'match' mode requires OpenCV (rebuild with OpenCV installed and "
         "IBMR_WITH_OPENCV=ON).\n"
#endif
      << std::endl;
}

bool LoadHw1Config(const std::string& path, int* max_iters, double* thresh,
                   std::uint64_t* seed) {
  std::ifstream in(path);
  if (!in) {
    std::cerr << "Failed to open config: " << path << std::endl;
    return false;
  }
  nlohmann::json j;
  in >> j;
  *max_iters = j.value("ransac_max_iterations", 2000);
  *thresh = j.value("ransac_sampson_threshold", 1e-3);
  *seed = j.value("random_seed", 42ULL);
  return true;
}

int RunFundamental(int argc, char** argv) {
  std::string config_path =
      std::string(IBMR_CODES_DIR) + "/configs/hw1_ransac.json";
  int argi = 2;
  while (argi + 1 < argc) {
    const std::string flag = argv[argi];
    if (flag == "--config") {
      config_path = argv[argi + 1];
      argi += 2;
      continue;
    }
    std::cerr << "Unknown flag: " << flag << std::endl;
    PrintUsage();
    return 2;
  }
  if (argi >= argc) {
    PrintUsage();
    return 2;
  }
  const std::string corr_path = argv[argi];

  int max_iters = 2000;
  double thresh = 1e-3;
  std::uint64_t seed = 42;
  if (!LoadHw1Config(config_path, &max_iters, &thresh, &seed)) {
    return 3;
  }

  Eigen::MatrixXd pts;
  if (!ibmr::io::LoadCorrespondences2d2d(corr_path, &pts)) {
    return 4;
  }
  if (pts.cols() < 8) {
    std::cerr << "Need at least 8 correspondences, got " << pts.cols()
              << std::endl;
    return 5;
  }

  const auto ransac =
      ibmr::geometry::RansacFundamental(pts, max_iters, thresh, seed);
  const int inlier_count = static_cast<int>(ransac.inlier_indices.size());
  const double ratio =
      static_cast<double>(inlier_count) / static_cast<double>(pts.cols());

  std::cout << "RANSAC iterations (requested): " << max_iters << "\n";
  std::cout << "Sampson threshold: " << thresh << "\n";
  std::cout << "Inliers: " << inlier_count << " / " << pts.cols() << " ("
            << ratio << ")\n";
  std::cout << "F (pixels):\n" << ransac.f << "\n";

  ibmr::geometry::CameraIntrinsics cam;
  cam.k << 800.0, 0.0, 320.0, 0.0, 800.0, 240.0, 0.0, 0.0, 1.0;
  std::cout << "Pose recovery uses a demo default intrinsics K; "
               "for real metric pose, use calibrated intrinsics.\n";
  const ibmr::geometry::RelativePose pose =
      ibmr::geometry::RecoverPoseFromFundamental(pts, cam, ransac.f);
  std::cout << "Recovered relative rotation R:\n" << pose.R << "\n";
  std::cout << "Recovered translation t (direction):\n"
            << pose.t.transpose() << "\n";

  return 0;
}

#if defined(IBMR_HAS_OPENCV)
std::string DefaultMatchVisualizationPath(const std::string& img1_path,
                                            const std::string& img2_path) {
  namespace fs = std::filesystem;
  return std::string("match_") + fs::path(img1_path).stem().string() + "_vs_" +
         fs::path(img2_path).stem().string() + ".png";
}

// Distinct BGR color per match index (full hue sweep) for easy correspondence.
cv::Scalar MatchColorBgr(std::size_t index, std::size_t num_matches) {
  double hue = 0.0;
  if (num_matches <= 1) {
    hue = 90.0;
  } else {
    hue = 179.0 * static_cast<double>(index) /
          static_cast<double>(num_matches - 1);
  }
  cv::Mat hsv(1, 1, CV_8UC3);
  hsv.at<cv::Vec3b>(0, 0) =
      cv::Vec3b(static_cast<uchar>(hue), 255, 255);
  cv::Mat bgr;
  cv::cvtColor(hsv, bgr, cv::COLOR_HSV2BGR);
  const cv::Vec3b c = bgr.at<cv::Vec3b>(0, 0);
  return cv::Scalar(c[0], c[1], c[2]);
}

void DrawColoredCorrespondences(const cv::Mat& bgr1, const cv::Mat& bgr2,
                                  const std::vector<cv::KeyPoint>& kp1,
                                  const std::vector<cv::KeyPoint>& kp2,
                                  const std::vector<cv::DMatch>& matches,
                                  cv::Mat* out_canvas) {
  const int h = std::max(bgr1.rows, bgr2.rows);
  const int w = bgr1.cols + bgr2.cols;
  cv::Mat canvas(h, w, CV_8UC3, cv::Scalar(24, 24, 24));
  bgr1.copyTo(canvas(cv::Rect(0, 0, bgr1.cols, bgr1.rows)));
  bgr2.copyTo(canvas(cv::Rect(bgr1.cols, 0, bgr2.cols, bgr2.rows)));

  for (std::size_t i = 0; i < matches.size(); ++i) {
    const cv::DMatch& dm = matches[i];
    if (dm.queryIdx < 0 || dm.trainIdx < 0 ||
        static_cast<std::size_t>(dm.queryIdx) >= kp1.size() ||
        static_cast<std::size_t>(dm.trainIdx) >= kp2.size()) {
      continue;
    }
    const cv::Scalar color = MatchColorBgr(i, matches.size());
    const cv::Point2f pt1 = kp1[static_cast<std::size_t>(dm.queryIdx)].pt;
    const cv::Point2f pt2(
        kp2[static_cast<std::size_t>(dm.trainIdx)].pt.x +
            static_cast<float>(bgr1.cols),
        kp2[static_cast<std::size_t>(dm.trainIdx)].pt.y);
    cv::line(canvas, pt1, pt2, color, 2, cv::LINE_AA);
    cv::circle(canvas, pt1, 4, color, -1, cv::LINE_AA);
    cv::circle(canvas, pt2, 4, color, -1, cv::LINE_AA);
  }
  *out_canvas = canvas;
}

int RunMatch(int argc, char** argv) {
  double ratio_th = 0.8;
  std::string out_path;
  int argi = 2;
  // Consume only known options; stop at first positional (image path). A
  // naive "while (argi + 1 < argc)" loop mis-pairs image paths as flags.
  while (argi < argc) {
    const std::string token = argv[argi];
    if (token == "--ratio") {
      if (argi + 1 >= argc) {
        std::cerr << "--ratio requires a numeric value\n";
        PrintUsage();
        return 2;
      }
      ratio_th = std::stod(argv[argi + 1]);
      argi += 2;
      continue;
    }
    if (token == "--out") {
      if (argi + 1 >= argc) {
        std::cerr << "--out requires a file path\n";
        PrintUsage();
        return 2;
      }
      out_path = argv[argi + 1];
      argi += 2;
      continue;
    }
    if (!token.empty() && token[0] == '-') {
      std::cerr << "Unknown flag: " << token << std::endl;
      PrintUsage();
      return 2;
    }
    break;
  }
  if (argi + 1 >= argc) {
    PrintUsage();
    return 2;
  }
  const std::string p1 = argv[argi];
  const std::string p2 = argv[argi + 1];
  if (out_path.empty()) {
    out_path = DefaultMatchVisualizationPath(p1, p2);
  }

  cv::Mat img1 = cv::imread(p1, cv::IMREAD_GRAYSCALE);
  cv::Mat img2 = cv::imread(p2, cv::IMREAD_GRAYSCALE);
  if (img1.empty() || img2.empty()) {
    std::cerr << "Failed to read images.\n";
    return 6;
  }

  auto orb = cv::ORB::create(800);
  std::vector<cv::KeyPoint> kp1;
  std::vector<cv::KeyPoint> kp2;
  cv::Mat d1;
  cv::Mat d2;
  orb->detectAndCompute(img1, cv::noArray(), kp1, d1);
  orb->detectAndCompute(img2, cv::noArray(), kp2, d2);

  cv::BFMatcher matcher(cv::NORM_HAMMING, /*crossCheck=*/false);
  std::vector<std::vector<cv::DMatch>> knn;
  matcher.knnMatch(d1, d2, knn, 2);

  std::vector<cv::DMatch> good_matches;
  good_matches.reserve(knn.size());
  for (const auto& m : knn) {
    if (m.size() < 2) {
      continue;
    }
    const double ratio = static_cast<double>(m[0].distance) /
                         static_cast<double>(m[1].distance + 1e-9);
    if (ratio < ratio_th) {
      good_matches.push_back(m[0]);
    }
  }

  constexpr int kMaxMatchesToDraw = 500;
  std::vector<cv::DMatch> matches_for_draw = good_matches;
  if (static_cast<int>(matches_for_draw.size()) > kMaxMatchesToDraw) {
    matches_for_draw.resize(static_cast<size_t>(kMaxMatchesToDraw));
    std::cout << "Note: drawing first " << kMaxMatchesToDraw << " of "
              << good_matches.size() << " matches in PNG for readability.\n";
  }

  cv::Mat vis1;
  cv::Mat vis2;
  cv::cvtColor(img1, vis1, cv::COLOR_GRAY2BGR);
  cv::cvtColor(img2, vis2, cv::COLOR_GRAY2BGR);
  cv::Mat vis;
  DrawColoredCorrespondences(vis1, vis2, kp1, kp2, matches_for_draw, &vis);
  if (!cv::imwrite(out_path, vis)) {
    std::cerr << "Failed to write visualization PNG: " << out_path << "\n";
    return 8;
  }

  std::cout << "ORB keypoints: " << kp1.size() << " / " << kp2.size() << "\n";
  std::cout << "Lowe ratio test kept matches: " << good_matches.size()
            << " (ratio<" << ratio_th << ")\n";
  std::cout << "Wrote match visualization: " << out_path << "\n";
  return 0;
}
#endif

}  // namespace

int main(int argc, char** argv) {
  if (argc < 2) {
    PrintUsage();
    return 2;
  }
  const std::string mode = argv[1];
  if (mode == "fundamental") {
    return RunFundamental(argc, argv);
  }
  if (mode == "match") {
#if defined(IBMR_HAS_OPENCV)
    return RunMatch(argc, argv);
#else
    std::cerr << "OpenCV not available in this build.\n";
    PrintUsage();
    return 7;
#endif
  }

  PrintUsage();
  return 2;
}
