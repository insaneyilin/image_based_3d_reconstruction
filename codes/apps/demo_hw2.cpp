#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <limits>
#include <nlohmann/json.hpp>
#include <random>
#include <string>
#include <vector>

#define STB_IMAGE_WRITE_IMPLEMENTATION
#include "stb_image_write.h"

#include "ibmr_paths.h"
#include "ibmr/geometry/camera.hpp"
#include "ibmr/geometry/pnp.hpp"
#include "ibmr/geometry/triangulation.hpp"
#include "ibmr/sfm/bundle_adjustment.hpp"

namespace {

constexpr double kPi = 3.14159265358979323846;

// Coordinate convention (same as unit tests and demo_hw1 / pose_from_fundamental):
// - World frame equals camera-0 frame: X_c0 = R0*Xw + t0 with R0=I, t0=0 so X_c0 = Xw.
// - Camera 1: X_c1 = R1*Xw + t1; projection u = K * X_c / Z with Z the third component
//   of X_c in each camera.
// Synthetic points are sampled in world space (same ranges as test_geometry_hw2.cpp)
// with rejection until both cameras have positive depth (Z>0).

void PrintUsage() {
  std::cout << "Usage: demo_hw2 [--config path] [--viz path.png]\n"
            << "  Synthetic two-view pipeline: noisy triangulation, PnP (RANSAC DLT "
               "+ GN), two-view point BA.\n"
            << "  Default config: <codes>/configs/hw2_pnp_ransac.json\n"
            << "  Optional --viz writes a PNG (two panels: cam0 and cam1 pixels).\n";
}

struct Hw2Config {
  int pnp_ransac_max_iterations = 200;
  double pnp_reprojection_inlier_threshold_px = 2.0;
  int pnp_refine_gauss_newton_iterations = 8;
  int bundle_adjustment_max_iterations = 12;
  int min_cam1_points_in_frame = 16;
  double pixel_noise_std = 0.5;
  std::uint64_t random_seed = 7;
};

bool LoadHw2Config(const std::string& path, Hw2Config* cfg) {
  std::ifstream in(path);
  if (!in) {
    std::cerr << "Failed to open config: " << path << std::endl;
    return false;
  }
  nlohmann::json j;
  in >> j;
  cfg->pnp_ransac_max_iterations = j.value("pnp_ransac_max_iterations", 200);
  cfg->pnp_reprojection_inlier_threshold_px =
      j.value("pnp_reprojection_inlier_threshold_px", 2.0);
  cfg->pnp_refine_gauss_newton_iterations =
      j.value("pnp_refine_gauss_newton_iterations", 8);
  cfg->bundle_adjustment_max_iterations =
      j.value("bundle_adjustment_max_iterations", 12);
  cfg->min_cam1_points_in_frame = j.value("min_cam1_points_in_frame", 16);
  cfg->pixel_noise_std = j.value("pixel_noise_std", 0.5);
  cfg->random_seed = j.value("random_seed", 7ULL);
  cfg->min_cam1_points_in_frame =
      std::max(0, std::min(24, cfg->min_cam1_points_in_frame));
  return true;
}

Eigen::Matrix3d RandomRotation(std::mt19937_64* rng) {
  std::normal_distribution<double> gauss(0.0, 1.0);
  Eigen::Quaterniond q(gauss(*rng), gauss(*rng), gauss(*rng), gauss(*rng));
  q.normalize();
  if (q.w() < 0.0) {
    q.coeffs() *= -1.0;
  }
  return q.toRotationMatrix();
}

struct PnpPoseMetrics {
  int visible_points = 0;
  int inliers_vs_noisy = 0;
  double mean_reproj_vs_clean = 0.0;
  double mean_reproj_vs_noisy = 0.0;
};

PnpPoseMetrics EvaluatePnpPoseMetrics(
    const std::vector<Eigen::Vector3d>& X_gt,
    const std::vector<Eigen::Vector2d>& uv_clean,
    const std::vector<Eigen::Vector2d>& uv_noisy,
    const ibmr::geometry::CameraIntrinsics& cam, const Eigen::Matrix3d& R,
    const Eigen::Vector3d& t, const double inlier_threshold_px) {
  PnpPoseMetrics m;
  double sum_reproj_vs_clean = 0.0;
  double sum_reproj_vs_noisy = 0.0;
  const int n = static_cast<int>(X_gt.size());
  for (int i = 0; i < n; ++i) {
    const Eigen::Vector3d Xc = R * X_gt[static_cast<size_t>(i)] + t;
    if (Xc(2) <= 1e-9) {
      continue;
    }
    const Eigen::Vector3d xh = cam.k * Xc;
    const Eigen::Vector2d pred = xh.head<2>() / xh(2);
    const double err_noisy = (pred - uv_noisy[static_cast<size_t>(i)]).norm();
    sum_reproj_vs_clean += (pred - uv_clean[static_cast<size_t>(i)]).norm();
    sum_reproj_vs_noisy += err_noisy;
    ++m.visible_points;
    if (err_noisy <= inlier_threshold_px) {
      ++m.inliers_vs_noisy;
    }
  }
  if (m.visible_points > 0) {
    m.mean_reproj_vs_clean =
        sum_reproj_vs_clean / static_cast<double>(m.visible_points);
    m.mean_reproj_vs_noisy =
        sum_reproj_vs_noisy / static_cast<double>(m.visible_points);
  }
  return m;
}

void SetRgb(std::vector<unsigned char>* img, int width, int height, int x, int y,
            unsigned char r, unsigned char g, unsigned char b) {
  if (x < 0 || y < 0 || x >= width || y >= height) {
    return;
  }
  const size_t o =
      (static_cast<size_t>(y) * static_cast<size_t>(width) + static_cast<size_t>(x)) *
      3U;
  (*img)[o + 0] = r;
  (*img)[o + 1] = g;
  (*img)[o + 2] = b;
}

void FillDisk(std::vector<unsigned char>* img, int width, int height, int cx, int cy,
              int radius, unsigned char r, unsigned char g, unsigned char b) {
  for (int dy = -radius; dy <= radius; ++dy) {
    for (int dx = -radius; dx <= radius; ++dx) {
      if (dx * dx + dy * dy > radius * radius) {
        continue;
      }
      SetRgb(img, width, height, cx + dx, cy + dy, r, g, b);
    }
  }
}

void DrawCross(std::vector<unsigned char>* img, int width, int height, int cx, int cy,
               int arm, unsigned char r, unsigned char g, unsigned char b) {
  for (int d = -arm; d <= arm; ++d) {
    SetRgb(img, width, height, cx + d, cy, r, g, b);
    SetRgb(img, width, height, cx, cy + d, r, g, b);
  }
}

void DrawLine(std::vector<unsigned char>* img, int width, int height, int x0, int y0,
              int x1, int y1, unsigned char r, unsigned char g, unsigned char b) {
  int dx = std::abs(x1 - x0);
  int sx = x0 < x1 ? 1 : -1;
  int dy = -std::abs(y1 - y0);
  int sy = y0 < y1 ? 1 : -1;
  int err = dx + dy;
  for (;;) {
    SetRgb(img, width, height, x0, y0, r, g, b);
    if (x0 == x1 && y0 == y1) {
      break;
    }
    const int e2 = 2 * err;
    if (e2 >= dy) {
      err += dy;
      x0 += sx;
    }
    if (e2 <= dx) {
      err += dx;
      y0 += sy;
    }
  }
}

void DrawRect(std::vector<unsigned char>* img, int width, int height, int x0, int y0,
              int x1, int y1, unsigned char r, unsigned char g, unsigned char b) {
  DrawLine(img, width, height, x0, y0, x1, y0, r, g, b);
  DrawLine(img, width, height, x1, y0, x1, y1, r, g, b);
  DrawLine(img, width, height, x1, y1, x0, y1, r, g, b);
  DrawLine(img, width, height, x0, y1, x0, y0, r, g, b);
}

// Two horizontal panels (cam0 | cam1), each 640x480, matching K principal area.
bool WriteTwoViewVizPng(
    const std::string& path, const std::vector<Eigen::Vector2d>& uv0_clean,
    const std::vector<Eigen::Vector2d>& uv0_noisy,
    const std::vector<Eigen::Vector2d>& uv1_clean,
    const std::vector<Eigen::Vector2d>& uv1_noisy,
    const std::vector<Eigen::Vector2d>& uv1_pnp_pred, int* n0_in_frame,
    int* n1_in_frame, int* n1_pred_in_frame) {
  constexpr int pw = 640;
  constexpr int ph = 480;
  constexpr int w = pw * 2;
  constexpr int h = ph;
  if (n0_in_frame != nullptr) {
    *n0_in_frame = 0;
  }
  if (n1_in_frame != nullptr) {
    *n1_in_frame = 0;
  }
  if (n1_pred_in_frame != nullptr) {
    *n1_pred_in_frame = 0;
  }

  std::vector<unsigned char> rgb(static_cast<size_t>(w) * static_cast<size_t>(h) * 3U, 225);
  // Visual anchors: panel divider + panel frames.
  DrawLine(&rgb, w, h, pw, 0, pw, h - 1, 120, 120, 120);
  DrawRect(&rgb, w, h, 0, 0, pw - 1, ph - 1, 90, 90, 90);
  DrawRect(&rgb, w, h, pw, 0, w - 1, ph - 1, 90, 90, 90);

  auto plot_panel = [&](int panel_x0, const Eigen::Vector2d& p_clean,
                        const Eigen::Vector2d& p_noisy,
                        const Eigen::Vector2d* p_extra, bool draw_extra) {
    const int ix0 = static_cast<int>(std::lround(p_clean(0))) + panel_x0;
    const int iy0 = static_cast<int>(std::lround(p_clean(1)));
    FillDisk(&rgb, w, h, ix0, iy0, 2, 40, 160, 40);
    const int ix1 = static_cast<int>(std::lround(p_noisy(0))) + panel_x0;
    const int iy1 = static_cast<int>(std::lround(p_noisy(1)));
    FillDisk(&rgb, w, h, ix1, iy1, 2, 40, 80, 200);
    if (draw_extra && p_extra != nullptr && p_extra->allFinite()) {
      const int ix2 = static_cast<int>(std::lround((*p_extra)(0))) + panel_x0;
      const int iy2 = static_cast<int>(std::lround((*p_extra)(1)));
      // Residual vector (pred -> noisy) in cam1 panel.
      DrawLine(&rgb, w, h, ix2, iy2, ix1, iy1, 245, 140, 30);
      DrawCross(&rgb, w, h, ix2, iy2, 4, 200, 40, 40);
    }
  };

  const int n = static_cast<int>(uv0_clean.size());
  for (int i = 0; i < n; ++i) {
    const int x0 = static_cast<int>(std::lround(uv0_noisy[static_cast<size_t>(i)](0)));
    const int y0 = static_cast<int>(std::lround(uv0_noisy[static_cast<size_t>(i)](1)));
    if (x0 >= 0 && x0 < pw && y0 >= 0 && y0 < ph && n0_in_frame != nullptr) {
      ++(*n0_in_frame);
    }

    const int x1 = static_cast<int>(std::lround(uv1_noisy[static_cast<size_t>(i)](0)));
    const int y1 = static_cast<int>(std::lround(uv1_noisy[static_cast<size_t>(i)](1)));
    if (x1 >= 0 && x1 < pw && y1 >= 0 && y1 < ph && n1_in_frame != nullptr) {
      ++(*n1_in_frame);
    }

    if (uv1_pnp_pred[static_cast<size_t>(i)].allFinite()) {
      const int xp =
          static_cast<int>(std::lround(uv1_pnp_pred[static_cast<size_t>(i)](0)));
      const int yp =
          static_cast<int>(std::lround(uv1_pnp_pred[static_cast<size_t>(i)](1)));
      if (xp >= 0 && xp < pw && yp >= 0 && yp < ph && n1_pred_in_frame != nullptr) {
        ++(*n1_pred_in_frame);
      }
    }

    plot_panel(0, uv0_clean[static_cast<size_t>(i)],
               uv0_noisy[static_cast<size_t>(i)], nullptr, false);
    plot_panel(pw, uv1_clean[static_cast<size_t>(i)],
               uv1_noisy[static_cast<size_t>(i)],
               &uv1_pnp_pred[static_cast<size_t>(i)], true);
  }

  const int ok =
      stbi_write_png(path.c_str(), w, h, 3, rgb.data(), w * 3);
  return ok != 0;
}

}  // namespace

int main(int argc, char** argv) {
  std::string config_path =
      std::string(IBMR_CODES_DIR) + "/configs/hw2_pnp_ransac.json";
  std::string viz_path;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    if (a == "--help" || a == "-h") {
      PrintUsage();
      return 0;
    }
    if (a == "--config" && i + 1 < argc) {
      config_path = argv[i + 1];
      ++i;
      continue;
    }
    if (a == "--viz" && i + 1 < argc) {
      viz_path = argv[i + 1];
      ++i;
      continue;
    }
    std::cerr << "Unknown argument: " << a << std::endl;
    PrintUsage();
    return 2;
  }

  Hw2Config cfg;
  if (!LoadHw2Config(config_path, &cfg)) {
    return 3;
  }

  std::mt19937_64 rng(cfg.random_seed);
  std::normal_distribution<double> noise(0.0, cfg.pixel_noise_std);

  ibmr::geometry::CameraIntrinsics cam;
  cam.k << 800.0, 0.0, 320.0, 0.0, 800.0, 240.0, 0.0, 0.0, 1.0;

  Eigen::Vector3d t1(0.15, -0.08, 0.05);
  t1.normalize();

  const Eigen::Matrix3d R0 = Eigen::Matrix3d::Identity();
  const Eigen::Vector3d t0 = Eigen::Vector3d::Zero();

  constexpr int k_num_points = 24;
  std::vector<Eigen::Vector3d> X_gt(static_cast<size_t>(k_num_points));
  std::vector<Eigen::Vector2d> uv0(static_cast<size_t>(k_num_points));
  std::vector<Eigen::Vector2d> uv1(static_cast<size_t>(k_num_points));
  std::vector<Eigen::Vector2d> uv0_n(static_cast<size_t>(k_num_points));
  std::vector<Eigen::Vector2d> uv1_n(static_cast<size_t>(k_num_points));

  // Same world-frame box idea as test_geometry_hw2 (triangulation / BA tests).
  // A random R1 can place the entire positive box behind camera 1; resample R1
  // until all points are drawn (same pattern as tests, but robust to rotation).
  std::uniform_real_distribution<double> ux(0.2, 0.8);
  std::uniform_real_distribution<double> uy(0.2, 0.8);
  std::uniform_real_distribution<double> uz(3.0, 8.0);
  constexpr double k_min_depth = 1e-3;
  constexpr int k_per_point_attempts = 5000;
  constexpr int k_scene_rotation_attempts = 256;

  Eigen::Matrix3d R1 = Eigen::Matrix3d::Identity();
  bool scene_ready = false;
  int accepted_cam1_in_frame = 0;
  int best_cam1_in_frame = -1;
  for (int scene_it = 0; scene_it < k_scene_rotation_attempts; ++scene_it) {
    const Eigen::Matrix3d R1_try = RandomRotation(&rng);
    bool full = true;
    int cam1_in_frame_try = 0;
    for (int i = 0; i < k_num_points; ++i) {
      Eigen::Vector3d Xw;
      bool ok = false;
      for (int attempt = 0; attempt < k_per_point_attempts; ++attempt) {
        Xw << ux(rng), uy(rng), uz(rng);
        const Eigen::Vector3d Xc0 = R0 * Xw + t0;
        const Eigen::Vector3d Xc1 = R1_try * Xw + t1;
        if (Xc0(2) > k_min_depth && Xc1(2) > k_min_depth) {
          ok = true;
          break;
        }
      }
      if (!ok) {
        full = false;
        break;
      }
      X_gt[static_cast<size_t>(i)] = Xw;
      const Eigen::Vector3d Xc0 = R0 * Xw + t0;
      const Eigen::Vector3d Xc1 = R1_try * Xw + t1;
      const Eigen::Vector3d h0 = cam.k * Xc0;
      const Eigen::Vector3d h1 = cam.k * Xc1;
      uv0[static_cast<size_t>(i)] = h0.head<2>() / h0(2);
      uv1[static_cast<size_t>(i)] = h1.head<2>() / h1(2);
      const int u1 =
          static_cast<int>(std::lround(uv1[static_cast<size_t>(i)](0)));
      const int v1 =
          static_cast<int>(std::lround(uv1[static_cast<size_t>(i)](1)));
      if (u1 >= 0 && u1 < 640 && v1 >= 0 && v1 < 480) {
        ++cam1_in_frame_try;
      }
      uv0_n[static_cast<size_t>(i)] =
          uv0[static_cast<size_t>(i)] +
          Eigen::Vector2d(noise(rng), noise(rng));
      uv1_n[static_cast<size_t>(i)] =
          uv1[static_cast<size_t>(i)] +
          Eigen::Vector2d(noise(rng), noise(rng));
    }
    best_cam1_in_frame = std::max(best_cam1_in_frame, cam1_in_frame_try);
    if (full && cam1_in_frame_try >= cfg.min_cam1_points_in_frame) {
      R1 = R1_try;
      accepted_cam1_in_frame = cam1_in_frame_try;
      scene_ready = true;
      break;
    }
  }
  if (!scene_ready) {
    std::cerr << "Failed to sample a random rotation and world points with positive "
                 "depth in both cameras while meeting min_cam1_points_in_frame="
              << cfg.min_cam1_points_in_frame << ". Best scene had "
              << best_cam1_in_frame << " / " << k_num_points
              << " cam1 points in frame."
              << std::endl;
    return 4;
  }
  std::cout << "Scene acceptance: cam1 in-frame points (clean) = "
            << accepted_cam1_in_frame << " / " << k_num_points
            << " (min required: " << cfg.min_cam1_points_in_frame << ")\n";

  Eigen::Matrix<double, 3, 4> P0;
  P0.block<3, 3>(0, 0) = cam.k * R0;
  P0.col(3) = cam.k * t0;
  Eigen::Matrix<double, 3, 4> P1;
  P1.block<3, 3>(0, 0) = cam.k * R1;
  P1.col(3) = cam.k * t1;

  double tri_err_sum = 0.0;
  int tri_ok = 0;
  for (int i = 0; i < k_num_points; ++i) {
    Eigen::Vector4d xh;
    ibmr::geometry::TriangulateHomogeneousDlt(
        P0, P1, uv0_n[static_cast<size_t>(i)],
        uv1_n[static_cast<size_t>(i)], &xh);
    Eigen::Vector3d X_est;
    if (!ibmr::geometry::DehomogenizeWorldPoint(xh, &X_est)) {
      continue;
    }
    tri_err_sum += (X_est - X_gt[static_cast<size_t>(i)]).norm();
    ++tri_ok;
  }
  if (tri_ok == 0) {
    std::cerr << "Triangulation produced no valid Euclidean points." << std::endl;
    return 4;
  }
  const double tri_mean = tri_err_sum / static_cast<double>(tri_ok);
  std::cout << "Mean ||X_triang - X_gt|| over " << tri_ok << " / " << k_num_points
            << " noisy triangulations: " << tri_mean << " (synthetic units)\n";

  const auto pnp = ibmr::geometry::RansacPnpDlt(
      X_gt, uv1_n, cam, cfg.pnp_ransac_max_iterations,
      cfg.pnp_reprojection_inlier_threshold_px, cfg.random_seed + 1ULL);
  const PnpPoseMetrics pnp_pre = EvaluatePnpPoseMetrics(
      X_gt, uv1, uv1_n, cam, pnp.R, pnp.t,
      cfg.pnp_reprojection_inlier_threshold_px);
  Eigen::Matrix3d R_est = pnp.R;
  Eigen::Vector3d t_est = pnp.t;
  ibmr::geometry::RefinePnpGaussNewton(
      X_gt, uv1_n, cam, cfg.pnp_refine_gauss_newton_iterations, &R_est, &t_est);

  std::vector<Eigen::Vector2d> uv1_pnp(static_cast<size_t>(k_num_points));
  for (int i = 0; i < k_num_points; ++i) {
    const Eigen::Vector3d Xc = R_est * X_gt[static_cast<size_t>(i)] + t_est;
    if (Xc(2) > 1e-12) {
      const Eigen::Vector3d xh = cam.k * Xc;
      uv1_pnp[static_cast<size_t>(i)] = xh.head<2>() / xh(2);
    } else {
      uv1_pnp[static_cast<size_t>(i)] =
          Eigen::Vector2d(std::numeric_limits<double>::quiet_NaN(),
                          std::numeric_limits<double>::quiet_NaN());
    }
  }

  const PnpPoseMetrics pnp_post = EvaluatePnpPoseMetrics(
      X_gt, uv1, uv1_n, cam, R_est, t_est, cfg.pnp_reprojection_inlier_threshold_px);

  const Eigen::Matrix3d r_err = R_est.transpose() * R1;
  const double angle = Eigen::AngleAxisd(r_err).angle();
  const double n_est = t_est.norm();
  const double n_gt = t1.norm();
  double t_cos = 0.0;
  if (n_est > 1e-12 && n_gt > 1e-12) {
    t_cos = t_est.dot(t1) / (n_est * n_gt);
  }
  t_cos = std::max(-1.0, std::min(1.0, t_cos));
  const double t_align_abs = std::abs(t_est.dot(t1));

  std::cout << "PnP stage summary (threshold = "
            << cfg.pnp_reprojection_inlier_threshold_px << " px)\n";
  std::cout << "  Pre-GN (RANSAC DLT): inliers/visible = "
            << pnp_pre.inliers_vs_noisy << " / " << pnp_pre.visible_points
            << ", mean reproj vs noisy = " << pnp_pre.mean_reproj_vs_noisy
            << " px, mean reproj vs clean = " << pnp_pre.mean_reproj_vs_clean
            << " px\n";
  std::cout << "  Post-GN: inliers/visible = " << pnp_post.inliers_vs_noisy
            << " / " << pnp_post.visible_points
            << ", mean reproj vs noisy = " << pnp_post.mean_reproj_vs_noisy
            << " px, mean reproj vs clean = " << pnp_post.mean_reproj_vs_clean
            << " px\n";
  std::cout << "PnP rotation error (angle deg): " << angle * 180.0 / kPi << "\n";
  std::cout << "PnP translation norms ||t_est||, ||t_gt||: " << n_est << ", " << n_gt
            << "\n";
  std::cout << "PnP translation cosine(t_est, t_gt): " << t_cos
            << "  (|t_est·t_gt| without normalization: " << t_align_abs << ")\n";
  const bool pnp_geom_ok =
      (angle * 180.0 / kPi) < 0.5 && t_cos > 0.98 &&
      pnp_post.mean_reproj_vs_noisy <
          cfg.pnp_reprojection_inlier_threshold_px * 0.6;
  std::cout << "PnP health check: " << (pnp_geom_ok ? "PASS" : "WARN")
            << " (rot<0.5deg, cos>0.98, post-GN mean noisy reproj < 0.6*threshold)\n";
  if (pnp_pre.inliers_vs_noisy == 0 && pnp_post.inliers_vs_noisy > 0) {
    std::cout << "  Note: pre-GN inliers can be zero while post-GN is good; this is\n"
              << "  typically due to linear DLT initialization + strict threshold,\n"
              << "  not necessarily a geometry implementation error.\n";
  }

  if (!viz_path.empty()) {
    int n0_in_frame = 0;
    int n1_in_frame = 0;
    int n1_pred_in_frame = 0;
    if (!WriteTwoViewVizPng(viz_path, uv0, uv0_n, uv1, uv1_n, uv1_pnp,
                            &n0_in_frame, &n1_in_frame, &n1_pred_in_frame)) {
      std::cerr << "Failed to write visualization PNG: " << viz_path << std::endl;
      return 6;
    }
    std::cout << "Wrote two-view visualization: " << viz_path << "\n";
    std::cout << "  Viz legend (console): clean=green, noisy=blue, PnP pred=red cross,\n"
              << "  residual (pred->noisy)=orange line. Panels: left=cam0, right=cam1.\n";
    std::cout << "  In-frame noisy points: cam0 " << n0_in_frame << " / "
              << k_num_points << ", cam1 " << n1_in_frame << " / " << k_num_points
              << "; in-frame PnP predictions (cam1): " << n1_pred_in_frame << " / "
              << k_num_points << "\n";
  }

  std::vector<ibmr::sfm::Observation2D> observations;
  observations.reserve(static_cast<size_t>(2 * k_num_points));
  std::vector<Eigen::Vector3d> X_ba(static_cast<size_t>(k_num_points));
  for (int i = 0; i < k_num_points; ++i) {
    Eigen::Vector4d xh;
    ibmr::geometry::TriangulateHomogeneousDlt(
        P0, P1, uv0_n[static_cast<size_t>(i)],
        uv1_n[static_cast<size_t>(i)], &xh);
    if (!ibmr::geometry::DehomogenizeWorldPoint(xh,
                                                &X_ba[static_cast<size_t>(i)])) {
      std::cerr << "BA init: triangulation failed for track " << i << std::endl;
      return 5;
    }
    ibmr::sfm::Observation2D o0;
    o0.view_id = 0;
    o0.track_id = i;
    o0.uv = uv0_n[static_cast<size_t>(i)];
    observations.push_back(o0);
    ibmr::sfm::Observation2D o1;
    o1.view_id = 1;
    o1.track_id = i;
    o1.uv = uv1_n[static_cast<size_t>(i)];
    observations.push_back(o1);
  }

  const auto ba_stats = ibmr::sfm::RunBundleAdjustmentTwoViewPointsOnly(
      cam, R0, t0, R1, t1, observations, k_num_points,
      cfg.bundle_adjustment_max_iterations, &X_ba);

  std::cout << "Two-view BA (points only, fixed poses):\n";
  std::cout << "  Initial RMS reprojection (px): " << ba_stats.initial_rms
            << "\n";
  std::cout << "  Final RMS reprojection (px): " << ba_stats.final_rms << "\n";
  std::cout << "  GN iterations: " << ba_stats.iterations << "\n";

  double mean_X_err = 0.0;
  for (int i = 0; i < k_num_points; ++i) {
    mean_X_err +=
        (X_ba[static_cast<size_t>(i)] - X_gt[static_cast<size_t>(i)]).norm();
  }
  mean_X_err /= static_cast<double>(k_num_points);
  std::cout << "Mean ||X_ba - X_gt|| after BA: " << mean_X_err << "\n";

  return 0;
}
