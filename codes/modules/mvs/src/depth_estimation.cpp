#include "ibmr/mvs/depth_estimation.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <limits>
#include <random>

#include "ibmr/io/image.hpp"

namespace ibmr {
namespace mvs {
namespace {

std::vector<float> ToGray(const io::Image& img) {
  std::vector<float> gray(static_cast<size_t>(img.width) *
                          static_cast<size_t>(img.height));
  if (img.channels <= 0) {
    return {};
  }
  for (int y = 0; y < img.height; ++y) {
    for (int x = 0; x < img.width; ++x) {
      const int idx = (y * img.width + x) * img.channels;
      float v = 0.0F;
      if (img.channels == 1) {
        v = static_cast<float>(img.data[static_cast<size_t>(idx)]);
      } else {
        const float r = static_cast<float>(img.data[static_cast<size_t>(idx + 0)]);
        const float g = static_cast<float>(img.data[static_cast<size_t>(idx + 1)]);
        const float b = static_cast<float>(img.data[static_cast<size_t>(idx + 2)]);
        v = 0.299F * r + 0.587F * g + 0.114F * b;
      }
      gray[static_cast<size_t>(y * img.width + x)] = v;
    }
  }
  return gray;
}

bool InImage(int x, int y, int w, int h) {
  return x >= 0 && y >= 0 && x < w && y < h;
}

double BilinearAt(const std::vector<float>& image, int width, int height, double x,
                  double y) {
  const int x0 = static_cast<int>(std::floor(x));
  const int y0 = static_cast<int>(std::floor(y));
  const int x1 = x0 + 1;
  const int y1 = y0 + 1;
  if (!InImage(x0, y0, width, height) || !InImage(x1, y1, width, height)) {
    return std::numeric_limits<double>::quiet_NaN();
  }
  const double dx = x - static_cast<double>(x0);
  const double dy = y - static_cast<double>(y0);
  const double i00 = image[static_cast<size_t>(y0 * width + x0)];
  const double i10 = image[static_cast<size_t>(y0 * width + x1)];
  const double i01 = image[static_cast<size_t>(y1 * width + x0)];
  const double i11 = image[static_cast<size_t>(y1 * width + x1)];
  return (1.0 - dx) * (1.0 - dy) * i00 + dx * (1.0 - dy) * i10 +
         (1.0 - dx) * dy * i01 + dx * dy * i11;
}

Eigen::Vector3d CameraCenter(const MvsView& view) {
  return -view.r_world_to_cam.transpose() * view.t_world_to_cam;
}

struct LoadedSourceView {
  MvsView view;
  std::vector<float> gray;
  int width = 0;
  int height = 0;
};

struct RefPatchStats {
  double mean = 0.0;
  double inv_std = 0.0;
  bool valid = false;
};

void PrecomputeRefPatchStats(const std::vector<float>& ref_gray, int w, int h,
                             int patch_radius, int pixel_step,
                             std::vector<RefPatchStats>* stats) {
  stats->resize(static_cast<size_t>(w) * static_cast<size_t>(h));
  for (int y = patch_radius; y < h - patch_radius; y += pixel_step) {
    for (int x = patch_radius; x < w - patch_radius; x += pixel_step) {
      const int ps = 2 * patch_radius + 1;
      const int n = ps * ps;
      double sum = 0.0;
      double sum_sq = 0.0;
      for (int dy = -patch_radius; dy <= patch_radius; ++dy) {
        for (int dx = -patch_radius; dx <= patch_radius; ++dx) {
          const double v = ref_gray[static_cast<size_t>((y + dy) * w + (x + dx))];
          sum += v;
          sum_sq += v * v;
        }
      }
      const double mean = sum / n;
      const double var = sum_sq / n - mean * mean;
      auto& s = (*stats)[static_cast<size_t>(y * w + x)];
      if (var < 1.0) {
        s.valid = false;
      } else {
        s.mean = mean;
        s.inv_std = 1.0 / std::sqrt(var);
        s.valid = true;
      }
    }
  }
}

double ComputeNccWithPrecomputed(
    const std::vector<float>& ref_gray, int ref_w,
    const RefPatchStats& ref_stats,
    const std::vector<float>& src_gray, int src_w, int src_h,
    const MvsView& ref_view, const MvsView& src_view,
    const Eigen::Matrix3d& ref_k_inv,
    int cx, int cy, int patch_radius, double depth) {
  if (!ref_stats.valid) {
    return -2.0;
  }
  const Eigen::Vector3d c_ref = CameraCenter(ref_view);
  const int ps = 2 * patch_radius + 1;
  const int n = ps * ps;

  double src_sum = 0.0;
  double src_sum_sq = 0.0;
  double cross = 0.0;

  for (int dy = -patch_radius; dy <= patch_radius; ++dy) {
    for (int dx = -patch_radius; dx <= patch_radius; ++dx) {
      const int rx = cx + dx;
      const int ry = cy + dy;
      const Eigen::Vector3d ray =
          ref_view.r_world_to_cam.transpose() *
          (ref_k_inv *
           Eigen::Vector3d(static_cast<double>(rx), static_cast<double>(ry), 1.0));
      const Eigen::Vector3d world = c_ref + depth * ray.normalized();
      const Eigen::Vector3d src_cam =
          src_view.r_world_to_cam * world + src_view.t_world_to_cam;
      if (src_cam(2) <= 1e-8) {
        return -2.0;
      }
      const Eigen::Vector3d src_uv_h = src_view.k * src_cam;
      const double sx = src_uv_h(0) / src_uv_h(2);
      const double sy = src_uv_h(1) / src_uv_h(2);
      const double s_int = BilinearAt(src_gray, src_w, src_h, sx, sy);
      if (!std::isfinite(s_int)) {
        return -2.0;
      }

      const double r_val =
          ref_gray[static_cast<size_t>(ry * ref_w + rx)];
      src_sum += s_int;
      src_sum_sq += s_int * s_int;
      cross += (r_val - ref_stats.mean) * s_int;
    }
  }

  const double src_mean = src_sum / n;
  const double src_var = src_sum_sq / n - src_mean * src_mean;
  if (src_var < 1.0) {
    return -2.0;
  }
  // cross = sum((r - mean_r) * s) = sum((r - mean_r) * (s - mean_s)) because
  // sum(r - mean_r) = 0. So NCC = (cross / n) / (std_r * std_s).
  return (cross / n) * ref_stats.inv_std / std::sqrt(src_var);
}

double EvaluateCost(const std::vector<float>& ref_gray, int ref_w,
                    const RefPatchStats& ref_stats,
                    const std::vector<LoadedSourceView>& sources,
                    const MvsView& ref_view,
                    const Eigen::Matrix3d& ref_k_inv,
                    int cx, int cy, int patch_radius, double depth,
                    int min_consistent_sources) {
  double score_sum = 0.0;
  int score_count = 0;
  for (const auto& src : sources) {
    const double ncc = ComputeNccWithPrecomputed(
        ref_gray, ref_w, ref_stats, src.gray, src.width, src.height,
        ref_view, src.view, ref_k_inv, cx, cy, patch_radius, depth);
    if (ncc > -1.5) {
      score_sum += ncc;
      ++score_count;
    }
  }
  if (score_count < min_consistent_sources) {
    return 2.0;
  }
  return -(score_sum / score_count);
}

}  // namespace

bool EstimateDepthRangeFromViews(const MvsView& reference_view,
                                 const std::vector<MvsView>& source_views,
                                 const DepthEstimationOptions& options,
                                 double* out_min_depth, double* out_max_depth,
                                 std::string* error_message) {
  if (out_min_depth == nullptr || out_max_depth == nullptr) {
    if (error_message != nullptr) {
      *error_message = "Output depth range pointers are null.";
    }
    return false;
  }
  if (source_views.empty()) {
    if (error_message != nullptr) {
      *error_message = "Cannot estimate depth range with empty source views.";
    }
    return false;
  }

  const Eigen::Vector3d c_ref = CameraCenter(reference_view);
  const double focal =
      std::max(1e-6, 0.5 * (reference_view.k(0, 0) + reference_view.k(1, 1)));
  const double max_disp_default = std::max(
      8.0,
      0.25 * static_cast<double>(std::min(reference_view.width, reference_view.height)));
  const double min_disp = std::max(0.5, options.auto_min_disparity_px);
  const double max_disp =
      std::max(min_disp + 1e-3, options.auto_max_disparity_px > 0.0
                                     ? options.auto_max_disparity_px
                                     : max_disp_default);

  double near_depth = std::numeric_limits<double>::infinity();
  double far_depth = 0.0;
  int valid_baselines = 0;
  for (const auto& src : source_views) {
    const double baseline = (CameraCenter(src) - c_ref).norm();
    if (baseline <= 1e-8) {
      continue;
    }
    const double d_near = focal * baseline / max_disp;
    const double d_far = focal * baseline / min_disp;
    near_depth = std::min(near_depth, d_near);
    far_depth = std::max(far_depth, d_far);
    ++valid_baselines;
  }
  if (valid_baselines == 0 || !std::isfinite(near_depth) ||
      !std::isfinite(far_depth)) {
    if (error_message != nullptr) {
      *error_message = "Failed to estimate depth range from camera baselines.";
    }
    return false;
  }

  near_depth =
      std::max(near_depth, std::max(1e-3, options.auto_min_depth_floor));
  far_depth = std::min(
      far_depth, std::max(near_depth + 1e-3, options.auto_max_depth_ceiling));
  if (far_depth <= near_depth) {
    far_depth = near_depth + std::max(1.0, 0.1 * near_depth);
  }

  *out_min_depth = near_depth;
  *out_max_depth = far_depth;
  return true;
}

bool EstimateDepthMap(const MvsView& reference_view,
                      const std::vector<MvsView>& source_views,
                      const DepthEstimationOptions& options, DepthMap* out_map,
                      std::string* error_message) {
  if (out_map == nullptr) {
    if (error_message != nullptr) {
      *error_message = "Output depth map pointer is null.";
    }
    return false;
  }
  io::Image ref_img;
  if (!io::LoadImage(reference_view.image_path, &ref_img)) {
    if (error_message != nullptr) {
      *error_message =
          "Failed to load reference image: " + reference_view.image_path;
    }
    return false;
  }
  if (ref_img.width != reference_view.width ||
      ref_img.height != reference_view.height) {
    if (error_message != nullptr) {
      *error_message = "Reference image size does not match metadata.";
    }
    return false;
  }
  std::vector<LoadedSourceView> sources;
  sources.reserve(source_views.size());
  for (const auto& src_view : source_views) {
    io::Image src_img;
    if (!io::LoadImage(src_view.image_path, &src_img)) {
      continue;
    }
    LoadedSourceView row;
    row.view = src_view;
    row.gray = ToGray(src_img);
    row.width = src_img.width;
    row.height = src_img.height;
    sources.push_back(std::move(row));
  }
  if (sources.empty()) {
    if (error_message != nullptr) {
      *error_message = "No source image can be loaded.";
    }
    return false;
  }

  const int W = ref_img.width;
  const int H = ref_img.height;
  const std::vector<float> ref_gray = ToGray(ref_img);
  out_map->width = W;
  out_map->height = H;
  const size_t npix = static_cast<size_t>(W) * static_cast<size_t>(H);
  out_map->depth.assign(npix, 0.0F);
  out_map->confidence.assign(npix, 0.0F);

  const Eigen::Matrix3d ref_k_inv = reference_view.k.inverse();
  const int pixel_step = std::max(1, options.pixel_step);
  const int pr = std::max(1, options.patch_radius);
  double min_depth = options.min_depth;
  double max_depth = options.max_depth;
  if (!(min_depth > 0.0 && max_depth > min_depth)) {
    if (!EstimateDepthRangeFromViews(reference_view, source_views, options,
                                     &min_depth, &max_depth, error_message)) {
      return false;
    }
  }
  min_depth = std::max(1e-3, min_depth);
  max_depth = std::max(min_depth + 1e-3, max_depth);

  const double inv_depth_min = 1.0 / max_depth;
  const double inv_depth_max = 1.0 / min_depth;

  // Precompute reference patch statistics.
  std::vector<RefPatchStats> ref_stats;
  PrecomputeRefPatchStats(ref_gray, W, H, pr, pixel_step, &ref_stats);

  // PatchMatch state.
  std::vector<double> inv_depth(npix, 0.0);
  std::vector<double> cost(npix, 2.0);

  std::mt19937_64 rng(options.pm_random_seed);
  std::uniform_real_distribution<double> uniform_inv(inv_depth_min, inv_depth_max);

  // Collect processable pixel positions.
  std::vector<std::pair<int, int>> pixels;
  for (int y = pr; y < H - pr; y += pixel_step) {
    for (int x = pr; x < W - pr; x += pixel_step) {
      pixels.emplace_back(x, y);
    }
  }

  // --- Random initialization ---
  const int n_init = std::max(1, options.pm_num_random_init_samples);
  for (const auto& [px, py] : pixels) {
    const size_t idx = static_cast<size_t>(py * W + px);
    const auto& rs = ref_stats[idx];
    double best_inv = uniform_inv(rng);
    double best_c = EvaluateCost(ref_gray, W, rs, sources, reference_view,
                                 ref_k_inv, px, py, pr, 1.0 / best_inv,
                                 options.min_consistent_sources);
    for (int k = 0; k < n_init; ++k) {
      const double cand_inv = uniform_inv(rng);
      const double c = EvaluateCost(ref_gray, W, rs, sources, reference_view,
                                    ref_k_inv, px, py, pr, 1.0 / cand_inv,
                                    options.min_consistent_sources);
      if (c < best_c) {
        best_inv = cand_inv;
        best_c = c;
      }
    }
    inv_depth[idx] = best_inv;
    cost[idx] = best_c;
  }

  // --- PatchMatch iterations ---
  const int pm_iters = std::max(1, options.pm_iterations);
  const double init_pert_ratio = options.pm_initial_perturbation_ratio;
  const double pert_decay = options.pm_perturbation_decay;

  for (int iter = 0; iter < pm_iters; ++iter) {
    const double pert_range =
        (inv_depth_max - inv_depth_min) * init_pert_ratio *
        std::pow(pert_decay, static_cast<double>(iter));

    const bool forward = (iter % 2 == 0);
    const int start = forward ? 0 : static_cast<int>(pixels.size()) - 1;
    const int end = forward ? static_cast<int>(pixels.size()) : -1;
    const int step = forward ? 1 : -1;

    for (int pi = start; pi != end; pi += step) {
      const int px = pixels[static_cast<size_t>(pi)].first;
      const int py = pixels[static_cast<size_t>(pi)].second;
      const size_t idx = static_cast<size_t>(py * W + px);
      const auto& rs = ref_stats[idx];
      double cur_inv = inv_depth[idx];
      double cur_cost = cost[idx];

      // Spatial propagation: try 4 neighbors.
      const int offsets[4][2] = {
          {-pixel_step, 0}, {pixel_step, 0}, {0, -pixel_step}, {0, pixel_step}};
      for (const auto& off : offsets) {
        const int nx = px + off[0];
        const int ny = py + off[1];
        if (nx < pr || nx >= W - pr || ny < pr || ny >= H - pr) {
          continue;
        }
        const size_t nidx = static_cast<size_t>(ny * W + nx);
        double cand_inv = inv_depth[nidx];
        cand_inv = std::clamp(cand_inv, inv_depth_min, inv_depth_max);
        const double c =
            EvaluateCost(ref_gray, W, rs, sources, reference_view, ref_k_inv,
                         px, py, pr, 1.0 / cand_inv,
                         options.min_consistent_sources);
        if (c < cur_cost) {
          cur_inv = cand_inv;
          cur_cost = c;
        }
      }

      // Random perturbation with exponential decay.
      for (int trial = 0; trial < 4; ++trial) {
        const double range = pert_range * std::pow(0.5, static_cast<double>(trial));
        std::uniform_real_distribution<double> pert_dist(-range, range);
        const double cand_inv =
            std::clamp(cur_inv + pert_dist(rng), inv_depth_min, inv_depth_max);
        const double c =
            EvaluateCost(ref_gray, W, rs, sources, reference_view, ref_k_inv,
                         px, py, pr, 1.0 / cand_inv,
                         options.min_consistent_sources);
        if (c < cur_cost) {
          cur_inv = cand_inv;
          cur_cost = c;
        }
      }

      inv_depth[idx] = cur_inv;
      cost[idx] = cur_cost;
    }
  }

  // --- Median consistency filter ---
  // Reject pixels whose depth deviates too much from the median of neighbors.
  std::vector<bool> keep(npix, false);
  for (const auto& [px, py] : pixels) {
    const size_t idx = static_cast<size_t>(py * W + px);
    const double ncc_score = -cost[idx];
    if (ncc_score < options.min_ncc_score) {
      continue;
    }
    const double d = 1.0 / inv_depth[idx];
    std::vector<double> neighbor_depths;
    neighbor_depths.reserve(8);
    for (int dy = -pixel_step; dy <= pixel_step; dy += pixel_step) {
      for (int dx = -pixel_step; dx <= pixel_step; dx += pixel_step) {
        if (dx == 0 && dy == 0) {
          continue;
        }
        const int nx = px + dx;
        const int ny = py + dy;
        if (nx < pr || nx >= W - pr || ny < pr || ny >= H - pr) {
          continue;
        }
        const size_t nidx = static_cast<size_t>(ny * W + nx);
        const double ns = -cost[nidx];
        if (ns >= options.min_ncc_score) {
          neighbor_depths.push_back(1.0 / inv_depth[nidx]);
        }
      }
    }
    if (neighbor_depths.size() < 2) {
      continue;
    }
    const size_t mid = neighbor_depths.size() / 2;
    std::nth_element(neighbor_depths.begin(),
                     neighbor_depths.begin() + static_cast<long>(mid),
                     neighbor_depths.end());
    const double med = neighbor_depths[mid];
    if (std::abs(d - med) < 0.25 * med) {
      keep[idx] = true;
    }
  }

  // --- Write output ---
  for (const auto& [px, py] : pixels) {
    const size_t idx = static_cast<size_t>(py * W + px);
    if (!keep[idx]) {
      continue;
    }
    const double ncc_score = -cost[idx];
    out_map->depth[idx] = static_cast<float>(1.0 / inv_depth[idx]);
    out_map->confidence[idx] = static_cast<float>(
        std::min(1.0, std::max(0.0, 0.5 * (ncc_score + 1.0))));
  }
  return true;
}

bool WriteDepthMapText(const std::string& path, const DepthMap& map,
                       std::string* error_message) {
  std::ofstream out(path);
  if (!out) {
    if (error_message != nullptr) {
      *error_message = "Failed to open depth map output file.";
    }
    return false;
  }
  out << map.width << " " << map.height << "\n";
  out << std::fixed << std::setprecision(6);
  for (int y = 0; y < map.height; ++y) {
    for (int x = 0; x < map.width; ++x) {
      const size_t idx = static_cast<size_t>(y * map.width + x);
      out << map.depth[idx] << ":" << map.confidence[idx];
      if (x + 1 < map.width) {
        out << " ";
      }
    }
    out << "\n";
  }
  return true;
}

}  // namespace mvs
}  // namespace ibmr
