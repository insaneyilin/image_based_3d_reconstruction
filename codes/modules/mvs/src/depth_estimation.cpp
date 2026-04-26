#include "ibmr/mvs/depth_estimation.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <limits>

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

Eigen::Vector3d CameraCenter(const MvsView& view);

double ComputePatchNcc(const std::vector<float>& ref, int ref_w, int ref_h,
                       const std::vector<float>& src, int src_w, int src_h,
                       const MvsView& ref_view, const MvsView& src_view, int cx,
                       int cy, int patch_radius, double center_depth) {
  std::vector<double> ref_vals;
  std::vector<double> src_vals;
  const int patch_size = 2 * patch_radius + 1;
  ref_vals.reserve(static_cast<size_t>(patch_size * patch_size));
  src_vals.reserve(static_cast<size_t>(patch_size * patch_size));
  for (int dy = -patch_radius; dy <= patch_radius; ++dy) {
    for (int dx = -patch_radius; dx <= patch_radius; ++dx) {
      const int rx = cx + dx;
      const int ry = cy + dy;
      if (!InImage(rx, ry, ref_w, ref_h)) {
        return -2.0;
      }
      const Eigen::Vector3d ray_ref =
          ref_view.r_world_to_cam.transpose() *
          (ref_view.k.inverse() *
           Eigen::Vector3d(static_cast<double>(rx), static_cast<double>(ry), 1.0));
      const Eigen::Vector3d c_ref = CameraCenter(ref_view);
      const Eigen::Vector3d world = c_ref + center_depth * ray_ref.normalized();
      const Eigen::Vector3d src_cam =
          src_view.r_world_to_cam * world + src_view.t_world_to_cam;
      if (src_cam(2) <= 1e-8) {
        return -2.0;
      }
      const Eigen::Vector3d src_uv_h = src_view.k * src_cam;
      if (std::abs(src_uv_h(2)) < 1e-12) {
        return -2.0;
      }
      const double sx = src_uv_h(0) / src_uv_h(2);
      const double sy = src_uv_h(1) / src_uv_h(2);
      const double s_int = BilinearAt(src, src_w, src_h, sx, sy);
      if (!std::isfinite(s_int)) {
        return -2.0;
      }
      ref_vals.push_back(ref[static_cast<size_t>(ry * ref_w + rx)]);
      src_vals.push_back(s_int);
    }
  }
  if (ref_vals.size() < 4) {
    return -2.0;
  }

  double mean_ref = 0.0;
  double mean_src = 0.0;
  for (size_t i = 0; i < ref_vals.size(); ++i) {
    mean_ref += ref_vals[i];
    mean_src += src_vals[i];
  }
  mean_ref /= static_cast<double>(ref_vals.size());
  mean_src /= static_cast<double>(src_vals.size());

  double num = 0.0;
  double den_ref = 0.0;
  double den_src = 0.0;
  for (size_t i = 0; i < ref_vals.size(); ++i) {
    const double a = ref_vals[i] - mean_ref;
    const double b = src_vals[i] - mean_src;
    num += a * b;
    den_ref += a * a;
    den_src += b * b;
  }
  const double denom = std::sqrt(den_ref * den_src);
  if (denom < 1e-9) {
    return -2.0;
  }
  return num / denom;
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
  const double focal = std::max(1e-6, 0.5 * (reference_view.k(0, 0) + reference_view.k(1, 1)));
  const double max_disp_default =
      std::max(8.0, 0.25 * static_cast<double>(std::min(reference_view.width, reference_view.height)));
  const double min_disp = std::max(0.5, options.auto_min_disparity_px);
  const double max_disp =
      std::max(min_disp + 1e-3,
               options.auto_max_disparity_px > 0.0 ? options.auto_max_disparity_px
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
  if (valid_baselines == 0 || !std::isfinite(near_depth) || !std::isfinite(far_depth)) {
    if (error_message != nullptr) {
      *error_message = "Failed to estimate depth range from camera baselines.";
    }
    return false;
  }

  near_depth = std::max(near_depth, std::max(1e-3, options.auto_min_depth_floor));
  far_depth = std::min(far_depth, std::max(near_depth + 1e-3, options.auto_max_depth_ceiling));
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
      *error_message = "Failed to load reference image: " + reference_view.image_path;
    }
    return false;
  }
  if (ref_img.width != reference_view.width || ref_img.height != reference_view.height) {
    if (error_message != nullptr) {
      *error_message = "Reference image size does not match metadata.";
    }
    return false;
  }
  std::vector<LoadedSourceView> loaded_sources;
  loaded_sources.reserve(source_views.size());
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
    loaded_sources.push_back(std::move(row));
  }
  if (loaded_sources.empty()) {
    if (error_message != nullptr) {
      *error_message = "No source image can be loaded.";
    }
    return false;
  }

  const std::vector<float> ref_gray = ToGray(ref_img);
  out_map->width = ref_img.width;
  out_map->height = ref_img.height;
  out_map->depth.assign(static_cast<size_t>(out_map->width * out_map->height), 0.0F);
  out_map->confidence.assign(static_cast<size_t>(out_map->width * out_map->height),
                             0.0F);

  const Eigen::Matrix3d ref_k_inv = reference_view.k.inverse();
  const Eigen::Vector3d c_ref = CameraCenter(reference_view);
  const int pixel_step = std::max(1, options.pixel_step);
  const int depth_samples = std::max(4, options.depth_samples);
  double min_depth = options.min_depth;
  double max_depth = options.max_depth;
  if (!(min_depth > 0.0 && max_depth > min_depth)) {
    if (!EstimateDepthRangeFromViews(reference_view, source_views, options, &min_depth,
                                     &max_depth, error_message)) {
      return false;
    }
  }
  min_depth = std::max(1e-3, min_depth);
  max_depth = std::max(min_depth + 1e-3, max_depth);

  for (int y = options.patch_radius; y < ref_img.height - options.patch_radius;
       y += pixel_step) {
    for (int x = options.patch_radius; x < ref_img.width - options.patch_radius;
         x += pixel_step) {
      const Eigen::Vector3d ref_ray =
          reference_view.r_world_to_cam.transpose() *
          (ref_k_inv * Eigen::Vector3d(static_cast<double>(x), static_cast<double>(y),
                                       1.0));
      const Eigen::Vector3d ray_dir = ref_ray.normalized();

      double best_depth = 0.0;
      double best_score = -2.0;
      int best_support = 0;
      for (int d = 0; d < depth_samples; ++d) {
        const double alpha = static_cast<double>(d) / static_cast<double>(depth_samples - 1);
        const double depth = min_depth + alpha * (max_depth - min_depth);
        const Eigen::Vector3d world = c_ref + depth * ray_dir;
        double score_sum = 0.0;
        int score_count = 0;

        for (const auto& src : loaded_sources) {
          const MvsView& src_view = src.view;
          const Eigen::Vector3d src_cam = src_view.r_world_to_cam * world + src_view.t_world_to_cam;
          if (src_cam(2) <= 1e-6) {
            continue;
          }

          const double ncc = ComputePatchNcc(ref_gray, ref_img.width, ref_img.height,
                                             src.gray, src.width, src.height,
                                             reference_view, src_view, x, y,
                                             options.patch_radius, depth);
          if (ncc <= -1.5) {
            continue;
          }
          score_sum += ncc;
          ++score_count;
        }

        if (score_count < options.min_consistent_sources) {
          continue;
        }
        const double avg_score = score_sum / static_cast<double>(score_count);
        if (avg_score > best_score) {
          best_score = avg_score;
          best_depth = depth;
          best_support = score_count;
        }
      }

      if (best_score < options.min_ncc_score) {
        continue;
      }
      const size_t idx = static_cast<size_t>(y * out_map->width + x);
      out_map->depth[idx] = static_cast<float>(best_depth);
      out_map->confidence[idx] =
          static_cast<float>(std::min(1.0, 0.5 * (best_score + 1.0) *
                                               static_cast<double>(best_support) /
                                               std::max(1, options.max_neighbors)));
    }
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
