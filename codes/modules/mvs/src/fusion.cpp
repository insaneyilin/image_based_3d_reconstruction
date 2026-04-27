#include "ibmr/mvs/fusion.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <limits>

#include "ibmr/io/image.hpp"

namespace ibmr {
namespace mvs {
namespace {

bool InImage(int x, int y, int w, int h) {
  return x >= 0 && y >= 0 && x < w && y < h;
}

Eigen::Vector3d CameraCenter(const MvsView& view) {
  return -view.r_world_to_cam.transpose() * view.t_world_to_cam;
}

Eigen::Vector3d PixelToWorld(const MvsView& view, int x, int y, double depth) {
  const Eigen::Vector3d ray =
      view.r_world_to_cam.transpose() *
      (view.k.inverse() *
       Eigen::Vector3d(static_cast<double>(x), static_cast<double>(y), 1.0));
  return CameraCenter(view) + depth * ray.normalized();
}

double SampleDepthNearest(const DepthMap& dm, double x, double y) {
  const int xi = static_cast<int>(std::round(x));
  const int yi = static_cast<int>(std::round(y));
  if (!InImage(xi, yi, dm.width, dm.height)) {
    return std::numeric_limits<double>::quiet_NaN();
  }
  const double d =
      static_cast<double>(dm.depth[static_cast<size_t>(yi * dm.width + xi)]);
  return d > 0.0 ? d : std::numeric_limits<double>::quiet_NaN();
}

}  // namespace

bool FuseDepthMaps(const std::vector<MvsView>& views,
                   const std::vector<DepthMap>& depth_maps,
                   const FusionOptions& options,
                   std::vector<ColoredPoint>* fused_points,
                   std::string* error_message) {
  if (fused_points == nullptr) {
    if (error_message != nullptr) {
      *error_message = "Output fused point vector pointer is null.";
    }
    return false;
  }
  fused_points->clear();
  if (views.size() != depth_maps.size()) {
    if (error_message != nullptr) {
      *error_message = "View list and depth map list sizes do not match.";
    }
    return false;
  }

  // Compute robust depth range across all depth maps for outlier rejection.
  std::vector<float> all_valid_depths;
  for (const auto& dm : depth_maps) {
    for (float d : dm.depth) {
      if (d > 0.0F) {
        all_valid_depths.push_back(d);
      }
    }
  }
  float depth_clip_max = std::numeric_limits<float>::max();
  if (all_valid_depths.size() > 10) {
    const size_t p75_idx = all_valid_depths.size() * 3 / 4;
    const size_t p25_idx = all_valid_depths.size() / 4;
    std::nth_element(all_valid_depths.begin(),
                     all_valid_depths.begin() + static_cast<long>(p75_idx),
                     all_valid_depths.end());
    const float p75 = all_valid_depths[p75_idx];
    std::nth_element(all_valid_depths.begin(),
                     all_valid_depths.begin() + static_cast<long>(p25_idx),
                     all_valid_depths.end());
    const float p25 = all_valid_depths[p25_idx];
    const float iqr = p75 - p25;
    depth_clip_max = p75 + 3.0F * std::max(iqr, 0.1F * p75);
  }

  for (size_t vid = 0; vid < views.size(); ++vid) {
    io::Image image;
    if (!io::LoadImage(views[vid].image_path, &image)) {
      continue;
    }
    const DepthMap& dm = depth_maps[vid];
    if (dm.width != image.width || dm.height != image.height) {
      continue;
    }
    for (int y = 0; y < dm.height; ++y) {
      for (int x = 0; x < dm.width; ++x) {
        const size_t idx = static_cast<size_t>(y * dm.width + x);
        const float depth = dm.depth[idx];
        const float conf = dm.confidence[idx];
        if (depth <= 0.0F || conf < options.min_confidence ||
            depth > depth_clip_max) {
          continue;
        }
        const Eigen::Vector3d world = PixelToWorld(views[vid], x, y, depth);
        int support = 0;

        for (size_t sid = 0; sid < views.size(); ++sid) {
          if (sid == vid) {
            continue;
          }
          // Forward: project ref 3D point to source view.
          const Eigen::Vector3d src_cam =
              views[sid].r_world_to_cam * world + views[sid].t_world_to_cam;
          if (src_cam(2) <= 1e-8) {
            continue;
          }
          const Eigen::Vector3d uv_h = views[sid].k * src_cam;
          const double u = uv_h(0) / uv_h(2);
          const double v = uv_h(1) / uv_h(2);
          if (u < 0.0 || v < 0.0 ||
              u >= static_cast<double>(depth_maps[sid].width - 1) ||
              v >= static_cast<double>(depth_maps[sid].height - 1)) {
            continue;
          }

          // Read source depth at projected location.
          const double sampled_depth =
              SampleDepthNearest(depth_maps[sid], u, v);
          if (!std::isfinite(sampled_depth)) {
            continue;
          }

          // Depth consistency: compare ray-distance.
          const double geometric_depth = src_cam.norm();
          const double depth_abs_err =
              std::abs(sampled_depth - geometric_depth);
          const double depth_allowed =
              options.max_depth_error_abs +
              options.max_depth_error_ratio * std::max(1.0, geometric_depth);
          if (depth_abs_err > depth_allowed) {
            continue;
          }

          // Bidirectional reprojection: unproject source pixel back to 3D,
          // then project to reference view and check pixel error.
          const int su = static_cast<int>(std::round(u));
          const int sv = static_cast<int>(std::round(v));
          const Eigen::Vector3d world_src =
              PixelToWorld(views[sid], su, sv, sampled_depth);
          const Eigen::Vector3d ref_cam =
              views[vid].r_world_to_cam * world_src + views[vid].t_world_to_cam;
          if (ref_cam(2) <= 1e-8) {
            continue;
          }
          const Eigen::Vector3d ref_uv_h = views[vid].k * ref_cam;
          const double rx = ref_uv_h(0) / ref_uv_h(2);
          const double ry = ref_uv_h(1) / ref_uv_h(2);
          const double reproj_err =
              std::sqrt((rx - x) * (rx - x) + (ry - y) * (ry - y));
          if (reproj_err > options.max_reprojection_error_px) {
            continue;
          }

          ++support;
        }

        if (support < options.min_consistent_views) {
          continue;
        }
        ColoredPoint p;
        p.xyz = world;
        const int base = (y * image.width + x) * image.channels;
        if (image.channels >= 3) {
          p.r = image.data[static_cast<size_t>(base + 0)];
          p.g = image.data[static_cast<size_t>(base + 1)];
          p.b = image.data[static_cast<size_t>(base + 2)];
        } else if (image.channels == 1) {
          const std::uint8_t gray = image.data[static_cast<size_t>(base)];
          p.r = gray;
          p.g = gray;
          p.b = gray;
        }
        fused_points->push_back(p);
      }
    }
  }
  return true;
}

bool WriteColoredPointsPly(const std::string& path,
                           const std::vector<ColoredPoint>& points,
                           std::string* error_message) {
  std::ofstream out(path);
  if (!out) {
    if (error_message != nullptr) {
      *error_message = "Failed to open fused PLY output path.";
    }
    return false;
  }
  out << "ply\nformat ascii 1.0\n";
  out << "element vertex " << points.size() << "\n";
  out << "property float x\nproperty float y\nproperty float z\n";
  out << "property uchar red\nproperty uchar green\nproperty uchar blue\n";
  out << "end_header\n";
  out << std::fixed << std::setprecision(8);
  for (const auto& p : points) {
    out << p.xyz(0) << " " << p.xyz(1) << " " << p.xyz(2) << " "
        << static_cast<int>(p.r) << " " << static_cast<int>(p.g) << " "
        << static_cast<int>(p.b) << "\n";
  }
  return true;
}

}  // namespace mvs
}  // namespace ibmr
