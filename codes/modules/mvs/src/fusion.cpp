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

double SampleDepthBilinear(const DepthMap& dm, double x, double y) {
  const int x0 = static_cast<int>(std::floor(x));
  const int y0 = static_cast<int>(std::floor(y));
  const int x1 = x0 + 1;
  const int y1 = y0 + 1;
  if (!InImage(x0, y0, dm.width, dm.height) || !InImage(x1, y1, dm.width, dm.height)) {
    return std::numeric_limits<double>::quiet_NaN();
  }
  const auto depth_at = [&](int xx, int yy) {
    return static_cast<double>(
        dm.depth[static_cast<size_t>(yy * dm.width + xx)]);
  };
  const double d00 = depth_at(x0, y0);
  const double d10 = depth_at(x1, y0);
  const double d01 = depth_at(x0, y1);
  const double d11 = depth_at(x1, y1);
  if (d00 <= 0.0 || d10 <= 0.0 || d01 <= 0.0 || d11 <= 0.0) {
    return std::numeric_limits<double>::quiet_NaN();
  }
  const double dx = x - static_cast<double>(x0);
  const double dy = y - static_cast<double>(y0);
  return (1.0 - dx) * (1.0 - dy) * d00 + dx * (1.0 - dy) * d10 +
         (1.0 - dx) * dy * d01 + dx * dy * d11;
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

  const int pixel_step = std::max(1, options.pixel_step);
  for (size_t vid = 0; vid < views.size(); ++vid) {
    io::Image image;
    if (!io::LoadImage(views[vid].image_path, &image)) {
      continue;
    }
    const DepthMap& dm = depth_maps[vid];
    if (dm.width != image.width || dm.height != image.height) {
      continue;
    }
    for (int y = 0; y < dm.height; y += pixel_step) {
      for (int x = 0; x < dm.width; x += pixel_step) {
        const size_t idx = static_cast<size_t>(y * dm.width + x);
        const float depth = dm.depth[idx];
        const float conf = dm.confidence[idx];
        if (depth <= 0.0F || conf < options.min_confidence) {
          continue;
        }
        const Eigen::Vector3d world = PixelToWorld(views[vid], x, y, depth);
        int support = 0;
        for (size_t sid = 0; sid < views.size(); ++sid) {
          if (sid == vid) {
            continue;
          }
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
          const double sampled_depth = SampleDepthBilinear(depth_maps[sid], u, v);
          if (!std::isfinite(sampled_depth)) {
            continue;
          }
          const double depth_abs_err = std::abs(sampled_depth - src_cam(2));
          const double depth_allowed =
              options.max_depth_error_abs +
              options.max_depth_error_ratio * std::max(1.0, src_cam(2));
          if (depth_abs_err > depth_allowed) {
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
          const std::uint8_t v = image.data[static_cast<size_t>(base)];
          p.r = v;
          p.g = v;
          p.b = v;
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
