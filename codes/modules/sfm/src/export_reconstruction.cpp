#include "ibmr/sfm/export_reconstruction.hpp"

#include <fstream>
#include <iomanip>

#include <nlohmann/json.hpp>

namespace ibmr {
namespace sfm {

bool WriteSparsePointsPly(const std::string& path,
                          const std::vector<Eigen::Vector3d>& points,
                          std::string* error_message) {
  std::ofstream out(path);
  if (!out) {
    if (error_message != nullptr) {
      *error_message = "Failed to open PLY file for writing.";
    }
    return false;
  }
  out << "ply\nformat ascii 1.0\n";
  out << "element vertex " << points.size() << "\n";
  out << "property float x\nproperty float y\nproperty float z\n";
  out << "end_header\n";
  out << std::fixed << std::setprecision(8);
  for (const auto& p : points) {
    out << p(0) << " " << p(1) << " " << p(2) << "\n";
  }
  return true;
}

bool WriteCamerasJson(const std::string& path,
                      const std::vector<Eigen::Matrix3d>& R_world_to_cam,
                      const std::vector<Eigen::Vector3d>& t_world_to_cam,
                      std::string* error_message) {
  if (R_world_to_cam.size() != t_world_to_cam.size()) {
    if (error_message != nullptr) {
      *error_message = "R and t vectors must have the same length.";
    }
    return false;
  }
  nlohmann::json arr = nlohmann::json::array();
  for (size_t i = 0; i < R_world_to_cam.size(); ++i) {
    nlohmann::json row;
    row["view_id"] = static_cast<int>(i);
    nlohmann::json rj = nlohmann::json::array();
    const Eigen::Matrix3d& R = R_world_to_cam[i];
    for (int a = 0; a < 3; ++a) {
      for (int b = 0; b < 3; ++b) {
        rj.push_back(R(a, b));
      }
    }
    row["R_row_major"] = rj;
    row["t"] = nlohmann::json::array({t_world_to_cam[i](0), t_world_to_cam[i](1),
                                       t_world_to_cam[i](2)});
    arr.push_back(row);
  }
  std::ofstream out(path);
  if (!out) {
    if (error_message != nullptr) {
      *error_message = "Failed to open JSON file for writing.";
    }
    return false;
  }
  out << arr.dump(2);
  return true;
}

}  // namespace sfm
}  // namespace ibmr
