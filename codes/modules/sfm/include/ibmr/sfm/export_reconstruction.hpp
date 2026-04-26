#pragma once

#include <Eigen/Dense>
#include <string>
#include <vector>

namespace ibmr {
namespace sfm {

// ASCII PLY with only vertex positions (x y z per line).
bool WriteSparsePointsPly(const std::string& path,
                          const std::vector<Eigen::Vector3d>& points,
                          std::string* error_message);

// JSON array of cameras: each entry has view_id, R (row-major 3x3), t (3).
bool WriteCamerasJson(const std::string& path,
                      const std::vector<Eigen::Matrix3d>& R_world_to_cam,
                      const std::vector<Eigen::Vector3d>& t_world_to_cam,
                      std::string* error_message);

}  // namespace sfm
}  // namespace ibmr
