#pragma once

#include <Eigen/Dense>
#include <string>

namespace ibmr {
namespace io {

// Each column of `out` is [x1, y1, x2, y2]^T (one correspondence per column).
// Lines starting with '#' are ignored.
//
// Supported text formats:
// - One match per line: x1 y1 x2 y2
// - Optional first line: integer N (match count), followed by N lines of
//   x1 y1 x2 y2 (compatible with some course reference data files).
bool LoadCorrespondences2d2d(const std::string& path, Eigen::MatrixXd* out);

}  // namespace io
}  // namespace ibmr
