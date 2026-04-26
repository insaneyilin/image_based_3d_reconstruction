#pragma once

#include "ibmr/math/types.hpp"

namespace ibmr {
namespace math {

// Returns the skew-symmetric matrix [v]_x such that [v]_x * w == v.cross(w).
inline Mat3 SkewSymmetric(const Vec3& v) {
  Mat3 m;
  m << 0.0, -v.z(), v.y(), v.z(), 0.0, -v.x(), -v.y(), v.x(), 0.0;
  return m;
}

}  // namespace math
}  // namespace ibmr
