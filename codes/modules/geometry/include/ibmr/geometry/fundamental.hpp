#pragma once

#include <Eigen/Dense>
#include <vector>

namespace ibmr {
namespace geometry {

// `pts` is 4 x N with rows [x1, y1, x2, y2]^T per column.
Eigen::Matrix3d EstimateFundamental8Point(
    const Eigen::MatrixXd& pts, const std::vector<int>& column_indices);

void EnforceFundamentalRank2(Eigen::Matrix3d* f);

double SampsonDistanceFundamental(const Eigen::Vector3d& x1_hom,
                                    const Eigen::Vector3d& x2_hom,
                                    const Eigen::Matrix3d& f);

int CountInliersFundamental(const Eigen::MatrixXd& pts,
                            const Eigen::Matrix3d& f, double sampson_threshold);

}  // namespace geometry
}  // namespace ibmr
