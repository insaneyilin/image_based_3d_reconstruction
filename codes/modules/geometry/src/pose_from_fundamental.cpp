#include "ibmr/geometry/pose_from_fundamental.hpp"

#include <algorithm>

#include "ibmr/geometry/triangulation.hpp"

namespace ibmr {
namespace geometry {

namespace {

int ScorePoseWithCheirality(const Eigen::MatrixXd& pts,
                            const Eigen::Matrix3d& k, const Eigen::Matrix3d& r,
                            const Eigen::Vector3d& t) {
  Eigen::Matrix<double, 3, 4> p1;
  p1.block<3, 3>(0, 0) = k * Eigen::Matrix3d::Identity();
  p1.col(3).setZero();

  Eigen::Matrix<double, 3, 4> p2;
  p2.block<3, 3>(0, 0) = k * r;
  p2.col(3) = k * t;

  int score = 0;
  const int n = static_cast<int>(pts.cols());
  const int sample = std::min(n, 64);
  for (int i = 0; i < sample; ++i) {
    const Eigen::Vector2d x1(pts(0, i), pts(1, i));
    const Eigen::Vector2d x2(pts(2, i), pts(3, i));
    Eigen::Vector4d x_hom;
    TriangulateHomogeneousDlt(p1, p2, x1, x2, &x_hom);
    if (PositiveDepthBothCameras(p1, p2, x_hom)) {
      ++score;
    }
  }
  return score;
}

}  // namespace

RelativePose RecoverPoseFromFundamental(const Eigen::MatrixXd& pts,
                                        const CameraIntrinsics& cam,
                                        const Eigen::Matrix3d& f) {
  RelativePose best;
  if (pts.cols() < 1) {
    return best;
  }

  const Eigen::Matrix3d k = cam.k;
  const Eigen::Matrix3d kinv = k.inverse();
  const Eigen::Matrix3d e = k.transpose() * f * k;

  Eigen::JacobiSVD<Eigen::Matrix3d> svd(
      e, Eigen::ComputeFullU | Eigen::ComputeFullV);
  Eigen::Matrix3d u = svd.matrixU();
  Eigen::Matrix3d vt = svd.matrixV().transpose();

  if (u.determinant() < 0.0) {
    u.col(2) *= -1.0;
  }
  if (vt.determinant() < 0.0) {
    vt.row(2) *= -1.0;
  }

  Eigen::Matrix3d w;
  w << 0.0, -1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0;

  Eigen::Matrix3d r1 = u * w * vt;
  Eigen::Matrix3d r2 = u * w.transpose() * vt;
  if (r1.determinant() < 0.0) {
    r1 = -r1;
  }
  if (r2.determinant() < 0.0) {
    r2 = -r2;
  }
  Eigen::Vector3d t_hat = u.col(2);
  if (!t_hat.allFinite() || t_hat.norm() < 1e-12) {
    return best;
  }
  t_hat.normalize();

  int best_score = -1;
  const std::vector<std::pair<Eigen::Matrix3d, Eigen::Vector3d>> candidates = {
      {r1, t_hat}, {r1, -t_hat}, {r2, t_hat}, {r2, -t_hat}};

  for (const auto& cand : candidates) {
    const int s = ScorePoseWithCheirality(pts, k, cand.first, cand.second);
    if (s > best_score) {
      best_score = s;
      best.R = cand.first;
      best.t = cand.second;
    }
  }

  return best;
}

}  // namespace geometry
}  // namespace ibmr
