#include "ibmr/geometry/pnp.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <random>

#include "ibmr/math/skew.hpp"

namespace ibmr {
namespace geometry {

namespace {

Eigen::Vector2d ProjectWorldToPixel(const CameraIntrinsics& cam,
                                    const Eigen::Matrix3d& R,
                                    const Eigen::Vector3d& t,
                                    const Eigen::Vector3d& Xw) {
  const Eigen::Vector3d Xc = R * Xw + t;
  if (Xc(2) <= 1e-12) {
    return Eigen::Vector2d(std::numeric_limits<double>::quiet_NaN(),
                           std::numeric_limits<double>::quiet_NaN());
  }
  const Eigen::Vector3d xh = cam.k * Xc;
  return xh.head<2>() / xh(2);
}

double ReprojectionRms(const std::vector<Eigen::Vector3d>& world_points,
                       const std::vector<Eigen::Vector2d>& pixels,
                       const CameraIntrinsics& cam, const Eigen::Matrix3d& R,
                       const Eigen::Vector3d& t,
                       const std::vector<int>& indices) {
  double sum_sq = 0.0;
  int count = 0;
  for (int i : indices) {
    const Eigen::Vector2d pred =
        ProjectWorldToPixel(cam, R, t, world_points[static_cast<size_t>(i)]);
    if (!pred.allFinite()) {
      continue;
    }
    const Eigen::Vector2d e = pixels[static_cast<size_t>(i)] - pred;
    sum_sq += e.squaredNorm();
    ++count;
  }
  if (count == 0) {
    return std::numeric_limits<double>::infinity();
  }
  return std::sqrt(sum_sq / static_cast<double>(count));
}

void ChooseTranslationSignByReprojection(
    const std::vector<Eigen::Vector3d>& world_points,
    const std::vector<Eigen::Vector2d>& pixels, const CameraIntrinsics& cam,
    const Eigen::Matrix3d& R, Eigen::Vector3d* t) {
  std::vector<int> all_idx(world_points.size());
  std::iota(all_idx.begin(), all_idx.end(), 0);
  const double e0 =
      ReprojectionRms(world_points, pixels, cam, R, *t, all_idx);
  const Eigen::Vector3d t_neg = -*t;
  const double e1 =
      ReprojectionRms(world_points, pixels, cam, R, t_neg, all_idx);
  if (std::isfinite(e0) && std::isfinite(e1)) {
    if (e1 < e0) {
      *t = t_neg;
    }
    return;
  }
  double sum_z = 0.0;
  double sum_z_neg = 0.0;
  for (const auto& X : world_points) {
    sum_z += (R * X + *t)(2);
    sum_z_neg += (R * X + t_neg)(2);
  }
  if (sum_z_neg > sum_z) {
    *t = t_neg;
  }
}

Eigen::Matrix3d ExpSo3(const Eigen::Vector3d& w) {
  const double theta = w.norm();
  if (theta < 1e-12) {
    return Eigen::Matrix3d::Identity() + ibmr::math::SkewSymmetric(w);
  }
  const Eigen::Vector3d a = w / theta;
  const Eigen::Matrix3d W = ibmr::math::SkewSymmetric(a);
  return Eigen::Matrix3d::Identity() + std::sin(theta) * W +
         (1.0 - std::cos(theta)) * W * W;
}

}  // namespace

bool SolvePnpDlt(const std::vector<Eigen::Vector3d>& world_points,
                 const std::vector<Eigen::Vector2d>& pixels,
                 const CameraIntrinsics& cam, Eigen::Matrix3d* R,
                 Eigen::Vector3d* t) {
  const size_t n = world_points.size();
  if (n != pixels.size() || n < 6 || R == nullptr || t == nullptr) {
    return false;
  }

  const Eigen::Matrix3d kinv = cam.k.inverse();
  Eigen::MatrixXd a(static_cast<int>(2 * n), 12);
  for (size_t i = 0; i < n; ++i) {
    const Eigen::Vector3d xn =
        kinv * Eigen::Vector3d(pixels[i](0), pixels[i](1), 1.0);
    const Eigen::Vector4d Xh(world_points[i](0), world_points[i](1),
                             world_points[i](2), 1.0);
    const double u = xn(0);
    const double v = xn(1);
    const int r0 = static_cast<int>(2 * i);
    a.row(r0) << -Xh(0), -Xh(1), -Xh(2), -Xh(3), 0.0, 0.0, 0.0, 0.0,
        u * Xh(0), u * Xh(1), u * Xh(2), u * Xh(3);
    a.row(r0 + 1) << 0.0, 0.0, 0.0, 0.0, -Xh(0), -Xh(1), -Xh(2), -Xh(3),
        v * Xh(0), v * Xh(1), v * Xh(2), v * Xh(3);
  }

  Eigen::JacobiSVD<Eigen::MatrixXd> svd(a, Eigen::ComputeThinV);
  if (svd.matrixV().cols() < 12) {
    return false;
  }
  const Eigen::VectorXd sol = svd.matrixV().col(11);
  Eigen::Matrix<double, 3, 4> p;
  p.row(0) = sol.segment<4>(0);
  p.row(1) = sol.segment<4>(4);
  p.row(2) = sol.segment<4>(8);

  Eigen::Matrix3d m = p.block<3, 3>(0, 0);
  const Eigen::Vector3d p4 = p.col(3);
  Eigen::JacobiSVD<Eigen::Matrix3d> svd_m(m, Eigen::ComputeFullU |
                                                 Eigen::ComputeFullV);
  Eigen::Matrix3d u = svd_m.matrixU();
  Eigen::Matrix3d v = svd_m.matrixV();
  Eigen::Matrix3d r_est = u * v.transpose();
  if (r_est.determinant() < 0.0) {
    v.col(2) *= -1.0;
    r_est = u * v.transpose();
  }
  const Eigen::Vector3d sig = svd_m.singularValues();
  const double s =
      std::max(1e-12, (sig(0) + sig(1)) * 0.5);
  *R = r_est;
  *t = p4 / s;

  ChooseTranslationSignByReprojection(world_points, pixels, cam, *R, t);
  return true;
}

PnpRansacResult RansacPnpDlt(const std::vector<Eigen::Vector3d>& world_points,
                             const std::vector<Eigen::Vector2d>& pixels,
                             const CameraIntrinsics& cam, int max_iterations,
                             const double reproj_threshold_px,
                             const std::uint64_t seed) {
  PnpRansacResult out;
  const int n = static_cast<int>(world_points.size());
  if (n != static_cast<int>(pixels.size()) || n < 6 || max_iterations < 1) {
    return out;
  }

  std::mt19937_64 rng(seed);
  std::uniform_int_distribution<int> dist(0, n - 1);

  Eigen::Matrix3d best_r = Eigen::Matrix3d::Identity();
  Eigen::Vector3d best_t = Eigen::Vector3d::Zero();
  std::vector<int> best_inliers;

  constexpr int k_sample = 6;
  std::vector<int> sample(k_sample);
  std::vector<Eigen::Vector3d> w_sub;
  std::vector<Eigen::Vector2d> p_sub;
  w_sub.reserve(k_sample);
  p_sub.reserve(k_sample);

  constexpr double kConfidence = 0.999;
  int adaptive_max = max_iterations;

  for (int it = 0; it < adaptive_max; ++it) {
    for (int j = 0; j < k_sample; ++j) {
      sample[j] = dist(rng);
    }
    std::sort(sample.begin(), sample.end());
    if (std::adjacent_find(sample.begin(), sample.end()) != sample.end()) {
      continue;
    }

    w_sub.clear();
    p_sub.clear();
    for (int idx : sample) {
      w_sub.push_back(world_points[static_cast<size_t>(idx)]);
      p_sub.push_back(pixels[static_cast<size_t>(idx)]);
    }

    Eigen::Matrix3d r_hyp;
    Eigen::Vector3d t_hyp;
    if (!SolvePnpDlt(w_sub, p_sub, cam, &r_hyp, &t_hyp)) {
      continue;
    }

    std::vector<int> inliers;
    inliers.reserve(static_cast<size_t>(n));
    for (int i = 0; i < n; ++i) {
      const Eigen::Vector2d pred = ProjectWorldToPixel(
          cam, r_hyp, t_hyp, world_points[static_cast<size_t>(i)]);
      if (!pred.allFinite()) {
        continue;
      }
      const double err =
          (pixels[static_cast<size_t>(i)] - pred).norm();
      if (err <= reproj_threshold_px) {
        inliers.push_back(i);
      }
    }

    if (inliers.size() > best_inliers.size()) {
      best_r = r_hyp;
      best_t = t_hyp;
      best_inliers = std::move(inliers);

      const double w = static_cast<double>(best_inliers.size()) / n;
      if (w > 0.0) {
        const double p_all_inliers = std::pow(w, k_sample);
        if (p_all_inliers > 0.0 && p_all_inliers < 1.0) {
          const int k = static_cast<int>(
              std::ceil(std::log(1.0 - kConfidence) /
                        std::log(1.0 - p_all_inliers)));
          adaptive_max = std::min(max_iterations, std::max(it + 1, k));
        }
      }
    }
    out.iterations_used = it + 1;
  }

  // If RANSAC never beat the empty set, fall back to DLT on all points.
  if (best_inliers.empty()) {
    Eigen::Matrix3d r_all;
    Eigen::Vector3d t_all;
    if (SolvePnpDlt(world_points, pixels, cam, &r_all, &t_all)) {
      best_r = r_all;
      best_t = t_all;
      best_inliers.clear();
      for (int i = 0; i < n; ++i) {
        const Eigen::Vector2d pred = ProjectWorldToPixel(
            cam, best_r, best_t, world_points[static_cast<size_t>(i)]);
        if (!pred.allFinite()) {
          continue;
        }
        const double err =
            (pixels[static_cast<size_t>(i)] - pred).norm();
        if (err <= reproj_threshold_px) {
          best_inliers.push_back(i);
        }
      }
    }
  }

  out.R = best_r;
  out.t = best_t;
  out.inlier_indices = std::move(best_inliers);

  // Refit on all inliers when enough points exist.
  if (static_cast<int>(out.inlier_indices.size()) >= 6) {
    w_sub.clear();
    p_sub.clear();
    for (int idx : out.inlier_indices) {
      w_sub.push_back(world_points[static_cast<size_t>(idx)]);
      p_sub.push_back(pixels[static_cast<size_t>(idx)]);
    }
    Eigen::Matrix3d r_ref;
    Eigen::Vector3d t_ref;
    if (SolvePnpDlt(w_sub, p_sub, cam, &r_ref, &t_ref)) {
      out.R = r_ref;
      out.t = t_ref;
      ChooseTranslationSignByReprojection(world_points, pixels, cam, out.R,
                                            &out.t);
    }
  }

  out.inlier_indices.clear();
  for (int i = 0; i < n; ++i) {
    const Eigen::Vector2d pred = ProjectWorldToPixel(
        cam, out.R, out.t, world_points[static_cast<size_t>(i)]);
    if (!pred.allFinite()) {
      continue;
    }
    const double err = (pixels[static_cast<size_t>(i)] - pred).norm();
    if (err <= reproj_threshold_px) {
      out.inlier_indices.push_back(i);
    }
  }

  return out;
}

void RefinePnpGaussNewton(const std::vector<Eigen::Vector3d>& world_points,
                          const std::vector<Eigen::Vector2d>& pixels,
                          const CameraIntrinsics& cam, const int max_iterations,
                          Eigen::Matrix3d* R, Eigen::Vector3d* t) {
  if (R == nullptr || t == nullptr || world_points.size() != pixels.size() ||
      world_points.empty()) {
    return;
  }

  const int m = static_cast<int>(world_points.size());
  const int dim = 6;
  const double eps = 1e-7;
  Eigen::MatrixXd j(2 * m, dim);
  Eigen::VectorXd r(2 * m);

  Eigen::Matrix3d r_cur = *R;
  Eigen::Vector3d t_cur = *t;

  for (int iter = 0; iter < max_iterations; ++iter) {
    r.setZero();
    std::vector<int> valid_rows;
    valid_rows.reserve(static_cast<size_t>(m));
    for (int i = 0; i < m; ++i) {
      const Eigen::Vector2d pred =
          ProjectWorldToPixel(cam, r_cur, t_cur, world_points[i]);
      if (!pred.allFinite()) {
        continue;
      }
      const Eigen::Vector2d obs = pixels[i];
      r(2 * i + 0) = obs(0) - pred(0);
      r(2 * i + 1) = obs(1) - pred(1);
      valid_rows.push_back(i);
    }
    if (static_cast<int>(valid_rows.size()) < 6) {
      break;
    }
    j.setZero();

    for (int k = 0; k < dim; ++k) {
      Eigen::Matrix3d r_pert = r_cur;
      Eigen::Vector3d t_pert = t_cur;
      if (k < 3) {
        Eigen::Vector3d dw = Eigen::Vector3d::Zero();
        dw(k) = eps;
        r_pert = ExpSo3(dw) * r_cur;
      } else {
        t_pert(k - 3) += eps;
      }
      for (int i : valid_rows) {
        const Eigen::Vector2d pred_p =
            ProjectWorldToPixel(cam, r_pert, t_pert, world_points[i]);
        const Eigen::Vector2d pred0 =
            ProjectWorldToPixel(cam, r_cur, t_cur, world_points[i]);
        if (!pred_p.allFinite() || !pred0.allFinite()) {
          continue;
        }
        j(2 * i + 0, k) = (pred0(0) - pred_p(0)) / eps;
        j(2 * i + 1, k) = (pred0(1) - pred_p(1)) / eps;
      }
    }

    const Eigen::MatrixXd jt = j.transpose();
    const Eigen::MatrixXd h = jt * j + 1e-6 * Eigen::MatrixXd::Identity(dim, dim);
    const Eigen::VectorXd g = jt * r;
    const Eigen::VectorXd dx = h.ldlt().solve(-g);
    if (!dx.allFinite() || dx.norm() < 1e-12) {
      break;
    }

    Eigen::Vector3d w_inc = dx.head<3>();
    Eigen::Vector3d t_inc = dx.tail<3>();
    r_cur = ExpSo3(w_inc) * r_cur;
    t_cur += t_inc;
  }

  ChooseTranslationSignByReprojection(world_points, pixels, cam, r_cur,
                                      &t_cur);
  *R = r_cur;
  *t = t_cur;
}

}  // namespace geometry
}  // namespace ibmr
