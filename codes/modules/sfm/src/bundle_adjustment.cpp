#include "ibmr/sfm/bundle_adjustment.hpp"

#include <cmath>
#include <limits>
#include <unordered_map>

#include "ibmr/math/skew.hpp"
#include "ibmr/sfm/reprojection.hpp"

namespace ibmr {
namespace sfm {

namespace {

void CameraRtForView(const int view_id, const Eigen::Matrix3d& R0,
                     const Eigen::Vector3d& t0, const Eigen::Matrix3d& R1,
                     const Eigen::Vector3d& t1, Eigen::Matrix3d* R_out,
                     Eigen::Vector3d* t_out) {
  if (view_id == 0) {
    *R_out = R0;
    *t_out = t0;
  } else {
    *R_out = R1;
    *t_out = t1;
  }
}

void CameraRtForViewN(const int view_id,
                        const std::vector<Eigen::Matrix3d>& R_all,
                        const std::vector<Eigen::Vector3d>& t_all,
                        Eigen::Matrix3d* R_out, Eigen::Vector3d* t_out) {
  if (view_id < 0 || view_id >= static_cast<int>(R_all.size()) ||
      static_cast<int>(t_all.size()) != static_cast<int>(R_all.size())) {
    *R_out = Eigen::Matrix3d::Identity();
    *t_out = Eigen::Vector3d::Zero();
    return;
  }
  *R_out = R_all[static_cast<size_t>(view_id)];
  *t_out = t_all[static_cast<size_t>(view_id)];
}

// Jacobian of pixel (u,v) w.r.t. camera coordinates Xc, for z > 0.
Eigen::Matrix<double, 2, 3> JacobianPixelWrtCameraCoords(
    const ibmr::geometry::CameraIntrinsics& cam, const Eigen::Vector3d& Xc) {
  const double z = Xc(2);
  if (z <= 1e-12) {
    return Eigen::Matrix<double, 2, 3>::Zero();
  }
  const double fx = cam.k(0, 0);
  const double fy = cam.k(1, 1);
  const double inv_z = 1.0 / z;
  const double inv_z2 = inv_z * inv_z;
  Eigen::Matrix<double, 2, 3> j;
  j(0, 0) = fx * inv_z;
  j(0, 1) = 0.0;
  j(0, 2) = -fx * Xc(0) * inv_z2;
  j(1, 0) = 0.0;
  j(1, 1) = fy * inv_z;
  j(1, 2) = -fy * Xc(1) * inv_z2;
  return j;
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

double RmsReprojectionTwoView(const ibmr::geometry::CameraIntrinsics& cam,
                              const Eigen::Matrix3d& R0,
                              const Eigen::Vector3d& t0,
                              const Eigen::Matrix3d& R1,
                              const Eigen::Vector3d& t1,
                              const std::vector<Observation2D>& observations,
                              const std::vector<Eigen::Vector3d>& world_points) {
  double sum_sq = 0.0;
  int count = 0;
  for (const auto& o : observations) {
    if (o.track_id < 0 ||
        o.track_id >= static_cast<int>(world_points.size())) {
      continue;
    }
    Eigen::Matrix3d Rv;
    Eigen::Vector3d tv;
    CameraRtForView(o.view_id, R0, t0, R1, t1, &Rv, &tv);
    const Eigen::Vector3d Xc =
        Rv * world_points[static_cast<size_t>(o.track_id)] + tv;
    if (Xc(2) <= 1e-9) {
      continue;
    }
    const Eigen::Vector2d pred = ProjectWorldPoint(cam, Rv, tv,
        world_points[static_cast<size_t>(o.track_id)]);
    const Eigen::Vector2d e = o.uv - pred;
    sum_sq += e.squaredNorm();
    ++count;
  }
  if (count == 0) {
    return std::numeric_limits<double>::infinity();
  }
  return std::sqrt(sum_sq / static_cast<double>(count));
}

BundleAdjustmentTwoViewStats RunBundleAdjustmentTwoViewPointsOnly(
    const ibmr::geometry::CameraIntrinsics& cam, const Eigen::Matrix3d& R0,
    const Eigen::Vector3d& t0, const Eigen::Matrix3d& R1,
    const Eigen::Vector3d& t1, const std::vector<Observation2D>& observations,
    const int num_tracks, const int max_iterations,
    std::vector<Eigen::Vector3d>* world_points) {
  BundleAdjustmentTwoViewStats stats;
  if (world_points == nullptr || num_tracks <= 0 ||
      static_cast<int>(world_points->size()) < num_tracks) {
    return stats;
  }

  stats.initial_rms =
      RmsReprojectionTwoView(cam, R0, t0, R1, t1, observations, *world_points);

  for (int it = 0; it < max_iterations; ++it) {
    std::vector<Eigen::Matrix3d> h_blocks(static_cast<size_t>(num_tracks),
                                            Eigen::Matrix3d::Zero());
    std::vector<Eigen::Vector3d> b_blocks(static_cast<size_t>(num_tracks),
                                          Eigen::Vector3d::Zero());

    for (const auto& o : observations) {
      if (o.track_id < 0 || o.track_id >= num_tracks) {
        continue;
      }
      Eigen::Matrix3d Rv;
      Eigen::Vector3d tv;
      CameraRtForView(o.view_id, R0, t0, R1, t1, &Rv, &tv);
      Eigen::Vector3d& Xw = (*world_points)[static_cast<size_t>(o.track_id)];
      const Eigen::Vector3d Xc = Rv * Xw + tv;
      if (Xc(2) <= 1e-9) {
        continue;
      }
      const Eigen::Vector2d pred = ProjectWorldPoint(cam, Rv, tv, Xw);
      const Eigen::Vector2d r = o.uv - pred;
      const Eigen::Matrix<double, 2, 3> jxc =
          JacobianPixelWrtCameraCoords(cam, Xc);
      // J_pi = d(pi)/dXw; Gauss-Newton for r=z-pi uses H=J_pi^T J_pi,
      // rhs = J_pi^T r (equivalent to J_res=-J_pi and H dx = -J_res^T r).
      const Eigen::Matrix<double, 2, 3> j_pi = jxc * Rv;
      const size_t ti = static_cast<size_t>(o.track_id);
      h_blocks[ti] += j_pi.transpose() * j_pi;
      b_blocks[ti] += j_pi.transpose() * r;
    }

    double max_step = 0.0;
    for (int j = 0; j < num_tracks; ++j) {
      const size_t sj = static_cast<size_t>(j);
      Eigen::Matrix3d h = h_blocks[sj];
      h.diagonal().array() += 1e-8;
      const Eigen::Vector3d dx = h.ldlt().solve(b_blocks[sj]);
      if (dx.allFinite()) {
        (*world_points)[sj] += dx;
        max_step = std::max(max_step, dx.norm());
      }
    }
    stats.iterations = it + 1;
    if (max_step < 1e-6) {
      break;
    }
  }

  stats.final_rms =
      RmsReprojectionTwoView(cam, R0, t0, R1, t1, observations, *world_points);
  return stats;
}

double RmsReprojectionNView(const ibmr::geometry::CameraIntrinsics& cam,
                            const std::vector<Eigen::Matrix3d>& R,
                            const std::vector<Eigen::Vector3d>& t,
                            const std::vector<Observation2D>& observations,
                            const std::vector<Eigen::Vector3d>& world_points) {
  double sum_sq = 0.0;
  int count = 0;
  for (const auto& o : observations) {
    if (o.track_id < 0 ||
        o.track_id >= static_cast<int>(world_points.size())) {
      continue;
    }
    Eigen::Matrix3d Rv;
    Eigen::Vector3d tv;
    CameraRtForViewN(o.view_id, R, t, &Rv, &tv);
    const Eigen::Vector3d Xc =
        Rv * world_points[static_cast<size_t>(o.track_id)] + tv;
    if (Xc(2) <= 1e-9) {
      continue;
    }
    const Eigen::Vector2d pred = ProjectWorldPoint(
        cam, Rv, tv, world_points[static_cast<size_t>(o.track_id)]);
    const Eigen::Vector2d e = o.uv - pred;
    sum_sq += e.squaredNorm();
    ++count;
  }
  if (count == 0) {
    return std::numeric_limits<double>::infinity();
  }
  return std::sqrt(sum_sq / static_cast<double>(count));
}

BundleAdjustmentTwoViewStats RunBundleAdjustmentNViewPointsOnly(
    const ibmr::geometry::CameraIntrinsics& cam,
    const std::vector<Eigen::Matrix3d>& R,
    const std::vector<Eigen::Vector3d>& t,
    const std::vector<Observation2D>& observations, const int num_tracks,
    const int max_iterations, std::vector<Eigen::Vector3d>* world_points) {
  BundleAdjustmentTwoViewStats stats;
  if (world_points == nullptr || num_tracks <= 0 ||
      static_cast<int>(world_points->size()) < num_tracks || R.size() != t.size() ||
      R.empty()) {
    return stats;
  }

  stats.initial_rms =
      RmsReprojectionNView(cam, R, t, observations, *world_points);

  for (int it = 0; it < max_iterations; ++it) {
    std::vector<Eigen::Matrix3d> h_blocks(static_cast<size_t>(num_tracks),
                                          Eigen::Matrix3d::Zero());
    std::vector<Eigen::Vector3d> b_blocks(static_cast<size_t>(num_tracks),
                                          Eigen::Vector3d::Zero());

    for (const auto& o : observations) {
      if (o.track_id < 0 || o.track_id >= num_tracks) {
        continue;
      }
      Eigen::Matrix3d Rv;
      Eigen::Vector3d tv;
      CameraRtForViewN(o.view_id, R, t, &Rv, &tv);
      Eigen::Vector3d& Xw = (*world_points)[static_cast<size_t>(o.track_id)];
      const Eigen::Vector3d Xc = Rv * Xw + tv;
      if (Xc(2) <= 1e-9) {
        continue;
      }
      const Eigen::Vector2d pred = ProjectWorldPoint(cam, Rv, tv, Xw);
      const Eigen::Vector2d r = o.uv - pred;
      const Eigen::Matrix<double, 2, 3> jxc =
          JacobianPixelWrtCameraCoords(cam, Xc);
      const Eigen::Matrix<double, 2, 3> j_pi = jxc * Rv;
      const size_t ti = static_cast<size_t>(o.track_id);
      h_blocks[ti] += j_pi.transpose() * j_pi;
      b_blocks[ti] += j_pi.transpose() * r;
    }

    double max_step = 0.0;
    for (int j = 0; j < num_tracks; ++j) {
      const size_t sj = static_cast<size_t>(j);
      Eigen::Matrix3d h = h_blocks[sj];
      h.diagonal().array() += 1e-8;
      const Eigen::Vector3d dx = h.ldlt().solve(b_blocks[sj]);
      if (dx.allFinite()) {
        (*world_points)[sj] += dx;
        max_step = std::max(max_step, dx.norm());
      }
    }
    stats.iterations = it + 1;
    if (max_step < 1e-6) {
      break;
    }
  }

  stats.final_rms =
      RmsReprojectionNView(cam, R, t, observations, *world_points);
  return stats;
}

BundleAdjustmentTwoViewStats RunBundleAdjustmentNViewJoint(
    const ibmr::geometry::CameraIntrinsics& cam,
    const std::vector<Observation2D>& observations, const int num_tracks,
    const JointBaOptions& options, std::vector<CameraState>* cameras,
    std::vector<Eigen::Vector3d>* world_points) {
  BundleAdjustmentTwoViewStats stats;
  if (cameras == nullptr || world_points == nullptr || num_tracks <= 0 ||
      static_cast<int>(world_points->size()) < num_tracks || cameras->empty()) {
    return stats;
  }

  std::vector<Eigen::Matrix3d> R(cameras->size());
  std::vector<Eigen::Vector3d> t(cameras->size());
  for (size_t i = 0; i < cameras->size(); ++i) {
    R[i] = (*cameras)[i].R_world_to_cam;
    t[i] = (*cameras)[i].t_world_to_cam;
  }
  stats.initial_rms = RmsReprojectionNView(cam, R, t, observations, *world_points);

  std::vector<int> cam_var_idx(cameras->size(), -1);
  int num_active_cams = 0;
  for (size_t i = 0; i < cameras->size(); ++i) {
    bool fixed = (*cameras)[i].fixed;
    if (options.fix_first_camera && i == 0) {
      fixed = true;
    }
    if (options.fix_second_camera && i == 1) {
      fixed = true;
    }
    if (!fixed) {
      cam_var_idx[i] = num_active_cams++;
    }
  }

  if (num_active_cams == 0) {
    stats.final_rms = stats.initial_rms;
    return stats;
  }

  for (int it = 0; it < options.max_iterations; ++it) {
    std::vector<Eigen::Matrix<double, 6, 6>> U(
        static_cast<size_t>(num_active_cams), Eigen::Matrix<double, 6, 6>::Zero());
    std::vector<Eigen::Vector<double, 6>> bc(
        static_cast<size_t>(num_active_cams), Eigen::Vector<double, 6>::Zero());
    std::vector<Eigen::Matrix3d> V(static_cast<size_t>(num_tracks),
                                   Eigen::Matrix3d::Zero());
    std::vector<Eigen::Vector3d> bp(static_cast<size_t>(num_tracks),
                                    Eigen::Vector3d::Zero());
    std::vector<std::unordered_map<int, Eigen::Matrix<double, 6, 3>>> W(
        static_cast<size_t>(num_tracks));

    for (const auto& o : observations) {
      if (o.track_id < 0 || o.track_id >= num_tracks || o.view_id < 0 ||
          o.view_id >= static_cast<int>(cameras->size())) {
        continue;
      }
      const CameraState& cam_state = (*cameras)[static_cast<size_t>(o.view_id)];
      const Eigen::Vector3d& Xw = (*world_points)[static_cast<size_t>(o.track_id)];
      const Eigen::Vector3d Xc =
          cam_state.R_world_to_cam * Xw + cam_state.t_world_to_cam;
      if (Xc(2) <= 1e-9) {
        continue;
      }
      const Eigen::Vector2d pred =
          ProjectWorldPoint(cam, cam_state.R_world_to_cam, cam_state.t_world_to_cam, Xw);
      const Eigen::Vector2d r = o.uv - pred;
      const Eigen::Matrix<double, 2, 3> j_pi =
          JacobianPixelWrtCameraCoords(cam, Xc);
      const Eigen::Matrix<double, 2, 3> Jp = j_pi * cam_state.R_world_to_cam;
      V[static_cast<size_t>(o.track_id)] += Jp.transpose() * Jp;
      bp[static_cast<size_t>(o.track_id)] += Jp.transpose() * r;

      const int cidx = cam_var_idx[static_cast<size_t>(o.view_id)];
      if (cidx < 0) {
        continue;
      }
      Eigen::Matrix<double, 3, 6> dXc_dcam;
      const Eigen::Vector3d RXw = cam_state.R_world_to_cam * Xw;
      dXc_dcam.block<3, 3>(0, 0) = -ibmr::math::SkewSymmetric(RXw);
      dXc_dcam.block<3, 3>(0, 3) = Eigen::Matrix3d::Identity();
      const Eigen::Matrix<double, 2, 6> Jc = j_pi * dXc_dcam;
      U[static_cast<size_t>(cidx)] += Jc.transpose() * Jc;
      bc[static_cast<size_t>(cidx)] += Jc.transpose() * r;
      W[static_cast<size_t>(o.track_id)][cidx] += Jc.transpose() * Jp;
    }

    const int cam_dim = 6 * num_active_cams;
    Eigen::MatrixXd S = Eigen::MatrixXd::Zero(cam_dim, cam_dim);
    Eigen::VectorXd rhs = Eigen::VectorXd::Zero(cam_dim);

    for (int c = 0; c < num_active_cams; ++c) {
      Eigen::Matrix<double, 6, 6> Uc = U[static_cast<size_t>(c)];
      Uc.diagonal().array() += options.lambda;
      S.block<6, 6>(6 * c, 6 * c) += Uc;
      rhs.segment<6>(6 * c) += bc[static_cast<size_t>(c)];
    }

    std::vector<Eigen::Matrix3d> Vinv(static_cast<size_t>(num_tracks),
                                      Eigen::Matrix3d::Zero());
    for (int p = 0; p < num_tracks; ++p) {
      Eigen::Matrix3d Vp = V[static_cast<size_t>(p)];
      Vp.diagonal().array() += options.lambda;
      Vinv[static_cast<size_t>(p)] = Vp.inverse();
      const auto& wp = W[static_cast<size_t>(p)];
      for (const auto& a : wp) {
        const int ci = a.first;
        const Eigen::Matrix<double, 6, 3>& Wci = a.second;
        rhs.segment<6>(6 * ci) -= Wci * Vinv[static_cast<size_t>(p)] *
                                  bp[static_cast<size_t>(p)];
        for (const auto& b : wp) {
          const int cj = b.first;
          const Eigen::Matrix<double, 6, 3>& Wcj = b.second;
          S.block<6, 6>(6 * ci, 6 * cj) -=
              Wci * Vinv[static_cast<size_t>(p)] * Wcj.transpose();
        }
      }
    }

    const Eigen::VectorXd dc = S.ldlt().solve(rhs);
    if (!dc.allFinite()) {
      break;
    }

    double max_step = 0.0;
    for (size_t view = 0; view < cameras->size(); ++view) {
      const int cidx = cam_var_idx[view];
      if (cidx < 0) {
        continue;
      }
      const Eigen::Vector3d w_inc = dc.segment<3>(6 * cidx);
      const Eigen::Vector3d t_inc = dc.segment<3>(6 * cidx + 3);
      (*cameras)[view].R_world_to_cam = ExpSo3(w_inc) * (*cameras)[view].R_world_to_cam;
      (*cameras)[view].t_world_to_cam += t_inc;
      max_step = std::max(max_step, std::max(w_inc.norm(), t_inc.norm()));
    }

    for (int p = 0; p < num_tracks; ++p) {
      Eigen::Vector3d rhs_p = bp[static_cast<size_t>(p)];
      for (const auto& cp : W[static_cast<size_t>(p)]) {
        const int cidx = cp.first;
        rhs_p -= cp.second.transpose() * dc.segment<6>(6 * cidx);
      }
      const Eigen::Vector3d dp = Vinv[static_cast<size_t>(p)] * rhs_p;
      if (dp.allFinite()) {
        (*world_points)[static_cast<size_t>(p)] += dp;
        max_step = std::max(max_step, dp.norm());
      }
    }

    stats.iterations = it + 1;
    if (max_step < 1e-6) {
      break;
    }
  }

  for (size_t i = 0; i < cameras->size(); ++i) {
    R[i] = (*cameras)[i].R_world_to_cam;
    t[i] = (*cameras)[i].t_world_to_cam;
  }
  stats.final_rms = RmsReprojectionNView(cam, R, t, observations, *world_points);
  return stats;
}

}  // namespace sfm
}  // namespace ibmr
