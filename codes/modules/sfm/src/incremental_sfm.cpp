#include "ibmr/sfm/incremental_sfm.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "ibmr/geometry/pnp.hpp"
#include "ibmr/geometry/pose_from_fundamental.hpp"
#include "ibmr/geometry/ransac_fundamental.hpp"
#include "ibmr/geometry/triangulation.hpp"
#include "ibmr/sfm/bundle_adjustment.hpp"

namespace ibmr {
namespace sfm {

namespace {

bool GetUvForView(const Track& tr, int view_id, Eigen::Vector2d* uv) {
  for (const auto& o : tr.observations) {
    if (o.view_id == view_id) {
      if (uv != nullptr) {
        *uv = o.uv;
      }
      return true;
    }
  }
  return false;
}

Eigen::Matrix<double, 3, 4> ProjectionMatrix(const ibmr::geometry::CameraIntrinsics& cam,
                                            const Eigen::Matrix3d& R,
                                            const Eigen::Vector3d& t) {
  Eigen::Matrix<double, 3, 4> P;
  P.block<3, 3>(0, 0) = cam.k * R;
  P.col(3) = cam.k * t;
  return P;
}

bool TriangulateBetweenViews(const ibmr::geometry::CameraIntrinsics& cam,
                             const Eigen::Matrix3d& Ra,
                             const Eigen::Vector3d& ta,
                             const Eigen::Matrix3d& Rb,
                             const Eigen::Vector3d& tb, const Eigen::Vector2d& ua,
                             const Eigen::Vector2d& ub, Eigen::Vector3d* Xw) {
  if (Xw == nullptr) {
    return false;
  }
  const Eigen::Matrix<double, 3, 4> Pa = ProjectionMatrix(cam, Ra, ta);
  const Eigen::Matrix<double, 3, 4> Pb = ProjectionMatrix(cam, Rb, tb);
  Eigen::Vector4d xh;
  ibmr::geometry::TriangulateHomogeneousDlt(Pa, Pb, ua, ub, &xh);
  if (!ibmr::geometry::PositiveDepthBothCameras(Pa, Pb, xh)) {
    return false;
  }
  return ibmr::geometry::DehomogenizeWorldPoint(xh, Xw);
}

double ReprojectionErrorPx(const ibmr::geometry::CameraIntrinsics& cam,
                           const Eigen::Matrix3d& R, const Eigen::Vector3d& t,
                           const Eigen::Vector3d& Xw,
                           const Eigen::Vector2d& uv_obs) {
  const Eigen::Vector3d Xc = R * Xw + t;
  if (Xc(2) <= 0.0) {
    return std::numeric_limits<double>::max();
  }
  const Eigen::Vector3d proj = cam.k * Xc;
  return (Eigen::Vector2d(proj(0) / proj(2), proj(1) / proj(2)) - uv_obs).norm();
}

double MaxReprojError(const Track& track, const std::vector<char>& registered,
                      const ibmr::geometry::CameraIntrinsics& cam,
                      const std::vector<Eigen::Matrix3d>& R_all,
                      const std::vector<Eigen::Vector3d>& t_all,
                      const Eigen::Vector3d& Xw) {
  double worst = 0.0;
  for (const auto& o : track.observations) {
    if (o.view_id < 0 || o.view_id >= static_cast<int>(registered.size())) {
      continue;
    }
    if (!registered[static_cast<size_t>(o.view_id)]) {
      continue;
    }
    const double e = ReprojectionErrorPx(
        cam, R_all[static_cast<size_t>(o.view_id)],
        t_all[static_cast<size_t>(o.view_id)], Xw, o.uv);
    if (e > worst) {
      worst = e;
    }
  }
  return worst;
}

constexpr double kMaxTriangReprojPx = 4.0;

double MedianDisparityForPair(const std::vector<Track>& tracks, int va, int vb) {
  std::vector<double> disp;
  disp.reserve(tracks.size());
  for (const auto& tr : tracks) {
    Eigen::Vector2d ua;
    Eigen::Vector2d ub;
    if (!GetUvForView(tr, va, &ua) || !GetUvForView(tr, vb, &ub)) {
      continue;
    }
    disp.push_back((ua - ub).norm());
  }
  if (disp.empty()) {
    return 0.0;
  }
  const size_t mid = disp.size() / 2;
  std::nth_element(disp.begin(), disp.begin() + mid, disp.end());
  return disp[mid];
}

void CountPairSupport(const std::vector<Track>& tracks, int num_views,
                      std::vector<std::vector<int>>* support) {
  support->assign(static_cast<size_t>(num_views),
                  std::vector<int>(static_cast<size_t>(num_views), 0));
  for (const auto& tr : tracks) {
    for (size_t a = 0; a < tr.observations.size(); ++a) {
      for (size_t b = a + 1; b < tr.observations.size(); ++b) {
        const int va = tr.observations[a].view_id;
        const int vb = tr.observations[b].view_id;
        if (va < 0 || vb < 0 || va >= num_views || vb >= num_views || va == vb) {
          continue;
        }
        ++(*support)[static_cast<size_t>(va)][static_cast<size_t>(vb)];
        ++(*support)[static_cast<size_t>(vb)][static_cast<size_t>(va)];
      }
    }
  }
}

struct PairScore {
  int i = 0;
  int j = 0;
  int matches = 0;
  double disparity = 0.0;
};

bool TryInitializePair(const std::vector<Track>& tracks, int num_views, int vi, int vj,
                       const ibmr::geometry::CameraIntrinsics& cam,
                       const IncrementalSfMOptions& opt,
                       std::vector<Eigen::Matrix3d>* R_all,
                       std::vector<Eigen::Vector3d>* t_all,
                       std::vector<Eigen::Vector3d>* Xw,
                       std::vector<char>* has_point, std::string* fail_reason) {
  if (fail_reason != nullptr) {
    fail_reason->clear();
  }
  std::vector<int> track_ids;
  track_ids.reserve(tracks.size());
  std::vector<Eigen::Vector2d> uvi;
  std::vector<Eigen::Vector2d> uvj;
  uvi.reserve(tracks.size());
  uvj.reserve(tracks.size());
  for (size_t ti = 0; ti < tracks.size(); ++ti) {
    Eigen::Vector2d a;
    Eigen::Vector2d b;
    if (!GetUvForView(tracks[ti], vi, &a) || !GetUvForView(tracks[ti], vj, &b)) {
      continue;
    }
    track_ids.push_back(static_cast<int>(ti));
    uvi.push_back(a);
    uvj.push_back(b);
  }
  const int m = static_cast<int>(track_ids.size());
  if (m < 8) {
    if (fail_reason != nullptr) {
      *fail_reason = "Not enough shared tracks for two-view initialization.";
    }
    return false;
  }
  Eigen::MatrixXd pts(4, m);
  for (int c = 0; c < m; ++c) {
    pts(0, c) = uvi[static_cast<size_t>(c)](0);
    pts(1, c) = uvi[static_cast<size_t>(c)](1);
    pts(2, c) = uvj[static_cast<size_t>(c)](0);
    pts(3, c) = uvj[static_cast<size_t>(c)](1);
  }
  const auto fr = ibmr::geometry::RansacFundamental(
      pts, opt.fundamental_ransac_max_iterations,
      opt.fundamental_sampson_threshold, opt.random_seed);
  if (static_cast<int>(fr.inlier_indices.size()) < opt.min_fundamental_inliers) {
    if (fail_reason != nullptr) {
      *fail_reason = "Fundamental matrix RANSAC produced too few inliers (degenerate "
                     "motion, planar scene, or noisy matches).";
    }
    return false;
  }
  Eigen::MatrixXd inl(4, static_cast<int>(fr.inlier_indices.size()));
  for (size_t k = 0; k < fr.inlier_indices.size(); ++k) {
    const int col = fr.inlier_indices[k];
    inl.col(static_cast<int>(k)) = pts.col(col);
  }
  const ibmr::geometry::RelativePose pose =
      ibmr::geometry::RecoverPoseFromFundamental(inl, cam, fr.f);
  if (!pose.t.allFinite() || pose.t.norm() < 1e-9) {
    if (fail_reason != nullptr) {
      *fail_reason = "Recovered translation is near zero (near pure rotation or "
                     "numerical failure).";
    }
    return false;
  }

  R_all->assign(static_cast<size_t>(num_views), Eigen::Matrix3d::Identity());
  t_all->assign(static_cast<size_t>(num_views), Eigen::Vector3d::Zero());
  (*R_all)[static_cast<size_t>(vj)] = pose.R;
  (*t_all)[static_cast<size_t>(vj)] = pose.t;

  Xw->assign(tracks.size(), Eigen::Vector3d::Zero());
  has_point->assign(tracks.size(), 0);

  const Eigen::Matrix3d Ri = (*R_all)[static_cast<size_t>(vi)];
  const Eigen::Vector3d ti = (*t_all)[static_cast<size_t>(vi)];
  const Eigen::Matrix3d Rj = (*R_all)[static_cast<size_t>(vj)];
  const Eigen::Vector3d tj = (*t_all)[static_cast<size_t>(vj)];

  int tri_ok = 0;
  for (const int in_idx : fr.inlier_indices) {
    const int tid = track_ids[static_cast<size_t>(in_idx)];
    const Eigen::Vector2d ua = uvi[static_cast<size_t>(in_idx)];
    const Eigen::Vector2d ub = uvj[static_cast<size_t>(in_idx)];
    Eigen::Vector3d X;
    if (!TriangulateBetweenViews(cam, Ri, ti, Rj, tj, ua, ub, &X)) {
      continue;
    }
    (*Xw)[static_cast<size_t>(tid)] = X;
    (*has_point)[static_cast<size_t>(tid)] = 1;
    ++tri_ok;
  }
  if (tri_ok < opt.min_triangulated_points_after_init) {
    if (fail_reason != nullptr) {
      *fail_reason =
          "Too few points passed cheirality after two-view triangulation; baseline "
          "or scene may be ill-conditioned.";
    }
    return false;
  }
  const double disp = MedianDisparityForPair(tracks, vi, vj);
  if (disp < opt.min_median_pixel_disparity) {
    if (fail_reason != nullptr) {
      *fail_reason = "Median pixel disparity for the seed pair is too small; refusing "
                     "a near-degenerate baseline.";
    }
    return false;
  }
  return true;
}

void CollectObservationsForRegistered(
    const std::vector<Track>& tracks, const std::vector<char>& registered,
    const std::vector<char>& has_point, std::vector<Observation2D>* obs) {
  obs->clear();
  for (size_t ti = 0; ti < tracks.size(); ++ti) {
    if (!has_point[ti]) {
      continue;
    }
    for (const auto& o : tracks[ti].observations) {
      if (o.view_id < 0 ||
          o.view_id >= static_cast<int>(registered.size())) {
        continue;
      }
      if (!registered[static_cast<size_t>(o.view_id)]) {
        continue;
      }
      Observation2D row;
      row.view_id = o.view_id;
      row.track_id = static_cast<int>(ti);
      row.uv = o.uv;
      obs->push_back(row);
    }
  }
}

int CountPnpCorrespondences(const std::vector<Track>& tracks, int view,
                            const std::vector<char>& has_point) {
  int n = 0;
  for (size_t ti = 0; ti < tracks.size(); ++ti) {
    if (!has_point[ti]) {
      continue;
    }
    if (GetUvForView(tracks[ti], view, nullptr)) {
      ++n;
    }
  }
  return n;
}

bool TryTriangulateTrack(size_t ti, const Track& track,
                         const std::vector<char>& registered,
                         const std::vector<Eigen::Matrix3d>& R_all,
                         const std::vector<Eigen::Vector3d>& t_all,
                         const ibmr::geometry::CameraIntrinsics& cam,
                         Eigen::Vector3d* out_X) {
  struct ViewObs {
    int view_id;
    Eigen::Vector2d uv;
    Eigen::Vector3d center;
  };
  std::vector<ViewObs> views;
  for (const auto& o : track.observations) {
    if (o.view_id < 0 || o.view_id >= static_cast<int>(registered.size())) {
      continue;
    }
    if (!registered[static_cast<size_t>(o.view_id)]) {
      continue;
    }
    ViewObs vo;
    vo.view_id = o.view_id;
    vo.uv = o.uv;
    vo.center = -R_all[static_cast<size_t>(o.view_id)].transpose() *
                t_all[static_cast<size_t>(o.view_id)];
    views.push_back(vo);
  }
  if (views.size() < 2) {
    return false;
  }

  // Sort pairs by baseline (descending), try until one succeeds reproj check.
  struct Cand {
    int a, b;
    double baseline;
  };
  std::vector<Cand> cands;
  cands.reserve(views.size() * (views.size() - 1) / 2);
  for (size_t a = 0; a < views.size(); ++a) {
    for (size_t b = a + 1; b < views.size(); ++b) {
      Cand c;
      c.a = static_cast<int>(a);
      c.b = static_cast<int>(b);
      c.baseline = (views[a].center - views[b].center).norm();
      cands.push_back(c);
    }
  }
  std::sort(cands.begin(), cands.end(),
            [](const Cand& x, const Cand& y) { return x.baseline > y.baseline; });

  for (const auto& c : cands) {
    const auto& va = views[static_cast<size_t>(c.a)];
    const auto& vb = views[static_cast<size_t>(c.b)];
    Eigen::Vector3d X;
    if (!TriangulateBetweenViews(
            cam, R_all[static_cast<size_t>(va.view_id)],
            t_all[static_cast<size_t>(va.view_id)],
            R_all[static_cast<size_t>(vb.view_id)],
            t_all[static_cast<size_t>(vb.view_id)], va.uv, vb.uv, &X)) {
      continue;
    }
    const double err = MaxReprojError(track, registered, cam, R_all, t_all, X);
    if (err <= kMaxTriangReprojPx) {
      *out_X = X;
      return true;
    }
  }
  return false;
}

void TriangulateNewPointsForView(const std::vector<Track>& tracks, int new_view,
                                 const std::vector<char>& registered,
                                 const std::vector<Eigen::Matrix3d>& R_all,
                                 const std::vector<Eigen::Vector3d>& t_all,
                                 const ibmr::geometry::CameraIntrinsics& cam,
                                 std::vector<Eigen::Vector3d>* Xw,
                                 std::vector<char>* has_point) {
  for (size_t ti = 0; ti < tracks.size(); ++ti) {
    if ((*has_point)[ti]) {
      continue;
    }
    if (!GetUvForView(tracks[ti], new_view, nullptr)) {
      continue;
    }
    Eigen::Vector3d X;
    if (TryTriangulateTrack(ti, tracks[ti], registered, R_all, t_all, cam, &X)) {
      (*Xw)[ti] = X;
      (*has_point)[ti] = 1;
    }
  }
}

void RetriangulateAll(const std::vector<Track>& tracks,
                      const std::vector<char>& registered,
                      const std::vector<Eigen::Matrix3d>& R_all,
                      const std::vector<Eigen::Vector3d>& t_all,
                      const ibmr::geometry::CameraIntrinsics& cam,
                      std::vector<Eigen::Vector3d>* Xw,
                      std::vector<char>* has_point) {
  for (size_t ti = 0; ti < tracks.size(); ++ti) {
    if ((*has_point)[ti]) {
      continue;
    }
    Eigen::Vector3d X;
    if (TryTriangulateTrack(ti, tracks[ti], registered, R_all, t_all, cam, &X)) {
      (*Xw)[ti] = X;
      (*has_point)[ti] = 1;
    }
  }
}

void FilterOutlierPoints(const std::vector<Track>& tracks,
                         const std::vector<char>& registered,
                         const ibmr::geometry::CameraIntrinsics& cam,
                         const std::vector<Eigen::Matrix3d>& R_all,
                         const std::vector<Eigen::Vector3d>& t_all,
                         std::vector<Eigen::Vector3d>* Xw,
                         std::vector<char>* has_point,
                         double max_reproj_px) {
  for (size_t ti = 0; ti < tracks.size(); ++ti) {
    if (!(*has_point)[ti]) {
      continue;
    }
    const double err =
        MaxReprojError(tracks[ti], registered, cam, R_all, t_all, (*Xw)[ti]);
    if (err > max_reproj_px) {
      (*has_point)[ti] = 0;
    }
  }
}

}  // namespace

bool RunIncrementalSfM(const std::vector<Track>& tracks, const int num_views,
                       const ibmr::geometry::CameraIntrinsics& cam,
                       const IncrementalSfMOptions& options,
                       IncrementalSfMResult* result) {
  if (result == nullptr || num_views < 2) {
    return false;
  }
  result->ok = false;
  result->message.clear();
  result->initial_view_a = -1;
  result->initial_view_b = -1;
  result->R_world_to_cam.clear();
  result->t_world_to_cam.clear();
  result->world_points.clear();
  result->track_has_point.clear();
  result->final_rms_reprojection_px = 0.0;
  result->bundle_adjustment_iterations = 0;

  if (tracks.empty()) {
    result->message = "No tracks were provided.";
    return false;
  }

  std::vector<std::vector<int>> support;
  CountPairSupport(tracks, num_views, &support);

  std::vector<PairScore> scores;
  for (int i = 0; i < num_views; ++i) {
    for (int j = i + 1; j < num_views; ++j) {
      const int m = support[static_cast<size_t>(i)][static_cast<size_t>(j)];
      if (m < 8) {
        continue;
      }
      PairScore ps;
      ps.i = i;
      ps.j = j;
      ps.matches = m;
      ps.disparity = MedianDisparityForPair(tracks, i, j);
      scores.push_back(ps);
    }
  }
  std::sort(scores.begin(), scores.end(), [](const PairScore& a, const PairScore& b) {
    if (a.matches != b.matches) {
      return a.matches > b.matches;
    }
    return a.disparity > b.disparity;
  });

  if (scores.empty()) {
    result->message =
        "No view pair had enough co-visible tracks for two-view initialization.";
    return false;
  }

  std::vector<Eigen::Matrix3d> R_all;
  std::vector<Eigen::Vector3d> t_all;
  std::vector<Eigen::Vector3d> Xw;
  std::vector<char> has_point;
  std::string init_fail;
  bool initialized = false;
  int best_i = -1;
  int best_j = -1;
  for (const auto& cand : scores) {
    if (TryInitializePair(tracks, num_views, cand.i, cand.j, cam, options, &R_all,
                          &t_all, &Xw, &has_point, &init_fail)) {
      initialized = true;
      best_i = cand.i;
      best_j = cand.j;
      break;
    }
  }
  if (!initialized) {
    result->message =
        "Failed to initialize from any view pair. Last detail: " + init_fail;
    return false;
  }

  std::vector<char> registered(static_cast<size_t>(num_views), 0);
  registered[static_cast<size_t>(best_i)] = 1;
  registered[static_cast<size_t>(best_j)] = 1;

  auto run_ba = [&]() {
    std::vector<Observation2D> obs;
    CollectObservationsForRegistered(tracks, registered, has_point, &obs);
    const int ntracks = static_cast<int>(tracks.size());
    BundleAdjustmentTwoViewStats stats;
    if (options.use_joint_ba) {
      std::vector<CameraState> cams(static_cast<size_t>(num_views));
      for (int v = 0; v < num_views; ++v) {
        cams[static_cast<size_t>(v)].R_world_to_cam = R_all[static_cast<size_t>(v)];
        cams[static_cast<size_t>(v)].t_world_to_cam = t_all[static_cast<size_t>(v)];
        cams[static_cast<size_t>(v)].fixed = !registered[static_cast<size_t>(v)];
      }
      JointBaOptions jb;
      jb.max_iterations = options.bundle_adjustment_max_iterations;
      jb.lambda = options.joint_ba_lambda;
      jb.fix_first_camera = true;
      jb.fix_second_camera = options.joint_ba_fix_second_camera;
      stats = RunBundleAdjustmentNViewJoint(cam, obs, ntracks, jb, &cams, &Xw);
      for (int v = 0; v < num_views; ++v) {
        if (!registered[static_cast<size_t>(v)]) {
          continue;
        }
        R_all[static_cast<size_t>(v)] = cams[static_cast<size_t>(v)].R_world_to_cam;
        t_all[static_cast<size_t>(v)] = cams[static_cast<size_t>(v)].t_world_to_cam;
      }
    } else {
      stats = RunBundleAdjustmentNViewPointsOnly(
          cam, R_all, t_all, obs, ntracks, options.bundle_adjustment_max_iterations,
          &Xw);
    }
    result->bundle_adjustment_iterations += stats.iterations;
    result->final_rms_reprojection_px = stats.final_rms;
    FilterOutlierPoints(tracks, registered, cam, R_all, t_all, &Xw, &has_point,
                        kMaxTriangReprojPx);
    RetriangulateAll(tracks, registered, R_all, t_all, cam, &Xw, &has_point);
  };

  run_ba();

  int new_cams_since_ba = 0;
  bool stopped_due_to_failure = false;
  std::string stop_reason;
  while (true) {
    int best_v = -1;
    int best_c = 0;
    for (int v = 0; v < num_views; ++v) {
      if (registered[static_cast<size_t>(v)]) {
        continue;
      }
      const int c = CountPnpCorrespondences(tracks, v, has_point);
      if (c > best_c) {
        best_c = c;
        best_v = v;
      }
    }
    if (best_v < 0) {
      break;
    }
    if (best_c < 6) {
      stop_reason =
          "Stopped incremental registration: remaining views have fewer than six PnP "
          "correspondences.";
      break;
    }

    std::vector<Eigen::Vector3d> Xs;
    std::vector<Eigen::Vector2d> uvs;
    Xs.reserve(static_cast<size_t>(best_c));
    uvs.reserve(static_cast<size_t>(best_c));
    for (size_t ti = 0; ti < tracks.size(); ++ti) {
      if (!has_point[ti]) {
        continue;
      }
      Eigen::Vector2d uv;
      if (!GetUvForView(tracks[ti], best_v, &uv)) {
        continue;
      }
      Xs.push_back(Xw[ti]);
      uvs.push_back(uv);
    }
    auto pnp = ibmr::geometry::RansacPnpDlt(
        Xs, uvs, cam, options.pnp_ransac_max_iterations,
        options.pnp_reprojection_inlier_threshold_px, options.random_seed);
    if (static_cast<int>(pnp.inlier_indices.size()) < 6) {
      stop_reason = "PnP RANSAC failed for a candidate view (too few inliers).";
      stopped_due_to_failure = true;
      break;
    }
    Eigen::Matrix3d R_est = pnp.R;
    Eigen::Vector3d t_est = pnp.t;
    ibmr::geometry::RefinePnpGaussNewton(Xs, uvs, cam,
                                          options.pnp_refine_gauss_newton_iterations,
                                          &R_est, &t_est);
    R_all[static_cast<size_t>(best_v)] = R_est;
    t_all[static_cast<size_t>(best_v)] = t_est;
    registered[static_cast<size_t>(best_v)] = 1;

    TriangulateNewPointsForView(tracks, best_v, registered, R_all, t_all, cam, &Xw,
                                &has_point);

    ++new_cams_since_ba;
    if (options.ba_every_new_cameras > 0 &&
        new_cams_since_ba >= options.ba_every_new_cameras) {
      run_ba();
      new_cams_since_ba = 0;
    }
  }

  if (new_cams_since_ba > 0) {
    run_ba();
  }

  std::vector<Observation2D> obs_final;
  CollectObservationsForRegistered(tracks, registered, has_point, &obs_final);
  result->final_rms_reprojection_px =
      RmsReprojectionNView(cam, R_all, t_all, obs_final, Xw);

  int registered_count = 0;
  for (char r : registered) {
    if (r) {
      ++registered_count;
    }
  }
  const bool all_registered = (registered_count == num_views);
  result->ok = all_registered && !stopped_due_to_failure;
  result->initial_view_a = best_i;
  result->initial_view_b = best_j;
  result->R_world_to_cam = std::move(R_all);
  result->t_world_to_cam = std::move(t_all);
  result->world_points = std::move(Xw);
  result->track_has_point = std::move(has_point);
  if (result->ok) {
    result->message = "Incremental SfM completed.";
  } else if (stopped_due_to_failure) {
    result->message = stop_reason;
  } else if (!stop_reason.empty()) {
    result->message = stop_reason + " Partial reconstruction was exported.";
  } else {
    result->message = "Incremental SfM ended before registering all views.";
  }
  return true;
}

}  // namespace sfm
}  // namespace ibmr
