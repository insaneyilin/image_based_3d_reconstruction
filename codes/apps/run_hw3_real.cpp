#include <algorithm>
#include <cctype>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "ibmr_paths.h"
#include "ibmr/geometry/ransac_fundamental.hpp"
#include "ibmr/io/feature_matching.hpp"
#include "ibmr/sfm/build_tracks.hpp"
#include "ibmr/sfm/export_reconstruction.hpp"
#include "ibmr/sfm/incremental_sfm.hpp"

namespace {

namespace fs = std::filesystem;

void PrintUsage() {
  std::cout << "Usage: run_hw3_real --dataset <sequence_dir> "
               "[--config path] [--run-name name] [--out-root path]\n"
            << "  Expected dataset layout:\n"
            << "    <sequence_dir>/images/K.txt\n"
            << "    <sequence_dir>/images/*.jpg (or *.png)\n";
}

struct RealConfig {
  ibmr::io::OrbMatcherOptions orb;
  ibmr::sfm::IncrementalSfMOptions sfm;
  int max_frame_gap = -1;
  int pair_ransac_max_iterations = 1200;
  double pair_sampson_threshold = 4.0;
  int min_pair_matches = 40;
  int min_pair_inliers = 40;
  int min_observations_per_track = 2;
};

bool LoadK(const fs::path& path, Eigen::Matrix3d* k) {
  if (k == nullptr) {
    return false;
  }
  std::ifstream in(path.string());
  if (!in) {
    return false;
  }
  Eigen::Matrix3d kk = Eigen::Matrix3d::Zero();
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      if (!(in >> kk(r, c))) {
        return false;
      }
    }
  }
  *k = kk;
  return true;
}

std::string ToLower(std::string s) {
  for (char& ch : s) {
    ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
  }
  return s;
}

bool IsImageExt(const fs::path& p) {
  const std::string ext = ToLower(p.extension().string());
  return ext == ".jpg" || ext == ".jpeg" || ext == ".png" || ext == ".bmp";
}

std::vector<fs::path> CollectImages(const fs::path& dir) {
  std::vector<fs::path> paths;
  if (!fs::exists(dir) || !fs::is_directory(dir)) {
    return paths;
  }
  for (const auto& entry : fs::directory_iterator(dir)) {
    if (!entry.is_regular_file()) {
      continue;
    }
    if (IsImageExt(entry.path())) {
      paths.push_back(entry.path());
    }
  }
  std::sort(paths.begin(), paths.end());
  return paths;
}

bool EnsureDir(const fs::path& p) {
  std::error_code ec;
  if (fs::exists(p, ec)) {
    return fs::is_directory(p, ec);
  }
  return fs::create_directories(p, ec);
}

bool LoadConfig(const std::string& path, RealConfig* cfg) {
  if (cfg == nullptr) {
    return false;
  }
  std::ifstream in(path);
  if (!in) {
    return false;
  }
  nlohmann::json j;
  in >> j;
  cfg->orb.max_features = j.value("orb_max_features", cfg->orb.max_features);
  cfg->orb.lowe_ratio = j.value("orb_lowe_ratio", cfg->orb.lowe_ratio);
  cfg->orb.cross_check = j.value("orb_cross_check", cfg->orb.cross_check);
  cfg->orb.mutual_check = j.value("orb_mutual_check", cfg->orb.mutual_check);
  cfg->max_frame_gap = j.value("max_frame_gap", cfg->max_frame_gap);
  cfg->pair_ransac_max_iterations =
      j.value("pair_ransac_max_iterations", cfg->pair_ransac_max_iterations);
  cfg->pair_sampson_threshold =
      j.value("pair_sampson_threshold", cfg->pair_sampson_threshold);
  cfg->min_pair_matches = j.value("min_pair_matches", cfg->min_pair_matches);
  cfg->min_pair_inliers = j.value("min_pair_inliers", cfg->min_pair_inliers);
  cfg->min_observations_per_track =
      j.value("min_observations_per_track", cfg->min_observations_per_track);

  auto& o = cfg->sfm;
  o.fundamental_ransac_max_iterations =
      j.value("fundamental_ransac_max_iterations",
              o.fundamental_ransac_max_iterations);
  o.fundamental_sampson_threshold =
      j.value("fundamental_sampson_threshold", o.fundamental_sampson_threshold);
  o.min_fundamental_inliers =
      j.value("min_fundamental_inliers", o.min_fundamental_inliers);
  o.min_median_pixel_disparity =
      j.value("min_median_pixel_disparity", o.min_median_pixel_disparity);
  o.min_triangulated_points_after_init =
      j.value("min_triangulated_points_after_init",
              o.min_triangulated_points_after_init);
  o.pnp_ransac_max_iterations =
      j.value("pnp_ransac_max_iterations", o.pnp_ransac_max_iterations);
  o.pnp_reprojection_inlier_threshold_px = j.value(
      "pnp_reprojection_inlier_threshold_px", o.pnp_reprojection_inlier_threshold_px);
  o.pnp_refine_gauss_newton_iterations = j.value(
      "pnp_refine_gauss_newton_iterations", o.pnp_refine_gauss_newton_iterations);
  o.random_seed = j.value("random_seed", o.random_seed);
  o.bundle_adjustment_max_iterations =
      j.value("bundle_adjustment_max_iterations", o.bundle_adjustment_max_iterations);
  o.ba_every_new_cameras =
      j.value("ba_every_new_cameras", o.ba_every_new_cameras);
  o.use_joint_ba = j.value("use_joint_ba", o.use_joint_ba);
  o.joint_ba_lambda = j.value("joint_ba_lambda", o.joint_ba_lambda);
  o.joint_ba_fix_second_camera =
      j.value("joint_ba_fix_second_camera", o.joint_ba_fix_second_camera);
  return true;
}

}  // namespace

int main(int argc, char** argv) {
  std::string config_path = std::string(IBMR_CODES_DIR) + "/configs/hw3_real_orb.json";
  std::string dataset_path;
  std::string run_name = "hw3_real";
  std::string out_root = std::string(IBMR_CODES_DIR) + "/build/out";

  for (int i = 1; i < argc; ++i) {
    const std::string token = argv[i];
    if (token == "-h" || token == "--help") {
      PrintUsage();
      return 0;
    }
    if (token == "--dataset" && i + 1 < argc) {
      dataset_path = argv[++i];
    } else if (token == "--config" && i + 1 < argc) {
      config_path = argv[++i];
    } else if (token == "--run-name" && i + 1 < argc) {
      run_name = argv[++i];
    } else if (token == "--out-root" && i + 1 < argc) {
      out_root = argv[++i];
    } else {
      std::cerr << "Unknown argument: " << token << std::endl;
      PrintUsage();
      return 2;
    }
  }
  if (dataset_path.empty()) {
    std::cerr << "--dataset is required.\n";
    PrintUsage();
    return 2;
  }

  RealConfig cfg;
  if (!LoadConfig(config_path, &cfg)) {
    std::cerr << "Failed to load config: " << config_path << std::endl;
    return 3;
  }

  const fs::path dataset(dataset_path);
  const fs::path images_dir = dataset / "images";
  const fs::path k_path = images_dir / "K.txt";
  Eigen::Matrix3d k;
  if (!LoadK(k_path, &k)) {
    std::cerr << "Failed to load intrinsics K from: " << k_path.string() << std::endl;
    return 4;
  }
  const std::vector<fs::path> image_paths = CollectImages(images_dir);
  if (image_paths.size() < 2) {
    std::cerr << "Need at least 2 images under: " << images_dir.string() << std::endl;
    return 5;
  }

  const fs::path run_root = fs::path(out_root) / run_name;
  const fs::path dir_features = run_root / "features";
  const fs::path dir_matches = run_root / "matches";
  const fs::path dir_tracks = run_root / "tracks";
  const fs::path dir_sparse = run_root / "sparse";
  if (!EnsureDir(dir_features) || !EnsureDir(dir_matches) || !EnsureDir(dir_tracks) ||
      !EnsureDir(dir_sparse)) {
    std::cerr << "Failed to create stage output directories under: "
              << run_root.string() << std::endl;
    return 6;
  }

  std::vector<ibmr::io::OrbFrameFeatures> all_features(image_paths.size());
  for (size_t i = 0; i < image_paths.size(); ++i) {
    std::string err;
    if (!ibmr::io::ExtractOrbFeatures(image_paths[i].string(), cfg.orb,
                                      &all_features[i], &err)) {
      std::cerr << "Feature extraction failed on " << image_paths[i].string()
                << ": " << err << std::endl;
      return 7;
    }
    nlohmann::json jf;
    jf["view_id"] = static_cast<int>(i);
    jf["image_path"] = image_paths[i].string();
    jf["keypoints"] = all_features[i].keypoints_uv.size();
    jf["descriptor_len"] = all_features[i].descriptor_len;
    std::ofstream out((dir_features / ("view_" + std::to_string(i) + ".json")).string());
    out << jf.dump(2);
  }

  std::vector<ibmr::sfm::PairwiseMatches> pairwise;
  int total_pairs = 0;
  int geom_kept_pairs = 0;
  for (int i = 0; i < static_cast<int>(image_paths.size()); ++i) {
    for (int j = i + 1; j < static_cast<int>(image_paths.size()); ++j) {
      if (cfg.max_frame_gap > 0 && (j - i) > cfg.max_frame_gap) {
        continue;
      }
      ++total_pairs;
      std::vector<std::pair<int, int>> ij;
      std::string err;
      if (!ibmr::io::MatchOrbPair(all_features[static_cast<size_t>(i)],
                                  all_features[static_cast<size_t>(j)], cfg.orb, &ij,
                                  &err)) {
        std::cerr << "Pair matching failed for (" << i << ", " << j
                  << "): " << err << std::endl;
        return 8;
      }
      nlohmann::json jm;
      jm["view_a"] = i;
      jm["view_b"] = j;
      jm["num_raw_matches"] = ij.size();
      nlohmann::json ij_rows = nlohmann::json::array();
      for (const auto& m : ij) {
        ij_rows.push_back({m.first, m.second});
      }
      jm["index_pairs"] = ij_rows;

      if (static_cast<int>(ij.size()) < cfg.min_pair_matches) {
        jm["num_inliers"] = 0;
        jm["status"] = "skip_low_raw_matches";
        std::ofstream mout((dir_matches / ("pair_" + std::to_string(i) + "_" +
                                           std::to_string(j) + ".json"))
                               .string());
        mout << jm.dump(2);
        continue;
      }

      Eigen::MatrixXd pts(4, static_cast<int>(ij.size()));
      for (int k = 0; k < static_cast<int>(ij.size()); ++k) {
        const auto& m = ij[static_cast<size_t>(k)];
        const auto& uva =
            all_features[static_cast<size_t>(i)].keypoints_uv[static_cast<size_t>(m.first)];
        const auto& uvb =
            all_features[static_cast<size_t>(j)].keypoints_uv[static_cast<size_t>(m.second)];
        pts(0, k) = uva(0);
        pts(1, k) = uva(1);
        pts(2, k) = uvb(0);
        pts(3, k) = uvb(1);
      }
      const auto fr = ibmr::geometry::RansacFundamental(
          pts, cfg.pair_ransac_max_iterations, cfg.pair_sampson_threshold,
          cfg.sfm.random_seed + static_cast<std::uint64_t>(1000 * i + j));
      jm["num_inliers"] = fr.inlier_indices.size();
      if (static_cast<int>(fr.inlier_indices.size()) < cfg.min_pair_inliers) {
        jm["status"] = "skip_low_geom_inliers";
        std::ofstream mout((dir_matches / ("pair_" + std::to_string(i) + "_" +
                                           std::to_string(j) + ".json"))
                               .string());
        mout << jm.dump(2);
        continue;
      }

      ibmr::sfm::PairwiseMatches pm;
      pm.view_a = i;
      pm.view_b = j;
      pm.feature_index_a.reserve(fr.inlier_indices.size());
      pm.feature_index_b.reserve(fr.inlier_indices.size());
      pm.uv_a.reserve(fr.inlier_indices.size());
      pm.uv_b.reserve(fr.inlier_indices.size());
      for (int idx : fr.inlier_indices) {
        const auto& m = ij[static_cast<size_t>(idx)];
        pm.feature_index_a.push_back(m.first);
        pm.feature_index_b.push_back(m.second);
        pm.uv_a.push_back(all_features[static_cast<size_t>(i)]
                              .keypoints_uv[static_cast<size_t>(m.first)]);
        pm.uv_b.push_back(all_features[static_cast<size_t>(j)]
                              .keypoints_uv[static_cast<size_t>(m.second)]);
      }
      jm["status"] = "kept_geom_inliers";
      ++geom_kept_pairs;
      std::ofstream mout((dir_matches / ("pair_" + std::to_string(i) + "_" +
                                         std::to_string(j) + ".json"))
                             .string());
      mout << jm.dump(2);
      pairwise.push_back(std::move(pm));
    }
  }

  std::vector<ibmr::sfm::Track> tracks;
  std::string track_diag;
  ibmr::sfm::BuildTracksFromPairwiseMatches(
      pairwise, cfg.min_observations_per_track, &tracks, &track_diag);
  if (tracks.empty()) {
    std::cerr << "Track building produced no tracks. Detail: " << track_diag << std::endl;
    return 9;
  }

  nlohmann::json jt;
  jt["diagnostic"] = track_diag;
  jt["num_tracks"] = tracks.size();
  jt["num_pair_blocks"] = pairwise.size();
  nlohmann::json tracks_json = nlohmann::json::array();
  for (const auto& tr : tracks) {
    nlohmann::json obs = nlohmann::json::array();
    for (const auto& o : tr.observations) {
      obs.push_back(
          {{"view_id", o.view_id},
           {"feature_index", o.feature_index},
           {"uv", {o.uv(0), o.uv(1)}}});
    }
    tracks_json.push_back({{"observations", obs}});
  }
  jt["tracks"] = tracks_json;
  std::ofstream tout((dir_tracks / "tracks_summary.json").string());
  tout << jt.dump(2);

  ibmr::geometry::CameraIntrinsics cam;
  cam.k = k;
  ibmr::sfm::IncrementalSfMResult sfm_result;
  if (!ibmr::sfm::RunIncrementalSfM(tracks, static_cast<int>(image_paths.size()), cam,
                                    cfg.sfm, &sfm_result)) {
    std::cerr << "Incremental SfM failed: " << sfm_result.message << std::endl;
    return 10;
  }
  if (!sfm_result.ok) {
    std::cerr << "Warning: Incremental SfM ended partially: "
              << sfm_result.message << std::endl;
  }

  std::vector<Eigen::Vector3d> sparse_points;
  sparse_points.reserve(sfm_result.world_points.size());
  int solved_tracks = 0;
  for (size_t i = 0; i < sfm_result.world_points.size(); ++i) {
    if (i < sfm_result.track_has_point.size() && sfm_result.track_has_point[i]) {
      sparse_points.push_back(sfm_result.world_points[i]);
      ++solved_tracks;
    }
  }

  std::string err;
  const fs::path points_ply = dir_sparse / "points.ply";
  const fs::path cameras_json = dir_sparse / "cameras.json";
  if (!ibmr::sfm::WriteSparsePointsPly(points_ply.string(), sparse_points, &err)) {
    std::cerr << "Failed to write sparse points: " << err << std::endl;
    return 11;
  }
  if (!ibmr::sfm::WriteCamerasJson(cameras_json.string(), sfm_result.R_world_to_cam,
                                   sfm_result.t_world_to_cam, &err)) {
    std::cerr << "Failed to write cameras JSON: " << err << std::endl;
    return 12;
  }

  nlohmann::json summary;
  summary["dataset"] = dataset_path;
  summary["num_images"] = image_paths.size();
  summary["total_pairs"] = total_pairs;
  summary["geom_kept_pairs"] = geom_kept_pairs;
  summary["pair_blocks_used"] = pairwise.size();
  summary["num_tracks"] = tracks.size();
  summary["triangulated_tracks"] = solved_tracks;
  summary["seed_view_a"] = sfm_result.initial_view_a;
  summary["seed_view_b"] = sfm_result.initial_view_b;
  summary["final_rms_px"] = sfm_result.final_rms_reprojection_px;
  summary["sfm_message"] = sfm_result.message;
  std::ofstream sout((run_root / "run_summary.json").string());
  sout << summary.dump(2);

  std::cout << "HW3 real pipeline done.\n"
            << "  dataset: " << dataset_path << "\n"
            << "  images: " << image_paths.size() << "\n"
            << "  pair blocks kept: " << pairwise.size() << " / " << total_pairs
            << " (geom kept: " << geom_kept_pairs << ")\n"
            << "  tracks: " << tracks.size() << "\n"
            << "  solved tracks: " << solved_tracks << "\n"
            << "  final RMS: " << sfm_result.final_rms_reprojection_px << " px\n"
            << "  output root: " << run_root.string() << "\n";
  return 0;
}
