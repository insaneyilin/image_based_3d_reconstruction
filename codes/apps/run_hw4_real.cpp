#include <algorithm>
#include <cctype>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <nlohmann/json.hpp>

#include "ibmr_paths.h"
#include "ibmr/io/image.hpp"
#include "ibmr/mvs/depth_estimation.hpp"
#include "ibmr/mvs/fusion.hpp"

namespace {

namespace fs = std::filesystem;

struct Hw4Config {
  ibmr::mvs::DepthEstimationOptions depth;
  ibmr::mvs::FusionOptions fusion;
};

Eigen::Vector3d CameraCenter(const ibmr::mvs::MvsView& view) {
  return -view.r_world_to_cam.transpose() * view.t_world_to_cam;
}

void PrintUsage() {
  std::cout << "Usage: run_hw4_real --dataset <sequence_dir> --sparse <sparse_dir> "
               "[--config path] [--run-name name] [--out-root path]\n";
}

bool EnsureDir(const fs::path& p) {
  std::error_code ec;
  if (fs::exists(p, ec)) {
    return fs::is_directory(p, ec);
  }
  return fs::create_directories(p, ec);
}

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
    if (entry.is_regular_file() && IsImageExt(entry.path())) {
      paths.push_back(entry.path());
    }
  }
  std::sort(paths.begin(), paths.end());
  return paths;
}

bool LoadConfig(const std::string& path, Hw4Config* cfg) {
  if (cfg == nullptr) {
    return false;
  }
  std::ifstream in(path);
  if (!in) {
    return false;
  }
  nlohmann::json j;
  in >> j;
  cfg->depth.max_neighbors = j.value("max_neighbors", cfg->depth.max_neighbors);
  if (cfg->depth.max_neighbors < 1) {
    cfg->depth.max_neighbors = 1;
  }
  cfg->depth.patch_radius = j.value("patch_radius", cfg->depth.patch_radius);
  cfg->depth.pixel_step = j.value("pixel_step", cfg->depth.pixel_step);
  cfg->depth.depth_samples = j.value("depth_samples", cfg->depth.depth_samples);
  cfg->depth.min_depth = j.value("min_depth", cfg->depth.min_depth);
  cfg->depth.max_depth = j.value("max_depth", cfg->depth.max_depth);
  cfg->depth.auto_min_depth_floor =
      j.value("auto_min_depth_floor", cfg->depth.auto_min_depth_floor);
  cfg->depth.auto_max_depth_ceiling =
      j.value("auto_max_depth_ceiling", cfg->depth.auto_max_depth_ceiling);
  cfg->depth.auto_min_disparity_px =
      j.value("auto_min_disparity_px", cfg->depth.auto_min_disparity_px);
  cfg->depth.auto_max_disparity_px =
      j.value("auto_max_disparity_px", cfg->depth.auto_max_disparity_px);
  cfg->depth.min_ncc_score = j.value("min_ncc_score", cfg->depth.min_ncc_score);
  cfg->depth.min_consistent_sources =
      j.value("min_consistent_sources", cfg->depth.min_consistent_sources);
  cfg->depth.pm_iterations = j.value("pm_iterations", cfg->depth.pm_iterations);
  cfg->depth.pm_num_random_init_samples =
      j.value("pm_num_random_init_samples", cfg->depth.pm_num_random_init_samples);
  cfg->depth.pm_perturbation_decay =
      j.value("pm_perturbation_decay", cfg->depth.pm_perturbation_decay);
  cfg->depth.pm_initial_perturbation_ratio =
      j.value("pm_initial_perturbation_ratio", cfg->depth.pm_initial_perturbation_ratio);
  cfg->depth.pm_random_seed =
      j.value("pm_random_seed", static_cast<int64_t>(cfg->depth.pm_random_seed));

  cfg->fusion.min_confidence =
      j.value("fusion_min_confidence", cfg->fusion.min_confidence);
  cfg->fusion.pixel_step = j.value("fusion_pixel_step", cfg->fusion.pixel_step);
  cfg->fusion.max_reprojection_error_px = j.value(
      "fusion_max_reprojection_error_px", cfg->fusion.max_reprojection_error_px);
  cfg->fusion.max_depth_error_abs =
      j.value("fusion_max_depth_error_abs", cfg->fusion.max_depth_error_abs);
  cfg->fusion.max_depth_error_ratio =
      j.value("fusion_max_depth_error_ratio", cfg->fusion.max_depth_error_ratio);
  cfg->fusion.min_consistent_views =
      j.value("fusion_min_consistent_views", cfg->fusion.min_consistent_views);
  return true;
}

bool LoadViews(const fs::path& cameras_json_path, const std::vector<fs::path>& images,
               const Eigen::Matrix3d& k, std::vector<ibmr::mvs::MvsView>* views,
               std::string* error_message) {
  if (views == nullptr) {
    if (error_message != nullptr) {
      *error_message = "Output views pointer is null.";
    }
    return false;
  }
  std::ifstream in(cameras_json_path.string());
  if (!in) {
    if (error_message != nullptr) {
      *error_message = "Cannot open cameras.json.";
    }
    return false;
  }
  nlohmann::json arr;
  in >> arr;
  if (!arr.is_array()) {
    if (error_message != nullptr) {
      *error_message = "cameras.json is not an array.";
    }
    return false;
  }
  views->clear();
  for (const auto& row : arr) {
    const int vid = row.value("view_id", -1);
    if (vid < 0 || vid >= static_cast<int>(images.size())) {
      continue;
    }
    if (!row.contains("R_row_major") || !row.contains("t")) {
      continue;
    }
    const auto rj = row["R_row_major"];
    const auto tj = row["t"];
    if (!rj.is_array() || rj.size() != 9 || !tj.is_array() || tj.size() != 3) {
      continue;
    }
    ibmr::io::Image image;
    if (!ibmr::io::LoadImage(images[static_cast<size_t>(vid)].string(), &image)) {
      continue;
    }
    ibmr::mvs::MvsView v;
    v.view_id = vid;
    v.image_path = images[static_cast<size_t>(vid)].string();
    v.k = k;
    for (int i = 0; i < 9; ++i) {
      v.r_world_to_cam(i / 3, i % 3) = rj[static_cast<size_t>(i)].get<double>();
    }
    v.t_world_to_cam =
        Eigen::Vector3d(tj[0].get<double>(), tj[1].get<double>(), tj[2].get<double>());
    v.width = image.width;
    v.height = image.height;
    views->push_back(v);
  }
  std::sort(views->begin(), views->end(),
            [](const ibmr::mvs::MvsView& a, const ibmr::mvs::MvsView& b) {
              return a.view_id < b.view_id;
            });
  if (views->size() < 2) {
    if (error_message != nullptr) {
      *error_message = "Need at least 2 registered cameras for MVS.";
    }
    return false;
  }
  return true;
}

int CountValidDepthPixels(const ibmr::mvs::DepthMap& map) {
  int count = 0;
  for (float d : map.depth) {
    if (d > 0.0F) {
      ++count;
    }
  }
  return count;
}

}  // namespace

int main(int argc, char** argv) {
  std::string dataset_path;
  std::string sparse_path;
  std::string run_name = "hw4_real";
  std::string out_root = std::string(IBMR_CODES_DIR) + "/build/out";
  std::string config_path = std::string(IBMR_CODES_DIR) + "/configs/hw4_mvs.json";

  for (int i = 1; i < argc; ++i) {
    const std::string token = argv[i];
    if (token == "-h" || token == "--help") {
      PrintUsage();
      return 0;
    }
    if (token == "--dataset" && i + 1 < argc) {
      dataset_path = argv[++i];
    } else if (token == "--sparse" && i + 1 < argc) {
      sparse_path = argv[++i];
    } else if (token == "--run-name" && i + 1 < argc) {
      run_name = argv[++i];
    } else if (token == "--out-root" && i + 1 < argc) {
      out_root = argv[++i];
    } else if (token == "--config" && i + 1 < argc) {
      config_path = argv[++i];
    } else {
      std::cerr << "Unknown argument: " << token << "\n";
      PrintUsage();
      return 2;
    }
  }
  if (dataset_path.empty() || sparse_path.empty()) {
    std::cerr << "--dataset and --sparse are required.\n";
    PrintUsage();
    return 2;
  }

  Hw4Config cfg;
  if (!LoadConfig(config_path, &cfg)) {
    std::cerr << "Failed to load config: " << config_path << "\n";
    return 3;
  }

  const fs::path dataset(dataset_path);
  const fs::path images_dir = dataset / "images";
  Eigen::Matrix3d k;
  if (!LoadK(images_dir / "K.txt", &k)) {
    std::cerr << "Failed to load K from: " << (images_dir / "K.txt").string()
              << "\n";
    return 4;
  }
  const std::vector<fs::path> images = CollectImages(images_dir);
  if (images.empty()) {
    std::cerr << "No images found under: " << images_dir.string() << "\n";
    return 5;
  }

  std::vector<ibmr::mvs::MvsView> views;
  std::string err;
  if (!LoadViews(fs::path(sparse_path) / "cameras.json", images, k, &views, &err)) {
    std::cerr << "Failed to load MVS views: " << err << "\n";
    return 6;
  }

  const fs::path run_root = fs::path(out_root) / run_name;
  const fs::path dense_dir = run_root / "dense";
  if (!EnsureDir(dense_dir)) {
    std::cerr << "Failed to create output dir: " << dense_dir.string() << "\n";
    return 7;
  }

  std::vector<ibmr::mvs::DepthMap> depth_maps;
  depth_maps.resize(views.size());
  nlohmann::json per_view_depth_ranges = nlohmann::json::array();
  std::cout << "[HW4] Start depth estimation on " << views.size() << " views.\n";
  for (size_t i = 0; i < views.size(); ++i) {
    const auto view_start = std::chrono::steady_clock::now();
    struct CandidateView {
      double baseline = 0.0;
      ibmr::mvs::MvsView view;
    };
    std::vector<CandidateView> candidates;
    candidates.reserve(views.size());
    const Eigen::Vector3d c_ref = CameraCenter(views[i]);
    std::vector<ibmr::mvs::MvsView> sources;
    sources.reserve(static_cast<size_t>(cfg.depth.max_neighbors));
    for (size_t j = 0; j < views.size(); ++j) {
      if (j == i) {
        continue;
      }
      const double baseline = (CameraCenter(views[j]) - c_ref).norm();
      candidates.push_back(CandidateView{baseline, views[j]});
    }
    std::sort(candidates.begin(), candidates.end(),
              [](const CandidateView& a, const CandidateView& b) {
                return a.baseline > b.baseline;
              });
    for (const auto& c : candidates) {
      if (static_cast<int>(sources.size()) >= cfg.depth.max_neighbors) {
        break;
      }
      sources.push_back(c.view);
    }
    double used_min_depth = cfg.depth.min_depth;
    double used_max_depth = cfg.depth.max_depth;
    bool used_auto_range = false;
    std::string range_err;
    if (!(used_min_depth > 0.0 && used_max_depth > used_min_depth)) {
      if (!ibmr::mvs::EstimateDepthRangeFromViews(
              views[i], sources, cfg.depth, &used_min_depth, &used_max_depth,
              &range_err)) {
        std::cerr << "Depth range estimation failed for view " << views[i].view_id
                  << ": " << range_err << "\n";
        return 8;
      }
      used_auto_range = true;
    }

    per_view_depth_ranges.push_back(
        {{"view_id", views[i].view_id},
         {"used_auto_range", used_auto_range},
         {"used_min_depth", used_min_depth},
         {"used_max_depth", used_max_depth},
         {"num_source_views", static_cast<int>(sources.size())}});
    std::cout << "[HW4] View " << views[i].view_id << " (" << (i + 1) << "/"
              << views.size() << "): source_views=" << sources.size()
              << ", depth_range=[" << used_min_depth << ", " << used_max_depth
              << "], mode=" << (used_auto_range ? "auto" : "manual") << "\n";

    std::string depth_err;
    if (!ibmr::mvs::EstimateDepthMap(views[i], sources, cfg.depth, &depth_maps[i],
                                     &depth_err)) {
      std::cerr << "Depth estimation failed for view " << views[i].view_id << ": "
                << depth_err << "\n";
      return 8;
    }
    const std::string depth_path =
        (dense_dir / ("depth_view_" + std::to_string(views[i].view_id) + ".txt"))
            .string();
    if (!ibmr::mvs::WriteDepthMapText(depth_path, depth_maps[i], &depth_err)) {
      std::cerr << "Failed to write depth map for view " << views[i].view_id << ": "
                << depth_err << "\n";
      return 9;
    }
    const int valid_depth = CountValidDepthPixels(depth_maps[i]);
    const auto view_end = std::chrono::steady_clock::now();
    const auto ms =
        std::chrono::duration_cast<std::chrono::milliseconds>(view_end - view_start)
            .count();
    std::cout << "[HW4] View " << views[i].view_id
              << " done: valid_depth_pixels=" << valid_depth
              << ", elapsed_ms=" << ms << "\n";
  }

  std::vector<ibmr::mvs::ColoredPoint> fused;
  const auto fuse_start = std::chrono::steady_clock::now();
  std::cout << "[HW4] Start depth fusion...\n";
  if (!ibmr::mvs::FuseDepthMaps(views, depth_maps, cfg.fusion, &fused, &err)) {
    std::cerr << "Depth fusion failed: " << err << "\n";
    return 10;
  }
  const auto fuse_end = std::chrono::steady_clock::now();
  const auto fuse_ms =
      std::chrono::duration_cast<std::chrono::milliseconds>(fuse_end - fuse_start)
          .count();
  std::cout << "[HW4] Depth fusion done: fused_points=" << fused.size()
            << ", elapsed_ms=" << fuse_ms << "\n";
  if (!ibmr::mvs::WriteColoredPointsPly((dense_dir / "dense_points.ply").string(), fused,
                                        &err)) {
    std::cerr << "Failed to write dense point cloud: " << err << "\n";
    return 11;
  }

  nlohmann::json summary;
  summary["dataset"] = dataset_path;
  summary["sparse_dir"] = sparse_path;
  summary["registered_views"] = views.size();
  summary["fused_points"] = fused.size();
  summary["config"] = config_path;
  summary["per_view_depth_ranges"] = per_view_depth_ranges;
  std::ofstream out((run_root / "hw4_summary.json").string());
  out << summary.dump(2);

  std::cout << "HW4 MVS pipeline done.\n"
            << "  registered views: " << views.size() << "\n"
            << "  fused points: " << fused.size() << "\n"
            << "  output root: " << run_root.string() << "\n";
  return 0;
}
