# IBMR: Image-Based 3D Reconstruction System

## 1. Project Overview

A from-scratch C++ implementation of image-based 3D reconstruction, covering the full pipeline from feature extraction to dense point cloud generation. The system is structured as a series of homework assignments (HW1-HW8), each building on the previous.

**Tech stack:** C++17, CMake 3.16+, Eigen 3.4, stb_image, nlohmann/json, GoogleTest. Optional OpenCV for ORB features.

---

## 2. Architecture

### 2.1 Module Structure

```
codes/
  modules/
    math/          # Header-only: types, normalization, skew-symmetric
    io/            # Image I/O (stb), correspondences, ORB feature matching
    geometry/      # F estimation, RANSAC, pose recovery, triangulation, PnP
    sfm/           # Track building, incremental SfM, bundle adjustment, export
    mvs/           # PatchMatch depth estimation, geometric consistency fusion
  apps/            # Thin CLI entry points per homework
  tests/           # GoogleTest suite (ibmr_tests)
  configs/         # JSON configs per pipeline stage
  third_party/     # Git submodules (Eigen, stb, json, googletest, benchmark data)
```

### 2.2 Data Flow

```
Images + K.txt
    |
    v
Feature Extraction (ORB)  -->  Pairwise Matching + Ratio Test + Mutual Check
    |
    v
RANSAC Fundamental Matrix  -->  Geometric Verification
    |
    v
Track Building (Union-Find with conflict detection)
    |
    v
Incremental SfM:
    Init pair (F -> pose) -> Triangulate
    Loop: PnP register -> Triangulate -> Bundle Adjustment
    |
    v
Sparse Point Cloud (PLY) + Camera Poses (JSON)
    |
    v
PatchMatch MVS Depth Estimation (per-view)
    |
    v
Geometric Consistency Fusion --> Dense Point Cloud (PLY)
```

### 2.3 Key Data Structures

| Type | Location | Purpose |
|------|----------|---------|
| `CameraIntrinsics` | `geometry/camera.hpp` | Intrinsic matrix K |
| `Track` / `Observation` | `sfm/track.hpp` | Multi-view 2D observations of a 3D point |
| `PairwiseMatches` | `sfm/build_tracks.hpp` | Feature index pairs between two views |
| `IncrementalSfMResult` | `sfm/incremental_sfm.hpp` | Cameras, 3D points, RMS, diagnostics |
| `DepthMap` | `mvs/depth_estimation.hpp` | Per-pixel depth + confidence (ray distance) |
| `MvsView` | `mvs/depth_estimation.hpp` | View metadata (K, R, t, image path, size) |
| `ColoredPoint` | `mvs/fusion.hpp` | 3D point + RGB color |

### 2.4 Design Principles

- **Thin apps, thick modules.** Apps only parse args and orchestrate; algorithms live in testable libraries.
- **Explicit intermediate results.** Each stage writes JSON/PLY to disk; stages can be re-run independently.
- **Ray-distance depth convention.** Depth is Euclidean distance from camera center along the ray, not the Z-component of camera-space coordinates. This applies consistently in depth estimation, fusion, and `PixelToWorld`.

---

## 3. Algorithms Implemented

### 3.1 Feature Matching (io module)

- OpenCV ORB detection + BFMatcher (NORM_HAMMING)
- Lowe ratio test with configurable threshold
- Optional bidirectional mutual consistency check

### 3.2 Fundamental Matrix (geometry module)

- Hartley-normalized 8-point algorithm with SVD rank-2 enforcement
- Sampson distance for inlier scoring
- RANSAC with adaptive early termination: `k = ceil(log(1-p) / log(1-w^n))`

### 3.3 Pose Recovery (geometry module)

- Four-solution decomposition from essential matrix
- Cheirality test via triangulation to select the correct solution

### 3.4 Triangulation (geometry module)

- Homogeneous DLT (4x4 SVD)
- Positive-depth-both-cameras check
- Multi-pair triangulation: tries all registered view pairs sorted by baseline, picks best passing reprojection error check

### 3.5 PnP (geometry module)

- DLT PnP (6-point minimum)
- RANSAC with adaptive early termination
- Gauss-Newton refinement on SO(3) + translation

### 3.6 Bundle Adjustment (sfm module)

- Points-only BA: block Gauss-Newton, one normal equation per point
- Joint BA (cameras + points): Schur complement to eliminate points, left-perturbation SO(3) Jacobian, Levenberg-Marquardt damping
- Rotation update: `R' = exp(dw) * R`, translation update: `t' = t + dt`

### 3.7 Incremental SfM (sfm module)

- Initialization: select pair by match count + disparity, recover pose from F
- Registration: PnP with most visible 3D points, Gauss-Newton refinement
- Triangulation: try all registered view pairs per track, select by largest baseline, filter by max reprojection error
- BA after every new camera (configurable frequency)
- Post-BA re-triangulation of unsolved tracks + outlier point filtering

### 3.8 PatchMatch MVS (mvs module)

- **Inverse depth parameterization**: uniform sampling in 1/depth for better close-range resolution
- **Random initialization**: multiple random candidates per pixel in inverse-depth range
- **Spatial propagation**: alternating forward/backward scan, propagate from 4 grid neighbors
- **Random perturbation**: exponentially decaying search radius per iteration
- **Cost function**: multi-source averaged NCC with precomputed reference patch statistics
- **Median consistency filter**: reject pixels whose depth deviates > 25% from neighbor median
- Fronto-parallel assumption (no normal estimation)

### 3.9 Depth Fusion (mvs module)

- Forward projection: ref pixel -> 3D -> source view
- Depth consistency: ray-distance comparison with absolute + relative tolerance
- **Bidirectional reprojection**: source pixel -> 3D -> ref view, check pixel error
- **IQR outlier clipping**: depth > p75 + 3*IQR rejected before consistency check
- Configurable minimum consistent views

---

## 4. Homework Roadmap

### HW1: Geometry Fundamentals & Feature Matching

**Goal:** Normalized 8-point F estimation, RANSAC, pose recovery, feature detection + matching.

**Entry point:** `apps/demo_hw1` | **Config:** `configs/hw1_ransac.json`

**Status:** Complete. Tests: `test_math.cpp`, `test_geometry_fundamental.cpp`

---

### HW2: Triangulation, PnP & Bundle Adjustment

**Goal:** DLT triangulation, PnP + RANSAC, Gauss-Newton refinement, multi-view BA.

**Entry point:** `apps/demo_hw2` | **Config:** `configs/hw2_pnp_ransac.json`

**Status:** Complete. Tests: `test_geometry_hw2.cpp`

---

### HW3: Incremental SfM

**Goal:** Full incremental SfM pipeline on real image sequences. Track building, initialization pair selection, incremental registration, BA.

**Entry points:** `apps/demo_hw3`, `apps/run_hw3_real` | **Config:** `configs/hw3_real_orb.json`

**Benchmark:** Herz-Jesus-P8 (Strecha 2008) -- 8 views, 3072x2048

**Status:** Complete. 8/8 cameras registered, 743 sparse points, RMS 0.40 px. Tests: `test_sfm_incremental.cpp`

---

### HW4: Dense MVS & Depth Fusion

**Goal:** PatchMatch depth estimation, geometric consistency filtering, dense colored point cloud.

**Entry point:** `apps/run_hw4_real` | **Config:** `configs/hw4_mvs.json`

**Benchmark:** Herz-Jesus-P8 -- ~25K fused points, ~9s per view

**Status:** Complete. Tests: `test_mvs_hw4.cpp`

**Key config parameters:**
| Parameter | Value | Notes |
|-----------|-------|-------|
| `pixel_step` | 4 | Processing grid stride |
| `patch_radius` | 2 | 5x5 NCC patch |
| `pm_iterations` | 2 | PatchMatch propagation passes |
| `min_ncc_score` | 0.4 | Minimum NCC to accept depth |
| `auto_max_depth_ceiling` | 20.0 | Maximum auto-estimated depth |
| `fusion_min_consistent_views` | 2 | Require 2-view geometric consistency |

---

### HW5: Pipeline Integration (TODO)

**Goal:** Unified CLI with `--from-stage` / `--to-stage`, layered config, deterministic re-runs, minimal CI smoke test.

---

### HW6: Surface Reconstruction (TODO)

**Goal:** Point cloud -> triangle mesh (Delaunay / Poisson / Marching Cubes). Normal estimation, topology cleanup, export OBJ/PLY.

---

### HW7: Texture Mapping (TODO)

**Goal:** Per-face view selection, UV atlas, seam leveling. Export OBJ+MTL or glTF.

---

### HW8: Visualization (TODO)

**Goal:** Standalone viewer for reconstructed mesh + texture. Decoupled from main build.

---

## 5. Building & Running

```bash
# Configure and build
cmake -S codes -B codes/build -DCMAKE_BUILD_TYPE=RelWithDebInfo
cmake --build codes/build -j8

# Run tests
codes/build/tests/ibmr_tests

# Run SfM on Herz-Jesus-P8
codes/build/run_hw3_real \
  --dataset codes/third_party/SfM_quality_evaluation/Benchmarking_Camera_Calibration_2008/Herz-Jesus-P8

# Run MVS (requires SfM sparse output)
codes/build/run_hw4_real \
  --dataset codes/third_party/SfM_quality_evaluation/Benchmarking_Camera_Calibration_2008/Herz-Jesus-P8 \
  --sparse codes/build/out/hw3_real/sparse

# Output
codes/build/out/hw3_real/sparse/points.ply      # Sparse point cloud
codes/build/out/hw3_real/sparse/cameras.json     # Camera poses
codes/build/out/hw4_real/dense/dense_points.ply  # Dense colored point cloud
```

---

## 6. Test Suite

19 tests across 5 files:

| File | Tests | Covers |
|------|-------|--------|
| `test_math.cpp` | Normalize, skew-symmetric | Hartley normalization, basic math |
| `test_geometry_fundamental.cpp` | 8-point, RANSAC F, pose recovery | Epipolar geometry |
| `test_geometry_hw2.cpp` | Triangulation, PnP, BA | Two-view + multi-view geometry |
| `test_sfm_incremental.cpp` | 4-view convergence, low-parallax rejection | Incremental SfM |
| `test_mvs_hw4.cpp` | Depth range, fusion consistency | MVS pipeline |

---

## 7. Dependencies

| Library | Version | Purpose |
|---------|---------|---------|
| Eigen | 3.4.0 | Linear algebra, SVD, matrix ops |
| stb_image | HEAD | Image read/write (PNG, JPEG, BMP, PGM) |
| nlohmann/json | 3.11.3 | Config parsing, result serialization |
| GoogleTest | 1.14.0 | Unit testing |
| OpenCV | Optional | ORB feature extraction + BF matching |

All managed as git submodules under `codes/third_party/`.
