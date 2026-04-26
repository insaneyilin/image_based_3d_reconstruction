# Week 1–2: Repository Skeleton, `math` / `io`, and HW1

This milestone matches **§5.2 “周 1–2”** in
[`system_design_and_homework_roadmap.md`](../system_design_and_homework_roadmap.md).

## What was implemented

| Area | Location | Notes |
|------|----------|------|
| CMake project | `codes/CMakeLists.txt` | C++17, optional tests, optional OpenCV |
| `math` (header-only) | `codes/modules/math/include/ibmr/math/` | Skew matrix, 2D Hartley normalization |
| `io` | `codes/modules/io/` | `stb_image` load; 2D–2D correspondences file parser |
| HW1 geometry | `codes/modules/geometry/` | Normalized 8-point F, rank-2 enforcement, Sampson distance, RANSAC-F, pose from F (known K) + cheirality sampling |
| Demo CLI | `codes/apps/demo_hw1.cpp` | `fundamental` and optional `match` (ORB) |
| Unit tests | `codes/tests/` | Skew + normalization + synthetic F / pose smoke |
| RANSAC defaults | `codes/configs/hw1_ransac.json` | Iterations, Sampson threshold, RNG seed |

## Correspondence file format

Supported layouts:

1. **Plain**: each non-comment line is `x1 y1 x2 y2` (whitespace separated).
2. **With count header** (compatible with `ImageBasedModellingEdu/examples/task1/correspondences.txt`): first line is an integer `N` (number of matches), followed by `N` lines of `x1 y1 x2 y2`.

Lines starting with `#` are ignored.

## Configuration

`codes/configs/hw1_ransac.json` fields:

- `ransac_max_iterations` — RANSAC outer loop count.
- `ransac_sampson_threshold` — inlier threshold on Sampson distance (pixel-scale data may need tuning).
- `random_seed` — RNG seed for reproducible RANSAC sampling.

## Build and test

Initialize git submodules first (see [`codes/third_party/README.md`](../../codes/third_party/README.md)):

```bash
git submodule update --init --recursive
```

From the **`codes/`** directory:

```bash
cd codes
cmake -S . -B build -DCMAKE_BUILD_TYPE=RelWithDebInfo
cmake --build build -j
ctest --test-dir build --output-on-failure
```

`IBMR_WITH_OPENCV` defaults to **ON** in `codes/CMakeLists.txt`. Add `-DIBMR_WITH_OPENCV=OFF` if you want CMake to skip OpenCV entirely (for example, minimal CI or machines without OpenCV).

Equivalent from the repository root (after `git submodule update --init --recursive`):

```bash
cmake -S codes -B codes/build -DCMAKE_BUILD_TYPE=RelWithDebInfo
cmake --build codes/build -j
ctest --test-dir codes/build --output-on-failure
```

## Run `demo_hw1 fundamental`

From **`codes/`** (after building):

```bash
./build/demo_hw1 fundamental --config configs/hw1_ransac.json \
  ../ImageBasedModellingEdu/examples/task1/correspondences.txt
```

Omit `--config` to use the default file under `codes/configs/` (path is baked in at configure time via `ibmr_paths.h`).

The program prints:

- Sampson-threshold inlier count and ratio
- Estimated **F** (pixel coordinates, matching the file convention)
- Recovered **R** and **t** using a **default intrinsics matrix** baked into the demo (not calibrated from data — replace with real K for your datasets).

## Run `demo_hw1 match` (optional)

Requires OpenCV to be installed and discovered by CMake. `IBMR_WITH_OPENCV` is **ON** by default; the `match` subcommand is available when OpenCV is found (otherwise only `fundamental` is built with OpenCV features disabled).

```bash
cd codes
./build/demo_hw1 match --ratio 0.8 img1.png img2.png
# optional: ./build/demo_hw1 match --ratio 0.8 --out vis.png img1.png img2.png
```

Uses ORB features + brute-force Hamming + Lowe ratio test; prints counts and writes a side-by-side match visualization PNG (default filename `match_<stem1>_vs_<stem2>.png` in the current working directory; at most 500 matches drawn for readability).

## Known limitations / TODO

- **Distortion**: `UndistortNormalized` is a stub; add a radial model when HW1 data uses distorted images.
- **Intrinsic matrix** in `demo_hw1 fundamental` is a placeholder; wire calibration or read from config for real scenes.
- **Pose disambiguation** uses a finite sample of correspondences for cheirality scoring; increase coverage if needed.

## Acceptance checklist (from roadmap)

- [x] `ctest` passes on synthetic geometry.
- [x] `demo_hw1 fundamental` runs on bundled-format correspondence files.
- [ ] Tune Sampson threshold / iterations per dataset and record metrics in your lab notes.
