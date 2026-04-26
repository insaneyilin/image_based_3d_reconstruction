# Image-Based 3D Reconstruction (IBMR)

Course materials and documentation live at the repository root (`docs/`,
`lectures/`, `overview.md`). **All buildable C++ code, CMake, configs, and
dataset notes** live under [`codes/`](codes/).

**Current implementation status:** [`docs/PROGRESS.md`](docs/PROGRESS.md) (read this when continuing work on the codebase).

## Third-party code (git submodules)

Vendored dependencies live under `codes/third_party/` and are **not** downloaded
by CMake. After cloning this repo, initialize them once (see
[`codes/third_party/README.md`](codes/third_party/README.md)):

```bash
git submodule update --init --recursive
```

## Configure and build (from `codes/`)

```bash
cd codes
cmake -S . -B build -DCMAKE_BUILD_TYPE=RelWithDebInfo -DIBMR_WITH_OPENCV=OFF
cmake --build build -j
ctest --test-dir build --output-on-failure
```

OpenCV (optional, for `demo_hw1 match`):

```bash
cd codes
cmake -S . -B build -DIBMR_WITH_OPENCV=ON
cmake --build build -j
```

OpenCV is also required by `run_hw3_real` (real ORB all-pairs matching).

## HW1 demo

From the **`codes/`** directory (or any cwd — default config uses the absolute
`codes/` path from CMake):

```bash
./build/demo_hw1 fundamental --config configs/hw1_ransac.json \
  ../ImageBasedModellingEdu/examples/task1/correspondences.txt
```

See [`docs/system_design_and_homework_roadmap.md`](docs/system_design_and_homework_roadmap.md) and
[`docs/hw1/week1_2_setup_and_hw1.md`](docs/hw1/week1_2_setup_and_hw1.md).

## HW3 real-data pipeline

Use Strecha benchmark metadata from submodule path:

- `codes/third_party/SfM_quality_evaluation/Benchmarking_Camera_Calibration_2008/`

Run (OpenCV build):

```bash
cd codes
cmake -S . -B build_opencv -DIBMR_WITH_OPENCV=ON
cmake --build build_opencv -j
./build_opencv/run_hw3_real \
  --dataset third_party/SfM_quality_evaluation/Benchmarking_Camera_Calibration_2008/fountain-P11 \
  --config configs/hw3_real_orb.json \
  --run-name fountain_p11
```

Stage outputs are written to:

- `codes/build/out/<run-name>/features`
- `codes/build/out/<run-name>/matches`
- `codes/build/out/<run-name>/tracks`
- `codes/build/out/<run-name>/sparse`

See [`docs/hw3/week5_7_hw3_real_data.md`](docs/hw3/week5_7_hw3_real_data.md).

## Formatting

Google C++ style via `.clang-format` at repo root; pre-commit checks C/C++
sources under the whole tree.

```bash
pre-commit install
pre-commit run --all-files
```
