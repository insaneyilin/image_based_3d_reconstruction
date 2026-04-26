# Third-party libraries (git submodules)

CMake **does not** download these dependencies. Add them once as submodules
from the **repository root**, then commit `.gitmodules` and the submodule
commit pointers.

## One-time setup (run from repository root)

```bash
git submodule add https://gitlab.com/libeigen/eigen.git codes/third_party/eigen
git -C codes/third_party/eigen checkout 3.4.0

git submodule add https://github.com/nothings/stb.git codes/third_party/stb

git submodule add https://github.com/nlohmann/json.git codes/third_party/json
git -C codes/third_party/json checkout v3.11.3

git submodule add https://github.com/google/googletest.git codes/third_party/googletest
git -C codes/third_party/googletest checkout v1.14.0

git add .gitmodules codes/third_party
git commit -m "Add third_party submodules (Eigen, stb, nlohmann_json, googletest)"
```

## Clone an existing checkout

```bash
git submodule update --init --recursive
```

## Layout

| Directory | Project | Used for |
|-----------|---------|----------|
| `eigen/` | Eigen 3.4.x | Linear algebra (`Eigen3::Eigen`) |
| `stb/` | stb | `stb_image` in `ibmr_io` (`ibmr_stb`) |
| `json/` | nlohmann/json | `demo_hw1` config parsing (`nlohmann_json::nlohmann_json`) |
| `googletest/` | GoogleTest | Unit tests when `IBMR_BUILD_TESTS=ON` |
| `SfM_quality_evaluation/` | openMVG/SfM_quality_evaluation | Strecha 2008 benchmark metadata and camera GT files for HW3 real-data validation |

If you have another GoogleTest installed under `/usr/local/include` (e.g.
Homebrew), Apple Clang may pick those headers **before** the submodule’s
`-isystem` paths while still linking this build’s `libgtest.a`, causing link
errors. The project’s `codes/tests/CMakeLists.txt` links the built static
archives and uses a normal `-I` to the submodule include tree to avoid that
mismatch.

### Notes on `SfM_quality_evaluation`

- The repository under `codes/third_party/SfM_quality_evaluation/` contains
  benchmark metadata and camera ground-truth files (e.g., `*.jpg.camera`) used
  for trajectory / pose-quality evaluation.
- For HW3 real-image matching experiments, use the data layout documented in
  `docs/hw3/week5_7_hw3_real_data.md`.

## Optional: pin stb to a commit

`stb` rarely tags releases; after adding the submodule, pick a commit SHA and
record it:

```bash
git -C codes/third_party/stb checkout <sha>
cd codes/third_party/stb && git rev-parse HEAD
```

Commit the updated submodule pointer.
