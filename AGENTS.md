# AGENTS Guide: Image-Based 3D Reconstruction

## Project Mission
- Build a new end-to-end image-based 3D reconstruction system from scratch.
- Use `ImageBasedModellingEdu` only as a reference for workflow and evaluation ideas.
- Do not copy or directly port implementation code from the reference project.

## Background Snapshot
- Course scope: feature extraction/matching -> epipolar geometry -> incremental SfM -> MVS -> surface reconstruction -> texturing.
- Homework path: HW1/2/3/4/6/7/8 aligned with reference tasks, plus HW5 as an engineering integration milestone.
- Main design doc: `docs/system_design_and_homework_roadmap.md`.

## Primary Goals
- Build a modular C++ + CMake codebase with clear stage boundaries.
- Keep **all C++ libraries, applications, CMake, configs, dataset notes, and
  C++ tests** under [`codes/`](codes/). Configure with `cmake -S codes -B
  codes/build` (or `cd codes && cmake -S . -B build`).
- Keep outputs reproducible and debuggable through stage-wise artifacts and configs.
- Prioritize correctness and robustness before performance optimization.

## Non-Negotiable Constraints
- All code comments, logs, and print messages must be in English.
- Keep modules decoupled; avoid cross-layer implementation leakage.
- Add tests for geometry and pipeline critical paths whenever changes are substantial.

## Recommended Work Pattern
1. **Read [`docs/PROGRESS.md`](docs/PROGRESS.md)** to see what is already implemented, known limitations, and the current test matrix—**do this at the start of every development session** before changing code.
2. Confirm which homework/stage the task belongs to.
3. Read related sections in `docs/system_design_and_homework_roadmap.md`.
4. Implement minimal viable version first, then add robustness checks.
5. Record key metrics (inlier ratio, reprojection error, runtime).
6. **Update `docs/PROGRESS.md`** when milestones, modules, tests, or known limitations change; keep it the single in-repo status source.
7. Update other docs if interfaces, assumptions, or acceptance criteria changed.

## Stage Ownership Map
- HW1: camera model, F estimation, RANSAC, feature matching.
- HW2: triangulation, PnP, local optimization, BA basics.
- HW3: incremental SfM pipeline and sparse outputs.
- HW4: depth estimation and dense point cloud generation.
- HW5: config system, pipeline CLI, regression/perf baseline.
- HW6: mesh reconstruction and mesh cleaning.
- HW7: texture view selection, seam handling, textured export.
- HW8: visualization and final demo integration.

## Engineering lessons & debugging playbook

These items come from real integration work on this repo; use them to avoid
repeat pitfalls and to debug faster.

### Third-party code (git submodules)

- Vendored deps live under `codes/third_party/` and are wired only via CMake
  `add_subdirectory` / `IMPORTED` targets — **no `FetchContent`** for
  third-party sources.
- After clone, **`git submodule update --init --recursive`** before the first
  `cmake` in `codes/`. Commands and pinned versions are documented in
  `codes/third_party/README.md`.
- If CMake reports a missing submodule path, treat it as an **environment /
  checkout** issue first, not an algorithm bug.

### CMake project layout

- The **only** CMake project root for buildable code is `codes/` (see
  `codes/CMakeLists.txt`). Prefer `cmake -S codes -B codes/build` or
  `cd codes && cmake -S . -B build`.
- Default runtime paths for demos should not assume the process CWD: use
  **`configure_file`** (e.g. `ibmr_paths.h` with `IBMR_CODES_DIR`) so configs
  under `codes/configs/` resolve reliably.

### Apple Clang + GoogleTest header vs library mismatch

**Symptom:** Link errors for `testing::internal::MakeAndRegisterTestInfo(...)`
with a **C-string / legacy** signature, while `libgtest.a` from the submodule
exports the **modern** `std::string` API.

**Cause:** A system copy of gtest headers (often **`/usr/local/include/gtest`**
from Homebrew) is picked up **before** the submodule’s `-isystem` include path
for `#include <gtest/gtest.h>` on Apple Clang, while the linker still uses the
**submodule-built** static library — **headers and `.a` disagree**.

**Fix pattern (used in `codes/tests/CMakeLists.txt`):**

1. Add a **normal** `-I` (non-SYSTEM) to `codes/third_party/googletest/googletest/include`.
2. Link **`${CMAKE_BINARY_DIR}/lib/libgtest.a`** and **`libgtest_main.a`**
   explicitly so you do not inherit `gtest`’s `SYSTEM INTERFACE` include
   propagation from the `gtest` CMake targets.
3. Ensure **`Threads::Threads`** is linked when linking static gtest
   (`find_package(Threads REQUIRED)` at project scope).

**Debug habit:** reproduce the compile line, then run **`c++ … -H -E test.cpp`**
and confirm which `gtest/gtest.h` path is opened; compare **`nm` on the `.o`**
(undefined symbol) vs **`nm libgtest.a`** (defined symbol) for mangled-name
compatibility.

### General troubleshooting paradigm

1. **Separate concerns:** configuration / toolchain vs geometry vs IO — narrow
   the failing stage (configure, compile, link, runtime).
2. **Make failure binary:** smallest command (`cmake`, single translation unit,
   `ctest -R OneTest`) and turn on verbose flags (`-v`, `-H`, `--output-on-failure`).
3. **Align versions at boundaries:** same major for headers and libs; watch
   **include order** and **SYSTEM vs non-SYSTEM** semantics on macOS.
4. **Document once fixed:** update `codes/third_party/README.md` or this file
   when a non-obvious platform interaction is discovered.

### Synthetic data vs algorithm bugs (geometry demos and tests)

- **Well-posed inputs first:** PnP, reprojection inliers, and any code path that
  skips `Z <= 0` projections assume **3D points lie in front of the camera** with
  positive depth. Random world points in an axis-aligned box **do not** satisfy
  that for an arbitrary second view—**bad demo data can look like a broken DLT
  or RANSAC implementation**.
- **Do not let BA “green” mislead you:** bundle adjustment that holds
  **ground-truth** extrinsics and only optimizes structure can converge even when
  PnP output is wrong; treat BA metrics and PnP metrics as **independent checks**.
- **Prefer top-down debugging:** align synthetic data generation with unit tests
  (same conventions, cheirality, noise model); fix data and metrics **before**
  rewriting core solvers.
- **Progress discipline:** record what landed and what is still fragile in
  `docs/PROGRESS.md` so the next session does not repeat the same confusion.

## Definition of Done (per task)
- Build passes for affected targets.
- Key tests or smoke commands run successfully.
- Output artifacts are generated and sanity-checked.
- Documentation/config updates are included when behavior changes.
- **`docs/PROGRESS.md` updated** when the task changes milestone status, modules, tests, or known limitations.
