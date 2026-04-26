# Weeks 3–4: `geometry` extensions, `sfm` core, and HW2

This milestone matches **§5.2 “周 3–4”** in
[`system_design_and_homework_roadmap.md`](../system_design_and_homework_roadmap.md).

## What was implemented

| Area | Location | Notes |
|------|----------|-------|
| Triangulation (public) | `codes/modules/geometry/` `triangulation.hpp` / `triangulation.cpp` | DLT + homogeneous world point; cheirality helper; `pose_from_fundamental` reuses the same routines |
| PnP | `codes/modules/geometry/` `pnp.hpp` / `pnp.cpp` | DLT PnP (≥6 points), RANSAC wrapper, Gauss–Newton refinement (6-DoF, finite-difference Jacobian) |
| `sfm` | `codes/modules/sfm/` | `Track` / `Observation`, reprojection helpers, two-view **point-only** bundle adjustment (block-diagonal Gauss–Newton) |
| Demo | `codes/apps/demo_hw2.cpp` | Synthetic two-view scene: world-frame box sampling matching `test_geometry_hw2`, rejection on positive depth in **both** cameras, optional **R1** resampling if the box misses cam1’s forward half-space; plus scene acceptance with `min_cam1_points_in_frame` to keep cam1 panel informative; noisy triangulation; **PnP = RANSAC DLT + GN** on cam1 pixels; logs include stage summary (Pre-GN / Post-GN), health check (PASS/WARN), `‖t_est‖`, `‖t_gt‖`, translation cosine, and raw `|t_est·t_gt|`; optional **`--viz path.png`** (1280×480 PNG, stb); BA on noisy observations with RMS before/after |
| Config | `codes/configs/hw2_pnp_ransac.json` | RANSAC iterations, inlier threshold, GN iterations, BA iterations, pixel noise, RNG seed |
| Unit tests | `codes/tests/test_geometry_hw2.cpp` | Noiseless triangulation, PnP pose recovery, BA RMS decrease |

## Configuration (`hw2_pnp_ransac.json`)

- `pnp_ransac_max_iterations` — RANSAC hypotheses for PnP.
- `pnp_reprojection_inlier_threshold_px` — pixel threshold on reprojection when counting inliers.
- `pnp_refine_gauss_newton_iterations` — non-linear refinement iterations after RANSAC + DLT refit.
- `bundle_adjustment_max_iterations` — GN iterations for point-only two-view BA (extrinsics fixed).
- `min_cam1_points_in_frame` — minimum number of sampled points whose **clean cam1 projection** must land inside the 640×480 panel before accepting a random scene (`R1` + points). Helps keep `--viz` informative.
- `pixel_noise_std` — synthetic Gaussian noise on image points in `demo_hw2` (not used by unit tests).
- `random_seed` — RNG seed for the demo.

## Build and test

From the repository root (after `git submodule update --init --recursive`):

```bash
cmake -S codes -B codes/build -DCMAKE_BUILD_TYPE=RelWithDebInfo -DIBMR_WITH_OPENCV=OFF
cmake --build codes/build -j
ctest --test-dir codes/build --output-on-failure
```

## Run `demo_hw2`

From **`codes/`** after building:

```bash
./build/demo_hw2
```

Optional:

```bash
./build/demo_hw2 --config configs/hw2_pnp_ransac.json
./build/demo_hw2 --viz /tmp/hw2_two_view.png
```

Set `pixel_noise_std` to `0` in the JSON for a noiseless sanity check (triangulation / PnP should match tests to numerical noise).

The program prints scene acceptance stats (`cam1 in-frame points`), mean triangulation error (noisy pixels), PnP stage summary (Pre-GN / Post-GN), reprojection means, rotation error (deg), translation norms and **cosine** `(t_est·t_gt)/(‖t_est‖‖t_gt‖)` (plus raw `|t_est·t_gt|` for reference), PnP health check (`PASS/WARN`), two-view BA initial/final RMS reprojection (pixels), and mean 3D error after BA vs ground truth.

With **`--viz`**, writes a 1280×480 RGB PNG with panel frames and a center divider: left panel = cam0, right panel = cam1. Color legend: green = noiseless observations, blue = noisy observations, red cross = PnP reprojection after GN (cam1), orange line = residual from prediction to noisy observation (cam1). The console also prints in-frame counts for cam0/cam1 noisy points and cam1 predictions to explain sparse-looking panels.

## Known limitations / TODO

- **PnP**: DLT + RANSAC (not EPnP); degenerate configurations (planar points, few inliers) are not specially detected beyond low inlier count.
- **BA**: Only **world points** are optimized with **fixed** extrinsics; no joint camera–structure LM in this MVP (reserved for HW3-style incremental SfM).
- **Distortion**: still ignored; intrinsics follow the same pinhole stub as HW1 demos.

## Acceptance checklist (from roadmap)

- [x] Linear triangulation (DLT) exposed and tested; cheirality helper available.
- [x] PnP + RANSAC + non-linear refinement; synthetic pose recovery test.
- [x] `sfm`: track/observation types, reprojection, two-view point BA; RMS reprojection drops after GN on synthetic noisy triangulation init.
- [x] `demo_hw2` exercises triangulation + PnP + BA with logged metrics.
