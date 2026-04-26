# Weeks 5-7: HW3 real-data setup and artifact convention

This note defines the dataset entry, expected folder structure, and staged
artifact outputs for the HW3 real-image incremental SfM pipeline.

## Dataset source for HW3

Use the existing submodule:

- `codes/third_party/SfM_quality_evaluation/`
- Benchmark subset root:
  `codes/third_party/SfM_quality_evaluation/Benchmarking_Camera_Calibration_2008/`

Recommended first sequence for fast validation:

- `fountain-P11`

## What exists in the submodule today

Inside each sequence (for example `fountain-P11`) we already have:

- `images/K.txt` (intrinsics matrix K)
- `gt_dense_cameras/*.jpg.camera` (camera GT metadata for evaluation)

The `K.txt` in `fountain-P11` is:

```text
2759.48 0 1520.69
0 2764.16 1006.81
0 0 1
```

## Required image layout for real ORB matching

The HW3 real-data app expects RGB images in:

- `.../<sequence>/images/`

with names sortable by filename (for example `0000.jpg`, `0001.jpg`, ...).

If a sequence folder only has `K.txt` but no image files, populate
`images/` first before running real ORB matching.

## Planned run output (staged artifacts)

All outputs are written under:

- `<codes>/build/out/<run_name>/`

Stage directories:

- `features/`
  - per-view keypoints and extractor summary
- `matches/`
  - per-pair match index files and pair statistics
- `tracks/`
  - merged tracks and track-length histogram summary
- `sparse/`
  - sparse reconstruction exports (`points.ply`, `cameras.json`, run summary)

## Example command shape

After implementation, the intended command style is:

```bash
cd codes
./build/run_hw3_real \
  --dataset third_party/SfM_quality_evaluation/Benchmarking_Camera_Calibration_2008/fountain-P11 \
  --run-name fountain_p11_orb \
  --config configs/hw3_incremental.json
```

## Validation checklist

- At least one sequence can complete end-to-end from real images to
  `sparse/points.ply`.
- `features/`, `matches/`, `tracks/`, and `sparse/` are all generated.
- Run summary logs include: number of image pairs, good matches per pair, track
  count, registered camera count, and final reprojection RMS.
