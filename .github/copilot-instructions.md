## Purpose
Concise, actionable guidance for AI coding agents working on this repository.

**Project Status: v1.0 - Complete stereo-to-centerline pipeline with visualization tools**

## Quick overview
- Repo processes stereo images through a three-stage pipeline: **generate → filter → lane center**.
- **Stage 1:** `generate_clouds.py` reconstructs 3D point clouds from stereo pairs → `clouds/`
- **Stage 2:** `filter_clouds.py` removes non-ground points via plane fitting → `mod_clouds/` + `obstacle_clouds/`
- **Stage 3:** `lane_center.py` extracts centerline trajectories → `centerlines/` + `line_with_cloud/`
- **Single-frame runner:** `run.py` executes entire pipeline on one stereo frame
- **Batch runner:** `run_on_batch.sh` processes all frames in `left_images/`, `right_images/`, `calib/` through entire pipeline
- **Utilities:** `view_cloud.py` (point clouds), `view_line.py` (line sets)

## Core data flow (complete pipeline)
### Stage 1: Generation (`generate_clouds.py`)
- Input: `left_images/<id>_10.png`, `right_images/<id>_10.png`, `calib/<id>.txt`
- Processing: `calc_clouds(id)` loads calibration, runs StereoSGBM, reconstructs 3D points from projection matrices (P2/P3)
- Output: `clouds/<id>.ply` (Open3D point cloud, colors normalized to [0,1])

### Stage 2: Filtering (`filter_clouds.py`)
- Input: `clouds/*.ply`
- Processing: `process_ply(in_path, out_dir, mode='plane', obstacle_dir=...)` fits ground plane via RANSAC, splits points near vs. far from plane (default: ±0.05m)
- Output: `mod_clouds/*.ply` (ground-plane points), `obstacle_clouds/*.ply` (filtered out obstacles: cars, trees, buildings)

### Stage 3: Lane Centerline (`lane_center.py`)
- Input: `mod_clouds/*.ply`
- Processing: `process_file(path, dst_dir, combined_dir=...)` fits ground plane, rotates to horizontal, bins along forward axis (X), finds left/right extrema per bin, computes lateral midpoints
- Output: `centerlines/<name>.ply` (LineSet with connected red line segments), `line_with_cloud/<name>.ply` (combined point cloud showing ground plane + red centerline points)

## Files and functions to inspect first
### Stage 1: `generate_clouds.py`
- `load_calib_cam_to_cam(path)` — parses `key: v1 v2 ...` lines into numpy arrays
- `compute_pointcloud_from_stereo(...)` — runs StereoSGBM, divides disparity by 16, computes XYZ from P matrices, filters `disp > min_disp`
- `save_ply(points, colors, filename)` — builds Open3D point cloud and writes PLY

### Stage 2: `filter_clouds.py`
- `process_ply(in_path, out_dir, mode='plane', ..., obstacle_dir=None)` — fits ground plane via RANSAC, filters points within distance threshold of plane, optionally saves obstacle points
- Modes: `plane` (RANSAC, default), `mean`, `median`, `percentile` (Y-axis thresholds)
- Key params: `plane_distance_threshold` (0.05m), `normal_y_thresh` (0.6–0.7), `keep_above` flag, `obstacle_dir` (optional path for filtered-out points)

### Stage 3: `lane_center.py`
- `fit_plane(pcd, ...)` — RANSAC plane fitting, returns (normal, point_on_plane)
- `rotation_to_align(v_from, v_to)` — computes rotation matrix to make plane horizontal
- `build_centerline(points, bin_size=0.5, ...)` — bins along forward axis (X), finds lateral extrema (Z), outputs midpoints
- `process_file(path, dst_dir, combined_dir=None)` — orchestrates plane fit → rotation → binning → back-transform → save red centerline PLY

### Single-frame runner: `run.py`
- `run_on_one_frame(left_img_path, right_img_path, calib_path, output_name=None)` — executes entire pipeline on one stereo frame
- Creates all output directories, validates inputs, runs all three stages sequentially
- Returns dict with paths to all generated files

### Utility: `view_cloud.py`
- Prompts for ID or filename, loads `clouds/<id>.ply` (or custom path), calls `o3d.visualization.draw_geometries`

### Utility: `view_line.py`
- Prompts for ID or filename, loads `centerlines/<id>_centerline.ply` (or custom path), visualizes LineSet geometry

## Conventions & important gotchas
- **Output file naming:** Always `folder/id.ext` (e.g., `clouds/um_000012.ply`), NEVER `folder/id_suffix.ext` — keep outputs clean and consistent.
- ID format: 6-digit zero-padded (`str(i).zfill(6)`) and image filenames include `_10` suffix.
- Calib lookup order: prefer `P_rect_02/P_rect_03`, else `P_rect_2/P_rect_3`, else `P_rect_00/P_rect_01`.
- Calib parser: only tokens convertible to `float` after `:` are kept; malformed lines are ignored.
- Baseline: computed as `(P2[0,3] - P3[0,3]) / fx`; if baseline == 0 reconstruction fails.
- Disparity: OpenCV StereoSGBM returns disparity×16 — code divides by 16 before depth calculation.
- Colors: `save_ply` divides colors by 255.0 for Open3D; keep that practice when changing output formatting.

## Run commands (PowerShell)
### Batch processing (process all frames)
```powershell
# Run entire pipeline on all frames in left_images/, right_images/, calib/
.\run_on_batch.sh    # activates venv, installs deps, runs generate → filter → lane_center
```

### Full pipeline (typical workflow)
```powershell
# 1. Generate point clouds from stereo images
python .\generate_clouds.py        # default: ids 000000..000199

# 2. Filter to ground plane only
python .\filter_clouds.py          # reads clouds/, writes mod_clouds/ and obstacle_clouds/

# 3. Extract lane centerline
python .\lane_center.py            # reads mod_clouds/, writes centerlines/

# 4. View results
python .\view_cloud.py             # prompts for ID/filename
```

Note for WSL users: If you plan to run the Open3D visualizer from inside Windows Subsystem for Linux (WSL), set the environment variable `export XDG_SESSION_TYPE=x11` in your shell before running `view_cloud.py` (and ensure an X server is available). This helps Open3D/OpenGL pick the correct session type under WSL.

### Single-frame workflow
```powershell
# Run entire pipeline on one stereo frame
python .\run.py left_images\um_000012_10.png right_images\um_000012_10.png calib\um_000012.txt
```

### Single-ID workflow
```powershell
# Generate one cloud
python -c "from generate_clouds import calc_clouds; calc_clouds('000012')"

# Filter manually (or run filter_clouds.py on full folder)
python -c "from filter_clouds import process_ply; process_ply('clouds/um_000012.ply', 'mod_clouds')"

# Extract centerline for one file
python -c "from lane_center import process_file; process_file('mod_clouds/um_000012.ply', 'centerlines')"
```

## Edit guidance for agents (do this, not that)
- Preserve filename/ID conventions and public API (`calc_clouds(id)`, `process_ply()`, `process_file()`) when adding CLI wrappers.
- If changing calibration parsing, update reshape/consumers that expect (3,4) arrays.
- When tuning StereoSGBM or RANSAC params, add a small visual test that saves outputs for review.
- Before writing out `.ply`, ensure colors are normalized to [0,1] for Open3D (current code divides by 255). Keep that behavior or make it an explicit option.
- Lane center: forward axis is X, lateral is Z after rotation; maintain this convention when modifying binning logic.

## Low-risk improvements to offer
- Add an `argparse` CLI to any of the scripts to support custom paths/parameters without breaking existing functions.
- Add `README.md` with quick start commands and troubleshooting notes (baseline, missing calib keys).
- Add progress bars or batch reporting for pipeline scripts.

If you want any of the low-risk improvements implemented now, tell me which one to start with.
