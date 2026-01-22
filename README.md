# Stereo Vision Lane Centerline Extraction

**Version 1.0** - Complete pipeline for extracting lane centerlines from stereo image pairs.

## Overview

This project processes stereo camera images through a three-stage pipeline to extract road lane centerlines:

1. **Generate** - Reconstruct 3D point clouds from stereo pairs using StereoSGBM
2. **Filter** - Isolate ground plane points using RANSAC plane fitting
3. **Extract** - Compute lane centerline trajectory from filtered ground points

## Features

- ✅ Full stereo-to-centerline pipeline
- ✅ Batch processing of multiple frames
- ✅ Single-frame execution
- ✅ Obstacle/ground separation
- ✅ Interactive visualization tools
- ✅ Combined outputs (centerline + ground plane)

## Installation

### Prerequisites
- Python 3.7+
- Virtual environment recommended

### Setup

```powershell
# Create and activate virtual environment
python -m venv .venv
.\.venv\Scripts\Activate.ps1

# Install dependencies
pip install -r requirements.txt
```

**Dependencies:**
- `numpy` - Array operations
- `opencv-python` - Stereo vision processing
- `open3d` - 3D point cloud processing and visualization

## Quick Start

### Batch Processing (Recommended)

Process all frames in `left_images/`, `right_images/`, and `calib/`:

```powershell
.\run_on_batch.sh
```

This runs the complete pipeline: generate → filter → lane_center

### Single Frame Processing

Process one stereo pair:

```powershell
python run.py left_images\um_000012_10.png right_images\um_000012_10.png calib\um_000012.txt
```

## Pipeline Stages

### Stage 1: Point Cloud Generation

```powershell
python generate_clouds.py
```

- **Input:** Stereo image pairs + calibration files
  - `left_images/<id>_10.png`
  - `right_images/<id>_10.png`
  - `calib/<id>.txt`
- **Processing:** StereoSGBM disparity computation → 3D reconstruction
- **Output:** `clouds/<id>.ply` (colored point clouds)

### Stage 2: Ground Plane Filtering

```powershell
python filter_clouds.py
```

- **Input:** `clouds/*.ply`
- **Processing:** RANSAC plane fitting → split near/far points
- **Output:**
  - `mod_clouds/<id>.ply` (ground plane points)
  - `obstacle_clouds/<id>.ply` (filtered obstacles: cars, trees, buildings)

### Stage 3: Centerline Extraction

```powershell
python lane_center.py
```

- **Input:** `mod_clouds/*.ply`
- **Processing:** Plane fitting → rotation → forward binning → lateral midpoint computation
- **Output:**
  - `centerlines/<id>.ply` (LineSet geometry with connected red line segments)
  - `line_with_cloud/<id>.ply` (combined visualization: ground + centerline)

## Visualization

### View Point Clouds

```powershell
python view_cloud.py
# Enter ID (e.g., um_000012) or full path
```

Works with any `.ply` point cloud file.

### View Centerlines

```powershell
python view_line.py
# Enter ID (e.g., um_000012) or full path
```

Displays LineSet geometry (connected line segments).

## Output Structure

```
clouds/              # Stage 1: Raw 3D point clouds
mod_clouds/          # Stage 2: Ground plane only
obstacle_clouds/     # Stage 2: Filtered obstacles
centerlines/         # Stage 3: Lane centerline (LineSet)
line_with_cloud/     # Stage 3: Combined visualization
```

**File naming convention:** `folder/<id>.ply` (e.g., `clouds/um_000012.ply`)

## Configuration

### Key Parameters

**Stage 1 (generate_clouds.py):**
- `numDisparities=96` - Disparity search range
- `blockSize=11` - Matching block size

**Stage 2 (filter_clouds.py):**
- `plane_distance_threshold=0.05` - Ground plane tolerance (meters)
- `normal_y_thresh=0.6` - Minimum vertical component for ground normal
- `ransac_iter=500` - RANSAC iterations

**Stage 3 (lane_center.py):**
- `bin_size=0.5` - Forward binning interval (meters)
- `min_points=10` - Minimum points per bin

## Troubleshooting

### Empty point clouds
- **Cause:** Zero baseline in calibration (P2 and P3 translation identical)
- **Fix:** Check `calib/<id>.txt` for valid projection matrices

### Poor plane fitting
- **Cause:** Insufficient ground plane points or too many obstacles
- **Fix:** Adjust `plane_distance_threshold` or `normal_y_thresh` in Stage 2

### Centerline extraction fails
- **Cause:** Insufficient filtered points or irregular ground geometry
- **Fix:** Lower `min_points` parameter or check filtered cloud quality

### Missing calibration keys
- **Expected keys:** `P_rect_02`/`P_rect_03` (or `P_rect_2`/`P_rect_3`, or `P_rect_00`/`P_rect_01`)
- **Format:** `key: v1 v2 v3 ... v12` (12 values reshape to 3×4 matrix)

## Input Data Format

### Images
- **Format:** PNG, grayscale or color
- **Naming:** `<id>_10.png` (e.g., `um_000012_10.png`)
- **Pairs:** Left and right images must have matching IDs

### Calibration Files
- **Format:** Text file with key-value pairs
- **Naming:** `<id>.txt` (e.g., `um_000012.txt`)
- **Required keys:** Projection matrices (P_rect_02, P_rect_03, etc.)
- **Format:** `key: v1 v2 v3 ... v12` (space-separated floats)

## Advanced Usage

### Programmatic API

```python
# Single frame pipeline
from run import run_on_one_frame
results = run_on_one_frame('left.png', 'right.png', 'calib.txt')
print(results['centerline'])  # Path to centerline output

# Individual stages
from generate_clouds import compute_pointcloud_from_stereo
from filter_clouds import process_ply
from lane_center import process_file

# Stage 1
compute_pointcloud_from_stereo('left.png', 'right.png', 'calib.txt', 'output.ply')

# Stage 2
process_ply('clouds/frame.ply', 'mod_clouds', obstacle_dir='obstacle_clouds')

# Stage 3
process_file('mod_clouds/frame.ply', 'centerlines', combined_dir='line_with_cloud')
```

## Project Structure

```
├── generate_clouds.py      # Stage 1: Stereo reconstruction
├── filter_clouds.py         # Stage 2: Ground plane filtering
├── lane_center.py           # Stage 3: Centerline extraction
├── run.py                   # Single-frame pipeline runner
├── run_on_batch.sh          # Batch processing script
├── view_cloud.py            # Point cloud visualizer
├── view_line.py             # Line set visualizer
├── requirements.txt         # Python dependencies
├── left_images/             # Input: Left stereo images
├── right_images/            # Input: Right stereo images
└── calib/                   # Input: Calibration Files
```


## Acknowledgments

Used the KIITI Road/Lane Detection Dataset as test data.
