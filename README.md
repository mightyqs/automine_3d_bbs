# automine_3d_bbs

`automine_3d_bbs` is a ROS1/catkin integration of the upstream
[`3d_bbs`](https://github.com/KOKIAOKI/3d_bbs) CPU implementation for coarse
global LiDAR relocalization against a prebuilt FAST-LIO map.

This package is designed for offline evaluation and integration before replacing
an existing coarse relocalization stage in a live ROS pipeline.

## Overview

This package provides:

- A catkin-built CPU wrapper around the upstream `3d_bbs` library
- A bag-to-PCD export script for generating source scans at configurable times
- An offline relocalization node for evaluating source scans against a FAST-LIO
  global map
- Optional comparison against FAST-LIO reference odometry from CSV
- Output artifacts for inspection:
  - aligned source scan
  - local overlay cloud
  - summary CSV

The intended workflow is:

1. Build a global map with FAST-LIO and save it as PCD
2. Export one source scan, or a small multi-frame source cloud, from a rosbag
3. Run `3d_bbs` offline against the map
4. Inspect the estimated coarse pose and alignment quality

## Repository Layout

- `src/3d_bbs`
  - upstream repository checkout
  - ignored by catkin through `CATKIN_IGNORE`
- `src/automine_3d_bbs`
  - ROS1 wrapper package
- `src/automine_3d_bbs/scripts/export_source_scan_from_bag.py`
  - exports body-frame source scan PCD files from bag data
- `src/automine_3d_bbs/src/bbs3d_cpu_offline.cpp`
  - offline evaluator for map-vs-scan relocalization
- `src/automine_3d_bbs/config/offline_cpu.yaml`
  - standalone offline runtime configuration
- `src/automine_3d_bbs/launch/offline_cpu.launch`
  - launch entry point for offline evaluation

## Dependencies

### Runtime

- ROS1 Noetic
- PCL
- Eigen3
- Boost filesystem/system
- `rosbag` for source-scan export

### Upstream `3d_bbs`

This wrapper currently uses the upstream CPU code only. CUDA is not required.

The upstream repository must exist at:

```bash
src/3d_bbs
```

The wrapper builds these upstream CPU sources:

```bash
src/3d_bbs/bbs3d/src/cpu_bbs3d/bbs3d.cpp
src/3d_bbs/bbs3d/src/cpu_bbs3d/voxelmaps.cpp
src/3d_bbs/bbs3d/src/cpu_bbs3d/voxelmaps_io.cpp
```

## Build

From the catkin workspace root:

```bash
cd /path/to/catkin_ws
catkin_make --pkg automine_3d_bbs
source devel/setup.bash
```

## Inputs and Assumptions

### Target map

The target map is expected to be a FAST-LIO global map PCD, typically:

```bash
src/FAST_LIO/PCD/scans.pcd
```

### Source scan

The source scan must be a local observation, not a crop from the global map.

The export script writes source scans in the FAST-LIO body/gravity-aligned frame
so that `3d_bbs` can search with narrow roll/pitch bounds.

### Reference pose

Optional reference evaluation uses FAST-LIO odometry in CSV form:

```bash
src/FAST_LIO/Log/fast_lio_odom.csv
```

This reference is only used for evaluation. It does not initialize `3d_bbs`.

## Export Source Scans from Bag

The helper script exports a source scan PCD from a rosbag at a configurable
trigger time.

### Single-frame export

```bash
rosrun automine_3d_bbs export_source_scan_from_bag.py \
  --bag-path /path/to/input.bag \
  --cloud-topic /ouster_lidar/points \
  --trigger-sec 34.0 \
  --trigger-relative \
  --num-scans 1 \
  --min-range 1.0 \
  --max-range 120.0 \
  --output /path/to/source_scan_single.pcd
```

### Multi-frame export with pose compensation

```bash
rosrun automine_3d_bbs export_source_scan_from_bag.py \
  --bag-path /path/to/input.bag \
  --cloud-topic /ouster_lidar/points \
  --trigger-sec 34.0 \
  --trigger-relative \
  --mode pose \
  --pose-csv /path/to/fast_lio_odom.csv \
  --scans-before 1 \
  --scans-after 2 \
  --min-range 1.0 \
  --max-range 120.0 \
  --voxel-leaf 0.2 \
  --output /path/to/source_scan_pose.pcd
```

### Export outputs

Each export generates:

- `*.pcd`
  - body-frame source scan used by offline `3d_bbs`
- `*.txt`
  - metadata including:
    - selected scan timestamps
    - anchor timestamp
    - trigger origin
    - output point count

## Offline Relocalization

### Configuration

Offline runtime settings are stored in:

[offline_cpu.yaml](/home/qishi/catkin_ws/src/automine_3d_bbs/config/offline_cpu.yaml)

Important fields:

- `map_path`
- `scan_path`
- `source_meta_path`
- `reference_pose_csv`
- `output_aligned_scan_path`
- `output_overlay_path`
- `output_summary_path`
- `min_level_res`
- `max_level`
- `score_threshold_percentage`
- `map_leaf_size`
- `scan_leaf_size`
- `min_roll`, `max_roll`
- `min_pitch`, `max_pitch`
- `min_yaw`, `max_yaw`

### Launch

Start a local ROS master:

```bash
export ROS_MASTER_URI=http://127.0.0.1:11311
export ROS_IP=127.0.0.1
roscore
```

In a second terminal:

```bash
export ROS_MASTER_URI=http://127.0.0.1:11311
export ROS_IP=127.0.0.1
source /path/to/catkin_ws/devel/setup.bash
roslaunch automine_3d_bbs offline_cpu.launch
```

### Offline outputs

The offline node can generate:

- `aligned_scan.pcd`
  - source scan transformed by the estimated coarse pose
- `overlay.pcd`
  - cropped global map in gray plus aligned scan in red
- `summary.csv`
  - anchor timestamp, estimated pose, optional reference pose, translation
    error, yaw error, best score, and runtime

The overlay is not rendered against the full map. It is rendered against a
cropped local map centered on the estimated pose using `overlay_crop_radius_m`.

## Parameter Notes

### `score_threshold_percentage`

This is a post-search acceptance threshold on the raw `3d_bbs` score.

For diagnosis and early integration, `0.0` is often more useful than a strict
threshold because it allows you to inspect the estimated alignment even when the
coarse score is weak.

### `min_level_res` and `max_level`

These control the hierarchical voxel pyramid used by upstream `3d_bbs`.

- Larger `min_level_res`
  - faster search
  - weaker spatial discrimination
- Larger `max_level`
  - broader hierarchy
  - potentially more search overhead

### Roll and pitch search

`3d_bbs` works best when the source scan is already approximately
gravity-aligned. Keep roll/pitch bounds narrow unless you have a strong reason
to widen them.

## Known Limitations

- CPU-only integration at the moment; CUDA is not wired into this package
- Offline workflow only; no live ROS topic relocalization node yet
- The package assumes the upstream `src/3d_bbs` checkout already exists
- Coarse pose only; no NDT/GICP refinement is performed inside
  `bbs3d_cpu_offline`
- Runtime can become large if:
  - the map is dense
  - scan filtering is weak
  - roll/pitch bounds are widened
  - the source scan is not gravity-aligned

## Recommended Evaluation Workflow

1. Generate a source scan at a known timestamp from bag data
2. Run `offline_cpu.launch`
3. Inspect:
   - `summary.csv`
   - `aligned_scan.pcd`
   - `overlay.pcd`
4. Compare against FAST-LIO reference pose from CSV
5. Tune:
   - source scan generation
   - scan downsampling
   - roll/pitch bounds
   - voxel settings

## Publishing Notes

This README documents the package as an integration artifact for reproducible
offline evaluation. If the package is later extended into a general-purpose ROS1
global relocalization node, the README should be updated to separate:

- offline dataset tooling
- reusable `3d_bbs` wrapper library
- live online relocalization workflows
