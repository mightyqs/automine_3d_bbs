# automine_3d_bbs

CPU-only catkin wrapper around upstream `3d_bbs` for bringing the library into this ROS1 workspace first, before wiring it into live relocalization.

## What is included

- Vendored CPU build from `src/3d_bbs/bbs3d/src/cpu_bbs3d/*`
- Catkin package `automine_3d_bbs`
- Offline smoke-test executable `bbs3d_cpu_offline`
- Launch file with the FAST-LIO map defaulted to `$(find FAST_LIO)/PCD/scans.pcd`

## Build

```bash
cd /home/qishi/catkin_ws
catkin_make --pkg automine_3d_bbs
```

## Offline smoke test

Prepare one source scan PCD first, then run:

```bash
source /home/qishi/catkin_ws/devel/setup.bash
roscore
```

In a second terminal:

```bash
source /home/qishi/catkin_ws/devel/setup.bash
roslaunch automine_3d_bbs offline_cpu.launch
```

All offline parameters now live in:

```bash
/home/qishi/catkin_ws/src/automine_3d_bbs/config/offline_cpu.yaml
```

The default outputs are:

```bash
/home/qishi/datasets/automine_3d_bbs_output/bbs3d_single_aligned.pcd
/home/qishi/datasets/automine_3d_bbs_output/bbs3d_single_overlay.pcd
/home/qishi/datasets/automine_3d_bbs_output/bbs3d_single_summary.csv
```

## Export source scan from bag

Single-frame export around a bag-relative trigger:

```bash
rosrun automine_3d_bbs export_source_scan_from_bag.py \
  --config /home/qishi/catkin_ws/src/automine_relocalization/config/automine_relocalization.yaml \
  --output /tmp/source_scan.pcd
```

Multi-frame export with pose compensation:

```bash
rosrun automine_3d_bbs export_source_scan_from_bag.py \
  --bag-path /home/qishi/datasets/AutoMine-Nav/docs/2022_09_08_SUV_param/2022_09_08_SUV_01_1K.bag \
  --pose-csv /home/qishi/catkin_ws/src/FAST_LIO/Log/fast_lio_odom.csv \
  --mode pose \
  --trigger-sec 34.0 \
  --scans-before 1 \
  --scans-after 2 \
  --output /tmp/source_scan.pcd
```

## Notes

- `3d_bbs` expects the source scan to be roughly gravity-aligned; keeping roll/pitch search narrow is important for CPU runtime.
- The current wrapper is offline and file-based on purpose. It proves the library, dependencies, and parameter surface before binding to your live ROS topics.
- The upstream cloned repo is intentionally ignored by catkin through `src/3d_bbs/CATKIN_IGNORE`.
