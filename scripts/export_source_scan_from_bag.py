#!/usr/bin/env python3

import argparse
import csv
import math
import os
from collections import deque

import numpy as np
import rosbag
from sensor_msgs import point_cloud2


def parse_scalar(value):
    value = value.strip().strip("'\"")
    lower = value.lower()
    if lower in ("true", "yes", "on"):
        return True
    if lower in ("false", "no", "off"):
        return False
    try:
        if "." in value or "e" in lower:
            return float(value)
        return int(value)
    except ValueError:
        return value


def load_top_level_yaml(path):
    config = {}
    if not path:
        return config
    with open(path, "r", encoding="utf-8") as handle:
        for raw_line in handle:
            line = raw_line.split("#", 1)[0].rstrip()
            if not line or line.startswith(" ") or ":" not in line:
                continue
            key, value = line.split(":", 1)
            config[key.strip()] = parse_scalar(value)
    return config


def quat_to_mat(qx, qy, qz, qw):
    x2 = qx + qx
    y2 = qy + qy
    z2 = qz + qz
    xx = qx * x2
    yy = qy * y2
    zz = qz * z2
    xy = qx * y2
    xz = qx * z2
    yz = qy * z2
    wx = qw * x2
    wy = qw * y2
    wz = qw * z2
    return np.array(
        [
            [1.0 - (yy + zz), xy - wz, xz + wy],
            [xy + wz, 1.0 - (xx + zz), yz - wx],
            [xz - wy, yz + wx, 1.0 - (xx + yy)],
        ],
        dtype=np.float64,
    )


def make_transform(x, y, z, qx, qy, qz, qw):
    tf = np.eye(4, dtype=np.float64)
    tf[:3, :3] = quat_to_mat(qx, qy, qz, qw)
    tf[:3, 3] = [x, y, z]
    return tf


def load_pose_csv(path):
    if not path:
        return []
    poses = []
    with open(path, "r", encoding="utf-8") as handle:
        reader = csv.DictReader(handle)
        for row in reader:
            poses.append(
                (
                    float(row["stamp"]),
                    make_transform(
                        float(row["x"]),
                        float(row["y"]),
                        float(row["z"]),
                        float(row["qx"]),
                        float(row["qy"]),
                        float(row["qz"]),
                        float(row["qw"]),
                    ),
                )
            )
    poses.sort(key=lambda item: item[0])
    return poses


def nearest_pose(poses, stamp, max_gap=None):
    if not poses:
        return None
    best = min(poses, key=lambda item: abs(item[0] - stamp))
    if max_gap is not None and abs(best[0] - stamp) > max_gap:
        return None
    return best


def build_extrinsic(extrinsic_t, extrinsic_r):
    tf = np.eye(4, dtype=np.float64)
    tf[:3, :3] = np.array(extrinsic_r, dtype=np.float64).reshape(3, 3)
    tf[:3, 3] = np.array(extrinsic_t, dtype=np.float64)
    return tf


def cloud_to_points(msg, min_range, max_range):
    points = []
    for p in point_cloud2.read_points(msg, field_names=("x", "y", "z"), skip_nans=True):
        x, y, z = float(p[0]), float(p[1]), float(p[2])
        dist = math.sqrt(x * x + y * y + z * z)
        if min_range > 0.0 and dist < min_range:
            continue
        if max_range > 0.0 and dist > max_range:
            continue
        points.append((x, y, z))
    return np.asarray(points, dtype=np.float32)


def voxel_downsample(points, leaf):
    if leaf is None or leaf <= 0.0 or len(points) == 0:
        return points
    keys = np.floor(points / float(leaf)).astype(np.int64)
    _, unique_idx = np.unique(keys, axis=0, return_index=True)
    unique_idx.sort()
    return points[unique_idx]


def transform_points(points, tf):
    if len(points) == 0:
        return points
    homo = np.ones((len(points), 4), dtype=np.float64)
    homo[:, :3] = points.astype(np.float64)
    transformed = (tf @ homo.T).T[:, :3]
    return transformed.astype(np.float32)


def write_pcd(path, points):
    points = np.asarray(points, dtype=np.float32).reshape(-1, 3)
    header = "\n".join(
        [
            "# .PCD v0.7 - Point Cloud Data file format",
            "VERSION 0.7",
            "FIELDS x y z",
            "SIZE 4 4 4",
            "TYPE F F F",
            "COUNT 1 1 1",
            f"WIDTH {len(points)}",
            "HEIGHT 1",
            "VIEWPOINT 0 0 0 1 0 0 0",
            f"POINTS {len(points)}",
            "DATA binary",
        ]
    )
    with open(path, "wb") as handle:
        handle.write((header + "\n").encode("ascii"))
        handle.write(points.astype("<f4", copy=False).tobytes())


def write_meta(path, rows):
    with open(path, "w", encoding="utf-8") as handle:
        for line in rows:
            handle.write(line + "\n")


def main():
    parser = argparse.ArgumentParser(description="Export a source scan PCD from a rosbag at a trigger time.")
    parser.add_argument("--config", default="", help="Optional top-level YAML config to reuse bag/topic/trigger values.")
    parser.add_argument("--bag-path", default="", help="Rosbag path.")
    parser.add_argument("--cloud-topic", default="", help="PointCloud2 topic.")
    parser.add_argument("--clock-topic", default="/clock", help="Clock topic used for bag-relative trigger.")
    parser.add_argument("--trigger-sec", type=float, default=None, help="Trigger time in seconds.")
    parser.add_argument("--trigger-relative", action="store_true", help="Interpret trigger-sec relative to first /clock stamp.")
    parser.add_argument("--trigger-absolute", action="store_true", help="Interpret trigger-sec as an absolute bag stamp.")
    parser.add_argument("--num-scans", type=int, default=None, help="Shortcut for forward accumulation after trigger.")
    parser.add_argument("--scans-before", type=int, default=0, help="Number of scans before the trigger scan.")
    parser.add_argument("--scans-after", type=int, default=0, help="Number of scans after the trigger scan.")
    parser.add_argument("--mode", choices=("raw", "pose"), default="raw", help="raw: concatenate points; pose: transform by FAST-LIO poses.")
    parser.add_argument("--pose-csv", default="", help="FAST-LIO odom CSV used in pose mode.")
    parser.add_argument("--pose-tolerance", type=float, default=0.2, help="Max pose lookup gap in seconds.")
    parser.add_argument("--extrinsic-t", nargs=3, type=float, default=[0.015, -0.208, -0.185], help="Lidar-to-body translation.")
    parser.add_argument(
        "--extrinsic-r",
        nargs=9,
        type=float,
        default=[
            0.998951, -0.0438749, 0.013137,
            -0.0438141, -0.999028, -0.00487996,
            0.0133383, 0.00429925, -0.999902,
        ],
        help="Lidar-to-body rotation matrix in row-major order.",
    )
    parser.add_argument("--min-range", type=float, default=0.0, help="Min range filter for each scan.")
    parser.add_argument("--max-range", type=float, default=0.0, help="Max range filter for each scan.")
    parser.add_argument("--voxel-leaf", type=float, default=0.0, help="Optional voxel downsample on the merged cloud.")
    parser.add_argument("--output", required=True, help="Output PCD path.")
    parser.add_argument("--frame-id", default="body", help="Label written to the metadata file.")
    args = parser.parse_args()

    config = load_top_level_yaml(args.config)
    bag_path = args.bag_path or str(config.get("bag_path", ""))
    cloud_topic = args.cloud_topic or str(config.get("cloud_topic", "/ouster_lidar/points"))
    trigger_sec = args.trigger_sec if args.trigger_sec is not None else float(config.get("relocalization_trigger_time_sec", 0.0))
    if not args.trigger_relative and not args.trigger_absolute:
        trigger_relative = True
    else:
        trigger_relative = args.trigger_relative

    if args.num_scans is not None and args.num_scans <= 0:
        raise SystemExit("num-scans must be positive")
    if args.scans_before < 0 or args.scans_after < 0:
        raise SystemExit("scans-before and scans-after must be non-negative")

    if not bag_path:
        raise SystemExit("bag path is required")
    if not os.path.exists(bag_path):
        raise SystemExit(f"bag path does not exist: {bag_path}")

    poses = load_pose_csv(args.pose_csv)
    extrinsic = build_extrinsic(args.extrinsic_t, args.extrinsic_r)

    before_buffer = deque(maxlen=args.scans_before)
    selected = []
    clock_start = None
    trigger_stamp = None
    anchor_index = None
    if args.num_scans is not None:
        after_needed = args.num_scans - 1
    elif args.scans_before == 0 and args.scans_after == 0:
        after_needed = int(config.get("num_accumulated_scans", 1)) - 1
    else:
        after_needed = args.scans_after
    if after_needed < 0:
        raise SystemExit("Invalid accumulation window")

    trigger_origin = "unknown"
    with rosbag.Bag(bag_path, "r") as bag:
        bag_start_time = bag.get_start_time()
        for topic, msg, bag_time in bag.read_messages(topics=[args.clock_topic, cloud_topic]):
            if topic == args.clock_topic:
                clock_time = msg.clock.to_sec()
                if clock_start is None:
                    clock_start = clock_time
                continue

            stamp = msg.header.stamp.to_sec() if msg.header.stamp and msg.header.stamp.to_sec() > 0.0 else bag_time.to_sec()
            if trigger_stamp is None:
                if trigger_relative:
                    if clock_start is not None:
                        trigger_stamp = clock_start + trigger_sec
                        trigger_origin = "clock"
                    else:
                        trigger_stamp = bag_start_time + trigger_sec
                        trigger_origin = "bag_start"
                else:
                    trigger_stamp = trigger_sec
                    trigger_origin = "absolute"

            if stamp + 1e-9 < trigger_stamp:
                before_buffer.append((stamp, msg))
                continue

            if anchor_index is None:
                selected = list(before_buffer)
                anchor_index = len(selected)
                selected.append((stamp, msg))
                if after_needed == 0:
                    break
                continue

            if after_needed > 0:
                selected.append((stamp, msg))
                after_needed -= 1
                if after_needed == 0:
                    break

    if trigger_stamp is None:
        raise SystemExit("No trigger stamp could be established.")
    if not selected or anchor_index is None or anchor_index >= len(selected):
        raise SystemExit("No cloud messages were selected.")

    anchor_stamp, anchor_msg = selected[anchor_index]
    anchor_points = transform_points(cloud_to_points(anchor_msg, args.min_range, args.max_range), extrinsic)
    if len(anchor_points) == 0:
        raise SystemExit("Anchor cloud is empty after filtering.")

    if args.mode == "raw":
        merged = [anchor_points]
        for _, msg in selected[1:]:
            pts = transform_points(cloud_to_points(msg, args.min_range, args.max_range), extrinsic)
            if len(pts):
                merged.append(pts)
        merged = np.vstack(merged) if merged else anchor_points
    else:
        if not poses:
            raise SystemExit("--pose-csv is required in pose mode")
        anchor_pose = nearest_pose(poses, anchor_stamp, args.pose_tolerance)
        if anchor_pose is None:
            raise SystemExit("No FAST-LIO pose close enough to the anchor scan stamp")
        t_w_b_anchor = anchor_pose[1]
        t_b_anchor_w = np.linalg.inv(t_w_b_anchor)
        merged = []
        for stamp, msg in selected:
            pose = nearest_pose(poses, stamp, args.pose_tolerance)
            if pose is None:
                continue
            t_w_b = pose[1]
            pts = cloud_to_points(msg, args.min_range, args.max_range)
            if len(pts) == 0:
                continue
            pts_anchor = transform_points(pts, t_b_anchor_w @ t_w_b @ extrinsic)
            merged.append(pts_anchor)
        merged = np.vstack(merged) if merged else np.empty((0, 3), dtype=np.float32)

    if len(merged) == 0:
        raise SystemExit("Merged output cloud is empty after filtering/accumulation.")

    merged = voxel_downsample(merged, args.voxel_leaf)
    os.makedirs(os.path.dirname(args.output) or ".", exist_ok=True)
    write_pcd(args.output, merged)

    meta_path = os.path.splitext(args.output)[0] + ".txt"
    meta_lines = [
        f"bag_path={bag_path}",
        f"cloud_topic={cloud_topic}",
        f"clock_topic={args.clock_topic}",
        f"trigger_stamp={trigger_stamp:.9f}",
        f"trigger_origin={trigger_origin}",
        f"trigger_mode={'relative' if trigger_relative else 'absolute'}",
        f"mode={args.mode}",
        f"anchor_stamp={anchor_stamp:.9f}",
        f"anchor_index={anchor_index}",
        f"selected_scans={len(selected)}",
        f"output_points={len(merged)}",
        f"frame_id={args.frame_id}",
    ]
    meta_lines.extend([f"selected_stamp_{idx}={stamp:.9f}" for idx, (stamp, _) in enumerate(selected)])
    write_meta(meta_path, meta_lines)
    print(f"wrote {args.output} ({len(merged)} points)")
    print(f"wrote {meta_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
