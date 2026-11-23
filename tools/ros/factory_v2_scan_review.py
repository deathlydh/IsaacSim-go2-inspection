"""Export a Factory V2 rosbag scan and matching TF for selected Kit waypoint samples.

Run with ROS 2 Humble sourced. Output CSV contains the received ROS rays in
lidar_link and odom, plus Isaac world coordinates from the matching Kit sample.
"""
import argparse
import csv
import json
import math
from pathlib import Path

import rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage


def stamp_ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def rotate(q, p):
    x, y, z, w = q.x, q.y, q.z, q.w
    a, b, c = p
    tx, ty, tz = 2 * (y*c - z*b), 2 * (z*a - x*c), 2 * (x*b - y*a)
    return (a + w*tx + y*tz - z*ty,
            b + w*ty + z*tx - x*tz,
            c + w*tz + x*ty - y*tx)


def transform(t, p):
    x, y, z = rotate(t.rotation, p)
    return x + t.translation.x, y + t.translation.y, z + t.translation.z


def read_records(bag, stamps):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id="sqlite3"),
                rosbag2_py.ConverterOptions("", ""))
    reader.set_filter(rosbag2_py.StorageFilter(topics=["/scan", "/tf", "/tf_static"]))
    scans, poses, mount, counts = {}, {}, None, dict.fromkeys(("/scan", "/tf", "/tf_static"), 0)
    first, last = None, None
    while reader.has_next():
        topic, raw, received = reader.read_next()
        counts[topic] += 1
        if topic == "/scan":
            first = received if first is None else first
            last = received
            scan = deserialize_message(raw, LaserScan)
            stamp = stamp_ns(scan.header.stamp)
            if stamp in stamps:
                scans[stamp] = scan
        else:
            for tf in deserialize_message(raw, TFMessage).transforms:
                frames = tf.header.frame_id, tf.child_frame_id
                stamp = stamp_ns(tf.header.stamp)
                if topic == "/tf" and frames == ("odom", "base_link") and stamp in stamps:
                    poses[stamp] = tf.transform
                elif topic == "/tf_static" and frames == ("base_link", "lidar_link"):
                    mount = tf.transform
    if mount is None or not stamps.issubset(scans) or not stamps.issubset(poses):
        raise RuntimeError(f"Bag lacks matched scan/TF records: scans {stamps-scans.keys()}, "
                           f"poses {stamps-poses.keys()}, static TF available={mount is not None}")
    duration = (last - first) / 1e9 if first is not None and last > first else 0
    return scans, poses, mount, {"messages": counts, "scan_receive_span_s": duration,
                                 "scan_hz_wall": (counts["/scan"]-1) / duration if duration else None}


def export(destination, sample, scan, pose, mount):
    if scan.header.frame_id != "lidar_link" or len(scan.ranges) != len(sample["ranges_m"]):
        raise ValueError("Unexpected ROS scan frame or beam count")
    world = sample["world_from_lidar"]
    for lidar_r, kit_r in zip(scan.ranges, sample["ranges_m"]):
        if (math.isfinite(lidar_r) != (kit_r is not None)
                or kit_r is not None and abs(lidar_r-kit_r) > 1e-5):
            raise ValueError("Received ROS scan differs from the timestamp-matched Kit sample")
    with destination.open("w", newline="", encoding="utf-8") as file:
        writer = csv.writer(file)
        writer.writerow(["angle_rad", "range_m", "lidar_x_m", "lidar_y_m",
                         "odom_x_m", "odom_y_m", "world_x_m", "world_y_m", "kit_hit_prim"])
        for i, distance in enumerate(scan.ranges):
            if not math.isfinite(distance):
                continue
            angle = scan.angle_min + scan.angle_increment * i
            p = (distance * math.cos(angle), distance * math.sin(angle), 0)
            odom = transform(pose, transform(mount, p))
            xy = [offset + sum(axis * value for axis, value in zip(row, p))
                  for offset, row in zip(world["translation_m"], world["rotation"])]
            writer.writerow([angle, distance, *p[:2], *odom[:2], *xy[:2], sample["collision_paths"][i]])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag", type=Path)
    parser.add_argument("samples", type=Path, nargs="+")
    args = parser.parse_args()
    samples = {path: json.loads(path.read_text(encoding="utf-8")) for path in args.samples}
    stamps = {sample["stamp_ns"] for sample in samples.values()}
    scans, poses, mount, summary = read_records(args.bag, stamps)
    for path, sample in samples.items():
        stamp = sample["stamp_ns"]
        destination = path.with_suffix(".csv")
        export(destination, sample, scans[stamp], poses[stamp], mount)
        print(destination)
    summary["frame_chain"] = "odom -> base_link -> lidar_link"
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
