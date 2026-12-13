#!/usr/bin/env python3
"""Export stamped ROS 2 odometry bag topics for the C++ evaluator."""

import argparse
import csv
import math
from pathlib import Path


def stamp_seconds(message):
    stamp = message.header.stamp
    return stamp.sec + stamp.nanosec * 1e-9


def pose_row(message):
    q = message.pose.pose.orientation
    yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                     1.0 - 2.0 * (q.y * q.y + q.z * q.z))
    position = message.pose.pose.position
    return (stamp_seconds(message), position.x, position.y, yaw,
            message.header.frame_id)


def wheel_row(message):
    return (stamp_seconds(message), message.twist.twist.linear.x,
            message.twist.covariance[0])


def write_rows(path, header, rows):
    with path.open("w", newline="", encoding="utf-8") as output:
        writer = csv.writer(output)
        writer.writerow(header)
        for stamp in sorted(rows):
            writer.writerow(rows[stamp])


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("bag", help="ROS 2 bag directory")
    parser.add_argument("output", help="output CSV directory")
    parser.add_argument("--storage-id", default="sqlite3")
    parser.add_argument("--orb-topic", default="")
    args = parser.parse_args()

    from rclpy.serialization import deserialize_message
    import rosbag2_py
    from rosidl_runtime_py.utilities import get_message

    topics = {
        "/sim/ground_truth/odom": ("reference.csv", pose_row),
        "/localization/ekf/odom": ("ekf.csv", pose_row),
        "/sim/wheel/odom": ("wheel.csv", wheel_row),
    }
    if args.orb_topic:
        topics[args.orb_topic] = ("orb.csv", pose_row)
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=args.bag,
                                          storage_id=args.storage_id),
                rosbag2_py.ConverterOptions("", ""))
    type_map = {topic.name: topic.type
                for topic in reader.get_all_topics_and_types()}
    missing = [topic for topic in topics if topic not in type_map]
    if missing:
        raise RuntimeError(f"bag lacks required topic(s): {missing}")
    for topic in topics:
        if type_map[topic] != "nav_msgs/msg/Odometry":
            raise RuntimeError(f"{topic} is not nav_msgs/msg/Odometry")
    rows = {topic: {} for topic in topics}
    while reader.has_next():
        topic, data, _ = reader.read_next()
        if topic not in topics:
            continue
        message = deserialize_message(data, get_message(type_map[topic]))
        row = topics[topic][1](message)
        if not math.isfinite(row[0]) or row[0] <= 0:
            raise RuntimeError(f"{topic} has invalid header timestamp")
        # EKF may publish twice at one IMU stamp, after propagation and after
        # wheel correction. Retain the latest recorded state for that stamp.
        rows[topic][row[0]] = row
    for topic, samples in rows.items():
        if not samples:
            raise RuntimeError(f"bag contains no messages on {topic}")
    output = Path(args.output)
    output.mkdir(parents=True, exist_ok=True)
    for topic, (filename, make_row) in topics.items():
        header = ("stamp_sec", "speed_mps", "variance_mps2") if \
            make_row is wheel_row else \
            ("stamp_sec", "x_m", "y_m", "yaw_rad", "frame_id")
        write_rows(output / filename, header, rows[topic])
        print(f"{topic}: {len(rows[topic])} unique stamps -> {filename}")


if __name__ == "__main__":
    main()
