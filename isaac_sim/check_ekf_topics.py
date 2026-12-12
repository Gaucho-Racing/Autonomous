#!/usr/bin/env python3
"""Check live Isaac EKF sensor stamps, frames, and basic message contracts."""

import argparse
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu


def stamp_key(message):
    stamp = message.header.stamp
    return stamp.sec, stamp.nanosec


def validate(topic, message):
    stamp = stamp_key(message)
    if stamp == (0, 0):
        raise AssertionError(f"{topic}: zero sensor timestamp")
    if topic == "/sim/imu":
        if message.header.frame_id != "base_link":
            raise AssertionError("IMU frame is not base_link")
        if message.angular_velocity_covariance[8] <= 0:
            raise AssertionError("IMU yaw-rate variance missing")
    elif topic == "/sim/wheel/odom":
        if message.child_frame_id != "base_link":
            raise AssertionError("wheel child frame is not base_link")
        if message.twist.covariance[0] <= 0:
            raise AssertionError("wheel speed variance missing")
    elif topic == "/sim/ground_truth/odom":
        if message.header.frame_id != "sim_world" or \
                message.child_frame_id != "base_link":
            raise AssertionError("reference frame contract broken")
    elif topic == "/localization/ekf/odom":
        if message.header.frame_id != "odom" or \
                message.child_frame_id != "base_link":
            raise AssertionError("EKF frame contract broken")
    return stamp


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--with-ekf", action="store_true")
    parser.add_argument("--timeout", type=float, default=15.0)
    args = parser.parse_args()
    if args.timeout <= 0:
        parser.error("--timeout must be positive")

    topics = {
        "/sim/imu": Imu,
        "/sim/wheel/odom": Odometry,
        "/sim/ground_truth/odom": Odometry,
    }
    if args.with_ekf:
        topics["/localization/ekf/odom"] = Odometry
    received = {topic: set() for topic in topics}
    failures = []
    rclpy.init()
    node = rclpy.create_node("autonomousgr_ekf_topic_check")
    subscriptions = []
    try:
        for topic, message_type in topics.items():
            def callback(message, topic_name=topic):
                try:
                    received[topic_name].add(validate(topic_name, message))
                except AssertionError as error:
                    failures.append(str(error))

            subscriptions.append(node.create_subscription(
                message_type, topic, callback, qos_profile_sensor_data
            ))
        deadline = time.monotonic() + args.timeout
        while time.monotonic() < deadline and not failures:
            rclpy.spin_once(node, timeout_sec=0.2)
            if all(received.values()) and set.intersection(*received.values()):
                common = max(set.intersection(*received.values()))
                print(f"EKF sensor contract OK; common stamp={common}")
                return
        if failures:
            raise RuntimeError(failures[0])
        missing = [topic for topic, stamps in received.items() if not stamps]
        raise RuntimeError(f"Missing topics or common stamp: {missing or list(topics)}")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
