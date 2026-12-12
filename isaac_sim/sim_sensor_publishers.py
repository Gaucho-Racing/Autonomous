"""Isaac-only ROS publishers for wheel motion, yaw gyro, and pose reference."""

import math
import random

import rclpy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from isaacsim.core.experimental.prims import Articulation

from sim_sensor_contract import (
    REAR_WHEEL_JOINTS,
    quaternion_xyzw_from_wxyz,
    rear_wheel_speed,
    stamp_parts,
)


class SimSensorPublishers:
    def __init__(self, robot_prim, wheel_radius_m, left_sign, right_sign):
        rclpy.init(args=None)
        self.node = rclpy.create_node("autonomousgr_sim_sensors")
        self.vehicle = Articulation(robot_prim)
        self.wheel_radius_m = wheel_radius_m
        self.left_sign = left_sign
        self.right_sign = right_sign
        self.joint_names = self.vehicle.dof_names
        self.wheels_available = all(
            name in self.joint_names for name in REAR_WHEEL_JOINTS
        )
        if not self.wheels_available:
            self.node.get_logger().error(
                "Rear wheel DOFs missing; wheel measurement will not publish"
            )
        self.imu_pub = self.node.create_publisher(Imu, "/sim/imu", 10)
        self.wheel_pub = self.node.create_publisher(
            Odometry, "/sim/wheel/odom", 10
        )
        self.reference_pub = self.node.create_publisher(
            Odometry, "/sim/ground_truth/odom", 10
        )
        self.random = random.Random(17)
        self.last_time = 0.0
        self.warned_physics = False

    def publish(self, sim_time):
        if not math.isfinite(sim_time) or sim_time <= self.last_time:
            return
        if not self.vehicle.is_physics_tensor_entity_valid():
            if not self.warned_physics:
                self.node.get_logger().warning("Vehicle physics state not ready")
                self.warned_physics = True
            return
        seconds, nanoseconds = stamp_parts(sim_time)
        positions, orientations = self.vehicle.get_world_poses()
        linear_velocities, angular_velocities = self.vehicle.get_velocities()
        position = positions.numpy()[0]
        orientation = orientations.numpy()[0]  # Isaac uses wxyz.
        linear = linear_velocities.numpy()[0]
        angular = angular_velocities.numpy()[0]
        if not all(math.isfinite(float(value)) for value in
                   (*position, *orientation, *linear, *angular)):
            return
        qx, qy, qz, qw = quaternion_xyzw_from_wxyz(orientation)

        # This is a simulated body yaw gyro, not a root-pose heading update.
        # The estimator receives only its angular rate, with fixed-seed noise.
        imu = Imu()
        imu.header.stamp.sec = seconds
        imu.header.stamp.nanosec = nanoseconds
        imu.header.frame_id = "base_link"
        imu.orientation.w = 1.0
        imu.orientation_covariance[0] = -1.0  # Orientation unavailable.
        imu.linear_acceleration_covariance[0] = -1.0
        imu.angular_velocity.z = float(angular[2]) + 0.005 + \
            self.random.gauss(0.0, 0.01)
        imu.angular_velocity_covariance[8] = 0.01 ** 2
        self.imu_pub.publish(imu)

        if self.wheels_available:
            joint_rates = self.vehicle.get_dof_velocities().numpy()[0]
            try:
                speed = rear_wheel_speed(
                    self.joint_names, joint_rates, self.wheel_radius_m,
                    self.left_sign, self.right_sign
                )
            except ValueError:
                speed = None
            if speed is not None:
                wheel = Odometry()
                wheel.header.stamp.sec = seconds
                wheel.header.stamp.nanosec = nanoseconds
                wheel.header.frame_id = "sim_wheel"
                wheel.child_frame_id = "base_link"
                wheel.twist.twist.linear.x = speed + self.random.gauss(0.0, 0.05)
                wheel.twist.covariance[0] = 0.05 ** 2
                for axis in (0, 7, 14, 21, 28, 35):
                    wheel.pose.covariance[axis] = 1e6
                self.wheel_pub.publish(wheel)

        # Independent pose reference comes from the physics root pose and
        # velocity. It does not use the wheel-rate or EKF messages.
        reference = Odometry()
        reference.header.stamp.sec = seconds
        reference.header.stamp.nanosec = nanoseconds
        reference.header.frame_id = "sim_world"
        reference.child_frame_id = "base_link"
        reference.pose.pose.position.x = float(position[0])
        reference.pose.pose.position.y = float(position[1])
        reference.pose.pose.position.z = float(position[2])
        reference.pose.pose.orientation.x = qx
        reference.pose.pose.orientation.y = qy
        reference.pose.pose.orientation.z = qz
        reference.pose.pose.orientation.w = qw
        yaw = math.atan2(2.0 * (qw * qz + qx * qy),
                         1.0 - 2.0 * (qy * qy + qz * qz))
        reference.twist.twist.linear.x = (
            math.cos(yaw) * float(linear[0]) +
            math.sin(yaw) * float(linear[1])
        )
        reference.twist.twist.linear.y = (
            -math.sin(yaw) * float(linear[0]) +
            math.cos(yaw) * float(linear[1])
        )
        reference.twist.twist.angular.z = float(angular[2])
        self.reference_pub.publish(reference)
        self.last_time = sim_time

    def close(self):
        self.node.destroy_node()
        rclpy.shutdown()
