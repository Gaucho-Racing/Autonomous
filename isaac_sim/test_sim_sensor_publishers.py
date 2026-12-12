"""Exercise message wiring without requiring an Isaac/ROS installation."""

import importlib
import sys
import types
import unittest
from unittest.mock import patch


class Data:
    def __init__(self, values):
        self.values = values

    def numpy(self):
        return self.values


class Vector:
    x = 0.0
    y = 0.0
    z = 0.0


class Quaternion(Vector):
    w = 0.0


class Stamp:
    sec = 0
    nanosec = 0


class Header:
    def __init__(self):
        self.stamp = Stamp()
        self.frame_id = ""


class Imu:
    def __init__(self):
        self.header = Header()
        self.orientation = Quaternion()
        self.orientation_covariance = [0.0] * 9
        self.linear_acceleration_covariance = [0.0] * 9
        self.angular_velocity = Vector()
        self.angular_velocity_covariance = [0.0] * 9


class Pose:
    def __init__(self):
        self.position = Vector()
        self.orientation = Quaternion()


class Twist:
    def __init__(self):
        self.linear = Vector()
        self.angular = Vector()


class Odometry:
    def __init__(self):
        self.header = Header()
        self.child_frame_id = ""
        self.pose = types.SimpleNamespace(pose=Pose(), covariance=[0.0] * 36)
        self.twist = types.SimpleNamespace(twist=Twist(), covariance=[0.0] * 36)


class Publisher:
    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(message)


class Node:
    def __init__(self):
        self.publishers = {}

    def create_publisher(self, message_type, topic, depth):
        publisher = Publisher()
        self.publishers[topic] = publisher
        return publisher

    def get_logger(self):
        return types.SimpleNamespace(error=lambda message: None,
                                     warning=lambda message: None)

    def destroy_node(self):
        pass


class Vehicle:
    dof_names = ["Wheel__Upright__Rear_Left", "Wheel__Upright__Rear_Right"]

    def __init__(self, path):
        self.position = [0.0, 0.0, 0.0]
        self.rates = [10.0, 10.0]

    def is_physics_tensor_entity_valid(self):
        return True

    def get_world_poses(self):
        return Data([self.position]), Data([[1.0, 0.0, 0.0, 0.0]])

    def get_velocities(self):
        return Data([[1.0, 0.0, 0.0]]), Data([[0.0, 0.0, 0.1]])

    def get_dof_velocities(self):
        return Data([self.rates])


class SimSensorPublishersTest(unittest.TestCase):
    def test_common_stamps_and_independent_sources(self):
        node = Node()
        rclpy = types.ModuleType("rclpy")
        rclpy.init = lambda args=None: None
        rclpy.create_node = lambda name: node
        rclpy.shutdown = lambda: None
        nav_msgs = types.ModuleType("nav_msgs")
        nav_msgs_msg = types.ModuleType("nav_msgs.msg")
        nav_msgs_msg.Odometry = Odometry
        sensor_msgs = types.ModuleType("sensor_msgs")
        sensor_msgs_msg = types.ModuleType("sensor_msgs.msg")
        sensor_msgs_msg.Imu = Imu
        isaacsim = types.ModuleType("isaacsim")
        core = types.ModuleType("isaacsim.core")
        experimental = types.ModuleType("isaacsim.core.experimental")
        prims = types.ModuleType("isaacsim.core.experimental.prims")
        prims.Articulation = Vehicle
        modules = {
            "rclpy": rclpy, "nav_msgs": nav_msgs,
            "nav_msgs.msg": nav_msgs_msg, "sensor_msgs": sensor_msgs,
            "sensor_msgs.msg": sensor_msgs_msg, "isaacsim": isaacsim,
            "isaacsim.core": core, "isaacsim.core.experimental": experimental,
            "isaacsim.core.experimental.prims": prims,
        }
        with patch.dict(sys.modules, modules):
            sys.modules.pop("sim_sensor_publishers", None)
            module = importlib.import_module("sim_sensor_publishers")
            sensors = module.SimSensorPublishers("/World/Leatherback", 0.052, 1, 1)
            sensors.publish(1.25)
            sensors.publish(1.25)  # A duplicate simulation tick is not a sample.
            self.assertEqual(len(sensors.imu_pub.messages), 1)
            self.assertEqual(len(sensors.wheel_pub.messages), 1)
            self.assertEqual(len(sensors.reference_pub.messages), 1)
            messages = [pub.messages[-1] for pub in
                        (sensors.imu_pub, sensors.wheel_pub, sensors.reference_pub)]
            self.assertEqual({(m.header.stamp.sec, m.header.stamp.nanosec)
                              for m in messages}, {(1, 250_000_000)})
            self.assertEqual(messages[0].header.frame_id, "base_link")
            self.assertEqual(messages[1].child_frame_id, "base_link")
            self.assertEqual(messages[2].header.frame_id, "sim_world")
            self.assertAlmostEqual(messages[1].twist.twist.linear.x, 0.52, delta=0.2)
            self.assertEqual(messages[2].pose.pose.position.x, 0.0)
            sensors.vehicle.position[0] = 9.0
            sensors.vehicle.rates = [0.0, 0.0]
            sensors.publish(1.5)
            self.assertEqual(sensors.reference_pub.messages[-1].pose.pose.position.x, 9.0)
            self.assertAlmostEqual(sensors.wheel_pub.messages[-1].twist.twist.linear.x,
                                   0.0, delta=0.2)
            sensors.close()
            sys.modules.pop("sim_sensor_publishers", None)


if __name__ == "__main__":
    unittest.main()
