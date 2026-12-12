import math
import unittest

from sim_sensor_contract import (
    REAR_WHEEL_JOINTS,
    quaternion_xyzw_from_wxyz,
    rear_wheel_speed,
    stamp_parts,
)


class SimSensorContractTest(unittest.TestCase):
    def test_wheel_speed_uses_joint_motion(self):
        names = ("steering", *REAR_WHEEL_JOINTS)
        self.assertAlmostEqual(rear_wheel_speed(names, (100, 10, 20)), 0.78)
        self.assertAlmostEqual(rear_wheel_speed(names, (100, 0, 0)), 0.0)
        self.assertAlmostEqual(
            rear_wheel_speed(names, (100, 10, -20), right_sign=-1), 0.78
        )

    def test_invalid_wheel_contract(self):
        with self.assertRaises(ValueError):
            rear_wheel_speed(REAR_WHEEL_JOINTS, (1, 2), wheel_radius_m=0)
        with self.assertRaises(ValueError):
            rear_wheel_speed(REAR_WHEEL_JOINTS, (1, math.nan))
        with self.assertRaises(ValueError):
            rear_wheel_speed(REAR_WHEEL_JOINTS, (1, 2), left_sign=0)

    def test_stamp_and_quaternion(self):
        self.assertEqual(stamp_parts(1.25), (1, 250_000_000))
        with self.assertRaises(ValueError):
            stamp_parts(0)
        self.assertEqual(quaternion_xyzw_from_wxyz((1, 0, 0, 0)), (0, 0, 0, 1))


if __name__ == "__main__":
    unittest.main()
