import math
from types import SimpleNamespace as S
import unittest

from export_ekf_bag import pose_row, wheel_row


class ExportEkfBagTest(unittest.TestCase):
    def test_pose_and_wheel_rows_use_header_stamp(self):
        q = S(w=math.cos(math.pi / 4), x=0, y=0,
              z=math.sin(math.pi / 4))
        message = S(
            header=S(stamp=S(sec=2, nanosec=500_000_000), frame_id="sim_world"),
            pose=S(pose=S(position=S(x=3, y=4), orientation=q)),
            twist=S(twist=S(linear=S(x=1.2)), covariance=[0.04] + [0] * 35),
        )
        stamp, x, y, yaw, frame = pose_row(message)
        self.assertEqual((stamp, x, y, frame), (2.5, 3, 4, "sim_world"))
        self.assertAlmostEqual(yaw, math.pi / 2)
        self.assertEqual(wheel_row(message), (2.5, 1.2, 0.04))


if __name__ == "__main__":
    unittest.main()
