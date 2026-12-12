"""Small, Isaac-independent conversions for simulated EKF sensor messages."""

import math


REAR_WHEEL_JOINTS = (
    "Wheel__Upright__Rear_Left",
    "Wheel__Upright__Rear_Right",
)
WHEEL_RADIUS_M = 0.052


def stamp_parts(sim_time):
    """Return a nonzero ROS stamp in seconds and nanoseconds."""
    if not math.isfinite(sim_time) or sim_time <= 0.0:
        raise ValueError("simulation time must be positive and finite")
    seconds = math.floor(sim_time)
    nanoseconds = round((sim_time - seconds) * 1_000_000_000)
    if nanoseconds == 1_000_000_000:
        seconds += 1
        nanoseconds = 0
    return seconds, nanoseconds


def rear_wheel_speed(joint_names, joint_rates, wheel_radius_m=WHEEL_RADIUS_M,
                     left_sign=1, right_sign=1):
    """Convert measured rear joint angular rates to longitudinal m/s.

    Joint rates are actual physics state, never Ackermann requested speed.
    Sign factors are explicit because the Leatherback asset's joint axes need
    qualification on the target Isaac build.
    """
    if not math.isfinite(wheel_radius_m) or wheel_radius_m <= 0.0:
        raise ValueError("wheel radius must be positive and finite")
    if left_sign not in (-1, 1) or right_sign not in (-1, 1):
        raise ValueError("wheel signs must be +1 or -1")
    if len(joint_names) != len(joint_rates):
        raise ValueError("joint names and rates differ in length")
    rates = []
    for name, sign in zip(REAR_WHEEL_JOINTS, (left_sign, right_sign)):
        index = joint_names.index(name)
        rate = float(joint_rates[index])
        if not math.isfinite(rate):
            raise ValueError("rear wheel joint rate is not finite")
        rates.append(sign * rate)
    return wheel_radius_m * sum(rates) / 2.0


def quaternion_xyzw_from_wxyz(values):
    if len(values) != 4 or not all(math.isfinite(float(v)) for v in values):
        raise ValueError("invalid world quaternion")
    w, x, y, z = values
    return float(x), float(y), float(z), float(w)
