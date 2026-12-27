"""Q1 body velocity limits in SI units, with no card or driver imports."""

# Software input floors. These are not measured gait thresholds.
MIN_LINEAR_M_S = 0.2
MIN_YAW_RAD_S = 0.2
MAX_VX_M_S, MAX_VY_M_S, MAX_YAW_RAD_S = 0.5, 0.5, 1.0
WATCHDOG_MS = 300
JOINT_NAMES = ("vx", "vy", "vz", "wx", "wy", "wz")
AXIS_UNITS = ("m/s",) * 3 + ("rad/s",) * 3
UPPER = (MAX_VX_M_S, MAX_VY_M_S, 0, 0, 0, MAX_YAW_RAD_S)
LOWER = tuple(-limit for limit in UPPER)


def minimum_magnitudes():
    return MIN_LINEAR_M_S, MIN_LINEAR_M_S, 0, 0, 0, MIN_YAW_RAD_S


def check_deadband(values):
    for axis, value, minimum, unit in zip(JOINT_NAMES, values, minimum_magnitudes(), AXIS_UNITS):
        if 0 < abs(value) < minimum:
            raise ValueError(f"{axis} 非零幅度不得小于驱动下限 {minimum:g} {unit}")
