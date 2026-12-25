"""G1 joint order on rt/lowstate (unused wrist slots remain reserved on G1_23)."""

LEGS = ("hip_pitch", "hip_roll", "hip_yaw", "knee", "ankle_pitch", "ankle_roll")
ARMS = ("shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow",
        "wrist_roll", "wrist_pitch", "wrist_yaw")


def paired(names):
    return tuple(f"{side}_{name}_joint" for side in ("left", "right") for name in names)


NAMES = paired(LEGS) + ("waist_yaw_joint", "waist_roll_joint", "waist_pitch_joint") + paired(ARMS)


def skeleton(joints, quaternion, stamp_ms):
    for joint, name in zip(joints, NAMES):
        joint["name"] = name
    return {"joints": joints, "imu_quat": list(quaternion), "stamp_ms": stamp_ms}
