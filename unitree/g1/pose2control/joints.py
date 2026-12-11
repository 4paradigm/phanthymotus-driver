"""G1 upper-body target contract shared by target producers and the actuator."""

ARM_AXES = ("shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow", "wrist_roll")
ARM_NAMES = {side: tuple(f"{side}_{axis}_joint" for axis in ARM_AXES)
             for side in ("left", "right")}
JOINTS = ("waist_yaw_joint", *ARM_NAMES["left"], *ARM_NAMES["right"])
G1_MOTORS = (12, 15, 16, 17, 18, 19, 22, 23, 24, 25, 26)
TARGET_SCHEMA = "motus.vision2pose.joint_targets/1"
