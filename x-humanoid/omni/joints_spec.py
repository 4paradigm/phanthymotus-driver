"""Single source of truth for X-humanoid Omni (Omni-Ultra, 21-DOF) joints and FSM codes.

Derived directly from the robot's installed configuration:
  - /home/nvidia/data/param/body_hw_config.yaml (robot_type: 15, omni_v1.4.1)
  - env-omni-ultra.yaml (21 actuated joints: 6+6 legs, 1 waist, 4+4 arms)
  - assets/omni-ultra/omni_ultra.xml (kinematic tree & joint limits)
  - hric_msgs/msg/MotionStatus.msg & hric_msgs/srv/SetMotionMode.srv
"""
from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class JointSpec:
    idx: int
    motor_id: int
    name: str
    group: str
    zero_pos: float
    lower: float
    upper: float


# Authoritative 21-joint table in env-omni-ultra.yaml index order.
# Joint names MUST exactly match <joint name="..."> in resource/omni_model.urdf.
OMNI_JOINTS: tuple[JointSpec, ...] = (
    # Left leg (6 DOF)
    JointSpec(0,  51, "hip_pitch_l_joint",      "left_leg",  -0.261799, -2.68781,  2.68781),
    JointSpec(1,  52, "hip_roll_l_joint",       "left_leg",   0.0,      -0.523599, 2.96706),
    JointSpec(2,  53, "hip_yaw_l_joint",        "left_leg",   0.0,      -2.75762,  2.75762),
    JointSpec(3,  54, "knee_pitch_l_joint",     "left_leg",   0.558505,  0.0,      2.87979),
    JointSpec(4,  55, "ankle_pitch_l_joint",    "left_leg",  -0.296706, -0.872665, 0.523599),
    JointSpec(5,  56, "ankle_roll_l_joint",     "left_leg",   0.0,      -0.261799, 0.261799),
    # Right leg (6 DOF)
    JointSpec(6,  61, "hip_pitch_r_joint",      "right_leg", -0.261799, -2.68781,  2.68781),
    JointSpec(7,  62, "hip_roll_r_joint",       "right_leg",  0.0,      -2.96706,  0.523599),
    JointSpec(8,  63, "hip_yaw_r_joint",        "right_leg",  0.0,      -2.75762,  2.75762),
    JointSpec(9,  64, "knee_pitch_r_joint",     "right_leg",  0.558505,  0.0,      2.87979),
    JointSpec(10, 65, "ankle_pitch_r_joint",    "right_leg", -0.296706, -0.872665, 0.523599),
    JointSpec(11, 66, "ankle_roll_r_joint",     "right_leg",  0.0,      -0.261799, 0.261799),
    # Waist (1 DOF)
    JointSpec(12, 31, "waist_yaw_joint",        "waist",      0.0,      -2.70526,  2.70526),
    # Left arm (4 DOF)
    JointSpec(13, 11, "shoulder_pitch_l_joint", "left_arm",   0.0,      -3.14159,  2.70526),
    JointSpec(14, 12, "shoulder_roll_l_joint",  "left_arm",   0.0,      -0.523599, 2.35619),
    JointSpec(15, 13, "shoulder_yaw_l_joint",   "left_arm",   0.0,      -2.61799,  2.61799),
    JointSpec(16, 14, "elbow_pitch_l_joint",    "left_arm",  -0.7,      -2.61799,  0.523599),
    # Right arm (4 DOF)
    JointSpec(17, 21, "shoulder_pitch_r_joint", "right_arm",  0.0,      -3.14159,  2.70526),
    JointSpec(18, 22, "shoulder_roll_r_joint",  "right_arm",  0.0,      -2.35619,  0.523599),
    JointSpec(19, 23, "shoulder_yaw_r_joint",   "right_arm",  0.0,      -2.61799,  2.61799),
    JointSpec(20, 24, "elbow_pitch_r_joint",    "right_arm", -0.7,      -2.61799,  0.523599),
)

MOTOR_ID_TO_SPEC: dict[int, JointSpec] = {j.motor_id: j for j in OMNI_JOINTS}
JOINT_NAME_TO_SPEC: dict[str, JointSpec] = {j.name: j for j in OMNI_JOINTS}
NUM_JOINTS = len(OMNI_JOINTS)


# ── hric_msgs/MotionStatus.walk_mode values ──────────────────────────────────
# Matches common/ros_motion_service.py WalkMode and hric_msgs/msg/MotionStatus.msg.
class WalkMode:
    STOP = 0          # PASSIVE (damping protection, NO balance)
    ZERO = 1          # FIXEDPOSE (PD default stance, NO dynamic balance)
    Z2S = 2           # Transition ZERO -> STAND
    STAND = 3         # Balanced standing (LocoMode standing)
    S2W = 4           # Transition STAND -> WALK
    WALK = 5          # Balanced walking (LocoMode walking)
    START = 6         # Startup / init
    RUN = 7           # RunMode (high-speed running, NOT exposed to Agent)
    STC = 8
    CTS = 9
    KCRAWL = 10
    MCRAWL = 11
    LOCO_PERCEPT = 12
    GETUP_MODE = 13
    CLIMB_BOX = 14


WALK_MODE_NAMES: dict[int, str] = {
    WalkMode.STOP: "passive_stop",
    WalkMode.ZERO: "fixed_pose",
    WalkMode.Z2S: "transition_zero_to_stand",
    WalkMode.STAND: "loco_stand",
    WalkMode.S2W: "transition_stand_to_walk",
    WalkMode.WALK: "loco_walk",
    WalkMode.START: "start",
    WalkMode.RUN: "run_mode",
    WalkMode.STC: "stc",
    WalkMode.CTS: "cts",
    WalkMode.KCRAWL: "kcrawl",
    WalkMode.MCRAWL: "mcrawl",
    WalkMode.LOCO_PERCEPT: "loco_percept",
    WalkMode.GETUP_MODE: "getup_mode",
    WalkMode.CLIMB_BOX: "climb_box",
}

# Modes in which velocity commands on /hric/robot/cmd_vel are safe and balanced
LOCO_BALANCED_MODES: frozenset[int] = frozenset({WalkMode.STAND, WalkMode.WALK})

# Modes in which entering LOCOMODE via SetMotionMode(3) is allowed
ENTER_LOCO_ALLOWED_MODES: frozenset[int] = frozenset({WalkMode.ZERO, WalkMode.RUN})

# Transitional modes where mode switching must be refused
TRANSITIONAL_MODES: frozenset[int] = frozenset({WalkMode.Z2S, WalkMode.S2W})

# Unbalanced / passive states
PASSIVE_MODES: frozenset[int] = frozenset({WalkMode.STOP, WalkMode.START})


# ── hric_msgs/SetMotionMode.srv walk_mode_request values ─────────────────────
# Verified from deploy_omni_sim_real/main.py NAV_MODE_TO_COMMAND and FSM/config/ros_service.yaml.
class SetModeRequest:
    START = 0  # no-op
    STOP = 1   # ONE-WAY irreversible emergency damping latch (requires rl_control restart)
    LOCO = 3   # Enter LocoMode (only honored in AUTO mode from FIXEDPOSE/RUN_MODE)


def walk_mode_name(mode_id: int | None) -> str:
    if mode_id is None:
        return "unknown"
    return WALK_MODE_NAMES.get(int(mode_id), f"unknown({mode_id})")


def walk_mode_description(mode_id: int | None) -> str:
    if mode_id is None:
        return "unknown — no fresh /hric/motion/status received (is rl_control running?)"
    descs = {
        WalkMode.STOP: "PASSIVE damping protection (no balance control; operator must use RC D key to enter FIXEDPOSE)",
        WalkMode.ZERO: "FIXEDPOSE default joint hold (no dynamic balance; ready to enter_loco when AUTO is enabled)",
        WalkMode.Z2S: "transitioning from FIXEDPOSE to LOCOMODE",
        WalkMode.STAND: "LOCOMODE balanced standing (ready for velocity commands when AUTO is enabled)",
        WalkMode.S2W: "transitioning from stand to walk",
        WalkMode.WALK: "LOCOMODE balanced walking",
        WalkMode.START: "initializing",
        WalkMode.RUN: "RUN_MODE high-speed running (reserved; use enter_loco to settle back to LocoMode)",
    }
    return descs.get(int(mode_id), f"unrecognized walk_mode={mode_id}")
