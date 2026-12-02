import math
import threading
import time
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

from agibot.A3.device import ARM_JOINTS, RESOURCE_DIR
from common.control.kinematics import ArmChain


RIGHT = ARM_JOINTS["right"]
SEED = (-0.60, -0.35, -0.15, 0.95, 0.10, 0.30, 0.0)
POSE = (0.45537797, -0.41057236, -0.04931151,
        0.78107481, 0.55127171, -0.21491537, -0.19958214)
RIGHT_MIN = (-1.0, -1.0, -1.0, 0.30, -0.8, -0.4, -0.7)
RIGHT_MAX = (-0.15, 0.05, 0.65, 1.55, 0.65, 0.8, 0.7)
WAIST = {"waist_yaw_joint": 0.0, "waist_roll_joint": 0.0, "waist_pitch_joint": 0.0}


class TabletopMotionTests(unittest.TestCase):
    def test_a3_model_reaches_observed_goal_and_lifts(self):
        from agibot.A3.tabletop_motion import GraspPlanner

        urdf = str(RESOURCE_DIR / "a3_ultra.urdf")
        planner = GraspPlanner(urdf, RIGHT, {
            "workspace_torso_min_m": [0.3, -0.6, -0.10],
            "workspace_torso_max_m": [0.6, -0.25, 0.15],
            "right_arm_min_rad": RIGHT_MIN,
            "right_arm_max_rad": RIGHT_MAX,
            "palm_orientation_torso_xyzw": POSE[3:],
            "clearance_torso_z_m": -0.13,
            "approach_m": 0.035,
            "lift_m": 0.06,
        })
        segments = planner.plan(POSE[:3], SEED, WAIST, threading.Event())
        self.assertEqual([name for name, _ in segments], ["approach", "descend", "lift"])
        chain = ArmChain(urdf, tip_link="right_hand_palm_Link", joint_names=RIGHT)
        q_grasp = segments[1][1][-1]
        q_lift = segments[2][1][-1]
        # Torso origin is [-0.02, 0, 0.005] at zero waist angles in A3's URDF.
        self.assertLess(math.dist(chain.forward(q_grasp, WAIST)[:3],
                                  [0.43537797, -0.41057236, -0.04431151]), 0.003)
        self.assertLess(math.dist(chain.forward(q_lift, WAIST)[:3],
                                  [0.43537797, -0.41057236, 0.01568849]), 0.003)
        flattened = [SEED] + [point for _, segment in segments for point in segment]
        self.assertLessEqual(max(max(abs(a - b) for a, b in zip(left, right))
                                 for left, right in zip(flattened, flattened[1:])), 0.004)
        with self.assertRaisesRegex(ValueError, "工作范围"):
            planner.plan([2, -0.4, 0], SEED, WAIST, threading.Event())

    def test_arm_stream_has_fourteen_names_and_closure_precedes_lift(self):
        from agibot.A3 import tabletop_motion

        left = [0] * 7
        hand_names = [f"right_joint_{index}" for index in range(10)]
        hand_moves = True
        groups = {
            "arm_state": {"name": ARM_JOINTS["left"] + RIGHT, "position": [*left, *SEED]},
            "waist_state": {"name": list(WAIST), "position": list(WAIST.values())},
            "hand_state": {"name": hand_names, "position": [0] * 10},
        }
        arm_commands = []
        hand_commands = []

        def publish(channel, positions, **args):
            if channel == "arm_command_pub":
                self.assertEqual(list(positions), ARM_JOINTS["left"] + RIGHT)
                arm_commands.append(tuple(positions[name] for name in RIGHT))
                groups["arm_state"]["position"] = list(positions.values())
            if channel == "hand_command_pub":
                self.assertEqual(args["frame_id"], "O10Hand")
                hand_commands.append(tuple(positions.values()))
                if hand_moves:
                    groups["hand_state"]["position"] = list(positions.values())

        clock = [0.0]
        modes = [0.0]

        def wait(delay):
            clock[0] += delay
            modes[0] = clock[0]

        cancel = SimpleNamespace(is_set=lambda: False, wait=wait)
        nodes = SimpleNamespace(publish_joint_command=publish)
        motion = tabletop_motion.A3GraspMotion(nodes, {}, "", ARM_JOINTS, Mock())
        motion._feedback = lambda: groups
        lifted = (*SEED[:-1], 0.02)
        segments = [("approach", [SEED]), ("descend", [SEED]), ("lift", [lifted])]
        with patch.object(tabletop_motion.time, "monotonic", side_effect=lambda: clock[0]):
            result = motion._execute(segments, SEED, left, list(WAIST.values()), hand_names,
                                     [0] * 10, [0] * 10, [300] * 10, 1.0, cancel,
                                     threading.Lock(), 10, modes)
            self.assertEqual(result["state"], "motion_completed")
            self.assertIsNone(result["grasp_verified"])
            self.assertEqual(hand_commands[arm_commands.index(lifted) - 1], (300,) * 10)
            hand_moves = False
            groups["arm_state"]["position"] = [*left, *SEED]
            groups["hand_state"]["position"] = [0] * 10
            arm_commands.clear()
            with self.assertRaisesRegex(ValueError, "未观测到 O10Hand 合拢"):
                motion._execute(segments, SEED, left, list(WAIST.values()), hand_names,
                                [0] * 10, [0] * 10, [300] * 10, 1.0, cancel,
                                threading.Lock(), 10, modes)
            self.assertNotIn(lifted, arm_commands)

    def test_legacy_sustained_joint_output_takes_precedence(self):
        from agibot.A3.tabletop_motion import A3GraspMotion

        nodes = SimpleNamespace(_joint_output_lock=threading.RLock(), _joint_hold_count=1)
        gate = Mock()
        motion = A3GraspMotion(nodes, {}, "", ARM_JOINTS, gate)
        result = motion.run("bottle", POSE[:3], threading.Event(), Mock(), threading.Lock())
        self.assertEqual(result["state"], "busy")
        gate.assert_not_called()

    def test_stale_clear_estop_does_not_authorize_motion(self):
        from agibot.A3.tabletop_motion import A3GraspMotion

        nodes = SimpleNamespace(
            lock=threading.Lock(), values={"estop": {"grasp_estop_clear": True}},
            _grasp_estop_at=time.monotonic() - 10,
        )
        motion = A3GraspMotion(nodes, {}, "", ARM_JOINTS, Mock())
        with self.assertRaisesRegex(ValueError, "缺少新鲜的急停状态"):
            motion._feedback()
