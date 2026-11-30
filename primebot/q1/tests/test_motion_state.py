"""Local motion-state contract tests; no ROS, DDS, RPC or robot connection."""
import copy
import json
import math
import sys
import unittest
from pathlib import Path
from types import ModuleType, SimpleNamespace
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from motion_state import MotionStateCard, motion_state_payload, orientation_estimate
from preset_postures import BASIC_POSTURES, MOTIONS, PRESETS
from preset_robot import orientation_details


NOW = 1000.0
ALL_ACTIONS = set(BASIC_POSTURES) | set(PRESETS) | set(MOTIONS) | {"reset"}
STANDING_ACTIONS = ALL_ACTIONS - {"stand_up"}


def fresh_snapshot():
    """Worker-format sample from an upright, ready whole-body-control mode."""
    return {
        "connection_state": "ready", "actuator_enabled": True,
        "request_in_progress": False,
        "sample": {
            "observed_at": NOW,
            "common": (NOW - .125, {
                "action": {"value": 1005, "description": "BIPED_WHOLE_BODY_CTRL",
                           "status": 100, "switch_ready": True},
                "is_fallen": False, "is_lifted": False, "is_moving": False,
                "fsm_state": 2, "form_state": 1, "task_id": 123,
                "motion_name": "WAVE", "player_state": 2, "current_steps": 7,
                "reported_roll_pitch_yaw_rad": [0., 0., .1],
            }),
            "posture": {
                "upright": True, "classification": "upright", "label": "直立朝向",
                "source": "/torso_imu_orientation", "age_s": .125,
                "frame_id": "q1_imu_state",
                "quaternion_xyzw": [0., 0., 0., 1.],
                "roll_pitch_yaw_rad": [0., 0., 0.], "ground_contact_confirmed": None,
            },
            "services": {name: True for name in
                         ("GetMcAction", "SetMcAction", "SetMcPresetMotion", "SetMcMotion")},
        },
    }


class MotionStatePayloadTests(unittest.TestCase):
    def assert_available(self, data, expected):
        self.assertEqual(set(data["action_readiness"]), ALL_ACTIONS)
        self.assertCountEqual(data["available_actions"], expected)
        for name, condition in data["action_readiness"].items():
            self.assertIs(condition["can_request"], name in expected, name)
            self.assertTrue(condition["label"], name)
            self.assertTrue(condition["message"], name)

    def test_fresh_data_preserves_telemetry_without_claiming_rpc_or_completion(self):
        snapshot = fresh_snapshot()
        original = copy.deepcopy(snapshot)
        with patch("motion_state.time.time", return_value=1234.5):
            data = motion_state_payload(snapshot, NOW + .25)
        self.assertEqual(data["state"], "live")
        self.assertIs(data["fresh"], True)
        self.assertEqual(data["timestamp_ms"], 1234500)
        self.assertEqual(data["posture"]["classification"], "upright")
        self.assertEqual(data["posture"]["quaternion_xyzw"], [0., 0., 0., 1.])
        self.assertIsNone(data["posture"]["ground_contact_confirmed"])
        self.assertEqual(data["posture"]["age_s"], .375)
        self.assertEqual(data["workmode"]["age_s"], .375)
        self.assertEqual(data["workmode"]["code"], 1005)
        self.assertEqual(data["workmode"]["status_name"], "运行中")
        self.assertIs(data["workmode"]["switch_ready"], True)
        self.assertEqual(data["motion"]["task_id"], 123)
        self.assertEqual(data["motion"]["motion_name"], "WAVE")
        self.assertEqual(data["motion"]["player_state_name"], "PLAYING")
        self.assertEqual(data["motion"]["current_steps"], 7)
        self.assertIs(data["assessment"]["rpc_verified"], False)
        self.assertIs(data["assessment"]["requires_execution_recheck"], True)
        self.assertIs(data["assessment"]["execution_confirmed"], False)
        self.assert_available(data, STANDING_ACTIONS)
        self.assertEqual(snapshot, original)  # Aging must not alter the shared cache.
        json.dumps(data, allow_nan=False)

    def test_waiting_for_first_sample_never_offers_actions(self):
        for snapshot in (None, {}, {"sample": None}, {"sample": {}}):
            with self.subTest(snapshot=snapshot):
                data = motion_state_payload(snapshot, NOW)
                self.assertEqual(data["state"], "waiting")
                self.assertIs(data["fresh"], False)
                self.assertEqual(data["posture"]["classification"], "unknown")
                self.assertIsNone(data["workmode"]["code"])
                self.assert_available(data, set())

    def test_native_state_missing_stale_or_future_disables_every_action(self):
        for stamp in (None, NOW - .501, NOW + .001):
            with self.subTest(stamp=stamp):
                snapshot = fresh_snapshot()
                sample = snapshot["sample"]
                sample["common"] = None if stamp is None else (stamp, sample["common"][1])
                data = motion_state_payload(snapshot, NOW)
                self.assertEqual(data["state"], "stale")
                self.assertIs(data["workmode"]["fresh"], False)
                self.assertIsNone(data["workmode"]["code"])
                self.assertIsNone(data["workmode"]["switch_ready"])
                self.assertIsNone(data["motion"]["task_id"])
                self.assertIsNone(data["motion"]["is_moving"])
                self.assertIs(data["posture"]["fresh"], True)
                self.assert_available(data, set())

    def test_posture_missing_stale_or_future_disables_posture_dependent_actions(self):
        for age in (None, .501, -.001):
            with self.subTest(age=age):
                snapshot = fresh_snapshot()
                snapshot["sample"]["posture"]["age_s"] = age
                data = motion_state_payload(snapshot, NOW)
                self.assertEqual(data["state"], "stale")
                self.assertIs(data["fresh"], False)
                self.assertEqual(data["posture"]["classification"], "unknown")
                self.assertIsNone(data["posture"]["upright"])
                self.assertNotIn("quaternion_xyzw", data["posture"])
                self.assertIs(data["workmode"]["fresh"], True)
                # The actuator's reset requires native readiness, not an IMU pose.
                self.assert_available(data, {"reset"})
        for posture in (None, {}, {"upright": None, "age_s": 0}):
            with self.subTest(posture=posture):
                snapshot = fresh_snapshot()
                snapshot["sample"]["posture"] = posture
                data = motion_state_payload(snapshot, NOW)
                self.assertEqual(data["posture"]["classification"], "unknown")
                self.assert_available(data, {"reset"})

    def test_cached_frame_is_reaged_at_the_half_second_boundary(self):
        snapshot = fresh_snapshot()
        at_limit = motion_state_payload(snapshot, NOW + .375)
        self.assertIs(at_limit["fresh"], True)
        self.assert_available(at_limit, STANDING_ACTIONS)
        expired = motion_state_payload(snapshot, NOW + .376)
        self.assertIs(expired["fresh"], False)
        self.assert_available(expired, set())
        stopped = motion_state_payload(snapshot, NOW + 10)
        self.assertEqual(stopped["services"], {})
        self.assert_available(stopped, set())

    def test_stale_service_discovery_is_cleared_even_with_fresh_native_state(self):
        snapshot = fresh_snapshot()
        snapshot["sample"]["observed_at"] = NOW - .501
        data = motion_state_payload(snapshot, NOW)
        self.assertIs(data["workmode"]["fresh"], True)
        self.assertIs(data["posture"]["fresh"], False)
        self.assertEqual(data["services"], {})
        self.assert_available(data, set())

    def test_future_observation_is_not_fresh(self):
        snapshot = fresh_snapshot()
        snapshot["sample"]["observed_at"] = NOW + .001
        data = motion_state_payload(snapshot, NOW)
        self.assertIs(data["fresh"], False)
        self.assertEqual(data["services"], {})
        self.assert_available(data, set())

    def test_each_unavailable_service_blocks_only_its_dependent_actions(self):
        blocked_by = {
            "GetMcAction": ALL_ACTIONS, "SetMcAction": ALL_ACTIONS,
            "SetMcPresetMotion": set(PRESETS) | {"reset"},
            "SetMcMotion": set(MOTIONS),
        }
        for service, blocked in blocked_by.items():
            for value in (False, None, 1, "missing"):
                with self.subTest(service=service, value=value):
                    snapshot = fresh_snapshot()
                    services = snapshot["sample"]["services"]
                    if value == "missing":
                        del services[service]
                    else:
                        services[service] = value
                    data = motion_state_payload(snapshot, NOW)
                    self.assert_available(data, STANDING_ACTIONS - blocked)
                    for name in blocked:
                        self.assertIn("服务不可用", data["action_readiness"][name]["message"])

    def test_reset_service_requirement_follows_current_mode(self):
        for mode in (1002, 1003, 1005):
            with self.subTest(mode=mode):
                snapshot = fresh_snapshot()
                snapshot["sample"]["common"][1]["action"]["value"] = mode
                snapshot["sample"]["services"]["SetMcPresetMotion"] = False
                data = motion_state_payload(snapshot, NOW)
                self.assertIs(data["action_readiness"]["reset"]["can_request"], mode != 1005)

    def test_connection_disabled_actuator_and_busy_request_block_every_action(self):
        cases = (("connection_state", "initializing", "连接尚未就绪"),
                 ("connection_state", "unavailable", "连接尚未就绪"),
                 ("actuator_enabled", False, "动作卡已停止"),
                 ("actuator_enabled", None, "动作卡已停止"),
                 ("request_in_progress", True, "请求正在处理"))
        for key, value, reason in cases:
            with self.subTest(key=key, value=value):
                snapshot = fresh_snapshot()
                snapshot[key] = value
                data = motion_state_payload(snapshot, NOW)
                self.assertIs(data["fresh"], True)  # Telemetry and permission are distinct.
                self.assert_available(data, set())
                for condition in data["action_readiness"].values():
                    self.assertIn(reason, condition["message"])

    def test_switching_protection_and_unknown_lift_or_motion_block_requests(self):
        for section, key, value in (("action", "status", 200),
                                    ("action", "switch_ready", False),
                                    ("action", "value", 2),
                                    ("native", "is_lifted", True),
                                    ("native", "is_lifted", None),
                                    ("native", "is_moving", True),
                                    ("native", "is_moving", None)):
            with self.subTest(key=key, value=value):
                snapshot = fresh_snapshot()
                native = snapshot["sample"]["common"][1]
                (native["action"] if section == "action" else native)[key] = value
                self.assert_available(motion_state_payload(snapshot, NOW), set())

    def test_ground_recovery_preserves_zero_mode_and_does_not_claim_completion(self):
        snapshot = fresh_snapshot()
        native = snapshot["sample"]["common"][1]
        native["action"].update(value=0, description="BIPED_GROUND_POSE")
        native["is_fallen"] = True
        snapshot["sample"]["posture"].update(upright=False, classification="horizontal")
        data = motion_state_payload(snapshot, NOW)
        self.assertEqual(data["workmode"]["code"], 0)
        self.assertEqual(data["workmode"]["name"], "BIPED_GROUND_POSE")
        self.assertEqual(data["posture"]["classification"], "horizontal")
        self.assertIs(data["assessment"]["execution_confirmed"], False)
        self.assert_available(data, {"stand_up", "store_default"})


class OrientationEstimateTests(unittest.TestCase):
    def pose(self, quaternion):
        return {"quaternion_xyzw": quaternion, "fresh": True,
                "source": "/torso_imu_orientation", "frame_id": "q1_imu_state"}

    def test_principal_body_orientations(self):
        half = math.sqrt(.5)
        cases = (([0, 0, 0, 1], "upright", [0, 0, -1]),
                 ([0, -half, 0, half], "supine", [-1, 0, 0]),
                 ([0, half, 0, half], "prone", [1, 0, 0]),
                 ([half, 0, 0, half], "side_lying", [0, -1, 0]),
                 ([-half, 0, 0, half], "side_lying", [0, 1, 0]),
                 ([1, 0, 0, 0], "inverted", [0, 0, 1]))
        for q, expected, gravity in cases:
            with self.subTest(expected=expected, q=q):
                result = orientation_estimate(self.pose(q))
                self.assertEqual(result["classification"], expected)
                for actual, target in zip(result["gravity_body_xyz"], gravity):
                    self.assertAlmostEqual(actual, target)
                self.assertEqual(result["source_kind"], "driver_inferred")
                self.assertIs(result["physical_state_confirmed"], False)

    def test_heading_quaternion_sign_and_scale_do_not_swap_supine_and_prone(self):
        for pitch, expected in ((-math.pi/2, "supine"), (math.pi/2, "prone")):
            for yaw in (0, math.pi/2, math.pi, -math.pi/2):
                # Independent yaw-about-world-Z followed by body pitch.
                sy, cy = math.sin(yaw/2), math.cos(yaw/2)
                sp, cp = math.sin(pitch/2), math.cos(pitch/2)
                for scale in (1, -1, 3):
                    q = [scale*v for v in (-sy*sp, cy*sp, sy*cp, cy*cp)]
                    with self.subTest(pitch=pitch, yaw=yaw, scale=scale):
                        self.assertEqual(orientation_estimate(self.pose(q))["classification"], expected)

    def test_ambiguous_diagonal_is_unknown_instead_of_forcing_a_pose(self):
        q = [0, math.sin(math.pi/8), 0, math.cos(math.pi/8)]
        result = orientation_estimate(self.pose(q))
        self.assertEqual(result["classification"], "unknown")
        self.assertIn("分类边界", result["reason"])

    def test_unknown_source_frame_and_expired_data_do_not_receive_pose_labels(self):
        for field, value in (("source", "/unverified/imu"), ("frame_id", "other_imu"),
                             ("frame_id", None), ("fresh", False)):
            pose = self.pose([0, -math.sqrt(.5), 0, math.sqrt(.5)])
            pose[field] = value
            result = orientation_estimate(pose)
            self.assertEqual(result["classification"], "unknown")
            self.assertIsNone(result["gravity_body_xyz"])
        pose = self.pose([0, 0, 0, 1])
        pose["source"] = "/aima/hal/imu/state"
        self.assertEqual(orientation_estimate(pose)["classification"], "upright")

    def test_invalid_quaternion_returns_serializable_unknown(self):
        for q in (None, [], [0, 0, 1], [0, 0, 0, 0], [False, 0, 0, 1],
                  ["0", 0, 0, 1], [float("nan"), 0, 0, 1],
                  [float("inf"), 0, 0, 1], [1e308]*4):
            with self.subTest(q=q):
                result = orientation_estimate(self.pose(q))
                self.assertEqual(result["classification"], "unknown")
                json.dumps(result, allow_nan=False)

    def test_display_threshold_does_not_relax_actuator_upright_guard(self):
        pitch = math.radians(40)
        q = SimpleNamespace(x=0., y=math.sin(pitch/2), z=0., w=math.cos(pitch/2))
        snapshot = fresh_snapshot()
        snapshot["sample"]["posture"].update(orientation_details(q))
        data = motion_state_payload(snapshot, NOW)
        self.assertEqual(data["posture"]["orientation_estimate"]["classification"], "upright")
        self.assertIs(data["posture"]["upright"], False)  # Original >0.85 guard remains.
        for action in (*PRESETS, *MOTIONS, "lie_face_up", "lie_face_down"):
            self.assertIs(data["action_readiness"][action]["can_request"], False, action)
        self.assertIs(data["action_readiness"]["stand_up"]["can_request"], True)

    def test_folded_remains_unknown_for_every_mode_and_orientation(self):
        for mode in (1, 1001, 1002, 1008, 1009, 1010):
            for pitch in (-math.pi/2, 0, math.pi/2):
                snapshot = fresh_snapshot()
                snapshot["sample"]["common"][1]["action"]["value"] = mode
                q = SimpleNamespace(x=0., y=math.sin(pitch/2), z=0., w=math.cos(pitch/2))
                snapshot["sample"]["posture"].update(orientation_details(q))
                data = motion_state_payload(snapshot, NOW)
                self.assertEqual(data["posture"]["folded"]["state"], "unknown")
                self.assertIsNone(data["posture"]["folded"]["confirmed"])
                self.assertIs(data["posture"]["orientation_estimate"]["physical_state_confirmed"], False)

    def test_provenance_and_expiry_are_explicit(self):
        snapshot = fresh_snapshot()
        data = motion_state_payload(snapshot, NOW)
        self.assertEqual(data["posture"]["provenance"]["quaternion_xyzw"], "robot_reported")
        self.assertEqual(data["posture"]["provenance"]["classification"], "driver_inferred")
        self.assertEqual(data["workmode"]["source_kind"], "robot_reported")
        self.assertEqual(data["motion"]["source_kind"], "robot_reported")
        self.assertEqual(data["assessment"]["readiness_source"], "driver_precheck")
        expired = motion_state_payload(snapshot, NOW + .376)
        self.assertEqual(expired["posture"]["orientation_estimate"]["classification"], "unknown")
        self.assertIsNone(expired["posture"]["orientation_estimate"]["gravity_body_xyz"])
        self.assertEqual(expired["posture"]["folded"]["state"], "unknown")
        self.assertEqual(expired["available_actions"], [])


class MotionStateCardTests(unittest.TestCase):
    def setUp(self):
        # Substitute the ROS boundary before construction; no ROS installation
        # is imported. The shared card exposes only the passive snapshot API.
        self.node = Mock(spec_set=["create_publisher", "create_timer", "destroy_node"])
        self.publisher = self.node.create_publisher.return_value
        self.presets = Mock(spec_set=["motion_snapshot"])
        self.ros = SimpleNamespace(ctx_core=object(), executor_core=Mock(spec_set=["add_node"]))
        modules = {name: ModuleType(name) for name in
                   ("rclpy", "rclpy.node", "std_msgs", "std_msgs.msg")}
        self.node_factory = Mock(return_value=self.node)
        modules["rclpy.node"].Node = self.node_factory
        modules["std_msgs.msg"].String = SimpleNamespace
        with patch.dict(sys.modules, modules):
            self.card = MotionStateCard("test_q1", self.ros, self.presets)
        self.card.latest = fresh_snapshot()

    def test_card_declares_a_readonly_sensor_on_the_core_topic(self):
        definition = self.card.get_tool()
        self.assertEqual(definition["name"], "motion_state")
        self.assertEqual(definition["type"], "sensor")
        self.assertIs(definition["multiInstance"], False)
        self.assertEqual(definition["inputSchema"]["properties"], {})
        self.assertEqual(definition["topic_out"],
                         [{"topic": "/test_q1/motion/state", "format": "data/json"}])
        self.node_factory.assert_called_once_with("test_q1_motion_state", context=self.ros.ctx_core)
        self.ros.executor_core.add_node.assert_called_once_with(self.node)
        self.assertEqual(self.presets.mock_calls, [])

    def test_canvas_dispatch_reads_cache_without_rpc_or_starting_worker(self):
        with patch("motion_state.time.monotonic", return_value=NOW), \
                patch("motion_state.threading.Thread") as reader:
            for action in ("start", "stop", "info", "status", "motion_state"):
                result = self.card.dispatch(action, {})
                self.assertEqual(result["state"], "idle" if action == "stop" else "running")
                self.assertEqual(result["data"]["state"], "live")
            self.assertIsNone(self.card.dispatch("wave", {}))
            reader.assert_not_called()
        self.assertEqual(self.presets.mock_calls, [])
        self.node.create_timer.assert_not_called()
        self.assertFalse(self.card.stopping.is_set())

    def test_publisher_reages_cache_and_stops_publishing_after_shutdown(self):
        with patch("motion_state.time.monotonic", return_value=NOW + 1):
            self.card._publish()
        self.publisher.publish.assert_called_once()
        data = json.loads(self.publisher.publish.call_args.args[0].data)
        self.assertEqual(data["state"], "stale")
        self.assertEqual(data["available_actions"], [])
        self.assertEqual(self.presets.mock_calls, [])
        self.card.stop()
        self.card._publish()
        self.publisher.publish.assert_called_once()

    def test_reader_uses_only_passive_snapshot_and_clears_cache_after_error(self):
        for failure in (False, True):
            with self.subTest(failure=failure):
                self.card.stopping.clear()
                self.presets.reset_mock()
                self.presets.motion_snapshot.return_value = fresh_snapshot()
                self.presets.motion_snapshot.side_effect = RuntimeError("worker offline") if failure else None
                with patch.object(self.card.stopping, "wait", side_effect=lambda _: self.card.stopping.set()):
                    self.card._read()
                self.presets.motion_snapshot.assert_called_once_with()
                self.assertEqual(len(self.presets.mock_calls), 1)
                data = motion_state_payload(self.card.latest, NOW)
                if failure:
                    self.assertEqual(data["connection_state"], "unavailable")
                    self.assertEqual(data["message"], "worker offline")
                    self.assertEqual(data["available_actions"], [])
                else:
                    self.assertEqual(data["state"], "live")

    def test_driver_lifecycle_starts_one_reader_and_cancels_it_on_shutdown(self):
        with patch("motion_state.threading.Thread") as reader:
            self.card.start()
            self.card.start()
            reader.assert_called_once()
            reader.return_value.start.assert_called_once_with()
            self.node.create_timer.assert_called_once_with(.5, self.card._publish)
            self.card.stop()
            self.card.stop()
            self.assertTrue(self.card.stopping.is_set())
            self.node.create_timer.return_value.cancel.assert_called_once_with()
            reader.return_value.join.assert_called_once_with(timeout=4)
            self.node.destroy_node.assert_called_once_with()
        self.assertEqual(self.presets.mock_calls, [])


if __name__ == "__main__":
    unittest.main()
