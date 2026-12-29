"""A read-only subscriber has no actuator client, even on error paths."""
import json
import time
import unittest
from unittest.mock import MagicMock, Mock, patch

from common.control.navi_preview import NaviPreview, ros_subscription

TOPIC = "/actucore/navi/cmd"


class SubscriptionTests(unittest.TestCase):
    def connect(self, outcome):
        self.node = Mock()
        self.nodes = []

        def add(node):
            if outcome == "refuse":
                return False
            if outcome == "missing":
                return None
            self.nodes.append(node)
            if outcome == "wake_error":
                raise RuntimeError("wake failed after registration")
            return outcome == "accepted" or None

        self.executor = Mock(add_node=add, remove_node=self.nodes.remove, get_nodes=lambda: self.nodes)
        with patch.dict("sys.modules", {
            "rclpy.node": Mock(Node=Mock(return_value=self.node)),
            "rclpy.qos": Mock(), "std_msgs.msg": Mock(),
        }):
            return ros_subscription(self.executor)(TOPIC, Mock())

    def test_failed_or_incomplete_registration_never_leaks_a_node(self):
        for outcome in ("refuse", "missing", "wake_error"):
            with self.subTest(outcome=outcome):
                with self.assertRaises(RuntimeError):
                    self.connect(outcome)
                self.assertEqual([], self.nodes)
                self.node.destroy_node.assert_called_once_with()

    def test_registration_tracks_membership_with_either_return_convention(self):
        for outcome in ("accepted", "implicit"):
            with self.subTest(outcome=outcome):
                close = self.connect(outcome)
                self.assertEqual([self.node], self.nodes)
                close()
                self.assertEqual([], self.nodes)
                self.node.destroy_node.assert_called_once_with()

    def test_failed_registration_keeps_unconfirmed_cleanup_isolated(self):
        nodes = []
        node = Mock()
        node.destroy_node.side_effect = [RuntimeError(), None]

        def fail_after_insert(value):
            nodes.append(value)
            raise RuntimeError("wake failed")

        executor = Mock(add_node=fail_after_insert, remove_node=nodes.remove, get_nodes=lambda: nodes)
        subscribe = Mock(wraps=ros_subscription(executor))
        card = NaviPreview("test", subscribe=subscribe, feedback=dict)
        with patch.dict("sys.modules", {
            "rclpy.node": Mock(Node=Mock(return_value=node)),
            "rclpy.qos": Mock(), "std_msgs.msg": Mock(),
        }):
            for _ in range(2):
                self.assertEqual("error", card.dispatch("start", {"input_topic": TOPIC})["state"])
        subscribe.assert_called_once()
        self.assertEqual([], nodes)
        self.assertEqual("error", card.dispatch("info", {})["state"])
        self.assertEqual("idle", card.dispatch("stop", {})["state"])
        self.assertEqual(2, node.destroy_node.call_count)

    def test_remove_wake_error_after_detach_releases_the_handle(self):
        close = self.connect("accepted")

        def remove(node):
            self.nodes.remove(node)
            raise RuntimeError("executor wake failed")

        self.executor.remove_node = remove
        second_close = Mock()
        card = NaviPreview("test", subscribe=Mock(side_effect=[close, second_close]), feedback=dict)
        self.assertEqual("ready", card.dispatch("start", {"input_topic": TOPIC})["state"])
        self.assertEqual("idle", card.dispatch("stop", {})["state"])
        self.assertEqual([], self.nodes)
        self.node.destroy_node.assert_called_once_with()
        self.assertEqual("ready", card.dispatch("start", {"input_topic": "/other"})["state"])
        card.stop()
        second_close.assert_called_once_with()
        self.node.destroy_node.assert_called_once_with()

    def test_destroy_wake_error_requires_proof_from_the_node_handle(self):
        class InvalidHandle(Exception):
            pass

        close = self.connect("accepted")
        self.node.handle = MagicMock()
        self.node.destroy_node.side_effect = RuntimeError("already destroyed")
        with patch.dict("sys.modules", {"rclpy.exceptions": Mock(InvalidHandle=InvalidHandle)}):
            with self.assertRaises(RuntimeError):
                close()  # The error text alone is no proof.
            self.node.handle.__enter__.side_effect = InvalidHandle()
            close()
        self.assertEqual([], self.nodes)

    def test_retry_does_not_repeat_completed_teardown_steps(self):
        close = self.connect("accepted")
        self.node.destroy_node.side_effect = [False, None]
        with self.assertRaises(RuntimeError):
            close()
        self.assertEqual([], self.nodes)
        close()
        self.assertEqual(2, self.node.destroy_node.call_count)

        close = self.connect("accepted")
        self.executor.remove_node = Mock(side_effect=RuntimeError("still registered"))
        with self.assertRaises(RuntimeError):
            close()
        self.assertEqual([self.node], self.nodes)
        self.executor.remove_node = Mock(return_value=None)
        with self.assertRaises(RuntimeError):  # No exception, but still registered.
            close()
        self.executor.remove_node = self.nodes.remove
        close()
        self.assertEqual([], self.nodes)
        self.node.destroy_node.assert_called_once_with()


class PreviewTests(unittest.TestCase):
    def test_canvas_owns_wiring_and_agent_uses_a_separate_preview_resource(self):
        schema = self.card.get_tool()["inputSchema"]
        self.assertEqual(1, schema["properties"]["input_topics"]["maxItems"])
        self.assertEqual(schema["x-resource"], ["base_preview"])
        self.assertEqual(set(schema["properties"]["action"]["enum"]),
                         {"start", "stop", "pause", "resume", "info"})
        actions = schema["x-action-params"]
        self.assertEqual(set(actions), {"pause", "resume", "info"})
        for action in actions.values():
            self.assertEqual(action["params"], [])
            self.assertEqual(action.get("required", []), [])

    def test_subscription_timeout_diagnoses_initialization_without_exposing_payload(self):
        self.listen.side_effect = TimeoutError("private detail")
        result = self.card.dispatch("start", {"input_topic": TOPIC})
        self.assertEqual(result["state"], "error")
        self.assertIn("初始化超时", result["message"])
        self.assertNotIn("private detail", result["message"])
        self.assertEqual(self.card.dispatch("info", {})["topic_in"], [])

    def setUp(self):
        self.now = 1700000000000
        for name, value in (
            ("time_ns", lambda: self.now * 1000000), ("time", lambda: self.now / 1000),
            ("monotonic", lambda: self.now / 1000),
        ):
            fake = patch.object(time, name, value)
            fake.start()
            self.addCleanup(fake.stop)
        self.listen = Mock(return_value=Mock())
        self.card = NaviPreview("test", subscribe=self.listen, feedback=dict, lateral=True)
        self.addCleanup(self.card.stop)

    def start(self):
        result = self.card.dispatch("start", {"input_topic": TOPIC, "input_topics": [TOPIC]})
        self.assertEqual("ready", result["state"])
        self.assertTrue(result["ok"])
        self.assertTrue(result["control_interface"]["dry_run"])
        self.assertEqual([{"topic": TOPIC, "format": "control/velocity"}], result["topic_in"])
        self.now += 1
        self.receive = self.listen.call_args.args[1]

    def info(self):
        return self.card.dispatch("info", {})

    def frame(self, seq=1, **changes):
        return json.dumps(dict({"schema": "motus.control/1", "source": "mcp__actucore__navi",
                                "stamp_ms": self.now, "obs_stamp_ms": self.now, "seq": seq,
                                "ttl_ms": 200, "mode": "twist", "dof": 6,
                                "values": [.25, -.2, 0, 0, 0, .6]}, **changes))

    def test_wiring_and_no_motion_switch(self):
        for args in ({}, {"input_topics": [TOPIC, TOPIC]}, {"input_topic": TOPIC, "input_topics": ["/b"]},
                     {"input_topic": "bad topic"}, {"input_topic": TOPIC, "dry_run": False}):
            self.assertEqual("error", self.card.dispatch("start", args)["state"])
        self.listen.assert_not_called()
        self.start()
        self.assertEqual("error", self.card.dispatch("config", {"dry_run": False})["state"])
        self.assertFalse(self.info()["physical_output"])
        self.assertEqual("error", self.card.dispatch("start", {"input_topic": "/other"})["state"])
        self.listen.assert_called_once()

    def test_limits_sequence_and_zero(self):
        self.start()
        self.receive(self.frame())
        self.assertEqual([.1, -.1, 0, 0, 0, .15], self.info()["preview"])
        self.receive(self.frame(2, values=[0, 0, 0, 0, 0, .5]))
        self.assertEqual([0, 0, 0, 0, 0, .3], self.info()["preview"])
        self.receive(self.frame(3, values=[0]*6))
        self.assertFalse(any(self.info()["preview"]))
        self.receive(self.frame(2))
        self.assertEqual(3, self.info()["accepted"])
        self.assertEqual(1, self.info()["dropped"])
        self.assertEqual(0, self.info()["rejected"])

    def test_network_drops_neither_erase_nor_renew_the_last_valid_preview(self):
        self.start()
        self.now += 250
        self.receive(self.frame(3))
        previous = self.info()["preview"]
        self.assertTrue(any(previous))
        self.now += 50
        self.receive(self.frame(3))
        self.receive(self.frame(2))
        old = self.now - 220
        self.receive(self.frame(4, stamp_ms=old, obs_stamp_ms=old))
        state = self.info()
        self.assertEqual(previous, state["preview"])
        self.assertEqual((1, 3, 0), (state["accepted"], state["dropped"], state["rejected"]))
        self.assertIn("expired", state["last_drop_reason"])
        self.now += 151
        self.assertFalse(any(self.info()["preview"]))
        self.receive(self.frame(4))
        self.assertTrue(any(self.info()["preview"]))
        self.receive(self.frame(5, frame_id="map"))
        self.assertEqual(1, self.info()["rejected"])
        self.assertFalse(any(self.info()["preview"]))
        self.card.dispatch("stop", {})
        self.start()
        self.assertEqual((0, ""), (self.info()["dropped"], self.info()["last_drop_reason"]))

    def test_reject_before_clamping(self):
        self.start()
        self.receive(self.frame(source="untrusted_sender"))
        self.assertIn("mcp__actucore__navi", self.info()["reason"])
        self.assertNotIn("untrusted_sender", self.info()["reason"])
        for change in ({"source": "mcp__actucore__navi_head"}, {"schema": "bad"},
                       {"obs_stamp_ms": None}, {"stamp_ms": 2000},
                       {"ttl_ms": 301}, {"frame": "map"}, {"seq": -1},
                       {"values": [1, 0, 0, 0, 0, 0]}, {"values": [float("nan")] * 6},
                       {"values": [True] * 6}, {"values": [10**400] * 6}):
            self.receive(self.frame(**change))
        self.receive("{")
        self.assertEqual(13, self.info()["rejected"])
        self.receive(self.frame(obs_stamp_ms=1))
        self.assertEqual(1, self.info()["dropped"])
        self.assertIn("observation", self.info()["last_drop_reason"])
        self.assertFalse(any(self.info()["preview"]))

    def test_advertised_ttl_covers_the_core_watchdog_and_rejects_overruns(self):
        self.start()
        rate = self.info()["control_interface"]["rate"]
        self.assertEqual(300, rate["watchdog_ms"])
        self.assertEqual(rate["watchdog_ms"], rate["max_command_ttl_ms"])
        self.receive(self.frame(ttl_ms=rate["max_command_ttl_ms"]))
        self.assertEqual(1, self.info()["accepted"])
        self.receive(self.frame(2, ttl_ms=rate["max_command_ttl_ms"] + 1))
        self.assertEqual(1, self.info()["rejected"])
        self.assertFalse(any(self.info()["preview"]))
        self.assertFalse(self.info()["physical_output"])

    def test_conflicting_metadata_and_explicit_single_base_group(self):
        self.start()
        desc = self.info()["control_interface"]
        for extra in ({"frame_id": "odom"}, {"frame": "base_link", "frame_id": "map"},
                      {"control_interface": {**desc, "frame_id": "map"}},
                      {"units": {"linear": "cm/s", "angular": "deg/s"}},
                      {"joint_names": list(reversed(desc["joint_names"]))}):
            with self.subTest(extra=extra):
                self.receive(self.frame(1, **extra))
                self.assertFalse(any(self.info()["preview"]))
        self.assertEqual(5, self.info()["rejected"])
        self.assertEqual([{"name": "base", "offset": 0, "count": 6, "resource": "base"}],
                         desc["groups"])
        self.receive(self.frame(1, control_interface=desc))
        self.assertEqual(1, self.info()["accepted"])

    def test_velocity_units_without_optional_time_and_explicit_conflicts(self):
        self.start()
        units = {"linear": "m/s", "angular": "rad/s"}
        for bad in (None, {}, "m/s", {"linear": "m/s"}, {**units, "time": "ms"},
                    {**units, "angular": "deg/s"}, {**units, "angle": "deg"}):
            self.receive(self.frame(units=bad))
        self.assertEqual(7, self.info()["rejected"])
        self.receive(self.frame(1, units=units))
        self.receive(self.frame(2, control_interface={"units": units}))
        self.receive(self.frame(3, groups=[{"resource": "base", "units": units}]))
        self.assertEqual(3, self.info()["accepted"])
        self.receive(self.frame(4, control_interface={"units": {**units, "time": "ms"}}))
        self.assertFalse(any(self.info()["preview"]))
        self.assertEqual(8, self.info()["rejected"])

    def test_primary_head_yaw_cannot_replace_a_base_preview(self):
        self.start()
        yaw = [0, 0, 0, 0, 0, .25]
        self.receive(self.frame(1, values=yaw))  # Untagged legacy base.
        self.assertEqual(.15, self.info()["preview"][5])
        # Port 0 can carry head-only yaw on /cmd with the regular Navi source.
        self.receive(self.frame(2, values=yaw, format="control/head_velocity", resource="head"))
        rejected = self.info()
        self.assertEqual((1, 1), (rejected["accepted"], rejected["rejected"]))
        self.assertFalse(any(rejected["preview"]))
        self.assertFalse(rejected["physical_output"])
        # Rejected targets must not advance the base sequence.
        self.receive(self.frame(2, values=yaw, format="control/velocity", resource="base"))
        self.assertEqual(2, self.info()["accepted"])
        self.assertEqual(.15, self.info()["preview"][5])

    def test_resource_and_format_must_agree_on_message_echo_and_group(self):
        self.start()
        base = {"resource": "base", "format": "control/velocity"}
        desc = self.info()["control_interface"]
        group = {**desc["groups"][0], "unit": "m/s", "mode": "twist"}
        conflicts = (
            {"resource": "head"}, {"format": "control/head_velocity"},
            {"resource": "arm"}, {"format": None},
            {"groups": [{**group, "resource": "head"}]},
            {"groups": [{**group, "name": "head"}]},
            {"groups": [{**group, "format": "control/head_velocity"}]},
            {"groups": [{**group, "count": 5}]},
            {"groups": [group, {"resource": "head"}]},
            {"groups": ["head"]},
        )
        for conflict in conflicts:
            for location in ("message", "echo"):
                with self.subTest(conflict=conflict, location=location):
                    message, echo = dict(base), {**desc, **base}
                    (message if location == "message" else echo).update(conflict)
                    self.receive(self.frame(1, control_interface=echo, **message))
                    self.assertFalse(any(self.info()["preview"]))
        self.assertEqual(2 * len(conflicts), self.info()["rejected"])
        self.assertEqual(0, self.info()["accepted"])
        self.receive(self.frame(1, **base, control_interface={**desc, **base, "groups": [group]}))
        self.receive(self.frame(2, resource="base"))
        self.receive(self.frame(3, format="control/velocity"))
        self.assertEqual(3, self.info()["accepted"])

    def test_expiry_before_successor_and_watchdog_escalation(self):
        self.start()
        self.receive(self.frame())
        self.now += 201
        self.receive(self.frame(2))
        self.assertEqual(.1, self.info()["preview"][0])
        for _ in range(7):
            self.now += 301
            self.assertFalse(any(self.info()["preview"]))
        self.receive(self.frame(3, obs_stamp_ms=self.now - 490))
        self.assertTrue(any(self.info()["preview"]))
        self.now += 11
        self.assertFalse(any(self.info()["preview"]))

    def test_pause_stop_restart_and_queued_callback(self):
        self.start()
        old = self.receive
        frame = self.frame()
        self.card.dispatch("pause", {})
        old(frame)
        self.now += 10
        self.card.dispatch("resume", {})
        old(frame)
        self.assertEqual(0, self.info()["accepted"])
        self.card.dispatch("stop", {})
        self.listen.return_value.assert_called_once()
        self.start()
        old(self.frame())
        self.assertEqual(0, self.info()["accepted"])
        self.receive(self.frame())
        self.assertEqual(1, self.info()["accepted"])
        self.card.stop()
        self.assertEqual("error", self.card.dispatch("start", {"input_topic": TOPIC})["state"])

    def test_resume_preserves_sequence_guard_at_the_inclusive_boundary(self):
        self.start()
        self.receive(self.frame())
        self.card.dispatch("pause", {})
        self.card.dispatch("resume", {})
        self.receive(self.frame())
        self.assertFalse(any(self.info()["preview"]))
        self.assertEqual(1, self.info()["accepted"])
        self.receive(self.frame(2))
        self.assertEqual(2, self.info()["accepted"])

    def test_resume_rejects_older_stamp_even_with_new_seq_but_accepts_boundary(self):
        self.start()
        self.receive(self.frame())
        delayed = self.frame(2)
        self.card.dispatch("pause", {})
        self.now += 1
        self.card.dispatch("resume", {})
        self.receive(delayed)
        state = self.info()
        self.assertIn("predates", state["reason"])
        self.assertFalse(any(state["preview"]))
        self.assertEqual((1, 1, 0), (state["accepted"], state["rejected"], state["dropped"]))
        self.receive(self.frame(2))
        self.assertEqual(2, self.info()["accepted"])

    def test_failure_to_release_blocks_start_and_retains_cleanup(self):
        self.start()
        close = self.listen.return_value
        close.side_effect = [RuntimeError(), False, None]
        for _ in range(2):
            self.assertEqual("error", self.card.dispatch("stop", {})["state"])
            self.assertEqual("error", self.info()["state"])
            self.assertEqual("error", self.card.dispatch("start", {"input_topic": TOPIC})["state"])
            self.listen.assert_called_once()
        self.assertEqual("idle", self.card.dispatch("stop", {})["state"])
        self.assertEqual(3, close.call_count)
        close.side_effect = None
        self.start()
        close.return_value = False
        self.assertIn("1/3", self.card.dispatch("stop", {})["message"])

    def test_unconfirmed_close_is_bounded_and_blocks_all_new_subscriptions(self):
        self.start()
        self.receive(self.frame())
        close = self.listen.return_value
        close.side_effect = RuntimeError("already destroyed")
        for attempt in (1, 2, 3):
            failure = self.card.dispatch("stop", {})
            self.assertIn(f"{attempt}/3", failure["message"])
            self.assertEqual("error", failure["state"])
            self.assertEqual(attempt < 3, "stop" in failure["message"])
            self.receive(self.frame(2))
            info = self.info()
            self.assertEqual("error", info["state"])
            self.assertEqual(failure["message"], info["reason"])
            self.assertFalse(info["topic_in"])
            self.assertFalse(any(info["preview"]))
            self.assertEqual(1, info["accepted"])
        self.assertIn("重启驱动", failure["message"])
        for action in ("stop", "start", "pause", "resume", "stop"):
            blocked = self.card.dispatch(action, {"input_topic": "/other"})
            self.assertEqual(failure, blocked)
        self.card.stop()
        self.listen.assert_called_once()
        self.assertEqual(3, close.call_count)

    def test_lost_handshake_also_limits_cleanup_and_blocks_rewiring(self):
        close = Mock(return_value=False)
        self.listen.side_effect = lambda topic, receive: (receive(None), close)[1]
        self.assertEqual("error", self.card.dispatch("start", {"input_topic": TOPIC})["state"])
        for _ in range(5):
            self.assertEqual("error", self.card.dispatch("stop", {})["state"])
        self.assertEqual(3, close.call_count)
        self.assertIn("重启驱动", self.info()["reason"])
        self.assertEqual("error", self.card.dispatch("start", {"input_topic": TOPIC})["state"])
        self.listen.assert_called_once()

    def test_lost_during_subscription_handshake(self):
        close = Mock()
        self.listen.side_effect = lambda topic, receive: (receive(None), close)[1]
        self.assertEqual("error", self.card.dispatch("start", {"input_topic": TOPIC})["state"])
        self.assertFalse(self.info()["topic_in"])
        close.assert_called_once()

    def test_transport_loss_invalidates_wiring_until_restarted(self):
        self.start()
        self.receive(self.frame())
        self.receive(None)
        self.assertEqual("error", self.info()["state"])
        self.assertFalse(self.info()["ok"])
        self.assertFalse(self.info()["topic_in"])
        self.assertFalse(any(self.info()["preview"]))
        self.card.dispatch("stop", {})
        self.start()

    def test_subscription_failure_and_invalid_feedback(self):
        self.listen.side_effect = RuntimeError
        self.assertEqual("error", self.card.dispatch("start", {"input_topic": TOPIC})["state"])
        self.assertEqual("idle", self.info()["state"])
        self.card._feedback = lambda: {"vx": float("inf")}
        self.assertFalse(self.info()["feedback"]["available"])
