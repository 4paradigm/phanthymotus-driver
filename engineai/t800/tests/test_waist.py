import math
import sys
import threading
import time
import types
import unittest
from contextlib import ExitStack
from unittest.mock import Mock, patch

from test_device_contract import CONFIG, FakeRos, load_device
from test_device_contract import JointMotionPlanState as Feedback


class WaistTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.device = load_device()

    def setUp(self):
        from main import T800DeviceBundle

        plugins = {k: {"enabled": True} for k in ("state", "joint_plan", "safety", "waist")}
        plugins["waist"]["motion_enabled"] = True
        with patch.dict(sys.modules, {"device": self.device}):
            self.bundle = T800DeviceBundle(dict(CONFIG, plugins=plugins), "robot", FakeRos())
            import waist
        self.waist = waist
        self.card = next(p for p in self.bundle._plugins if isinstance(p, waist.WaistPlugin))
        self.state = self.card.state
        self.plan = self.card.planner
        self.done = threading.Event()
        self.reports = []

        def report(ident, status, result, tool):
            self.reports.append((ident, status, result, tool))
            self.done.set()
            return True

        patches = ExitStack()
        self.addCleanup(patches.close)
        patches.enter_context(patch.object(waist, "_t800_acp_notify", report))
        patches.enter_context(patch.object(waist, "_t800_acp_status", return_value={"configured": True}))
        self.timing = patches.enter_context(ExitStack())
        self.timing.enter_context(patch.object(waist, "SETTLE_S", 0.04))
        self.timing.enter_context(patch.object(waist, "STOP_TIMEOUT_S", 0.25))
        self.bundle.start_all()
        self.addCleanup(self.bundle.stop_all)
        self.assertFalse(self.bundle._startup_errors)
        self.refresh_state()
        self.call("start")

    def refresh_state(self):
        self.state._set("motion_state", {"current_motion_task": "lower_body_balance"})
        self.state._set("battery", {"enabled": True, "error_code": 0})
        self.state._set("imu", {"rpy_rad": [0.0] * 3, "angular_velocity_rad_s": [0.0] * 3})
        self.state._set("motor_health", {"enabled": [1] * 25, "offline": [0] * 25, "error_code": [0] * 25})
        self.sample(0)

    def sample(self, angle, speed=0, stamp=0):
        positions, velocities = [0.0] * 25, [0.0] * 25
        positions[12] = math.radians(angle)
        velocities[12] = speed
        header = types.SimpleNamespace(stamp=types.SimpleNamespace(sec=0, nanosec=stamp))
        self.state._on_joints(types.SimpleNamespace(
            position=positions, velocity=velocities, torque=[0.0] * 25, header=header))

    def call(self, action, **args):
        return self.bundle.dispatch("waist", {"action": action, **args})

    def stale_sample(self):
        # Age the local receipt time. The ROS stamp only controls frame ordering.
        with patch.object(time, "monotonic", return_value=time.monotonic() - 1):
            self.sample(0)

    def begin(self, target=10, reply=True):
        result = self.call("set_angle", angle_deg=target, confirm=True)
        self.assertEqual(result.get("state"), "accepted", result)
        if reply:
            self.bundle.action_response_sent(result["action_id"])
        return result

    def settle(self, angle, stamp=0):
        deadline = time.monotonic() + 1
        while self.card.motion_active() and time.monotonic() < deadline:
            self.sample(angle, stamp=stamp)
            if stamp:
                stamp += 1
            time.sleep(0.01)
        self.assertFalse(self.card.motion_active())
        self.assertTrue(self.done.wait(1))
        self.assertIsNone(self.plan.head_status()["owner"])

    def test_schema_status_and_rejected_commands_never_publish(self):
        schema = self.card.get_tool()["inputSchema"]
        self.assertNotIn("x-resource", schema)
        self.assertGreaterEqual(schema["x-completion"]["timeout"], 30)
        self.assertEqual(set(schema["x-action-params"]), {"start", "info", "stop", "set_angle", "center", "status"})
        self.assertEqual(schema["x-completion"]["actions"], ["set_angle", "center"])
        self.sample(-10)
        self.assertAlmostEqual(self.call("status")["angle_deg"], -10)
        self.assertIn("error", self.call("center"))
        for value in (True, None, "2", math.inf, math.nan, -31, 31):
            self.assertIn("error", self.call("set_angle", angle_deg=value, confirm=True))
        for value in (False, 0, math.nan, 11):
            self.assertIn("error", self.call("center", duration_s=value, confirm=True))
        self.card.enabled = False
        self.assertIn("error", self.call("center", confirm=True))
        self.card.enabled = True
        self.state._set("motion_state", {"current_motion_task": "walk"})
        self.assertIn("error", self.call("center", confirm=True))
        self.state._on_joints(types.SimpleNamespace(position=[], velocity=[], torque=[]))
        self.assertIsNone(self.call("status")["angle_deg"])
        self.assertEqual(self.plan._publisher.messages, [])

    def test_session_must_be_started_again_after_stop_or_restart(self):
        self.call("stop")
        self.assertIn("error", self.call("center", confirm=True))
        self.assertTrue(self.call("start")["armed"])
        self.card.stop()
        self.card.start()
        self.assertFalse(self.call("status")["armed"])
        self.assertIn("error", self.call("center", confirm=True))
        self.assertFalse(self.plan._publisher.messages)

    def test_center_rejects_angle_before_pausing_or_publishing(self):
        with patch.object(self.card, "pause_streams") as pause:
            for value in (20, 0, None):
                result = self.call("center", angle_deg=value, confirm=True)
                self.assertIn("angle_deg", result["error"])
            pause.assert_not_called()
        self.assertFalse(self.plan._publisher.messages)
        self.assertIsNone(self.plan.head_status()["owner"])

    def test_restart_routes_receipts_only_to_started_plugins(self):
        self.bundle.stop_all()
        with patch.object(self.plan, "start", side_effect=RuntimeError("planner offline")):
            self.bundle.start_all()
        self.assertIn("WaistPlugin", self.bundle._startup_errors)
        self.assertIsNone(self.call("status"))
        with patch.object(self.card, "response_sent") as hook:
            self.bundle.action_response_sent("late")
            hook.assert_not_called()
        self.bundle.stop_all()
        self.bundle.start_all()
        self.refresh_state()
        self.assertTrue(self.call("start")["armed"])
        rid = self.begin()["request_id"]
        self.plan._on_state(Feedback(rid, Feedback.IDLE, 1))
        self.settle(10)
        self.assertEqual([r[1] for r in self.reports], ["completed"])

    def test_read_only_canvas_start_preserves_angle_query_without_arming(self):
        self.card.enabled = False
        result = self.call("start")
        self.assertNotIn("error", result)
        self.assertFalse(result["armed"])
        status = self.call("status")
        self.assertEqual(status["angle_deg"], 0)
        self.assertEqual(status["state"], "ready")
        self.assertIn("disabled", status["blocked"])
        self.assertIn("error", self.call("center", confirm=True))
        self.assertFalse(self.plan._publisher.messages)

    def test_readiness_is_independent_of_motion_admission(self):
        self.call("stop")
        self.assertEqual(self.call("status")["state"], "ready")
        self.assertIn("start", self.call("status")["blocked"])
        self.call("start")
        self.state._set("motion_state", {"current_motion_task": "walk"})
        self.assertEqual(self.call("status")["state"], "ready")
        self.assertIn("balance", self.call("status")["blocked"])
        self.stale_sample()
        self.assertEqual(self.call("status")["state"], "unavailable")

    def test_unknown_verb_is_an_action_error(self):
        self.assertIn("unknown waist action", self.call("unsupported")["error"])
        self.assertFalse(self.plan._publisher.messages)

    def test_info_and_status_agree_on_availability_and_admission(self):
        def check(expected):
            info = self.call("info")
            status = self.call("status")
            self.assertEqual(info["state"], expected)
            for key in ("state", "angle_deg", "blocked", "armed", "blocking_outputs"):
                self.assertEqual(info[key], status[key])

        self.card.enabled = False
        check("ready")
        self.stale_sample()
        check("unavailable")
        self.state._on_joints(types.SimpleNamespace(position=[], velocity=[], torque=[]))
        check("unavailable")
        self.sample(0)
        self.card.stop()
        check("unavailable")
        self.assertIn("closed", self.call("status")["blocked"])
        self.assertFalse(self.plan._publisher.messages)

    def test_only_admission_is_marked_for_the_common_runtime(self):
        from common.vendor_runtime import DriverBundle, marked_strings

        result = self.begin(reply=False)
        self.assertEqual(marked_strings(result), [result["action_id"]])
        for action in ("status", "info"):
            self.assertFalse(marked_strings(self.call(action)))
        self.assertIsNone(self.card.active.replied)
        DriverBundle([self.card]).action_response_sent(result["action_id"])
        self.assertTrue(self.card.active.replied)
        self.plan._on_state(Feedback(result["request_id"], Feedback.IDLE, 1))
        self.settle(10)
        self.assertEqual(self.reports[0][1], "completed")
        self.assertFalse(marked_strings(self.call("info")))

    def test_only_j12_and_fresh_stable_actual_angle_complete(self):
        self.sample(-20)
        result = self.begin(20)
        sent, = self.plan._publisher.messages
        self.assertEqual(sent.joint_indices, [12])
        self.assertAlmostEqual(sent.target_positions[0], math.radians(20))
        self.assertEqual(sent.execution_time, 4)
        rid = result["request_id"]
        self.plan._on_state(Feedback(rid, Feedback.IDLE, 0.0))
        self.sample(20)
        self.assertFalse(self.done.wait(0.07))
        self.plan._on_state(Feedback(rid, Feedback.IDLE, 0.9998))
        self.sample(15)
        self.assertFalse(self.done.wait(0.07))
        self.sample(20)
        self.assertFalse(self.done.wait(0.07))  # one sample read repeatedly
        self.settle(20)
        ident, status, report, tool = self.reports[0]
        self.assertEqual((ident, status, tool), (result["action_id"], "completed", "waist"))
        self.assertAlmostEqual(report["angle_deg"], 20)
        self.done.clear()
        centered = self.call("center", confirm=True)
        self.bundle.action_response_sent(centered["action_id"])
        self.assertEqual(self.plan._publisher.messages[-1].target_positions, [0.0])
        self.assertNotEqual(centered["action_id"], ident)
        self.plan._on_state(Feedback(centered["request_id"], Feedback.IDLE, 1.0))
        self.settle(0)

    def test_only_explicit_center_can_recover_from_outside_normal_range(self):
        for initial in (31.1, -31.1, 40, -40, 60, -60):
            with self.subTest(initial=initial):
                self.refresh_state()
                self.sample(initial)
                self.done.clear()
                before = len(self.plan._publisher.messages)
                self.assertIn("center", self.call("status")["blocked"])
                for target in (0, 20, -20):
                    self.assertIn("error", self.call("set_angle", angle_deg=target, confirm=True))
                self.assertIn("error", self.call("center"))
                self.assertEqual(len(self.plan._publisher.messages), before)
                result = self.call("center", confirm=True, duration_s=0.5)
                self.assertEqual(result.get("state"), "accepted", result)
                self.bundle.action_response_sent(result["action_id"])
                plan = self.plan._publisher.messages[-1]
                self.assertEqual(plan.joint_indices, [12])
                self.assertEqual(plan.target_positions, [0.0])
                self.assertAlmostEqual(plan.execution_time, abs(initial) / 10)
                with self.card.admission_lock:
                    move = self.card.active
                    for fraction in (1, 0.9, 0.5, 0.1, 0):
                        self.sample(initial * fraction)
                        self.card._observe(move)
                        self.assertIsNone(move.cancelling)
                self.plan._on_state(Feedback(result["request_id"], Feedback.IDLE, 1))
                self.settle(0)
                self.assertEqual(self.reports[-1][1], "completed")

    def test_recovery_rechecks_range_and_requires_valid_feedback(self):
        for angle in (61, -61, 72, -252, math.nan, math.inf):
            self.sample(angle)
            self.assertIn("error", self.call("center", confirm=True))
        self.sample(40, speed=0.1)
        self.assertIn("moving", self.call("center", confirm=True)["error"])
        for changed in (65, -40, 44):
            self.sample(40)
            self.card.pause_streams = lambda *_, angle=changed: self.sample(angle)
            self.assertIn("error", self.call("center", confirm=True))
        self.assertIsNone(self.plan.head_status()["owner"])
        self.assertFalse(self.plan._publisher.messages)

    def test_recovery_reversal_or_overshoot_cancels_once_and_requires_stop(self):
        for initial, bad in ((40, 42), (-40, -37), (40, -2), (-40, 2)):
            with self.subTest(initial=initial, bad=bad):
                self.refresh_state()
                self.call("start")
                self.done.clear()
                self.sample(initial)
                with self.card.admission_lock:
                    result = self.call("center", confirm=True)
                    self.bundle.action_response_sent(result["action_id"])
                    move = self.card.active
                    self.sample(initial * 0.85)
                    self.card._observe(move)
                    self.assertIsNone(move.cancelling)
                    self.sample(bad)
                    self.card._observe(move)
                    self.assertIsNotNone(move.cancelling)
                cancel = self.plan._publisher.messages[-1]
                self.assertEqual((cancel.request_type, cancel.request_id), (cancel.REQUEST_CANCEL, move.request_id + 1))
                self.assertEqual(self.plan.head_status()["owner"], "waist")
                self.plan._on_state(Feedback(move.request_id, Feedback.IDLE, 1))
                self.settle(bad)
                self.assertEqual(self.reports[-1][1], "error")
                self.assertFalse(self.call("status")["armed"])
        self.assertEqual(len(self.reports), 4)
        self.assertEqual(len(self.plan._publisher.messages), 8)

    def test_planner_requires_waist_ownership_and_matching_cancel(self):
        self.assertIn("error", self.plan.plan_waist(0.1, 1.5))
        self.assertIn("error", self.plan.cancel_waist(1))
        self.assertFalse(self.plan._publisher.messages)
        rid = self.begin()["request_id"]
        self.assertIn("error", self.plan.plan_waist(0.2, 1.5))
        self.assertIn("error", self.plan.cancel_waist(rid + 1))
        self.assertEqual(len(self.plan._publisher.messages), 1)
        self.call("stop")
        self.assertEqual(self.plan._publisher.messages[-1].request_id, rid + 1)
        self.plan._on_state(Feedback(rid, Feedback.IDLE, 1))
        self.settle(0)
        self.assertIn("error", self.plan.cancel_waist(rid))
        self.assertEqual(len(self.plan._publisher.messages), 2)

    def test_direct_plan_pending_and_reverse_exclusion(self):
        direct = self.plan.dispatch("plan", {"joint_indices": [12], "target_positions": [0.1]})
        self.assertIn("error", self.call("center", confirm=True))
        self.plan._on_state(Feedback(direct["request_id"], Feedback.IDLE, 1))
        move = self.begin()
        busy = {"error": "joint planner is busy", "owner": "waist", "request_id": move["request_id"]}
        self.assertEqual(self.plan.dispatch("arm_pose", {"side": "left", "target_positions": [0.] * 5}), busy)
        self.assertEqual(self.plan.acquire_head("gesture"), busy)
        self.assertIn("error", self.call("center", confirm=True))
        self.plan._on_state(Feedback(move["request_id"], Feedback.EXECUTING, 0.25))
        self.assertEqual(self.call("stop")["state"], "stopping")
        cancel = self.plan._publisher.messages[-1]
        self.assertEqual((cancel.request_type, cancel.request_id), (cancel.REQUEST_CANCEL, move["request_id"] + 1))
        self.assertEqual(self.plan.head_status()["owner"], "waist")
        self.assertFalse(self.done.is_set())
        self.plan._on_state(Feedback(move["request_id"], Feedback.IDLE, 0.3))
        self.settle(3)
        self.assertEqual(self.reports[0][1], "cancelled")

    def test_waist_requires_space_for_both_wire_ids(self):
        self.plan._on_state(Feedback(2**31 - 2, Feedback.IDLE, 1))
        self.assertIn("int32", self.call("center", confirm=True)["error"])
        self.assertFalse(self.plan._publisher.messages)
        self.assertIsNone(self.plan.head_status()["owner"])

    def test_stop_uses_fresh_id_and_correlates_cancel_idle_with_original_action(self):
        self.plan._on_state(Feedback(4, Feedback.IDLE, 1))
        action = self.begin(target=5)
        self.plan._on_state(Feedback(5, Feedback.EXECUTING, 0.3))
        self.sample(1.05)
        stop = self.call("stop")
        self.assertEqual(stop["request_id"], 5)
        self.assertEqual(stop["cancel_request_id"], 6)
        self.assertEqual(self.call("status")["cancel_request_id"], 6)
        plan, cancel = self.plan._publisher.messages
        self.assertEqual((plan.request_id, cancel.request_id, cancel.request_type), (5, 6, cancel.REQUEST_CANCEL))
        self.assertFalse(cancel.joint_indices or cancel.target_positions)
        self.plan._on_state(Feedback(6, Feedback.IDLE, 0))
        self.plan._on_state(Feedback(5, Feedback.IDLE, 1))
        self.assertFalse(self.done.wait(0.07))
        self.assertEqual(self.plan.head_status()["owner"], "waist")
        self.plan._on_state(Feedback(6, Feedback.IDLE, 0))
        self.settle(1.2)
        self.assertEqual(len(self.reports), 1)
        ident, status, report, _ = self.reports[0]
        self.assertEqual((ident, status), (action["action_id"], "cancelled"))
        self.assertEqual((report["request_id"], report["cancel_request_id"]), (5, 6))
        self.refresh_state()
        self.call("start")
        following = self.begin()
        self.assertEqual(following["request_id"], 7)
        self.plan._on_state(Feedback(7, Feedback.IDLE, 1))
        self.settle(10)

    def test_newer_planner_request_blocks_stop_even_before_monitor_tick(self):
        with self.card.admission_lock:
            rid = self.begin()["request_id"]
            self.plan._on_state(Feedback(rid + 1, Feedback.EXECUTING, 0.2))
            self.assertIn("superseded", self.call("stop")["cancel_error"])
        self.assertEqual(len(self.plan._publisher.messages), 1)
        self.plan._on_state(Feedback(rid + 1, Feedback.IDLE, 1))
        self.settle(2)
        self.assertEqual(self.reports[0][1], "error")

    def test_executing_on_cancel_id_is_a_competing_plan(self):
        rid = self.begin()["request_id"]
        self.plan._on_state(Feedback(rid, Feedback.EXECUTING, 0.3))
        self.call("stop")
        self.plan._on_state(Feedback(rid + 1, Feedback.EXECUTING, 0.1))
        self.assertTrue(self.done.wait(1))
        self.assertEqual(self.plan.head_status()["owner"], "waist")
        self.call("stop")
        self.assertEqual(len(self.plan._publisher.messages), 2)
        self.plan._on_state(Feedback(rid + 1, Feedback.IDLE, 0.4))
        self.settle(3)
        self.assertEqual(len(self.reports), 1)
        self.assertIn("superseded", self.reports[0][2]["error"])

    def test_cancel_before_first_echo_keeps_lease_until_recovery(self):
        rid = self.begin()["request_id"]
        self.call("stop")
        self.plan._on_state(Feedback(rid + 1, Feedback.IDLE, 0))
        self.assertTrue(self.done.wait(1))
        self.assertEqual(self.plan.head_status()["owner"], "waist")
        self.call("stop")
        self.assertEqual(len(self.plan._publisher.messages), 2)
        self.plan._on_state(Feedback(rid + 1, Feedback.IDLE, 0))
        self.settle(0)
        self.assertFalse(self.plan.waist_blocker())
        self.assertEqual([r[1] for r in self.reports], ["error"])

    def test_stop_cannot_claim_cancellation_if_plan_ran_to_end(self):
        # The same failure as a long ignored stop, but IDLE beats the timeout.
        for progress, angle, reason in (
            (1.0, 4.864, "plan completed"), (0.999, 2, "plan completed"),
            (0.4, 4.864, "waist at target"), (math.nan, 2, "invalid planner progress"),
            (-0.1, 2, "invalid planner progress"), (1.1, 2, "invalid planner progress"),
        ):
            with (
                self.subTest(progress=progress, angle=angle),
                patch.object(self.waist, "print", create=True) as logs,
            ):
                self.refresh_state()
                self.call("start")
                self.done.clear()
                self.reports.clear()
                rid = self.begin(target=5)["request_id"]
                self.plan._on_state(Feedback(rid, Feedback.EXECUTING, 0.3))
                self.sample(1.046)
                self.call("stop")
                self.plan._on_state(Feedback(rid, Feedback.IDLE, progress))
                self.settle(angle)
                self.assertEqual([r[1] for r in self.reports], ["error"])
                report = self.reports[0][2]
                self.assertTrue(report["settled"])
                self.assertEqual(report["error"], f"cancellation unconfirmed ({reason})")
                self.assertIn(report["error"], logs.call_args.args[0])
                self.assertFalse(self.call("status")["armed"])

    def test_late_success_before_next_monitor_tick_cannot_complete(self):
        with self.card.admission_lock:
            result = self.begin(reply=False)
            self.card.active.started -= 2.1
            self.bundle.action_response_sent(result["action_id"])
            self.assertEqual(self.card.active.error, "MCP reply timeout")
        self.plan._on_state(Feedback(result["request_id"], Feedback.IDLE, 1))
        self.settle(10)
        self.assertEqual(self.reports[0][1], "error")

    def test_production_reply_timeout_and_late_stop_confirmation(self):
        self.timing.close()
        result = self.begin(target=0, reply=False)
        rid = result["request_id"]
        started = self.card.active.started
        self.plan._on_state(Feedback(rid, Feedback.EXECUTING, 0.1))
        while len(self.plan._publisher.messages) == 1 and time.monotonic() - started < 3:
            self.refresh_state()
            time.sleep(0.02)
        cancel = self.plan._publisher.messages[-1]
        self.assertEqual((cancel.request_type, cancel.request_id), (cancel.REQUEST_CANCEL, rid + 1))
        self.assertGreaterEqual(self.card.active.cancelling - started, 2)
        self.assertTrue(self.done.wait(4))
        report = self.reports[0][2]
        self.assertEqual(report["error"], "MCP reply timeout")
        self.assertGreaterEqual(report["elapsed_s"], 2 + 3)
        self.assertEqual(self.plan.head_status()["owner"], "waist")
        self.bundle.action_response_failed(result["action_id"])
        self.assertEqual(len(self.plan._publisher.messages), 2)
        idle_at = time.monotonic()
        self.plan._on_state(Feedback(rid, Feedback.IDLE, 1))
        self.settle(0)
        self.assertGreaterEqual(time.monotonic() - idle_at, 0.3)
        self.assertEqual([r[1] for r in self.reports], ["error"])

    def test_zero_reported_speed_cannot_prove_stop_while_angle_drifts(self):
        self.timing.close()
        rid = self.begin()["request_id"]
        self.plan._on_state(Feedback(rid, Feedback.EXECUTING, 0.5))
        self.call("stop")
        self.plan._on_state(Feedback(rid, Feedback.IDLE, 0.5))
        start = time.monotonic()
        while time.monotonic() - start < 0.45:
            self.sample(3 + 5 * (time.monotonic() - start), speed=0)
            self.assertFalse(self.done.wait(0.01))
        self.assertEqual(self.plan.head_status()["owner"], "waist")
        self.settle(6)
        self.assertEqual([r[1] for r in self.reports], ["cancelled"])

    def test_unconfirmed_stop_keeps_lease_and_late_idle_does_not_report_twice(self):
        rid = self.begin()["request_id"]
        self.plan._on_state(Feedback(rid, Feedback.EXECUTING, 0.1))
        with patch.object(self.waist, "print", create=True) as logs:
            self.card.group.interrupt()
            self.assertTrue(self.done.wait(1))
            for action in ("info", "status"):
                status = self.call(action)
                self.assertEqual(status["planner_owner"], "waist")
                self.assertEqual(status["request_id"], rid)
                self.assertTrue(status["stop_timed_out"])
                self.assertEqual(status["waiting_for"], "planner")
            self.assertIn("waist", self.card.group.blocking_outputs())
            self.assertIn("error", self.call("center", confirm=True))
            self.plan._on_state(Feedback(rid, Feedback.IDLE, 0.2))
            self.settle(2)
        logs.assert_called_once()
        line = logs.call_args.args[0]
        self.assertIn(f"request_id={rid}", line)
        self.assertIn("stop unconfirmed", line)
        self.assertIn("settled=False", line)
        self.assertIsNone(self.call("status")["planner_owner"])
        self.assertEqual(self.reports[0][1], "error")
        self.assertEqual(len(self.reports), 1)

    def test_feedback_exception_breaks_stop_confirmation_window(self):
        rid = self.begin()["request_id"]
        failed = threading.Event()
        read = self.state.joint_sample

        def interrupted_read():
            if failed.is_set() or self.card.active.stable_since is not None:
                failed.set()
                raise RuntimeError("lost feedback")
            return read()

        with patch.object(self.state, "joint_sample", interrupted_read):
            self.call("stop")
            self.plan._on_state(Feedback(rid, Feedback.IDLE, 1))
            self.assertTrue(failed.wait(1))
            with self.card.admission_lock:
                self.assertIsNone(self.card.active.stable_since)
                self.assertEqual(self.plan.head_status()["owner"], "waist")
        self.settle(2)
        self.assertEqual(len(self.plan._publisher.messages), 2)
        self.assertEqual([r[1] for r in self.reports], ["error"])
        self.assertIn("lost feedback", self.reports[0][2]["error"])

    def test_cancel_before_executing_requires_new_idle_and_measured_stop(self):
        rid = self.begin()["request_id"]
        self.plan._on_state(Feedback(rid, Feedback.IDLE, 0))
        self.call("stop")
        self.plan._on_state(Feedback(rid, Feedback.IDLE, 0))
        self.assertTrue(self.done.wait(1))
        self.assertEqual(self.reports[0][1], "error")
        for _ in range(10):
            self.sample(0)
            time.sleep(0.01)
        self.assertEqual(self.plan.head_status()["owner"], "waist")
        self.call("stop")  # an already published cancel must not be replayed
        self.assertEqual(len(self.plan._publisher.messages), 2)
        for _ in range(10):
            self.plan._on_state(Feedback(rid, Feedback.IDLE, 0))
            self.sample(0, speed=0.1)
            time.sleep(0.01)
        self.assertTrue(self.card.motion_active())
        self.settle(0)
        self.assertIsNone(self.plan.acquire_head("gesture"))
        self.plan.release_head("gesture")
        self.assertEqual(self.plan.waist_blocker(), "")
        self.assertEqual(len(self.reports), 1)

    def test_failed_cancel_and_zero_idle_never_prove_release(self):
        rid = self.begin()["request_id"]
        with patch.object(self.plan._publisher, "publish", side_effect=RuntimeError("offline")):
            self.call("stop")
        self.assertTrue(self.done.wait(1))
        for _ in range(30):
            self.plan._on_state(Feedback(rid, Feedback.IDLE, 0))
            self.sample(0)
            time.sleep(0.01)
        self.assertEqual(self.plan.head_status()["owner"], "waist")
        self.assertIn("error", self.call("start"))
        self.plan._on_state(Feedback(rid, Feedback.IDLE, 1))
        self.settle(0)
        self.assertEqual(len(self.reports), 1)

    def test_zero_idle_recovery_survives_next_publish_failure_and_retry(self):
        rid = self.begin()["request_id"]
        self.call("stop")
        self.assertTrue(self.done.wait(1))
        for _ in range(2):
            self.plan._on_state(Feedback(rid, Feedback.IDLE, 0))
        self.settle(0)
        self.refresh_state()
        self.call("start")
        with (
            patch.object(self.plan._publisher, "publish", side_effect=RuntimeError("transport")),
            self.assertRaisesRegex(RuntimeError, "transport"),
        ):
            self.call("center", confirm=True)
        self.assertIsNone(self.plan.head_status()["owner"])
        self.assertEqual(self.plan.waist_blocker(), "")
        self.done.clear()
        retry = self.begin()
        self.plan._on_state(Feedback(rid, Feedback.IDLE, 0))
        self.assertFalse(self.done.wait(0.06))
        self.plan._on_state(Feedback(retry["request_id"], Feedback.IDLE, 1))
        self.settle(10)
        self.assertEqual([r[1] for r in self.reports], ["error", "completed"])

    def test_exiting_before_execution_gives_back_planner_only_after_stillness(self):
        rid = self.begin()["request_id"]
        self.plan._on_state(Feedback(rid, Feedback.EXITING, 0))
        for _ in range(10):
            self.sample(0, speed=0.1)
            time.sleep(0.01)
        self.assertTrue(self.card.motion_active())
        self.settle(1)
        self.assertEqual(self.reports[0][1], "error")
        self.assertTrue(self.plan.waist_blocker())
        self.assertIsNone(self.plan.acquire_head("head"))

    def test_disabled_during_stop_cannot_be_reported_as_success(self):
        rid = self.begin()["request_id"]
        self.call("stop")
        self.plan._on_state(Feedback(rid, Feedback.STATUS_DISABLED, 0))
        self.plan._on_state(Feedback(rid, Feedback.IDLE, 0))
        self.settle(0)
        self.assertEqual(self.reports[0][1], "error")
        self.assertFalse(self.plan.waist_blocker())

    def test_stalled_measurement_cancels_despite_planner_progress(self):
        rid = self.begin()["request_id"]
        with self.card.admission_lock:
            self.plan._on_state(Feedback(rid, Feedback.EXECUTING, 0.7))
            self.card.active.progress_at -= 2
        self.assertFalse(self.done.wait(0.08))
        cancel = self.plan._publisher.messages[-1]
        self.assertEqual((cancel.request_type, cancel.request_id), (cancel.REQUEST_CANCEL, rid + 1))
        self.plan._on_state(Feedback(rid, Feedback.IDLE, 0.7))
        self.settle(0)
        self.assertIn("progress", self.reports[0][2]["error"])

    def test_slow_eased_turn_keeps_stall_detection_in_both_directions(self):
        for target in (2, -2):
            self.refresh_state()
            self.call("start")
            self.done.clear()
            result = self.call("set_angle", angle_deg=target, duration_s=10, confirm=True)
            self.bundle.action_response_sent(result["action_id"])
            with self.card.admission_lock:
                move = self.card.active
                for step in range(101):
                    s = step / 100
                    angle = target * (10*s**3 - 15*s**4 + 6*s**5)
                    self.assertFalse(move.stalled(angle, move.started + 10*s))
                self.plan._on_state(Feedback(move.request_id, Feedback.IDLE, 1))
                self.sample(target)
            self.settle(target)

    def test_measured_progress_and_in_tolerance_hold_do_not_trip_watchdog(self):
        rid = self.begin()["request_id"]
        with self.card.admission_lock:
            move = self.card.active
            for angle in (2, 5, 9.5, 9.5):
                move.progress_at -= 2
                self.sample(angle)
                self.card._observe(move)
                self.assertIsNone(move.cancelling)
        self.plan._on_state(Feedback(rid, Feedback.IDLE, 1))
        self.settle(10)
        self.assertEqual(self.reports[0][1], "completed")

    def test_stream_pause_only_after_admission_and_reply_routed_by_bundle(self):
        pauses = []
        self.card.pause_streams = lambda *args: pauses.append(args)
        self.assertIn("error", self.call("center"))
        self.assertFalse(pauses)
        result = self.begin(reply=False)
        self.assertEqual(pauses, [("waist", "set_angle")])
        self.bundle.action_response_sent("unrelated")
        self.bundle.action_response_sent(self.call("status")["action_id"])
        self.assertIsNone(self.card.active.replied)
        self.bundle.action_response_sent(result["action_id"])
        self.plan._on_state(Feedback(result["request_id"], Feedback.IDLE, 1))
        self.settle(10)
        self.assertEqual(self.reports[0][1], "completed")

    def test_failed_response_stops_plan_and_prevents_false_completion(self):
        result = self.begin(reply=False)
        self.bundle.action_response_failed(result["action_id"])
        self.assertEqual(self.plan._publisher.messages[-1].request_type, self.plan._request_type.REQUEST_CANCEL)
        self.plan._on_state(Feedback(result["request_id"], Feedback.IDLE, 1))
        self.settle(10)
        self.assertEqual(self.reports[0][1], "error")

    def test_recovery_write_failure_and_late_success_cannot_complete(self):
        self.sample(-40)
        result = self.call("center", confirm=True)
        self.bundle.action_response_failed(self.call("info")["action_id"])
        self.assertEqual(len(self.plan._publisher.messages), 1)
        self.bundle.action_response_failed(result["action_id"])
        self.bundle.action_response_sent(result["action_id"])
        self.assertEqual(self.call("status")["state"], "stopping")
        self.assertEqual(len(self.plan._publisher.messages), 2)
        self.plan._on_state(Feedback(result["request_id"], Feedback.IDLE, 1))
        self.settle(-35)
        self.assertEqual([r[1] for r in self.reports], ["error"])
        self.assertEqual(self.reports[0][2]["error"], "MCP reply failed")

    def test_stop_during_stream_release_invalidates_admission(self):
        self.card.pause_streams = lambda *_: self.card.halt()
        self.assertIn("cancelled", self.call("center", confirm=True)["error"])
        self.assertIsNone(self.plan.head_status()["owner"])
        self.assertEqual(self.plan._publisher.messages, [])

    def test_external_plan_arriving_during_stream_release_blocks_publication(self):
        self.card.pause_streams = lambda *_: self.plan._on_state(Feedback(87, Feedback.EXECUTING, 0.1))
        self.assertIn("error", self.call("center", confirm=True))
        self.assertFalse(self.plan._publisher.messages)
        self.assertFalse(self.card.motion_active())
        self.assertIsNone(self.plan.head_status()["owner"])
        self.plan._on_state(Feedback(87, Feedback.IDLE, 1))
        self.assertFalse(self.plan.waist_blocker())

    def test_restart_after_stop_timeout_observes_only_without_replaying(self):
        rid = self.begin()["request_id"]
        self.plan._on_state(Feedback(rid, Feedback.EXECUTING, 0.1))
        self.card.stop()
        self.assertFalse(self.card.worker.is_alive())
        self.assertEqual(self.reports[0][1], "error")
        self.assertEqual(self.plan.head_status()["owner"], "waist")
        published = len(self.plan._publisher.messages)
        self.card.start()
        self.assertIn("error", self.call("start"))
        self.plan._on_state(Feedback(rid, Feedback.IDLE, 0.3))
        self.settle(3)
        self.assertEqual(len(self.plan._publisher.messages), published)
        self.assertEqual(len(self.reports), 1)
        self.assertFalse(self.call("status")["armed"])

    def test_shutdown_does_not_wait_for_blocked_acp_or_replay_on_restart(self):
        release = threading.Event()

        def delayed_notify(*args):
            self.done.set()
            release.wait(3)
            return False

        rid = self.begin()["request_id"]
        self.plan._on_state(Feedback(rid, Feedback.EXECUTING, 0.1))
        worker = self.card.worker
        with patch.object(self.waist, "_t800_acp_notify", side_effect=delayed_notify) as notify:
            try:
                started = time.monotonic()
                self.card.stop()
                self.assertLess(time.monotonic() - started, 2)
                self.assertTrue(self.done.is_set())
                self.assertTrue(worker.is_alive())
                self.assertEqual(self.card.last["state"], "error")
                self.assertFalse(self.card.last["settled"])
                self.assertEqual(self.plan.head_status()["owner"], "waist")
                self.card.start()
                self.assertIn("error", self.call("start"))
                self.plan._on_state(Feedback(rid, Feedback.IDLE, 0.1))
                self.settle(1)
                self.assertEqual(len(self.plan._publisher.messages), 2)
            finally:
                release.set()
                worker.join(1)
            self.assertFalse(worker.is_alive())
            self.assertFalse(self.card.last["acp_sent"])
            notify.assert_called_once()

    def test_source_clock_reset_does_not_freeze_receipt_based_readers(self):
        self.sample(2)
        self.sample(3)
        self.assertAlmostEqual(self.state.joint_positions()[12], math.radians(3))
        self.sample(4, stamp=100)
        _, received = self.state.joint_sample()
        with patch.object(time, "monotonic", return_value=received + 2):
            for angle, stamp in ((-8, 100), (-7, 99), (-6, 0), (-5, 1), (-4, 2)):
                self.sample(angle, stamp=stamp)
                self.assertAlmostEqual(self.state.joint_positions()[12], math.radians(angle))
                for frame in (self.state.dispatch("joints", {}),
                              self.state.dispatch("robot_snapshot", {})["joints"]):
                    self.assertAlmostEqual(frame["joints"][12]["q"], math.radians(angle))
                    self.assertFalse(frame["stale"])
                self.assertEqual(self.state.joint_sample()[1], received)
                self.assertIsNone(self.call("status")["angle_deg"])
            self.sample(5, stamp=101)
            self.assertAlmostEqual(self.state.joint_positions()[12], math.radians(5))
            status = self.call("status")
            self.assertFalse(status["stamp_stalled"])
            self.assertAlmostEqual(status["angle_deg"], 5)

    def test_constant_positive_stamp_blocks_waist_but_hold_current_gets_latest_positions(self):
        self.sample(4, stamp=100)
        _, received = self.state.joint_sample()
        self.sample(3, stamp=100)
        self.assertIn("timestamp", self.call("center", confirm=True)["error"])
        with patch.object(time, "monotonic", return_value=received + 2):
            for _ in range(300):
                self.sample(-8, stamp=100)
            self.assertEqual(self.state.joint_sample()[1], received)
            status = self.call("status")
            self.assertIsNone(status["angle_deg"])
            self.assertTrue(status["stamp_stalled"])
            self.assertFalse(self.plan._publisher.messages)
            result = self.bundle.dispatch("joint_plan", {"action": "hold_current"})
            self.assertTrue(result["published"])
            self.assertAlmostEqual(self.plan._publisher.messages[-1].target_positions[12], math.radians(-8))

    def test_constant_positive_stamp_cancels_once_and_cannot_release_lease(self):
        self.sample(0, stamp=100)
        rid = self.begin()["request_id"]
        self.plan._on_state(Feedback(rid, Feedback.EXECUTING, 0.2))
        deadline = time.monotonic() + 1
        while not self.done.wait(0.01) and time.monotonic() < deadline:
            self.sample(2, stamp=100)
        self.assertTrue(self.done.is_set())
        self.assertIn("timestamp", self.reports[0][2]["error"])
        self.assertFalse(self.reports[0][2]["settled"])
        self.plan._on_state(Feedback(rid, Feedback.IDLE, 0.2))
        for _ in range(12):
            self.sample(2, stamp=100)
            time.sleep(0.01)
        self.assertEqual(self.call("status")["planner_owner"], "waist")
        self.assertIn("error", self.plan.dispatch("hold_current", {}))
        self.settle(2, stamp=101)
        self.assertEqual(len(self.plan._publisher.messages), 2)
        self.assertEqual([r[1] for r in self.reports], ["error"])

    def test_repeated_source_stamp_cannot_prove_settling(self):
        rid = self.begin()["request_id"]
        self.plan._on_state(Feedback(rid, Feedback.IDLE, 1))
        self.sample(10, stamp=100)
        self.sample(12, stamp=100)
        self.assertAlmostEqual(self.call("status")["angle_deg"], 10)
        for _ in range(10):
            self.sample(10, stamp=100)
            self.assertFalse(self.done.wait(0.01))
        self.settle(10, stamp=101)

    def test_reordered_stamps_cannot_refresh_stale_feedback_or_confirm_stop(self):
        rid = self.begin()["request_id"]
        self.plan._on_state(Feedback(rid, Feedback.IDLE, 1))
        self.sample(10, stamp=100)
        first = self.state.joint_sample()[1]
        for _ in range(12):
            with self.state._lock:
                self.sample(9, stamp=99)
                self.sample(10, stamp=100)
            self.assertFalse(self.done.wait(0.01))
        self.assertLessEqual(self.state.joint_sample()[1], first)
        self.call("stop")
        for _ in range(10):
            self.sample(10, stamp=0)
            self.assertFalse(self.done.wait(0.01))
        self.assertIsNone(self.call("status")["angle_deg"])
        self.settle(10, stamp=101)
        self.assertNotEqual(self.reports[0][1], "completed")

    def test_stall_and_rejected_cancel_keep_both_causes_through_timeout(self):
        rid = self.begin()["request_id"]
        self.plan._on_state(Feedback(rid, Feedback.EXECUTING, 0.7))
        with patch.object(self.plan, "cancel_waist", return_value={"error": "planner busy"}):
            with self.card.admission_lock:
                self.card.active.progress_at -= 2
            self.assertTrue(self.done.wait(1))
        report = self.reports[0][2]
        self.assertIn("no measured progress", report["error"])
        self.assertEqual(report["cancel_error"], "planner busy")
        status = self.call("status")
        self.assertEqual(status["last_result"]["error"], report["error"])
        self.assertEqual(status["cancel_error"], "planner busy")
        self.assertEqual(self.plan.head_status()["owner"], "waist")
        self.call("stop")
        self.assertFalse(self.call("status")["cancel_error"])
        self.assertEqual(len(self.plan._publisher.messages), 2)
        self.assertEqual(self.plan._publisher.messages[-1].request_id, rid + 1)
        self.plan._on_state(Feedback(rid, Feedback.IDLE, 0.7))
        self.settle(0)
        self.assertEqual(len(self.reports), 1)

    def test_mcp_error_survives_cancel_exception_and_successful_retry(self):
        result = self.begin(reply=False)
        with patch.object(self.plan._publisher, "publish", side_effect=RuntimeError("offline")):
            self.bundle.action_response_failed(result["action_id"])
            retry = self.call("stop")
        self.assertEqual(retry["error"], "MCP reply failed")
        self.assertIn("offline", retry["cancel_error"])
        self.call("stop")
        self.assertEqual(len(self.plan._publisher.messages), 2)
        self.plan._on_state(Feedback(result["request_id"], Feedback.IDLE, 1))
        self.settle(10)
        self.assertEqual(self.reports[0][1], "error")
        self.assertEqual(self.reports[0][2]["error"], "MCP reply failed")
        self.assertFalse(self.reports[0][2].get("cancel_error"))

    def test_cancel_exception_is_logged_once_without_transport_details(self):
        rid = self.begin()["request_id"]
        with patch.object(self.waist, "print", create=True) as logs:
            with patch.object(self.plan, "cancel_waist", side_effect=RuntimeError("private detail")):
                self.call("stop")
            self.plan._on_state(Feedback(rid, Feedback.IDLE, 1))
            self.settle(1)
        logs.assert_called_once()
        line = logs.call_args.args[0]
        self.assertIn("cancel failed", line)
        self.assertNotIn("private detail", line)
        self.assertEqual(self.reports[0][1], "error")

    def test_cancel_transport_failure_is_retryable_without_replaying_target(self):
        rid = self.begin()["request_id"]
        self.plan._on_state(Feedback(rid, Feedback.EXECUTING, 0.1))
        with patch.object(self.plan._publisher, "publish", side_effect=RuntimeError("offline")):
            self.assertIn("offline", self.call("stop")["error"])
        self.call("stop")
        self.call("stop")
        self.assertEqual(len(self.plan._publisher.messages), 2)
        self.plan._on_state(Feedback(rid, Feedback.IDLE, 0.1))
        self.settle(1)
        self.assertEqual(self.reports[0][1], "error")

    def test_safety_idle_cancels_owned_request(self):
        safety = next(p for p in self.bundle._plugins if isinstance(p, self.device.SafetyControlPlugin))
        rid = self.begin()["request_id"]
        self.plan._on_state(Feedback(rid, Feedback.EXECUTING, 0.1))
        safety.dispatch("idle", {})
        cancel = self.plan._publisher.messages[-1]
        self.assertEqual((cancel.request_type, cancel.request_id), (cancel.REQUEST_CANCEL, rid + 1))
        self.plan._on_state(Feedback(rid, Feedback.IDLE, 0.1))
        self.settle(1)

    def test_lost_mode_cancels_and_waits_for_reply_before_acp(self):
        result = self.begin(reply=False)
        rid = result["request_id"]
        self.plan._on_state(Feedback(rid, Feedback.EXECUTING, 0.2))
        self.state._set("motion_state", {"current_motion_task": "passive"})
        self.plan._on_state(Feedback(rid, Feedback.IDLE, 0.2))
        deadline = time.monotonic() + 0.2
        while time.monotonic() < deadline:
            self.sample(1)
            self.assertFalse(self.done.wait(0.01))
            if self.call("status").get("waiting_for") == "mcp_reply":
                break
        status = self.call("status")
        self.assertEqual(status["state"], "stopping")
        self.assertEqual(status["waiting_for"], "mcp_reply")
        self.assertFalse(status["stop_timed_out"])
        self.bundle.action_response_sent(result["action_id"])
        self.settle(1)
        self.assertEqual(self.reports[0][1], "error")

    def test_power_motor_and_summary_faults_block_start_and_cancel_active_plan(self):
        for source, key, value, expected in (
            ("battery", "enabled", False, "power unavailable"),
            ("battery", "error_code", 1, "power unavailable"),
            ("motor_health", "enabled", 0, "invalid J12 motor"),
            ("motor_health", "offline", 1, "invalid J12 motor"),
            ("motor_health", "error_code", 1, "invalid J12 motor"),
            ("motor_health", "motor_temperature_c", 120, "motor or power fault"),
        ):
            with self.subTest(key=key, expected=expected):
                self.refresh_state()
                self.call("start")
                self.done.clear()
                fault = self.state.dispatch(source, {})
                if source == "battery":
                    fault[key] = value
                else:
                    fault[key] = list(fault.get(key, [0] * 25))
                    fault[key][12] = value
                self.state._set(source, fault)
                before = len(self.plan._publisher.messages)
                self.assertIn(expected, self.call("center", confirm=True)["error"])
                self.assertEqual(len(self.plan._publisher.messages), before)
                self.refresh_state()
                rid = self.begin()["request_id"]
                self.plan._on_state(Feedback(rid, Feedback.EXECUTING, 0.2))
                self.state._set(source, fault)
                self.plan._on_state(Feedback(rid, Feedback.IDLE, 1))
                self.settle(10)
                self.assertEqual(len(self.plan._publisher.messages), before + 2)
                cancel = self.plan._publisher.messages[-1]
                self.assertEqual((cancel.request_type, cancel.request_id), (cancel.REQUEST_CANCEL, rid + 1))
                self.assertEqual(self.reports[-1][1], "error")
                self.assertIn(expected, self.reports[-1][2]["error"])
                self.assertFalse(self.call("status")["armed"])

    def test_publication_in_progress_cannot_be_overtaken(self):
        entered, release = threading.Event(), threading.Event()

        def publish(_message):
            entered.set()
            release.wait(2)

        with patch.object(self.plan._publisher, "publish", publish):
            thread = threading.Thread(target=self.plan.dispatch, args=(
                "plan", {"joint_indices": [12], "target_positions": [0.1]}))
            thread.start()
            try:
                self.assertTrue(entered.wait(1))
                self.assertIn("publishing", self.call("center", confirm=True)["error"])
            finally:
                release.set()
                thread.join(1)
        self.assertFalse(thread.is_alive())

    def test_rejected_move_reports_only_streams_paused_by_this_call(self):
        servo = Mock()
        self.bundle._streaming_servos = {"head_servo": servo}
        servo.pause_for_explicit_command.side_effect = [True, False]
        with patch.object(self.plan, "plan_waist", return_value={"error": "planner busy"}):
            rejected = self.call("center", confirm=True)
            self.assertEqual(rejected["error"], "planner busy")
            self.assertEqual(rejected["paused_streams"], ["head_servo"])
            self.assertNotIn("paused_streams", self.call("center", confirm=True))
        self.assertFalse(self.plan._publisher.messages)
        self.assertIsNone(self.plan.head_status()["owner"])

    def test_publication_failure_releases_reservation(self):
        from head_servo import HeadServoPlugin

        servo = HeadServoPlugin({}, "robot", FakeRos(), state=self.state)
        self.addCleanup(servo.stop)
        self.bundle._streaming_servos = {"head_servo": servo}
        with patch.object(servo, "_open_ros"), patch.object(servo, "_start_control_loop"):
            self.assertEqual(servo.dispatch("start", {"dry_run": True})["state"], "running")
        with (
            patch.object(self.plan._publisher, "publish", side_effect=RuntimeError("offline")),
            self.assertRaisesRegex(RuntimeError, "offline"),
        ):
            self.call("center", confirm=True)
        self.assertIsNone(self.plan.head_status()["owner"])
        self.assertEqual(servo.dispatch("info", {})["state"], "paused")
        with patch.object(servo, "_start_control_loop"):
            self.assertEqual(servo.dispatch("resume", {})["state"], "running")
        self.assertFalse(self.card.motion_active())
        self.assertFalse(self.reports)

    def test_superseded_move_never_completes_or_cancels_the_new_owner(self):
        rid = self.begin()["request_id"]
        self.plan._on_state(Feedback(rid + 1, Feedback.EXECUTING, 0.2))
        self.assertTrue(self.done.wait(1))
        self.assertEqual(self.reports[0][1], "error")
        self.assertTrue(self.card.motion_active())
        self.plan._on_state(Feedback(rid + 1, Feedback.IDLE, 1))
        self.settle(10)
        self.assertEqual(len(self.reports), 1)
        self.assertTrue(all(m.request_id == rid for m in self.plan._publisher.messages))

    def test_out_of_order_idle_cannot_unlock_newer_direct_plan(self):
        self.plan._on_state(Feedback(7, Feedback.EXECUTING, 0.5))
        self.plan._on_state(Feedback(6, Feedback.IDLE, 1))
        self.assertIn("error", self.call("center", confirm=True))
        self.assertFalse(self.plan._publisher.messages)

    def lower_idle(self, rid=0):
        # Keep the other inputs fresh throughout the production recovery window.
        start = time.monotonic()
        while True:
            self.refresh_state()
            self.plan._on_state(Feedback(rid, Feedback.IDLE, 0))
            if time.monotonic() - start >= 0.35:
                return
            time.sleep(0.04)

    def test_boot_idle_minus_one_needs_continuous_feedback_before_first_plan(self):
        self.plan._on_state(Feedback(-1, Feedback.IDLE, 0))
        self.assertIn("regressed", self.call("center", confirm=True)["error"])
        self.lower_idle(-1)
        self.assertFalse(self.call("status")["blocked"])
        self.assertEqual(self.begin(3)["request_id"], 1)
        self.plan._on_state(Feedback(1, Feedback.IDLE, 1))
        self.settle(3)

    def test_boot_idle_cannot_mask_execution_or_nonzero_progress(self):
        self.lower_idle(-1)
        self.plan._on_state(Feedback(-1, Feedback.IDLE, 0.5))
        self.assertTrue(self.plan.waist_blocker())
        self.plan._on_state(Feedback(-1, Feedback.EXECUTING, 0))
        self.lower_idle(-1)
        self.assertTrue(self.plan.waist_blocker())
        self.assertFalse(self.plan._publisher.messages)

    def test_planner_id_rollback_after_idle_recovers_without_reusing_ids(self):
        self.plan._on_state(Feedback(93, Feedback.IDLE, 1))
        self.plan._on_state(Feedback(0, Feedback.IDLE, 0))
        self.assertIn("regressed", self.call("status")["blocked"])
        self.assertIn("regressed", self.call("center", confirm=True)["error"])
        self.lower_idle()
        self.assertFalse(self.call("status")["blocked"])
        rid = self.begin()["request_id"]
        self.assertEqual(rid, 94)
        self.plan._on_state(Feedback(rid, Feedback.IDLE, 1))
        self.settle(10)
        self.assertEqual([r[1] for r in self.reports], ["completed"])

    def test_rejected_other_plan_needs_fresh_idle_before_waist_can_move(self):
        for action, status, reason in (
            ("head_pose", Feedback.EXITING, "EXITING"),
            ("reset", Feedback.STATUS_DISABLED, "STATUS_DISABLED"),
        ):
            with self.subTest(action=action):
                self.refresh_state()
                rid = self.plan.dispatch(action, {})["request_id"]
                self.plan._on_state(Feedback(rid, status, 0))
                self.assertIsNone(self.plan.head_status()["owner"])
                blocked = self.call("status")["blocked"]
                self.assertIn(f"request {rid}", blocked)
                self.assertIn(reason, blocked)
                self.plan._on_state(Feedback(0, Feedback.IDLE, 0))
                self.assertEqual(self.call("center", confirm=True)["error"], blocked)
                self.lower_idle()
                self.assertFalse(self.call("info")["blocked"])
                self.done.clear()
                move = self.begin()
                self.assertEqual(move["request_id"], rid + 1)
                self.plan._on_state(Feedback(move["request_id"], Feedback.IDLE, 1))
                self.settle(10)
        self.assertEqual([r[1] for r in self.reports], ["completed", "completed"])

    def test_rejection_recovery_expires_and_is_rechecked_before_publication(self):
        self.plan._on_state(Feedback(93, Feedback.EXITING, 0))
        self.lower_idle(1)
        self.assertFalse(self.plan.waist_blocker())
        time.sleep(0.25)
        self.assertIn("EXITING", self.plan.waist_blocker())
        self.lower_idle(1)
        self.card.pause_streams = lambda *_: self.plan._on_state(Feedback(93, Feedback.STATUS_DISABLED, 0))
        self.assertIn("STATUS_DISABLED", self.call("center", confirm=True)["error"])
        self.assertIsNone(self.plan.head_status()["owner"])
        self.assertFalse(self.plan._publisher.messages)
        self.plan._on_state(Feedback(93, Feedback.EXECUTING, 0.2))
        self.lower_idle(1)
        self.assertIn("error", self.call("center", confirm=True))
        self.plan._on_state(Feedback(93, Feedback.IDLE, 1))
        self.assertFalse(self.plan.waist_blocker())

    def test_rejected_request_does_not_erase_a_different_executing_plan(self):
        self.plan._on_state(Feedback(7, Feedback.EXECUTING, 0.3))
        self.plan._on_state(Feedback(8, Feedback.EXITING, 0))
        self.lower_idle(6)
        self.assertIn("EXITING", self.plan.waist_blocker())
        self.lower_idle(7)
        self.assertFalse(self.plan.waist_blocker())

    def test_rejected_cancel_or_competing_plan_cannot_confirm_stop(self):
        for offset in (1, 2):
            with self.subTest(offset=offset):
                self.refresh_state()
                self.call("start")
                self.done.clear()
                rid = self.begin()["request_id"]
                self.plan._on_state(Feedback(rid, Feedback.EXECUTING, 0.3))
                self.call("stop")
                with self.card.admission_lock:
                    self.plan._on_state(Feedback(rid + offset, Feedback.EXITING, 0))
                    self.plan._on_state(Feedback(0, Feedback.IDLE, 0))
                    idle, error, _ = self.plan.waist_progress(rid)
                    self.assertFalse(idle)
                    self.assertIn("disabled" if offset == 1 else "superseded", error)
                    self.plan._on_state(Feedback(rid + offset, Feedback.EXITING, 0))
                for _ in range(10):
                    self.sample(2)
                    time.sleep(0.01)
                self.assertTrue(self.done.wait(1))
                self.assertFalse(self.reports[-1][2]["settled"])
                self.assertEqual(self.plan.head_status()["owner"], "waist")
                self.plan._on_state(Feedback(rid + offset, Feedback.IDLE, 1))
                self.settle(2)
        self.assertEqual([r[1] for r in self.reports], ["error", "error"])

    def test_lower_idle_must_be_continuous_fresh_and_rechecked_at_publication(self):
        self.plan._on_state(Feedback(93, Feedback.IDLE, 1))
        self.lower_idle(1)
        self.assertFalse(self.plan.waist_blocker())
        time.sleep(0.25)
        self.assertIn("regressed", self.plan.waist_blocker())
        self.plan._on_state(Feedback(1, Feedback.IDLE, 1))
        self.assertIn("regressed", self.plan.waist_blocker())
        self.lower_idle(2)
        self.plan._on_state(Feedback(3, Feedback.IDLE, 1))
        self.assertIn("regressed", self.plan.waist_blocker())
        self.lower_idle(3)
        self.card.pause_streams = lambda *_: self.plan._on_state(Feedback(3, Feedback.EXECUTING, 0.1))
        self.assertIn("regressed", self.call("center", confirm=True)["error"])
        self.assertIsNone(self.plan.head_status()["owner"])
        self.assertFalse(self.plan._publisher.messages)
        self.plan._on_state(Feedback(93, Feedback.IDLE, 1))
        self.assertIn("regressed", self.plan.waist_blocker())
        self.lower_idle(2)
        self.assertIn("regressed", self.plan.waist_blocker())
        self.lower_idle(3)
        self.assertFalse(self.plan.waist_blocker())

    def test_lower_idle_cannot_override_pending_or_executing_direct_plan(self):
        self.plan._on_state(Feedback(93, Feedback.IDLE, 1))
        self.lower_idle()
        direct = self.plan.dispatch("plan", {"joint_indices": [12], "target_positions": [0.1]})
        rid = direct["request_id"]
        self.lower_idle()
        self.assertIn("error", self.call("center", confirm=True))
        self.plan._on_state(Feedback(rid, Feedback.EXECUTING, 0.2))
        self.lower_idle(1)
        self.assertIn("error", self.call("center", confirm=True))
        self.assertEqual(len(self.plan._publisher.messages), 1)
        self.plan._on_state(Feedback(rid, Feedback.IDLE, 1))
        self.assertFalse(self.plan.waist_blocker())

    def test_lower_idle_cannot_acknowledge_a_move_or_unconfirmed_stop(self):
        self.plan._on_state(Feedback(93, Feedback.IDLE, 1))
        rid = self.begin()["request_id"]
        self.plan._on_state(Feedback(rid, Feedback.EXECUTING, 0.3))
        self.lower_idle()
        self.sample(10)
        self.assertFalse(self.done.wait(0.08))
        self.call("stop")
        self.assertTrue(self.done.wait(1))
        self.lower_idle(-1)
        self.assertEqual(self.plan.head_status()["owner"], "waist")
        self.lower_idle()
        self.assertIn("error", self.call("start"))
        self.assertIn("error", self.plan.acquire_head("gesture"))
        self.assertEqual(self.plan.head_status()["owner"], "waist")
        self.plan._on_state(Feedback(rid, Feedback.IDLE, 0.3))
        self.settle(3)
        self.assertEqual([r[1] for r in self.reports], ["error"])

    def test_angle_stays_unknown_when_joint_stream_stalls(self):
        self.stale_sample()
        self.assertIsNone(self.call("status")["angle_deg"])
        self.assertIn("stale", self.call("center", confirm=True)["error"])
        self.state._on_joints(types.SimpleNamespace(position=[], velocity=[], torque=[]))
        self.assertIn("missing", self.call("center", confirm=True)["error"])
        self.sample(80)
        self.assertIn("invalid", self.call("center", confirm=True)["error"])
        self.assertFalse(self.plan._publisher.messages)
