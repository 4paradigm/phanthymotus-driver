"""Offline unit tests for PrimeBot Q1 PICO 4 Ultra dual-arm teleop (`teleop_control`)."""
import math
import sys
import time
import unittest
from pathlib import Path

import numpy as np

_PARENTS = Path(__file__).resolve().parents
for _idx in (3, 1):
    if _idx < len(_PARENTS):
        _p = str(_PARENTS[_idx])
        if _p not in sys.path:
            sys.path.insert(0, _p)

from common.teleop_contract import (
    COMMAND_FORMAT,
    COMMAND_SCHEMA,
    COMMAND_TOPIC,
    FEEDBACK_FORMAT,
    STATE_TOPIC,
    TRACKING_FRAME,
    validate_feedback,
)
from joints import JOINT_NAMES
from unittest.mock import Mock, patch
from teleop_vendor_link import TeleopLinkSession, TeleopVendorLink
from teleop_control import MAX_JOINT_FEEDBACK_AGE_S, Q1TeleopControlCard
from teleop_kinematics import DUAL_ARM_INDICES, Q1ArmKinematics, RelativeMapping


class TeleopModeSharingTest(unittest.TestCase):
    def _mode_backend(self):
        from threading import Lock
        from types import SimpleNamespace as NS
        from teleop_robot import UpperBodyTeleopBackend

        # Exercise the real switch and RPC logic without ROS or a robot.
        services = Mock()
        services.SetMcAction.Request = type("Request", (), {
            "command": NS(action=NS()), "header": NS(),
        })
        messages = Mock(McActionStatus=NS(RUNNING=100), McFormState=NS(BIPEDAL=1),
                        CommonState=NS(SUCCESS=1))
        with patch.dict(sys.modules, {
            "rclpy": Mock(), "rclpy.executors": Mock(), "rclpy.qos": Mock(),
            "aimdk_msgs": Mock(), "aimdk_msgs.msg": messages, "aimdk_msgs.srv": services,
        }):
            sys.modules.pop("motion", None)
            import motion

        clock = _FakeClock()
        patcher = patch.object(motion, "time", NS(
            monotonic=lambda: clock() / 1e9, sleep=lambda delay: clock.advance_ms(delay * 1000)))
        patcher.start()
        self.addCleanup(patcher.stop)
        controller = motion.MotionController.__new__(motion.MotionController)
        controller.close_deadline = None
        controller.lock = Lock()
        controller.rpc_lock = Lock()
        controller.node = Mock()
        controller.executor = Mock()
        controller.set_mode = Mock()
        controller.set_mode.call_async.return_value.result.return_value.response = NS(
            header=NS(code=0), state=NS(value=1, reason=""))
        walk = NS(action_desc="BIPED_WALK_RUN", current_action=NS(value=1002), status=NS(value=100))
        upper = NS(action_desc="BIPED_CUSTOM_UPPER", status=NS(value=100))
        sample = NS(action_info=walk, lift_state=NS(is_lifted=False), is_fallen=False,
                    form_state=NS(current_form=1))
        controller.observe(sample)
        controller.read_mode = Mock(return_value=walk)

        def receive_state(delay):
            clock.advance_ms(delay * 1000)
            sample.action_info = upper if controller.set_mode.call_async.call_count == 1 else walk
            controller.observe(sample)

        backend = UpperBodyTeleopBackend.__new__(UpperBodyTeleopBackend)
        backend._motion = controller
        backend._wait_for_state = receive_state
        backend._lock = Lock()
        backend._authority = backend._source_registered = backend._mode_transition_pending = False
        backend._restore_mode = None
        backend._check_standing = Mock(return_value=walk)
        backend._input_source = Mock()
        return backend, upper

    def test_mode_switch_pumps_vendor_telemetry_for_entry_and_release(self):
        backend, upper = self._mode_backend()
        backend._motion.read_mode.side_effect = [upper, upper, backend._motion.read_mode.return_value]
        with patch.dict(sys.modules, {"aimdk_msgs.msg": Mock()}):
            self.assertTrue(backend.acquire()["ok"])
            self.assertTrue(backend.release()["ok"])
        self.assertEqual(backend._motion.set_mode.call_async.call_count, 2)
        self.assertFalse(backend.active)

    def test_mode_request_not_sent_or_rejected_does_not_latch_rollback(self):
        for failure in ("unavailable", "rejected"):
            with self.subTest(failure=failure):
                backend, _ = self._mode_backend()
                client = backend._motion.set_mode
                if failure == "unavailable":
                    client.wait_for_service.return_value = False
                else:
                    client.call_async.return_value.result.return_value.response.state.value = 0
                with patch.dict(sys.modules, {"aimdk_msgs.msg": Mock()}):
                    self.assertFalse(backend.acquire()["ok"])
                    self.assertTrue(backend.release()["ok"])
                self.assertFalse(backend.active)
                backend._input_source.assert_not_called()

    def test_sent_request_with_lost_reply_rolls_back_after_late_entry(self):
        backend, upper = self._mode_backend()
        controller = backend._motion
        walk = controller.read_mode.return_value
        client = controller.set_mode
        client.call_async.return_value.done.return_value = False
        with patch.dict(sys.modules, {"aimdk_msgs.msg": Mock()}):
            result = backend.acquire()
            self.assertIn("服务超时", result["error"])
            self.assertTrue(backend.cleanup_pending)
            self.assertFalse(backend.release()["ok"])
            controller.sample[1].action_info = upper
            client.call_async.return_value.done.return_value = True
            controller.read_mode.side_effect = [upper, walk]
            self.assertTrue(backend.release()["ok"])
        self.assertFalse(backend.active)
        self.assertEqual(client.call_async.call_count, 2)
        backend._input_source.assert_not_called()

    def test_teleop_entry_modes_come_from_the_walking_table(self):
        import waist
        from teleop_robot import ALLOWED_ENTRY_MODES, CUSTOM_UPPER_CODE, CUSTOM_UPPER_MODE, RELEASE_CODE, RELEASE_MODE

        self.assertEqual(ALLOWED_ENTRY_MODES, frozenset({
            "BIPED_WALK_RUN", "BIPED_WHOLE_BODY_CTRL", "BIPED_CUSTOM_UPPER",
            "BIPED_STAND_DEFAULT", "BIPED_WALK_RUN_DEFAULT"}))
        self.assertLessEqual(ALLOWED_ENTRY_MODES, waist.STANDING_MODES | {waist.WALK[0]})
        self.assertEqual((CUSTOM_UPPER_MODE, CUSTOM_UPPER_CODE), waist.CUSTOM_UPPER)
        self.assertEqual((RELEASE_MODE, RELEASE_CODE), waist.WALK)

    def test_teleop_joint_order_matches_the_waist_frames(self):
        import waist
        from teleop_kinematics import UPPER_BODY_JOINTS

        self.assertEqual(UPPER_BODY_JOINTS, waist.UPPER_JOINTS)

    def test_backend_switches_through_the_waist_transition_with_its_own_source_and_cancel(self):
        from teleop_robot import TELEOP_SOURCE, UpperBodyTeleopBackend

        backend = UpperBodyTeleopBackend.__new__(UpperBodyTeleopBackend)
        backend._motion = Mock()
        backend._wait_for_state = Mock()
        check = Mock()
        backend._switch_mode("BIPED_CUSTOM_UPPER", 1014, check_cancel=check)
        args, kwargs = backend._motion.switch_mode.call_args
        self.assertEqual(args[:2], ("BIPED_CUSTOM_UPPER", 1014))
        self.assertEqual(set(args[2]), {"BIPED_WALK_RUN", "BIPED_WHOLE_BODY_CTRL", "BIPED_CUSTOM_UPPER",
                                        "BIPED_STAND_DEFAULT", "BIPED_WALK_RUN_DEFAULT"})
        self.assertEqual(kwargs["source"], TELEOP_SOURCE)
        self.assertIs(kwargs["keep"], check)
        self.assertEqual(kwargs["timeout"], 8.0)
        # A stop on the loco or waist card leaves the worker's own event set; teleop must not see it.
        self.assertFalse(kwargs["cancel"].is_set())

        backend._switch_mode("BIPED_STAND_DEFAULT", 1234, timeout_s=5.0)
        args, kwargs = backend._motion.switch_mode.call_args
        self.assertEqual(args, ("BIPED_STAND_DEFAULT", 1234, ("BIPED_CUSTOM_UPPER",)))
        self.assertIsNone(kwargs["keep"])
        self.assertEqual(kwargs["timeout"], 5.0)


class TeleopLinkSessionTest(unittest.TestCase):
    def test_servo_activity_and_walk_transition_block_teleop_acquisition(self):
        from types import SimpleNamespace

        for active, transitioning in ((True, False), (False, True)):
            with self.subTest(active=active, transitioning=transitioning):
                motion = SimpleNamespace(state={"busy": False}, servo_active=active,
                                         servo_transitioning=transitioning)
                backend = Mock(active=False, cleanup_pending=False)
                send = Mock()
                session = TeleopLinkSession(Mock(), send, motion=motion, teleop=backend)
                deadline = time.monotonic() + 1
                session.handle("teleop", 1, ("availability", {}), deadline)
                self.assertFalse(send.call_args.args[0][2]["available"])
                session.handle("teleop", 2, ("acquire", {}), deadline)
                self.assertFalse(send.call_args.args[0][2]["ok"])
                backend.acquire.assert_not_called()

    def test_active_teleop_rejects_servo_velocity_with_a_velocity_ack(self):
        backend = Mock(active=True)
        send = Mock()
        session = TeleopLinkSession(Mock(), send, teleop=backend)
        session.handle("velocity", "velocity-1", {"values": [0.2, 0., 0.]}, time.monotonic() + 1)
        kind, request_id, reply = send.call_args.args[0]
        self.assertEqual((kind, request_id), ("velocity_ack", "velocity-1"))
        self.assertFalse(reply["accepted"])
        backend.acquire.assert_not_called()

    def test_busy_command_defers_mode_restore_until_cleanup(self):
        from threading import Lock
        from types import SimpleNamespace
        from unittest.mock import patch
        from teleop_robot import UpperBodyTeleopBackend

        msg = SimpleNamespace(McInputAction=SimpleNamespace(INPUTACTION_DELETE=1003))
        for busy in ("preset", "loco"):
            for mode in ("BIPED_CUSTOM_UPPER", "BIPED_STAND_DEFAULT"):
                with self.subTest(busy=busy, mode=mode), patch.dict(sys.modules, {"aimdk_msgs.msg": msg}):
                    backend = UpperBodyTeleopBackend.__new__(UpperBodyTeleopBackend)
                    backend._lock = Lock()
                    backend._authority = backend._source_registered = True
                    backend._restore_mode = ("BIPED_WALK_RUN", 1002)
                    backend._mode_transition_pending = False
                    backend._input_source = Mock()
                    backend._current_mode_desc = Mock(return_value=mode)
                    backend._switch_mode = Mock()
                    send = Mock()
                    motion = SimpleNamespace(state={"busy": busy == "loco"})
                    session = TeleopLinkSession(Mock(), send, motion=motion, teleop=backend)
                    if busy == "preset":
                        session.tracker = Mock()
                    deadline = time.monotonic() + 1
                    session.handle("teleop", 1, ("command", {}), deadline)
                    self.assertFalse(send.call_args.args[0][2]["ok"])
                    backend._input_source.assert_called_once_with(1003)
                    backend._switch_mode.assert_not_called()
                    self.assertTrue(backend.cleanup_pending)

                    session.handle("teleop", 2, ("release", {"restore_walk": True}), deadline)
                    self.assertTrue(send.call_args.args[0][2]["ok"])
                    if mode == "BIPED_CUSTOM_UPPER":
                        backend._switch_mode.assert_called_once_with("BIPED_WALK_RUN", 1002, timeout_s=5.0)
                    else:
                        backend._switch_mode.assert_not_called()
                    self.assertFalse(backend.active)

    def test_invalidated_teleop_command_never_enters_pipe(self):
        from contextlib import nullcontext
        link = TeleopVendorLink(93)
        link._ready, link._conn = True, Mock()
        refused = {"ok": False, "stale_generation": True}
        reply = link.request("teleop", ("command", {}), .35, send_guard=lambda: nullcontext(refused))
        self.assertEqual(reply, refused)
        link._conn.send.assert_not_called()
        self.assertFalse(link._pending)
        self.assertFalse(link._call.locked())


    def test_cancelled_acquire_signals_vendor_worker_and_releases_request_slot(self):
        from threading import Event

        link = TeleopVendorLink(93)
        cancelled = Event()
        link._ready, link._conn = True, Mock()
        link._conn.send.side_effect = lambda _: cancelled.set()
        self.assertTrue(link.request("teleop", ("acquire", {}), 10, cancelled)["cancelled"])
        self.assertTrue(link._acquire_cancel.is_set())
        self.assertFalse(link._call.locked())
        self.assertFalse(link._pending)

    def test_expired_acquire_never_reaches_sdk(self):
        backend = Mock()
        send = Mock()
        session = TeleopLinkSession(Mock(), send, teleop=backend)
        session.handle("teleop", 1, ("acquire", {}), time.monotonic() - 1)
        backend.acquire.assert_not_called()
        self.assertFalse(send.call_args.args[0][2]["ok"])

    def test_stop_motion_releases_active_teleop(self):
        backend = Mock(active=True)
        backend.release.return_value = {"ok": True}
        send = Mock()
        session = TeleopLinkSession(Mock(), send, teleop=backend)
        session.handle("stop_motion", 1, None, time.monotonic() + 5)
        backend.release.assert_called_once_with(restore_walk=True)
        self.assertTrue(send.call_args.args[0][2]["accepted"])


class _FakeClock:
    def __init__(self, start_ns: int = 10_000_000_000):
        self.now_ns = start_ns

    def __call__(self) -> int:
        return self.now_ns

    def advance_ms(self, ms: int) -> int:
        self.now_ns += int(ms) * 1_000_000
        return self.now_ns


class _FakeTeleopLink:
    def __init__(self):
        self.available = True
        self.acquires = 0
        self.commands = []
        self.releases = []
        self.next_command_reply = {"ok": True}

    def availability(self) -> dict:
        return {"available": self.available, "reason": "" if self.available else "loco_busy"}

    def acquire(self, cancelled=None) -> dict:
        self.acquires += 1
        return {"ok": True, "mode": "BIPED_CUSTOM_UPPER"}

    def send_command(self, payload: dict, send_guard) -> dict:
        with send_guard() as refused:
            if refused is not None:
                return refused
            self.commands.append(payload)
        return dict(self.next_command_reply)

    def release(self, *, restore_walk: bool = True) -> dict:
        self.releases.append(restore_walk)
        return {"ok": True}


def _make_frame(
    seq: int,
    now_ns: int,
    *,
    clock_id: str = "test-clock",
    instance_id: str = "pico_1",
    device_id: str = "pico-dev-1",
    left_pos=(0.25, 0.20, 0.90),
    right_pos=(0.25, -0.20, 0.90),
    left_grip: float = 0.0,
    right_grip: float = 0.0,
    x: bool = False,
    a: bool = False,
    y: bool = False,
    b: bool = False,
    tracked: bool = True,
) -> dict:
    def _hand(pos, grip, btns):
        return {
            "tracked": tracked,
            "position": list(pos) if tracked else None,
            "orientation_xyzw": [0.0, 0.0, 0.0, 1.0] if tracked else None,
            "grip": float(grip),
            "trigger": 0.0,
            "controls": {
                "buttons": {k: {"available": True, "pressed": bool(v)} for k, v in btns.items()},
                "axes": {},
            },
        }

    return {
        "schema": COMMAND_SCHEMA,
        "kind": "input",
        "instance_id": instance_id,
        "device_id": device_id,
        "clock_id": clock_id,
        "sequence": seq,
        "connection_epoch": 1,
        "space_epoch": 1,
        "source_monotonic_ns": now_ns,
        "received_monotonic_ns": now_ns,
        "tracking_frame": TRACKING_FRAME,
        "head_reference": {
            "tracked": tracked,
            "position": [0.0, 0.0, 1.5] if tracked else None,
            "orientation_xyzw": [0.0, 0.0, 0.0, 1.0] if tracked else None,
        },
        "left": _hand(left_pos, left_grip, {"x": x, "y": y}),
        "right": _hand(right_pos, right_grip, {"a": a, "b": b}),
    }


class TestQ1TeleopKinematics(unittest.TestCase):
    def test_ik_stops_at_input_deadline(self):
        kin = Q1ArmKinematics(urdf_path=None)
        with self.assertRaisesRegex(TimeoutError, "ik_timeout"):
            kin.solve_arm_ik("left", [0.1, 0.1, 0.1], [0, 0, 0, 1], [0] * 4,
                             deadline_ns=10, clock_ns=lambda: 10)

    def test_fk_ik_roundtrip_both_arms(self):
        kin = Q1ArmKinematics(urdf_path=None)  # builtin Q1 v3 fallback
        q_target_l = [-0.45, 0.35, 0.25, 0.65]
        q_target_r = [-0.40, -0.30, -0.20, 0.55]

        fk_l = kin.fk_arm("left", q_target_l)
        fk_r = kin.fk_arm("right", q_target_r)

        res_l = kin.solve_arm_ik("left", fk_l["position"], fk_l["orientation_xyzw"], [0.0, 0.2, 0.0, 0.2])
        res_r = kin.solve_arm_ik("right", fk_r["position"], fk_r["orientation_xyzw"], [0.0, -0.2, 0.0, 0.2])

        self.assertTrue(res_l.converged)
        self.assertTrue(res_r.converged)
        self.assertLess(res_l.position_error_m, 0.005)
        self.assertLess(res_r.position_error_m, 0.005)
        self.assertEqual(len(res_l.chain_points), 5)  # 4 arm joints + fixed wrist tip

        # Unreachable target far away
        far = kin.solve_arm_ik("left", [2.5, 2.5, 2.5], [0.0, 0.0, 0.0, 1.0], [0.0, 0.2, 0.0, 0.2])
        self.assertFalse(far.reachable)

    def test_relative_mapping_scale(self):
        mapping = RelativeMapping(scale=0.5)
        f0 = _make_frame(1, 1000, left_pos=(0.2, 0.2, 1.0), right_pos=(0.2, -0.2, 1.0))
        robot_poses = [
            [0.10, 0.15, 0.20, 0.0, 0.0, 0.0, 1.0],
            [0.10, -0.15, 0.20, 0.0, 0.0, 0.0, 1.0],
        ]
        mapping.calibrate(f0, robot_poses)
        f1 = _make_frame(2, 2000, left_pos=(0.30, 0.20, 1.10), right_pos=(0.20, -0.20, 1.0))
        targets = mapping.targets(f1)
        self.assertAlmostEqual(targets["left"][0][0], 0.15, places=4)
        self.assertAlmostEqual(targets["left"][0][2], 0.25, places=4)
        self.assertAlmostEqual(targets["right"][0][0], 0.10, places=4)


class TestQ1TeleopControl(unittest.TestCase):
    def _make_card(self, urdf_path=None, **cfg):
        clock = _FakeClock()
        link = _FakeTeleopLink()
        q_22 = [0.0] * len(JOINT_NAMES)
        q_22[DUAL_ARM_INDICES[3]] = 0.3  # slight left elbow bend
        q_22[DUAL_ARM_INDICES[7]] = 0.3  # slight right elbow bend
        motion_state = {
            "mode": "BIPED_WALK_RUN",
            "is_moving": False,
            "is_fallen": False,
            "is_lifted": False,
            "ts": time.time(),
        }
        feedbacks = []
        card = Q1TeleopControlCard(
            cfg,
            ros=None,
            link_client=link,
            joint_reader=lambda: (list(q_22), None),
            motion_reader=lambda: dict(motion_state),
            urdf_path=urdf_path,
            clock=clock,
            clock_id="test-clock",
            feedback_sink=feedbacks.append,
            auto_loop=False,
        )
        return card, clock, link, motion_state, feedbacks

    def test_live_refuses_the_builtin_model_when_the_configured_urdf_is_missing(self):
        card, clock, link, _, _ = self._make_card(urdf_path="/nonexistent/q1_v3.urdf", mode="live")
        self.assertEqual(card.info()["kinematics_model"], "builtin_q1_v3")
        card.dispatch("start", {"input_topic": COMMAND_TOPIC})
        for seq in range(1, 7):
            card.receive(_make_frame(seq, clock(), x=True, a=True))
            card.step()
            clock.advance_ms(210)
        card.receive(_make_frame(7, clock()))
        card.step()
        clock.advance_ms(20)
        card.receive(_make_frame(8, clock(), left_grip=1, right_grip=1))
        card.step()
        self.assertEqual(link.acquires, 0)
        self.assertEqual(link.commands, [])
        self.assertFalse(card.info()["engaged"])
        self.assertEqual(card._check_live_admission(), "kinematics_model_missing:/nonexistent/q1_v3.urdf")

    def test_explicit_builtin_model_keeps_live_available_for_offline_tests(self):
        card, _, _, _, _ = self._make_card(mode="live")
        self.assertIsNone(card._live_model_problem)

    def test_missing_joint_sample_has_numeric_age_for_headset(self):
        card, clock, _, _, _ = self._make_card()
        card._joint_reader = lambda: (None, "joint_state_waiting", None)
        card.dispatch("start", {"input_topic": COMMAND_TOPIC})
        card.receive(_make_frame(1, clock()))
        vis = card.step()["visualization"]
        self.assertFalse(vis["available"])
        self.assertTrue(vis["stale"])
        self.assertEqual(vis["feedback_age_ms"], 0)

    def test_tool_schema_and_shadow_default(self):
        card, _, _, _, _ = self._make_card()
        tool = card.get_tool()
        self.assertEqual(tool["name"], "teleop_control")
        self.assertEqual(tool["topic_in"][0]["format"], COMMAND_FORMAT)
        self.assertEqual(tool["topic_in"][0]["topic"], COMMAND_TOPIC)
        self.assertEqual(tool["topic_out"][0]["format"], FEEDBACK_FORMAT)
        self.assertEqual(tool["topic_out"][0]["topic"], STATE_TOPIC)
        self.assertEqual(tool["inputSchema"]["x-resource"], ["base", "arm_l", "arm_r"])
        self.assertEqual(card.info()["mode"], "shadow")

        # Missing / wrong input_topic rejected
        self.assertEqual(card.dispatch("start", {})["state"], "error")
        self.assertEqual(card.dispatch("start", {"input_topic": "/wrong/topic"})["state"], "error")

    def test_shadow_session_calibration_follow_and_valid_feedback(self):
        card, clock, link, _, feedbacks = self._make_card()
        res = card.dispatch("start", {"input_topic": COMMAND_TOPIC})
        self.assertEqual(res["state"], "ready")

        # Hold X+A for 1.0 s (grips released) -> confirm baseline
        card.receive(_make_frame(1, clock(), x=True, a=True))
        card.step()
        clock.advance_ms(200)
        card.receive(_make_frame(2, clock(), x=True, a=True))
        card.step()
        clock.advance_ms(250)
        card.receive(_make_frame(3, clock(), x=True, a=True))
        card.step()
        clock.advance_ms(250)
        card.receive(_make_frame(4, clock(), x=True, a=True))
        card.step()
        clock.advance_ms(250)
        card.receive(_make_frame(5, clock(), x=True, a=True))
        card.step()
        clock.advance_ms(100)
        card.receive(_make_frame(6, clock(), x=True, a=True))
        card.step()
        self.assertTrue(card.info()["calibrated"])

        # Release buttons
        clock.advance_ms(40)
        card.receive(_make_frame(7, clock()))
        card.step()

        # Both grips engaged -> active in shadow mode, valid feedback, ZERO hardware commands!
        clock.advance_ms(40)
        card.receive(_make_frame(8, clock(), left_pos=(0.30, 0.20, 0.95), left_grip=0.9, right_grip=0.9))
        fb = card.step()
        self.assertEqual(card.info()["session_state"], "active")
        self.assertTrue(card.info()["engaged"])
        self.assertEqual(link.commands, [])
        self.assertIsNotNone(fb)
        validate_feedback(fb, instance_id="pico_1", clock_id="test-clock", now_ns=clock())
        self.assertEqual(fb["execution"]["mode"], "shadow")
        self.assertFalse(fb["execution"]["armed"])
        self.assertTrue(fb["visualization"]["available"])
        self.assertEqual(len(fb["visualization"]["ik"]), 2)

    def test_live_disconnect_releases_and_requires_recalibration(self):
        card, clock, link, _, _ = self._make_card(mode="live")
        card.dispatch("start", {"input_topic": COMMAND_TOPIC})
        for seq in range(1, 7):
            card.receive(_make_frame(seq, clock(), x=True, a=True))
            card.step()
            clock.advance_ms(210)

        self.assertTrue(card.info()["calibrated"])
        clock.advance_ms(1000)
        card.step()
        self.assertEqual(link.releases, [True])
        self.assertFalse(card.info()["calibrated"])

        sent = len(link.commands)
        card.receive(_make_frame(7, clock(), left_grip=0.9, right_grip=0.9))
        card.step()
        self.assertEqual(len(link.commands), sent)

    def _engaged_session(self):
        card, clock, link, _, _ = self._make_card(mode="live")
        card.dispatch("start", {"input_topic": COMMAND_TOPIC})
        for seq in range(1, 7):
            card.receive(_make_frame(seq, clock(), x=True, a=True))
            card.step()
            clock.advance_ms(210)
        card.receive(_make_frame(7, clock()))
        card.step()
        clock.advance_ms(20)
        card.receive(_make_frame(8, clock(), left_grip=1, right_grip=1))
        card.step()
        self.assertTrue(card.info()["engaged"])
        return card, clock, link

    def test_overrun_waits_for_the_next_scheduled_slot(self):
        from unittest.mock import patch

        card, _, _, _, _ = self._make_card()
        closed = Mock()
        closed.is_set.side_effect = [False, True]
        with patch.object(card, "step") as step, patch(
            "teleop_control.time.perf_counter", side_effect=[0.0, 0.025]
        ):
            card._loop(closed)

        step.assert_called_once_with(closed)
        self.assertAlmostEqual(closed.wait.call_args.args[0], 0.015)

    def test_live_velocity_matches_sink_clamp_with_and_without_ipc_delay(self):
        from teleop_kinematics import DUAL_ARM_INDICES

        for ipc_delay_ms in (0, 35):
            with self.subTest(ipc_delay_ms=ipc_delay_ms):
                card, clock, link = self._engaged_session()
                descriptor = card._control_descriptor()
                descriptor["limits"]["max_delta_per_step"] = [0.005] * 10
                card._sink.reconfigure(descriptor)
                original_send = link.send_command

                def delayed_send(payload, guard):
                    clock.advance_ms(ipc_delay_ms)
                    return original_send(payload, guard)

                link.send_command = delayed_send
                previous = np.array(link.commands[-1]["arm_position"])
                q_22 = [0.0] * len(JOINT_NAMES)
                for index, value in zip(DUAL_ARM_INDICES, previous):
                    q_22[index] = value
                now = clock.advance_ms(20)
                card._blend_start_ns = now - 1_000_000_000
                card._joint_stamp_ns = now
                count = len(link.commands)
                card._emit_live_target(
                    previous + 0.1, q_22, now, freshly_engaged=False,
                    generation=card._generation, intent_ns=now,
                )
                self.assertEqual(len(link.commands), count + 1)
                sent = link.commands[-1]
                np.testing.assert_allclose(np.array(sent["arm_position"]) - previous, 0.005)
                np.testing.assert_allclose(sent["arm_velocity"], 0.005 / 0.020)

    def test_input_expiring_at_sink_holds_until_regrip(self):
        card, clock, link = self._engaged_session()
        original_send = link.send_command
        previous = link.commands[-1]["arm_position"]
        count = len(link.commands)
        clock.advance_ms(20)
        card.receive(_make_frame(9, clock(), left_grip=1, right_grip=1))
        clock.advance_ms(299)

        def delayed_send(payload, guard):
            clock.advance_ms(2)
            return original_send(payload, guard)

        link.send_command = delayed_send
        card.step()
        link.send_command = original_send
        status = card.info()
        self.assertEqual((status["session_state"], status["reason"]), ("hold", "input_stale"))
        self.assertTrue(status["live_authority"])
        self.assertFalse(status["engaged"])
        self.assertIsNone(status["first_fault"])
        self.assertFalse(link.releases)
        self.assertEqual(len(link.commands), count + 1)
        self.assertEqual(link.commands[-1]["arm_position"], previous)
        self.assertEqual(link.commands[-1]["arm_velocity"], [0.0] * 8)
        for seq, grip, engaged in ((10, 1, False), (11, 0, False), (12, 1, True)):
            clock.advance_ms(20)
            card.receive(_make_frame(seq, clock(), left_grip=grip, right_grip=grip))
            card.step()
            self.assertEqual(card.info()["engaged"], engaged)
        self.assertEqual(link.acquires, 1)
        self.assertFalse(link.releases)

    def test_sdk_command_failure_still_releases_authority(self):
        card, clock, link = self._engaged_session()
        link.next_command_reply = {"ok": False, "error": "publish failed"}
        clock.advance_ms(20)
        card.receive(_make_frame(9, clock(), left_grip=1, right_grip=1))
        card.step()
        self.assertEqual(card.info()["reason"], "sdk_command_failed")
        self.assertEqual(link.releases, [True])
        self.assertFalse(card.info()["live_authority"])

    def test_control_sink_refuses_observation_expired_before_pipe_submission(self):
        card, clock, link = self._engaged_session()
        original_send = link.send_command
        # The joint sample is already 200 ms old, so a 101 ms IPC delay puts the
        # observation 1 ms past the sink's limit while the PICO command stays fresh.
        joints = card._read_joints()[0]
        card._joint_reader = lambda: (list(joints), None, 0.2)
        delay_ms = int(MAX_JOINT_FEEDBACK_AGE_S * 1000) - 200 + 1

        def delayed_send(payload, guard):
            clock.advance_ms(delay_ms)
            return original_send(payload, guard)

        link.send_command = delayed_send
        count = len(link.commands)
        clock.advance_ms(20)
        card.receive(_make_frame(9, clock(), left_grip=1, right_grip=1))
        card.step()
        self.assertEqual(len(link.commands), count)
        self.assertEqual(link.releases, [True])
        self.assertIn("observation", card.info()["first_fault"])

    def test_control_sink_watchdog_releases_authority_without_refreshing_lease(self):
        card, clock, link = self._engaged_session()
        count = len(link.commands)
        clock.advance_ms(500)
        card.step()
        self.assertEqual(card.info()["reason"], "control_watchdog")
        self.assertFalse(card.info()["live_authority"])
        self.assertEqual(link.releases, [True])
        self.assertEqual(len(link.commands), count)

    def test_active_tick_only_sends_one_command(self):
        from unittest.mock import Mock
        card, clock, link = self._engaged_session()
        card._link = Mock(wraps=link)
        clock.advance_ms(20)
        card.step()
        self.assertEqual([call[0] for call in card._link.mock_calls], ["send_command"])

    def test_busy_status_poll_does_not_release_active_session(self):
        from unittest.mock import Mock
        card, clock, link = self._engaged_session()
        link.availability = Mock(return_value={"state": "busy"})
        clock.advance_ms(20)
        card.step()
        link.availability.assert_not_called()
        self.assertEqual(link.releases, [])
        self.assertTrue(card.info()["live_authority"])

    def test_missing_dds_profile_refuses_session(self):
        from unittest.mock import patch
        card, _, _, _, _ = self._make_card()
        card._ros = object()
        with patch.dict("os.environ", FASTRTPS_DEFAULT_PROFILES_FILE="/missing/q1-dds.xml"):
            card.start()
        self.assertEqual(card.info()["state"], "unavailable")
        result = card.dispatch("start", {"input_topic": COMMAND_TOPIC})
        self.assertEqual(result["code"], "teleop_dds_unavailable")

    def test_hold_stops_immediately_then_refreshes_at_reduced_rate(self):
        card, clock, link = self._engaged_session()
        before = len(link.commands)
        for seq in range(9, 15):
            clock.advance_ms(20)
            card.receive(_make_frame(seq, clock()))
            card.step()
            self.assertEqual(link.commands[-1]["arm_velocity"], [0.0] * 8)
            self.assertEqual(len(link.commands), before + (1 if seq < 14 else 2))

    def test_expired_source_prevents_publication(self):
        from threading import Lock
        from types import SimpleNamespace
        from unittest.mock import Mock, patch
        from teleop_robot import UpperBodyTeleopBackend

        backend = UpperBodyTeleopBackend.__new__(UpperBodyTeleopBackend)
        backend._lock = Lock()
        backend._authority = True
        backend._lease_deadline = time.monotonic() - 1
        backend._pub = Mock()
        msg = SimpleNamespace(JointCommand=object, McCustomJointCommand=object)
        with patch.dict(sys.modules, {"aimdk_msgs.msg": msg}):
            self.assertEqual(backend.command({})["error"], "teleop_source_expired")
        backend._pub.publish.assert_not_called()

    def test_mode_switch_requires_ready_and_consistent_native_state(self):
        from importlib import import_module
        from types import SimpleNamespace
        from unittest.mock import Mock, patch
        from teleop_robot import CUSTOM_UPPER_MODE

        modules = {name: Mock() for name in (
            "rclpy", "rclpy.executors", "rclpy.qos", "aimdk_msgs.msg", "aimdk_msgs.srv"
        )}
        with patch.dict(sys.modules, modules):
            sys.modules.pop("motion", None)
            motion = import_module("motion")
        controller = object.__new__(motion.MotionController)
        info = SimpleNamespace(action_desc=motion.WALK, switch_ready=False,
                               status=SimpleNamespace(value=motion.McActionStatus.RUNNING))
        controller.observe(SimpleNamespace(
            action_info=info, lift_state=SimpleNamespace(is_lifted=False),
            form_state=SimpleNamespace(current_form=motion.McFormState.BIPEDAL),
            posture=SimpleNamespace(roll=0, pitch=0), is_fallen=False, is_moving=False,
            motion_status=SimpleNamespace(player_state=SimpleNamespace(value=0)),
        ))
        controller.read_mode = Mock(return_value=info)
        with self.assertRaisesRegex(ValueError, "模式可切换"):
            controller.confirmed_mode(CUSTOM_UPPER_MODE)
        info.switch_ready = True
        self.assertIs(controller.confirmed_mode(CUSTOM_UPPER_MODE), info)
        controller.read_mode.return_value = SimpleNamespace(
            action_desc=CUSTOM_UPPER_MODE, status=info.status)
        with self.assertRaisesRegex(RuntimeError, "模式正在变化"):
            controller.confirmed_mode(CUSTOM_UPPER_MODE)

    def test_motion_flag_waived_only_for_authorized_upper_body_stream(self):
        from importlib import import_module
        from types import SimpleNamespace as NS
        from unittest.mock import patch
        from teleop_robot import CUSTOM_UPPER_MODE

        modules = {name: Mock() for name in (
            "rclpy", "rclpy.executors", "rclpy.qos", "aimdk_msgs.msg", "aimdk_msgs.srv"
        )}
        with patch.dict(sys.modules, modules):
            sys.modules.pop("motion", None)
            motion = import_module("motion")
        controller = object.__new__(motion.MotionController)
        info = NS(action_desc=CUSTOM_UPPER_MODE, switch_ready=True,
                  status=NS(value=motion.McActionStatus.RUNNING))
        sample = NS(action_info=info, lift_state=NS(is_lifted=False),
                    form_state=NS(current_form=motion.McFormState.BIPEDAL),
                    posture=NS(roll=0, pitch=0), is_fallen=False, is_moving=True,
                    motion_status=NS(player_state=NS(value=0)))
        controller.observe(sample)
        controller.read_mode = Mock(return_value=info)
        self.assertIs(controller.teleop_stream_mode(), info)
        sample.motion_status.player_state.value = 1
        with self.assertRaisesRegex(ValueError, "执行姿态动作"):
            controller.teleop_stream_mode()
        sample.motion_status.player_state.value = 0
        with self.assertRaisesRegex(ValueError, "正在移动"):
            controller.standing_mode(target=CUSTOM_UPPER_MODE)
        with self.assertRaisesRegex(ValueError, "正在移动"):
            controller.confirmed_mode(CUSTOM_UPPER_MODE)
        with self.assertRaisesRegex(ValueError, "正在移动"):
            controller.standing_mode()
        info.action_desc = motion.WALK
        with self.assertRaisesRegex(ValueError, "已退出上肢遥操模式"):
            controller.teleop_stream_mode()
        with self.assertRaisesRegex(ValueError, "正在移动"):
            controller.standing_mode(target=CUSTOM_UPPER_MODE)

    def test_failed_delete_is_retried_on_next_admission(self):
        from threading import Lock
        from types import SimpleNamespace
        from unittest.mock import Mock, patch
        from teleop_robot import UpperBodyTeleopBackend
        from teleop_vendor_link import TeleopLinkSession

        backend = UpperBodyTeleopBackend.__new__(UpperBodyTeleopBackend)
        backend._lock = Lock()
        backend._authority = backend._source_registered = True
        backend._restore_mode = None
        backend._input_source = Mock(side_effect=[TimeoutError("delete"), None])
        replies = []
        session = TeleopLinkSession(Mock(), replies.append, teleop=backend)
        msg = SimpleNamespace(McInputAction=SimpleNamespace(INPUTACTION_DELETE=2))
        with patch.dict(sys.modules, {"aimdk_msgs.msg": msg}):
            self.assertFalse(backend.release()["ok"])
            self.assertTrue(backend.cleanup_pending)
            session.handle("teleop", 1, ("availability", {}), time.monotonic() + 1)
        self.assertEqual(backend._input_source.call_count, 2)
        self.assertFalse(backend.active)
        self.assertTrue(replies[-1][2]["available"])

    def test_live_mode_admission_follow_hold_and_release(self):
        card, clock, link, motion_state, _ = self._make_card(mode="live")
        # Busy base refuses live start
        link.available = False
        self.assertEqual(card.dispatch("start", {"input_topic": COMMAND_TOPIC})["state"], "error")

        link.available = True
        self.assertEqual(card.dispatch("start", {"input_topic": COMMAND_TOPIC})["state"], "ready")

        # X+A 1.0 s calibration
        seq = 1
        card.receive(_make_frame(seq, clock(), x=True, a=True))
        card.step()
        for _ in range(5):
            seq += 1
            clock.advance_ms(210)
            card.receive(_make_frame(seq, clock(), x=True, a=True))
            card.step()
        self.assertTrue(card.info()["calibrated"])

        # Release buttons
        seq += 1
        clock.advance_ms(40)
        card.receive(_make_frame(seq, clock()))
        card.step()

        # Engage dual grip -> emits McCustomJointCommand payload!
        seq += 1
        clock.advance_ms(40)
        card.receive(_make_frame(seq, clock(), left_pos=(0.32, 0.20, 0.96), left_grip=0.9, right_grip=0.9))
        card.step()
        self.assertEqual(card.info()["session_state"], "active")
        self.assertTrue(card.info()["live_authority"])
        self.assertEqual(link.acquires, 1)
        self.assertGreaterEqual(len(link.commands), 2)
        self.assertEqual(len(link.commands[-1]["arm_position"]), 8)
        self.assertEqual(len(link.commands[-1]["waist_position"]), 2)

        # Release grip -> hold with zero velocity
        seq += 1
        clock.advance_ms(40)
        card.receive(_make_frame(seq, clock(), left_pos=(0.32, 0.20, 0.96), left_grip=0.0, right_grip=0.0))
        card.step()
        self.assertEqual(card.info()["session_state"], "hold")
        self.assertEqual(link.commands[-1]["arm_velocity"], [0.0] * 8)

        # Hold Y+B for 1.0 s -> releases authority back to walk mode
        for _ in range(6):
            seq += 1
            clock.advance_ms(210)
            card.receive(_make_frame(seq, clock(), y=True, b=True))
            card.step()
        self.assertFalse(card.info()["live_authority"])
        self.assertFalse(card.info()["calibrated"])
        self.assertEqual(card.info()["reason"], "authority_released")
        self.assertEqual(link.releases, [True])

        # Re-engage live, then switch live -> shadow immediately releases!
        card.dispatch("config", {"mode": "shadow"})
        self.assertEqual(card.info()["mode"], "shadow")
        card.dispatch("stop", {})

    def test_device_binding_and_tracking_loss_hold(self):
        card, clock, _, _, _ = self._make_card()
        card.dispatch("start", {"input_topic": COMMAND_TOPIC})
        self.assertTrue(card.receive(_make_frame(1, clock(), device_id="pico-dev-1")))
        with self.assertRaises(ValueError):
            card.receive(_make_frame(2, clock(), device_id="other-headset"))

        # Tracking loss triggers hold
        clock.advance_ms(40)
        card.receive(_make_frame(2, clock(), tracked=False))
        card.step()
        self.assertEqual(card.info()["session_state"], "hold")
        self.assertEqual(card.info()["reason"], "tracking_lost")

    def test_waist_and_teleop_are_mutually_exclusive_on_shared_link(self):
        from waist import ACTION, TOOL

        from loco import LocoCard

        deadline = time.monotonic() + 5
        replies = Mock()
        motion = Mock(state={"state": "held", "busy": True, "action": ACTION},
                      servo_active=False, servo_transitioning=False)
        backend = Mock(active=False, cleanup_pending=False)
        session = TeleopLinkSession(Mock(), replies, motion=motion, teleop=backend)

        session.handle("teleop", "probe", ("availability", {}), deadline)
        self.assertFalse(replies.call_args.args[0][2]["available"])
        session.handle("teleop", "acquire", ("acquire", {}), deadline)
        self.assertFalse(replies.call_args.args[0][2]["ok"])
        backend.acquire.assert_not_called()

        motion.state = {"state": "idle", "busy": False}
        backend.acquire.return_value = {"ok": True}
        session.handle("teleop", "acquire", ("acquire", {}), deadline)
        self.assertTrue(replies.call_args.args[0][2]["ok"])
        backend.active = True

        for tool_name, action in ((TOOL, ACTION), (TOOL, "center"), (LocoCard.PREFIX, "move")):
            with self.subTest(tool=tool_name, action=action):
                completion = Mock()
                session.handle("locomotion", action, (action, {
                    "_tool_name": tool_name, "_completion": completion,
                }), deadline)
                self.assertIn("遥操", replies.call_args.args[0][2]["error"])
                completion.close.assert_called_once_with()
        motion.handle.assert_not_called()

    def test_vendor_link_teleop_routing_and_arbitration(self):

        class _FakeTransport:
            on_common = None

        class _FakeTeleop:
            def __init__(self):
                self.cleanup_pending = False
                self.active = False
                self.acquires = 0
                self.cmds = []
                self.releases = []

            def acquire(self, timeout_ms=500):
                self.active = True
                self.acquires += 1
                return {"ok": True}

            def command(self, args):
                self.active = True
                self.cmds.append(args)
                return {"ok": True}

            def release(self, restore_walk=True):
                self.active = False
                self.releases.append(restore_walk)
                return {"ok": True}

        replies = []
        teleop = _FakeTeleop()
        session = TeleopLinkSession(_FakeTransport(), lambda ev: replies.append(ev), teleop=teleop)

        session.handle("teleop", "t1", ("availability", {}), time.monotonic() + 1)
        self.assertEqual(replies[-1], ("reply", "t1", {"available": True}))

        session.handle("teleop", "t2", ("command", {"arm_position": [0.0] * 8}), time.monotonic() + 1)
        self.assertTrue(replies[-1][2]["ok"])
        self.assertTrue(teleop.active)

        # While teleop is active, preset_postures motion is rejected as busy
        session.handle("motion", "p1", ("wave", "aid-1"), time.monotonic() + 1)
        self.assertEqual(replies[-1][2]["state"], "busy")

        # Release teleop
        session.handle("teleop", "t3", ("release", {"restore_walk": True}), time.monotonic() + 1)
        self.assertTrue(replies[-1][2]["ok"])
        self.assertFalse(teleop.active)

    def test_joint_speed_can_opt_in_to_ten_rad_per_second(self):
        card, _, _, _, _ = self._make_card()
        self.assertEqual(card.info()["max_joint_speed_rad_s"], 1.0)
        result = card.dispatch("config", {"max_joint_speed_rad_s": 10.0})
        self.assertEqual(result["max_joint_speed_rad_s"], 10.0)
        self.assertAlmostEqual(card._sink.descriptor.max_velocity[0], 10.0)
        configured, _, _, _, _ = self._make_card(max_joint_speed_rad_s=10.0)
        self.assertEqual(configured.info()["max_joint_speed_rad_s"], 10.0)

    def test_canvas_start_applies_saved_mode_without_acquiring_authority(self):
        card, _, link, _, _ = self._make_card()
        result = card.dispatch("start", {
            "input_topic": COMMAND_TOPIC, "mode": "live",
            "position_scale": 0.6, "max_joint_speed_rad_s": 10.0,
        })
        self.assertEqual(result["mode"], "live")
        self.assertEqual(result["position_scale"], 0.6)
        self.assertEqual(result["max_joint_speed_rad_s"], 10.0)
        self.assertFalse(result["calibrated"])
        self.assertFalse(result["live_authority"])
        self.assertEqual(link.acquires, 0)
        self.assertFalse(link.commands)
        self.assertEqual(card.dispatch("start", {"input_topic": COMMAND_TOPIC, "mode": "shadow"})["mode"], "live")
        card.dispatch("stop", {})
        self.assertEqual(card.dispatch("start", {"input_topic": COMMAND_TOPIC, "mode": "shadow"})["mode"], "shadow")

    def test_canvas_live_start_rejects_unavailable_robot_before_applying_configuration(self):
        card, _, link, _, _ = self._make_card()
        link.available = False
        result = card.dispatch("start", {"input_topic": COMMAND_TOPIC, "mode": "live"})
        self.assertEqual(result["code"], "live_admission_refused")
        self.assertEqual(result["mode"], "shadow")
        self.assertEqual(link.acquires, 0)
        self.assertFalse(link.commands)

    def test_pr882_invalid_and_overflow_config(self):
        card, _, _, _, _ = self._make_card()
        for bad in (
            {"max_joint_speed_rad_s": 10 ** 400},
            {"max_joint_speed_rad_s": 0.09},
            {"max_joint_speed_rad_s": 10.01},
            {"position_scale": 0.09},
            {"position_scale": 1.5},
            {"mode": "turbo"},
        ):
            self.assertEqual(card.dispatch("config", bad)["state"], "error", bad)

    def test_pr882_live_transition_invalidates_preview_anchor(self):
        card, clock, link, _, _ = self._make_card()
        card.dispatch("start", {"input_topic": COMMAND_TOPIC})
        seq = 1
        card.receive(_make_frame(seq, clock(), x=True, a=True))
        card.step()
        for _ in range(5):
            seq += 1
            clock.advance_ms(210)
            card.receive(_make_frame(seq, clock(), x=True, a=True))
            card.step()
        self.assertTrue(card.info()["calibrated"])

        # Switch shadow -> live must clear preview calibration and never emit commands
        res = card.dispatch("config", {"mode": "live"})
        self.assertEqual(res["mode"], "live")
        self.assertFalse(res["calibrated"])
        seq += 1
        clock.advance_ms(40)
        card.receive(_make_frame(seq, clock(), left_grip=1.0, right_grip=1.0))
        card.step()
        self.assertFalse(card.info()["calibrated"])
        self.assertEqual(link.commands, [])

    def test_pr882_combo_while_gripped_holds_and_requires_regrip(self):
        card, clock, link, _, _ = self._make_card(mode="live")
        card.dispatch("start", {"input_topic": COMMAND_TOPIC})
        seq = 1
        card.receive(_make_frame(seq, clock(), x=True, a=True))
        card.step()
        for _ in range(5):
            seq += 1
            clock.advance_ms(210)
            card.receive(_make_frame(seq, clock(), x=True, a=True))
            card.step()
        seq += 1
        clock.advance_ms(40)
        card.receive(_make_frame(seq, clock()))
        card.step()
        seq += 1
        clock.advance_ms(40)
        card.receive(_make_frame(seq, clock(), left_grip=1.0, right_grip=1.0))
        card.step()
        self.assertTrue(card.info()["engaged"])

        # Press X+A while keeping grips held -> immediate hold with zero velocity, stays unengaged until regrip
        for i in range(3):
            seq += 1
            clock.advance_ms(20)
            card.receive(_make_frame(seq, clock(), left_grip=1.0, right_grip=1.0, x=(i == 0), a=(i == 0)))
            card.step()
            self.assertFalse(card.info()["engaged"])
            self.assertEqual(link.commands[-1]["arm_velocity"], [0.0] * 8)

        # Fresh release -> double grip re-engages
        for grip in (0.0, 1.0):
            seq += 1
            clock.advance_ms(20)
            card.receive(_make_frame(seq, clock(), left_grip=grip, right_grip=grip))
            card.step()
        self.assertTrue(card.info()["engaged"])

    def test_pr882_input_cannot_cross_session_during_validation(self):
        from unittest.mock import patch
        import teleop_control

        card, clock, _, _, _ = self._make_card()
        queued = _make_frame(1, clock())
        clock.advance_ms(1)
        card.dispatch("start", {"input_topic": COMMAND_TOPIC})
        self.assertFalse(card.receive(queued))

        orig_validate = teleop_control.validate_input

        def restart_mid_validate(*args, **kwargs):
            card.dispatch("stop", {})
            card.dispatch("start", {"input_topic": COMMAND_TOPIC})
            return orig_validate(*args, **kwargs)

        with patch.object(teleop_control, "validate_input", side_effect=restart_mid_validate):
            self.assertFalse(card.receive(_make_frame(2, clock())))
        self.assertIsNone(card.info()["bound_device_id"])

    def test_pr882_waist_out_of_bounds_refuses_live_admission(self):
        from teleop_kinematics import WAIST_INDICES

        clock = _FakeClock()
        link = _FakeTeleopLink()
        q_bad = [0.0] * len(JOINT_NAMES)
        q_bad[WAIST_INDICES[0]] = 5.0  # out of [-0.2618, 0.2618]
        card = Q1TeleopControlCard(
            {"mode": "live"},
            ros=None,
            link_client=link,
            joint_reader=lambda: (q_bad, None, 0.02),
            motion_reader=lambda: {"mode": "BIPED_WALK_RUN", "is_fallen": False, "is_lifted": False, "ts": time.time()},
            urdf_path=None,
            clock=clock,
            clock_id="test-clock",
            auto_loop=False,
        )
        res = card.dispatch("start", {"input_topic": COMMAND_TOPIC})
        self.assertEqual(res["state"], "error")
        self.assertEqual(res["code"], "live_admission_refused")
        self.assertIn("waist_roll_joint", res["error"])

    def test_pr882_no_feedback_before_device_and_recheck_after_solve(self):
        from unittest.mock import patch

        card, clock, link, motion_state, feedbacks = self._make_card(mode="live")
        card.dispatch("start", {"input_topic": COMMAND_TOPIC})
        # No feedback published before any PICO input arrives
        card.step()
        self.assertEqual(feedbacks, [])

        # Calibrate & engage
        seq = 1
        card.receive(_make_frame(seq, clock(), x=True, a=True))
        card.step()
        for _ in range(5):
            seq += 1
            clock.advance_ms(210)
            card.receive(_make_frame(seq, clock(), x=True, a=True))
            card.step()
        seq += 1
        clock.advance_ms(40)
        card.receive(_make_frame(seq, clock()))
        card.step()
        seq += 1
        clock.advance_ms(40)
        card.receive(_make_frame(seq, clock(), left_grip=1.0, right_grip=1.0))
        fb = card.step()
        self.assertIsNotNone(fb["visualization"]["feedback_age_ms"])
        self.assertTrue(fb["execution"]["armed"])
        self.assertTrue(fb["execution"]["ownership_held"])
        self.assertTrue(fb["execution"]["output_active"])

        # Fault happens DURING IK solve -> must block output and release authority!
        orig_solve = card._kinematics.solve_arm_ik

        def fault_during_solve(*args, **kwargs):
            res = orig_solve(*args, **kwargs)
            motion_state["is_fallen"] = True
            return res

        seq += 1
        clock.advance_ms(40)
        card.receive(_make_frame(seq, clock(), left_pos=(0.35, 0.20, 0.95), left_grip=1.0, right_grip=1.0))
        cmds_before = len(link.commands)
        with patch.object(card._kinematics, "solve_arm_ik", side_effect=fault_during_solve):
            card.step()
        self.assertEqual(len(link.commands), cmds_before)
        self.assertEqual(link.releases, [True])
        self.assertEqual(card.info()["first_fault"], "robot_fallen")

    def test_pr882_loopback_profile_validation(self):
        import tempfile
        from teleop_control import check_loopback_profile

        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "dds-local.xml"
            with self.assertRaises(ValueError):
                check_loopback_profile(path, 42)
            xml = (
                '<dds><transport_descriptor><transport_id>lo</transport_id><type>UDPv4</type>'
                '<interfaceWhiteList><address>127.0.0.1</address></interfaceWhiteList></transport_descriptor>'
                '<participant is_default_profile="true"><rtps><userTransports><transport_id>lo</transport_id>'
                '</userTransports><useBuiltinTransports>false</useBuiltinTransports></rtps></participant></dds>'
            )
            path.write_text(xml, encoding="utf-8")
            check_loopback_profile(path, 42)
            with self.assertRaises(ValueError):
                check_loopback_profile(path, 0)
            path.write_text(xml.replace("127.0.0.1", "0.0.0.0"), encoding="utf-8")
            with self.assertRaises(ValueError):
                check_loopback_profile(path, 42)

    def test_p0_release_during_post_ik_check_blocks_motion_command(self):
        """P0-1: A grip release arriving during the post-IK admission check must never emit motion."""
        from unittest.mock import patch

        card, clock, link, _, _ = self._make_card(mode="live")
        card.dispatch("start", {"input_topic": COMMAND_TOPIC})
        seq = 1
        card.receive(_make_frame(seq, clock(), x=True, a=True))
        card.step()
        for _ in range(5):
            seq += 1
            clock.advance_ms(210)
            card.receive(_make_frame(seq, clock(), x=True, a=True))
            card.step()
        seq += 1
        clock.advance_ms(40)
        card.receive(_make_frame(seq, clock()))
        card.step()
        seq += 1
        clock.advance_ms(40)
        card.receive(_make_frame(seq, clock(), left_grip=1.0, right_grip=1.0))
        card.step()
        self.assertTrue(card.info()["engaged"])

        # Next tick: inject a grip-release frame DURING the post-IK _check_live_admission call!
        seq += 1
        clock.advance_ms(40)
        card.receive(_make_frame(seq, clock(), left_pos=(0.38, 0.20, 0.96), left_grip=1.0, right_grip=1.0))
        orig_check = card._check_live_admission
        injected = {"done": False, "call_n": 0}

        def inject_release_on_second_check(q_22=None, *, probe=True):
            res = orig_check(q_22, probe=probe)
            injected["call_n"] += 1
            if injected["call_n"] == 2 and not injected["done"]:
                injected["done"] = True
                clock.advance_ms(5)
                card.receive(_make_frame(seq + 1, clock(), left_pos=(0.38, 0.20, 0.96), left_grip=0.0, right_grip=0.0))
            return res

        cmds_before = len(link.commands)
        with patch.object(card, "_check_live_admission", side_effect=inject_release_on_second_check):
            card.step()
        self.assertTrue(injected["done"])
        # Zero new motion command emitted after grip release arrived!
        self.assertEqual(len(link.commands), cmds_before)

    def test_p0_joints_reader_rejects_stale_and_invalid_source_stamp(self):
        """P0-2: make_joints_reader must enforce vendor header.stamp <= 200ms, not just local receive time."""
        from types import SimpleNamespace
        from teleop_control import make_joints_reader

        joints_rows = [{"name": n, "q": 0.0} for n in JOINT_NAMES]
        now_wall = time.time()
        report = {
            "joints": joints_rows,
            "stamp": {"sec": int(now_wall - 5.0), "nanosec": 0},
            "stamp_valid": True,
            "age_s": 0.0,
        }
        fake_card = SimpleNamespace(dispatch=lambda action, args: {"data": report})
        reader = make_joints_reader(fake_card)
        q, err, _ = reader()
        self.assertIsNone(q)
        self.assertEqual(err, "joint_source_stamp_stale")

        # Invalid source stamp rejected
        report.update(stamp={"sec": 0, "nanosec": 0}, stamp_valid=False)
        q, err, _ = reader()
        self.assertIsNone(q)
        self.assertEqual(err, "joint_source_stamp_invalid")

        # Fresh source stamp accepted
        now_wall = time.time()
        sec = int(now_wall)
        nsec = int((now_wall - sec) * 1e9)
        report.update(stamp={"sec": sec, "nanosec": nsec}, stamp_valid=True)
        q, err, age = reader()
        self.assertIsNotNone(q)
        self.assertIsNone(err)
        self.assertLessEqual(age, 0.2)

    def test_p1_acquire_failure_rolls_back_custom_upper_mode(self):
        """P1-3: If SetMcInputSource fails after switching to 1014, backend rolls back to 1002."""
        from types import SimpleNamespace
        from unittest.mock import patch
        import teleop_robot

        backend = teleop_robot.UpperBodyTeleopBackend.__new__(teleop_robot.UpperBodyTeleopBackend)
        import threading
        backend._lock = threading.Lock()
        backend._authority = False
        backend._restore_mode = None
        backend._source_registered = False
        mode_state = {"desc": "BIPED_WALK_RUN"}
        switches = []

        backend._current_mode_desc = lambda: mode_state["desc"]
        backend._check_standing = lambda require_custom_upper=False: SimpleNamespace(
            action_desc=mode_state["desc"], current_action=SimpleNamespace(value=1002))

        def fake_switch(desc, code, timeout_s=8.0):
            switches.append((desc, code))
            mode_state["desc"] = desc

        def fail_add(action_value, *, missing_ok=False, timeout_ms=500):
            if action_value == 1:
                raise RuntimeError("input_source_add_failed")

        backend._switch_mode = fake_switch
        backend._input_source = fail_add

        fake_mc_action = SimpleNamespace(INPUTACTION_DELETE=2, INPUTACTION_ADD=1)
        fake_aimdk = SimpleNamespace(McInputAction=fake_mc_action)
        with patch.dict(sys.modules, {"aimdk_msgs": SimpleNamespace(msg=fake_aimdk), "aimdk_msgs.msg": fake_aimdk}):
            res = backend.acquire(timeout_ms=500)

        self.assertFalse(res["ok"])
        self.assertFalse(backend.active)
        self.assertEqual(mode_state["desc"], "BIPED_WALK_RUN")
        self.assertEqual(switches, [("BIPED_CUSTOM_UPPER", 1014), ("BIPED_WALK_RUN", 1002)])

    def test_p1_failed_hold_command_faults_and_releases_authority(self):
        """P1-4: A failed hold command must record first_fault and release authority, never be ignored."""
        card, clock, link, _, _ = self._make_card(mode="live")
        card.dispatch("start", {"input_topic": COMMAND_TOPIC})
        seq = 1
        card.receive(_make_frame(seq, clock(), x=True, a=True))
        card.step()
        for _ in range(5):
            seq += 1
            clock.advance_ms(210)
            card.receive(_make_frame(seq, clock(), x=True, a=True))
            card.step()
        seq += 1
        clock.advance_ms(40)
        card.receive(_make_frame(seq, clock()))
        card.step()
        seq += 1
        clock.advance_ms(40)
        card.receive(_make_frame(seq, clock(), left_grip=1.0, right_grip=1.0))
        card.step()
        self.assertTrue(card.info()["engaged"])

        # Make hold command fail when grip is released
        link.next_command_reply = {"ok": False, "error": "dds_send_failed"}
        seq += 1
        clock.advance_ms(40)
        card.receive(_make_frame(seq, clock(), left_grip=0.0, right_grip=0.0))
        card.step()

        info = card.info()
        self.assertEqual(info["first_fault"], "dds_send_failed")
        self.assertEqual(info["reason"], "hold_command_failed")
        self.assertFalse(info["live_authority"])
        self.assertEqual(link.releases, [True])

    def test_stop_can_close_session_while_takeover_rpc_is_pending(self):
        from concurrent.futures import ThreadPoolExecutor
        from threading import Event

        card, clock, link, _, _ = self._make_card(mode="live")
        card.dispatch("start", {"input_topic": COMMAND_TOPIC})
        entered, finish_rpc = Event(), Event()

        def acquire(cancelled):
            entered.set()
            self.assertTrue(finish_rpc.wait(2))
            self.assertTrue(cancelled.is_set())
            return {"ok": False, "cancelled": True}

        link.acquire = acquire
        for seq in range(1, 6):
            card.receive(_make_frame(seq, clock(), x=True, a=True))
            card.step()
            clock.advance_ms(210)
        card.receive(_make_frame(6, clock(), x=True, a=True))
        with ThreadPoolExecutor(max_workers=2) as pool:
            tick = pool.submit(card.step)
            try:
                self.assertTrue(entered.wait(1))
                reply = pool.submit(card.dispatch, "stop", {}).result(timeout=1)
                self.assertEqual(reply["session_state"], "idle")
                self.assertFalse(reply["live_authority"])
                self.assertEqual(link.releases, [True])
            finally:
                finish_rpc.set()
            tick.result(timeout=1)
        self.assertFalse(link.commands)

    def test_p1_first_baseline_rechecks_live_admission_before_and_after_acquire(self):
        """P1-5: Falling just before X+A reaches 1.0 s must block acquire and calibration."""
        card, clock, link, motion_state, _ = self._make_card(mode="live")
        card.dispatch("start", {"input_topic": COMMAND_TOPIC})
        seq = 1
        card.receive(_make_frame(seq, clock(), x=True, a=True))
        card.step()
        for _ in range(4):
            seq += 1
            clock.advance_ms(210)
            card.receive(_make_frame(seq, clock(), x=True, a=True))
            card.step()
        # Robot falls right before X+A completes 1.0 s
        motion_state["is_fallen"] = True
        seq += 1
        clock.advance_ms(210)
        card.receive(_make_frame(seq, clock(), x=True, a=True))
        card.step()

        self.assertEqual(link.acquires, 0)
        self.assertFalse(card.info()["calibrated"])
        self.assertEqual(card.info()["first_fault"], "robot_fallen")

    def test_p1_holding_xa_after_calibration_keeps_refreshing_hold_commands(self):
        """P1-6: Holding X+A for 700 ms after calibration must keep refreshing hold commands."""
        card, clock, link, _, _ = self._make_card(mode="live")
        card.dispatch("start", {"input_topic": COMMAND_TOPIC})
        seq = 1
        card.receive(_make_frame(seq, clock(), x=True, a=True))
        card.step()
        for _ in range(5):
            seq += 1
            clock.advance_ms(210)
            card.receive(_make_frame(seq, clock(), x=True, a=True))
            card.step()
        self.assertTrue(card.info()["calibrated"])
        self.assertTrue(card.info()["live_authority"])
        cmds_at_cal = len(link.commands)
        self.assertGreaterEqual(cmds_at_cal, 1)

        # Operator keeps holding X+A for another 700 ms -> hold commands keep refreshing!
        for _ in range(7):
            seq += 1
            clock.advance_ms(100)
            card.receive(_make_frame(seq, clock(), x=True, a=True))
            card.step()
        self.assertEqual(len(link.commands), cmds_at_cal + 7)
        self.assertEqual(link.commands[-1]["arm_velocity"], [0.0] * 8)

    def test_receive_processes_release_while_command_waits_for_reply(self):
        import threading

        card, clock, link, _, _ = self._make_card(mode="live")
        card.dispatch("start", {"input_topic": COMMAND_TOPIC})
        seq = 1
        card.receive(_make_frame(seq, clock(), x=True, a=True))
        card.step()
        for _ in range(5):
            seq += 1
            clock.advance_ms(210)
            card.receive(_make_frame(seq, clock(), x=True, a=True))
            card.step()
        seq += 1
        clock.advance_ms(40)
        card.receive(_make_frame(seq, clock()))
        card.step()
        seq += 1
        clock.advance_ms(40)
        card.receive(_make_frame(seq, clock(), left_grip=1.0, right_grip=1.0))
        card.step()

        in_send = threading.Event()
        release_finished = threading.Event()
        orig_send = link.send_command

        def checked_send(payload, send_guard):
            result = orig_send(payload, send_guard)
            in_send.set()
            self.assertTrue(release_finished.wait(1.0))
            return result

        link.send_command = checked_send
        seq += 1
        clock.advance_ms(40)
        card.receive(_make_frame(seq, clock(), left_pos=(0.35, 0.20, 0.95), left_grip=1.0, right_grip=1.0))

        def concurrent_release():
            in_send.wait(1.0)
            card.receive(_make_frame(seq + 1, clock(), left_grip=0.0, right_grip=0.0))
            release_finished.set()

        t = threading.Thread(target=concurrent_release)
        t.start()
        card.step()
        t.join(2.0)
        self.assertTrue(release_finished.is_set())

    def test_cancelled_takeover_retries_rollback_after_late_mode_change(self):
        from threading import Event, Lock
        from types import SimpleNamespace
        from unittest.mock import patch
        from teleop_robot import CUSTOM_UPPER_MODE, UpperBodyTeleopBackend

        backend = object.__new__(UpperBodyTeleopBackend)
        backend._lock = Lock()
        backend._authority = backend._source_registered = False
        backend._restore_mode = None
        backend._mode_transition_pending = False
        mode = "BIPED_STAND_DEFAULT"
        backend._check_standing = Mock(return_value=SimpleNamespace(
            action_desc=mode, current_action=SimpleNamespace(value=42)))
        backend._current_mode_desc = Mock(side_effect=[mode, CUSTOM_UPPER_MODE])
        backend._input_source = Mock()
        cancelled = Event()

        def switch(desc, code, timeout_s=8.0, *, check_cancel=None):
            if desc == CUSTOM_UPPER_MODE:
                cancelled.set()
                check_cancel()

        backend._switch_mode = Mock(side_effect=switch)
        with patch.dict(sys.modules, {"aimdk_msgs.msg": SimpleNamespace(McInputAction=Mock())}):
            self.assertFalse(backend.acquire(cancelled=cancelled)["ok"])
            self.assertEqual(backend._restore_mode, (mode, 42))
            self.assertTrue(backend.cleanup_pending)
            session = TeleopLinkSession(Mock(), Mock(), teleop=backend)
            session.tick()
        backend._switch_mode.assert_called_with(mode, 42, timeout_s=5.0)
        backend._input_source.assert_not_called()
        self.assertFalse(backend.active)

    def test_p1_mode_switch_timeout_still_rolls_back_when_robot_entered_custom_upper(self):
        """If SetMcAction entered 1014 but GetMcAction timed out, acquire() still rolls back to 1002."""
        import threading
        from types import SimpleNamespace
        from unittest.mock import patch
        import teleop_robot

        backend = teleop_robot.UpperBodyTeleopBackend.__new__(teleop_robot.UpperBodyTeleopBackend)
        backend._lock = threading.Lock()
        backend._authority = False
        backend._restore_mode = None
        backend._source_registered = False
        mode_state = {"desc": "BIPED_WALK_RUN"}
        switches = []

        backend._sample_getter = lambda: (
            time.monotonic(),
            SimpleNamespace(action_info=SimpleNamespace(action_desc="BIPED_WALK_RUN")),
        )
        backend._motion = SimpleNamespace(
            read_mode=lambda: SimpleNamespace(action_desc=mode_state["desc"])
        )
        backend._check_standing = lambda require_custom_upper=False: SimpleNamespace(
            action_desc=mode_state["desc"], current_action=SimpleNamespace(value=1002))

        def switch_that_times_out_on_1014(desc, code, timeout_s=8.0):
            switches.append((desc, code))
            mode_state["desc"] = desc
            if code == 1014:
                raise RuntimeError("GetMcAction timeout")

        backend._switch_mode = switch_that_times_out_on_1014
        backend._input_source = lambda *a, **kw: None

        fake_mc_action = SimpleNamespace(INPUTACTION_DELETE=2, INPUTACTION_ADD=1)
        fake_aimdk = SimpleNamespace(McInputAction=fake_mc_action)
        with patch.dict(sys.modules, {
            "aimdk_msgs": SimpleNamespace(msg=fake_aimdk),
            "aimdk_msgs.msg": fake_aimdk,
            "aimdk_msgs.srv": SimpleNamespace(GetMcAction=SimpleNamespace(Request=object)),
        }):
            res = backend.acquire(timeout_ms=500)

        self.assertFalse(res["ok"])
        self.assertFalse(backend.active)
        self.assertEqual(mode_state["desc"], "BIPED_WALK_RUN")
        self.assertEqual(switches, [("BIPED_CUSTOM_UPPER", 1014), ("BIPED_WALK_RUN", 1002)])

    def test_p1_release_preserves_externally_switched_mode(self):
        """Release must never overwrite an external/safety mode transition (e.g. BIPED_STAND_DEFAULT)."""
        import threading
        from types import SimpleNamespace
        from unittest.mock import patch
        import teleop_robot

        backend = teleop_robot.UpperBodyTeleopBackend.__new__(teleop_robot.UpperBodyTeleopBackend)
        backend._lock = threading.Lock()
        backend._authority = False
        backend._restore_mode = None
        backend._source_registered = False
        mode_state = {"desc": "BIPED_WALK_RUN"}
        switches = []

        backend._sample_getter = lambda: (
            time.monotonic(),
            SimpleNamespace(action_info=SimpleNamespace(action_desc="BIPED_WALK_RUN")),
        )
        backend._motion = SimpleNamespace(
            read_mode=lambda: SimpleNamespace(action_desc=mode_state["desc"])
        )
        backend._check_standing = lambda require_custom_upper=False: SimpleNamespace(
            action_desc=mode_state["desc"], current_action=SimpleNamespace(value=1002))

        def fake_switch(desc, code, timeout_s=8.0):
            switches.append((desc, code))
            mode_state["desc"] = desc

        backend._switch_mode = fake_switch
        backend._input_source = lambda *a, **kw: None

        fake_mc_action = SimpleNamespace(INPUTACTION_DELETE=2, INPUTACTION_ADD=1)
        fake_aimdk = SimpleNamespace(McInputAction=fake_mc_action)
        with patch.dict(sys.modules, {
            "aimdk_msgs": SimpleNamespace(msg=fake_aimdk),
            "aimdk_msgs.msg": fake_aimdk,
            "aimdk_msgs.srv": SimpleNamespace(GetMcAction=SimpleNamespace(Request=object)),
        }):
            self.assertTrue(backend.acquire(timeout_ms=500)["ok"])
            self.assertEqual(mode_state["desc"], "BIPED_CUSTOM_UPPER")

            # External controller / safety switches robot to BIPED_STAND_DEFAULT
            mode_state["desc"] = "BIPED_STAND_DEFAULT"
            rel = backend.release(restore_walk=True)

        self.assertTrue(rel["ok"])
        self.assertFalse(backend.active)
        # Mode remains BIPED_STAND_DEFAULT; NOT overwritten with BIPED_WALK_RUN!
        self.assertEqual(mode_state["desc"], "BIPED_STAND_DEFAULT")
        self.assertEqual(switches, [("BIPED_CUSTOM_UPPER", 1014)])

    def test_registration_failure_restores_only_mode_entered_by_this_session(self):
        from threading import Lock
        from types import SimpleNamespace
        from unittest.mock import Mock, patch
        from teleop_robot import CUSTOM_UPPER_MODE, RELEASE_MODE, UpperBodyTeleopBackend

        actions = SimpleNamespace(INPUTACTION_DELETE=2, INPUTACTION_ADD=1)
        # Synthetic stand code verifies that recovery uses the SDK sample.
        for initial_mode, code in ((RELEASE_MODE, 1002), ("BIPED_STAND_DEFAULT", 1234),
                                   ("BIPED_WHOLE_BODY_CTRL", 1005), (CUSTOM_UPPER_MODE, 1014)):
            with self.subTest(initial_mode=initial_mode):
                backend = UpperBodyTeleopBackend.__new__(UpperBodyTeleopBackend)
                backend._lock = Lock()
                backend._authority = backend._source_registered = False
                backend._restore_mode = None
                stale_info = SimpleNamespace(action_desc=initial_mode, current_action=SimpleNamespace(value=code))
                backend._check_standing = Mock(return_value=stale_info)
                backend._sample_getter = Mock(
                    return_value=(time.monotonic(), SimpleNamespace(action_info=stale_info))
                )
                backend._motion = Mock()
                backend._motion.read_mode.return_value.action_desc = CUSTOM_UPPER_MODE
                backend._switch_mode = Mock()
                backend._input_source = Mock(side_effect=[None, RuntimeError("registration failed"), None])
                with patch.dict(sys.modules, {
                    "aimdk_msgs": SimpleNamespace(),
                    "aimdk_msgs.msg": SimpleNamespace(McInputAction=actions),
                    "aimdk_msgs.srv": SimpleNamespace(GetMcAction=SimpleNamespace(Request=object)),
                }):
                    result = backend.acquire()

                self.assertFalse(result["ok"])
                self.assertFalse(backend.active)
                if initial_mode != CUSTOM_UPPER_MODE:
                    backend._motion.read_mode.assert_called_once()
                    self.assertEqual([c.args for c in backend._switch_mode.call_args_list],
                                     [(CUSTOM_UPPER_MODE, 1014), (initial_mode, code)])
                else:
                    backend._motion.read_mode.assert_not_called()
                    backend._switch_mode.assert_not_called()

    def test_stand_rollback_retry_and_normal_release(self):
        from threading import Lock
        from types import SimpleNamespace
        from unittest.mock import Mock, patch
        from teleop_robot import CUSTOM_UPPER_MODE, RELEASE_MODE, UpperBodyTeleopBackend

        actions = SimpleNamespace(INPUTACTION_DELETE=2, INPUTACTION_ADD=1)
        backend = UpperBodyTeleopBackend.__new__(UpperBodyTeleopBackend)
        backend._lock = Lock()
        backend._authority = backend._source_registered = False
        backend._restore_mode = None
        stand = SimpleNamespace(action_desc="BIPED_STAND_DEFAULT", current_action=SimpleNamespace(value=1234))
        backend._check_standing = Mock(return_value=stand)
        backend._current_mode_desc = Mock(return_value=CUSTOM_UPPER_MODE)
        backend._switch_mode = Mock(side_effect=[None, TimeoutError("restore"), None, None, None])
        backend._input_source = Mock(side_effect=[None, RuntimeError("registration failed"), None])
        with patch.dict(sys.modules, {"aimdk_msgs.msg": SimpleNamespace(McInputAction=actions)}):
            self.assertFalse(backend.acquire()["ok"])
            self.assertTrue(backend.cleanup_pending)
            self.assertTrue(backend.release()["ok"])
            backend._switch_mode.assert_called_with("BIPED_STAND_DEFAULT", 1234, timeout_s=5.0)
            self.assertFalse(backend.active)

            backend._input_source = Mock()
            self.assertTrue(backend.acquire()["ok"])
            self.assertTrue(backend.release()["ok"])
            backend._switch_mode.assert_called_with(RELEASE_MODE, 1002, timeout_s=5.0)


if __name__ == "__main__":
    unittest.main(verbosity=2)
