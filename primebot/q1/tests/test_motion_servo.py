"""Q1 servo ownership guards without ROS nodes or robot hardware."""
import importlib.util
import os
from pathlib import Path
import sys
import threading
import time
from types import ModuleType
import unittest
from unittest.mock import MagicMock, Mock, patch

Q1 = Path(__file__).resolve().parents[1]
ROOT = Q1.parents[1]
sys.path.insert(0, str(Q1))
sys.path.insert(0, str(ROOT))


def stub_module(name, **attributes):
    module = ModuleType(name)
    for key, value in attributes.items():
        setattr(module, key, value)
    module.__path__ = []
    return module


def load_motion_module():
    class Stub:
        pass

    msg = stub_module("aimdk_msgs.msg", **{
        name: type(name, (), {}) for name in (
            "CommonState", "JointCommand", "JointStateArray", "McActionStatus", "McCustomJointCommand",
            "McFormState", "McInputAction", "McLocomotionVelocity")
    })
    msg.McInputAction.INPUTACTION_ADD = 1
    msg.McInputAction.INPUTACTION_DELETE = 2
    srv = stub_module("aimdk_msgs.srv", **{
        name: type(name, (), {}) for name in ("GetMcAction", "SetMcAction", "SetMcInputSource")
    })
    qos = stub_module("rclpy.qos", QoSProfile=Stub, ReliabilityPolicy=Stub,
                       qos_profile_sensor_data=Stub())
    rclpy = stub_module("rclpy", create_node=lambda *_args, **_kwargs: None, qos=qos)
    executors = stub_module("rclpy.executors", SingleThreadedExecutor=Stub)
    srv.SetMcAction.Request = type("Request", (), {})
    aimdk = stub_module("aimdk_msgs", msg=msg, srv=srv)
    spec = importlib.util.spec_from_file_location("_q1_motion_servo_test", Q1 / "motion.py")
    module = importlib.util.module_from_spec(spec)
    replacements = {
        "rclpy": rclpy,
        "rclpy.executors": executors,
        "rclpy.qos": qos,
        "aimdk_msgs": aimdk,
        "aimdk_msgs.msg": msg,
        "aimdk_msgs.srv": srv,
    }
    with patch.dict(sys.modules, replacements):
        spec.loader.exec_module(module)
    return module


class MotionServoOwnershipTest(unittest.TestCase):
    def controller(self, motion_module):
        controller = motion_module.MotionController.__new__(motion_module.MotionController)
        controller.lock = threading.Lock()
        controller.cancel = threading.Event()
        controller.state = {"state": "idle", "busy": False}
        controller.held = None
        controller.pending = None
        controller.servo_enabled = True
        controller.servo_last_seq = 10
        controller.servo_external_motion = True
        controller.servo_transitioning = False
        controller.servo_transition_cancel = threading.Event()
        controller.servo_transition_generation = 0
        controller.servo_transition_thread = None
        controller.servo_transition_error = None
        controller.servo_active = False
        controller.servo_rearm_required = False
        controller.servo_velocity = (0.2, 0.0, 0.0)
        controller.servo_deadline = 0.0
        controller.servo_last_publish = 0.0
        return controller

    def test_live_servo_defaults_match_the_card_and_explicit_disable(self):
        from loco_servo import LocoServoCard

        module = load_motion_module()
        for environment, expected in (({}, False), ({"Q1_ENABLE_LIVE_SERVO": "1"}, True),
                                      ({"Q1_ENABLE_LIVE_SERVO": "0"}, False)):
            with self.subTest(environment=environment), patch.dict(os.environ, environment, clear=True), \
                 patch.object(module.rclpy, "create_node", return_value=Mock()), \
                 patch.object(module, "SingleThreadedExecutor"):
                controller = module.MotionController()
                card = LocoServoCard(Mock(), Mock())
            self.assertEqual(controller.servo_enabled, expected)
            self.assertEqual(card.hardware_enabled, expected)

    def test_servo_rpc_does_not_dispatch_when_the_executor_lock_times_out(self):
        module = load_motion_module()
        controller = self.controller(module)
        controller.rpc_lock = MagicMock()
        controller.rpc_lock.acquire.return_value = False
        client = Mock()

        with patch.object(module.time, "monotonic", return_value=10.):
            with self.assertRaises(RuntimeError):
                controller.call(client, Mock(), timeout_sec=.1)

        self.assertAlmostEqual(controller.rpc_lock.acquire.call_args.kwargs["timeout"], .1)
        client.call_async.assert_not_called()
        controller.rpc_lock.release.assert_not_called()

    def test_servo_rpc_lock_wait_consumes_the_spin_budget(self):
        module = load_motion_module()
        controller = self.controller(module)
        controller.rpc_lock = MagicMock()
        controller.node = Mock()
        controller.executor = Mock()
        client = Mock()
        now = [10.]

        def acquire(**_kwargs):
            now[0] += .075
            return True

        controller.rpc_lock.acquire.side_effect = acquire
        with patch.object(module.time, "monotonic", side_effect=lambda: now[0]):
            controller.call(client, Mock(), timeout_sec=.1)

        self.assertAlmostEqual(
            controller.executor.spin_until_future_complete.call_args.kwargs["timeout_sec"], .025)
        controller.rpc_lock.release.assert_called_once_with()

    def test_upper_body_dispatch_takes_motion_lock_before_rpc_and_releases_before_spin(self):
        module = load_motion_module()
        controller = self.controller(module)
        controller.rpc_lock = MagicMock()
        controller.close_deadline = None
        controller.cancel = threading.Event()
        controller.node = Mock()
        controller.executor = Mock()
        client = Mock()
        request = module.SetMcAction.Request()
        request.command = Mock(action_desc=module.waist.CUSTOM_UPPER[0])
        request.header = Mock()

        def acquire(**_kwargs):
            self.assertTrue(controller.lock.locked())
            return True

        def spin(*_args, **_kwargs):
            self.assertFalse(controller.lock.locked())

        controller.rpc_lock.acquire.side_effect = acquire
        controller.executor.spin_until_future_complete.side_effect = spin
        controller.call(client, request)
        controller.rpc_lock.release.assert_called_once_with()

    def test_disabling_loco_leaves_the_servo_walk_handoff_running(self):
        module = load_motion_module()
        controller = self.controller(module)
        controller.disabled_tools = set()
        controller.active_tool = None
        controller.cancel = threading.Event()
        controller.servo_transitioning = True

        reply = controller.handle("stop", {"_tool_name": "loco"})

        self.assertEqual(reply["state"], "idle")
        self.assertIn("loco", controller.disabled_tools)
        self.assertTrue(controller.servo_transitioning)
        self.assertFalse(controller.servo_transition_cancel.is_set())
        self.assertFalse(controller.cancel.is_set())

    def test_stop_move_still_cancels_the_servo_walk_handoff(self):
        module = load_motion_module()
        controller = self.controller(module)
        controller.disabled_tools = set()
        controller.active_tool = None
        controller.cancel = threading.Event()
        controller.servo_transitioning = True

        reply = controller.handle("stop_move", {"_tool_name": "loco"})

        self.assertFalse(reply["busy"])
        self.assertFalse(controller.servo_transitioning)
        self.assertTrue(controller.servo_transition_cancel.is_set())

    def test_loco_motion_blocks_servo_commands_and_servo_stop_frames(self):
        module = load_motion_module()
        for velocity in ((0.2, 0., 0.), (0., 0., 0.)):
            with self.subTest(velocity=velocity):
                controller = self.controller(module)
                controller.state = {"state": "publishing", "busy": True}
                controller.servo_external_motion = False
                controller.publish = Mock()
                controller.input_source = Mock()
                frame = {"seq": 11, "values": list(velocity)}
                with patch.object(module, "validate_frame", return_value=None):
                    reply = controller.set_servo_velocity(frame, deadline=time.monotonic() + 1)
                self.assertFalse(reply["accepted"])
                self.assertIn("loco", reply["reason"])
                controller.publish.assert_not_called()
                controller.input_source.assert_not_called()

    def test_posture_guard_rejects_velocity_and_consumes_sequence(self):
        motion_module = load_motion_module()
        controller = self.controller(motion_module)
        frame = {"seq": 11, "values": [0.2, 0.0, 0.0]}
        with patch.object(motion_module, "validate_frame", return_value=None):
            rejected = controller.set_servo_velocity(frame, deadline=time.monotonic() + 1)
            replayed = controller.set_servo_velocity(frame, deadline=time.monotonic() + 1)

        self.assertFalse(rejected["accepted"])
        self.assertIn("姿态动作", rejected["reason"])
        self.assertEqual(controller.servo_last_seq, 11)
        self.assertFalse(replayed["accepted"])
        self.assertIn("序号回退或重复", replayed["reason"])

    def test_stop_move_keeps_interrupt_rpc_alive_when_zero_publish_fails(self):
        motion_module = load_motion_module()
        controller = self.controller(motion_module)
        controller.servo_external_motion = False
        controller.servo_active = True
        controller.cancel = Mock()

        with patch.object(controller, "_stop_servo_locked", side_effect=RuntimeError("publisher gone")):
            result = controller.handle("stop_move", {"_tool_name": "loco"})

        self.assertEqual(result["state"], "idle")
        self.assertTrue(controller.servo_rearm_required)
        controller.cancel.set.assert_not_called()

    def test_failed_loco_precondition_does_not_require_servo_rearm(self):
        motion_module = load_motion_module()
        controller = self.controller(motion_module)
        controller.disabled_tools = set()
        controller.cancel = Mock()
        controller.servo_external_motion = False
        controller.servo_active = True

        def stop_servo():
            controller.servo_active = False

        with patch.object(controller, "_stop_servo_locked", side_effect=stop_servo) as stop_servo_mock, \
             patch.object(controller, "standing_mode", side_effect=ValueError("not standing")), \
             patch.object(motion_module, "Thread") as worker:
            result = controller.handle("move", {"_tool_name": "loco", "duration": 1.0, "publish_duration": 1.0})
        self.assertEqual(result["state"], "failed")
        self.assertFalse(controller.servo_active)
        self.assertFalse(controller.servo_rearm_required)
        stop_servo_mock.assert_called_once()
        worker.assert_not_called()

    def test_loco_handoff_stop_failure_returns_normal_motion_error(self):
        motion_module = load_motion_module()
        controller = self.controller(motion_module)
        controller.disabled_tools = set()
        controller.cancel = Mock()
        controller.servo_external_motion = False
        controller.servo_active = True

        with patch.object(controller, "_stop_servo_locked", side_effect=RuntimeError("publisher gone")) as stop, \
             patch.object(controller, "standing_mode", side_effect=ValueError("not standing")), \
             patch.object(motion_module, "Thread") as worker:
            result = controller.handle("move", {"_tool_name": "loco", "duration": 1.0, "publish_duration": 1.0})

        self.assertEqual(result["state"], "failed")
        self.assertEqual(result["error"], "not standing")
        stop.assert_called_once()
        worker.assert_not_called()

    def test_accepted_loco_action_requires_servo_rearm(self):
        motion_module = load_motion_module()
        controller = self.controller(motion_module)
        controller.disabled_tools = set()
        controller.cancel = Mock()
        controller.servo_external_motion = False
        with patch.object(controller, "standing_mode"), patch.object(motion_module, "Thread") as worker:
            result = controller.handle("move", {"_tool_name": "loco", "duration": 1.0, "publish_duration": 1.0})
        self.assertTrue(result["accepted"])
        self.assertTrue(controller.servo_rearm_required)
        worker.return_value.start.assert_called_once()

    def test_loco_worker_sets_rearm_before_start_and_releases_after_success(self):
        motion_module = load_motion_module()
        controller = self.controller(motion_module)
        controller.disabled_tools = set()
        controller.cancel = threading.Event()
        controller.servo_external_motion = False
        worker = Mock()
        worker.start.side_effect = lambda: self.assertTrue(controller.servo_rearm_required)
        with patch.object(controller, "standing_mode"), patch.object(motion_module, "Thread", return_value=worker):
            result = controller.handle("move", {"_tool_name": "loco", "duration": 1.0, "publish_duration": 1.0})
        self.assertTrue(result["accepted"])
        self.assertTrue(controller.servo_rearm_required)

        completion = Mock()
        completion.__enter__ = Mock(return_value=completion)
        completion.__exit__ = Mock(return_value=False)
        controller.pending = completion
        with patch.object(controller, "move", return_value={}):
            controller.run("move", {})

        self.assertFalse(controller.servo_rearm_required)
        self.assertEqual(controller.state["state"], "completed")
        completion.send.assert_called_once()

    def test_failed_loco_worker_keeps_servo_rearm_guard(self):
        motion_module = load_motion_module()
        controller = self.controller(motion_module)
        controller.state = {"state": "publishing", "busy": True}
        controller.active_tool = "loco"
        controller.servo_rearm_required = True
        controller.cancel = threading.Event()
        completion = Mock()
        completion.__enter__ = Mock(return_value=completion)
        completion.__exit__ = Mock(return_value=False)
        controller.pending = completion
        with patch.object(controller, "move", side_effect=RuntimeError("cleanup failed")):
            controller.run("move", {})

        self.assertTrue(controller.servo_rearm_required)
        self.assertEqual(controller.state["state"], "failed")

    def test_guard_has_single_owner_until_explicit_release(self):
        motion_module = load_motion_module()
        controller = self.controller(motion_module)
        controller.servo_external_motion = False

        self.assertTrue(controller.begin_external_motion()["accepted"])
        self.assertTrue(controller.servo_external_motion)
        second = controller.begin_external_motion()
        self.assertFalse(second["accepted"])
        controller.end_external_motion()
        self.assertFalse(controller.servo_external_motion)

    def test_lease_expiry_publishes_zero_before_releasing_input_source(self):
        motion_module = load_motion_module()
        controller = self.controller(motion_module)
        controller.servo_external_motion = False
        controller.servo_active = True
        controller.servo_deadline = 9.0
        events = []
        controller.publish = lambda velocity: events.append(("publish", velocity))
        controller.input_source = lambda action, **kwargs: events.append(("source", action))

        with patch.object(motion_module.time, "monotonic", return_value=10.0):
            controller.servo_tick()

        self.assertEqual(events, [("publish", motion_module.ZERO),
                                  ("source", motion_module.McInputAction.INPUTACTION_DELETE)])
        self.assertFalse(controller.servo_active)
        self.assertEqual(controller.servo_velocity, motion_module.ZERO)

    def test_servo_tick_contains_stop_failures_on_expiry_and_guard_errors(self):
        motion_module = load_motion_module()
        for expired in (True, False):
            with self.subTest(expired=expired):
                controller = self.controller(motion_module)
                controller.servo_external_motion = False
                controller.servo_active = True
                controller.servo_deadline = 9.0 if expired else 20.0
                with patch.object(motion_module.time, "monotonic", return_value=10.0), \
                     patch.object(controller, "_servo_ready", side_effect=RuntimeError("guard failed")), \
                     patch.object(controller, "_stop_servo_locked", side_effect=RuntimeError("stop failed")), \
                     patch("builtins.print") as log:
                    controller.servo_tick()
                self.assertTrue(log.called)


    def test_non_walk_velocity_starts_one_async_walk_transition(self):
        motion_module = load_motion_module()
        controller = self.controller(motion_module)
        controller.servo_external_motion = False
        info = type("Info", (), {"action_desc": "BIPED_CUSTOM_UPPER"})()
        frame = {"seq": 11, "values": [0.2, 0.0, 0.0]}
        with patch.object(controller, "_servo_ready", side_effect=ValueError("not WALK")), \
             patch.object(controller, "standing_mode", return_value=info), \
             patch.object(controller, "_start_servo_transition_locked") as start, \
             patch.object(motion_module, "validate_frame", return_value=None):
            result = controller.set_servo_velocity(frame, deadline=time.monotonic() + 1)

        self.assertFalse(result["accepted"])
        self.assertIn("切换到已就绪的 WALK", result["reason"])
        start.assert_called_once_with()

    def test_non_walk_readiness_uses_cached_telemetry_without_mode_rpc(self):
        module = load_motion_module()
        module.McFormState.BIPEDAL = 1
        module.McActionStatus.RUNNING = 1
        for age, transitions in ((.1, 1), (1.0, 0)):
            with self.subTest(telemetry_age=age):
                controller = self.controller(module)
                controller.servo_external_motion = False
                message = Mock(is_fallen=False, is_moving=False)
                message.lift_state.is_lifted = False
                message.form_state.current_form = module.McFormState.BIPEDAL
                message.posture.roll = message.posture.pitch = 0.0
                message.action_info.action_desc = "BIPED_CUSTOM_UPPER"
                message.action_info.status.value = module.McActionStatus.RUNNING
                message.action_info.switch_ready = True
                message.motion_status.player_state.value = 0
                controller.sample = (10.0 - age, message)
                controller.call = Mock(side_effect=AssertionError("readiness issued a mode RPC"))
                frame = {"seq": 11, "values": [0.2, 0.0, 0.0]}
                with patch.object(module.time, "monotonic", return_value=10.0), \
                        patch.object(module, "validate_frame", return_value=None), \
                        patch.object(controller, "_start_servo_transition_locked") as start:
                    result = controller.set_servo_velocity(frame, deadline=10.2)
                self.assertFalse(result["accepted"])
                controller.call.assert_not_called()
                self.assertEqual(start.call_count, transitions)

    def test_zero_velocity_cancels_pending_walk_transition(self):
        motion_module = load_motion_module()
        controller = self.controller(motion_module)
        controller.servo_external_motion = False
        controller.servo_transitioning = True
        controller.servo_transition_cancel = threading.Event()
        frame = {"seq": 11, "values": [0.0, 0.0, 0.0]}
        with patch.object(controller, "_cancel_servo_transition_locked") as cancel, \
             patch.object(motion_module, "validate_frame", return_value=None):
            result = controller.set_servo_velocity(frame, deadline=time.monotonic() + 1)

        self.assertTrue(result["accepted"])
        self.assertTrue(result["stopped"])
        cancel.assert_called_once_with()

    def test_transition_worker_releases_gate_after_success(self):
        motion_module = load_motion_module()
        controller = self.controller(motion_module)
        controller.servo_external_motion = False
        controller.servo_transitioning = True
        controller.servo_transition_generation = 4
        controller.servo_transition_thread = object()
        cancel = threading.Event()
        with patch.object(controller, "prepare_walking") as prepare:
            controller._run_servo_transition(4, cancel)

        prepare.assert_called_once_with(cancel_event=cancel)
        self.assertFalse(controller.servo_transitioning)
        self.assertIsNone(controller.servo_transition_thread)
        self.assertIsNone(controller.servo_transition_error)

    def test_close_joins_active_and_previously_cancelled_transitions_before_destroying_ros(self):
        module = load_motion_module()
        for already_cancelled in (False, True):
            with self.subTest(already_cancelled=already_cancelled):
                controller = self.controller(module)
                controller.closing = threading.Event()
                controller.worker = None
                controller.executor = Mock()
                controller.node = Mock()
                controller.servo_transitioning = True
                transition = Mock()
                transition.is_alive.return_value = False
                controller.servo_transition_thread = transition
                if already_cancelled:
                    controller._cancel_servo_transition_locked()

                def join(*, timeout):
                    self.assertEqual(timeout, 3)
                    self.assertTrue(controller.servo_transition_cancel.is_set())
                    controller.executor.shutdown.assert_not_called()
                    controller.node.destroy_node.assert_not_called()

                transition.join.side_effect = join
                controller.close()

                transition.join.assert_called_once_with(timeout=3)
                controller.executor.shutdown.assert_called_once_with()
                controller.node.destroy_node.assert_called_once_with()

    def test_close_preserves_ros_while_cancelled_transition_still_runs(self):
        module = load_motion_module()
        controller = self.controller(module)
        controller.closing = threading.Event()
        controller.worker = None
        controller.executor = Mock()
        controller.node = Mock()
        controller.servo_transitioning = True
        transition = Mock()
        transition.is_alive.return_value = True
        controller.servo_transition_thread = transition

        controller.close()

        transition.join.assert_called_once_with(timeout=3)
        self.assertTrue(controller.servo_transition_cancel.is_set())
        controller.executor.shutdown.assert_not_called()
        controller.node.destroy_node.assert_not_called()

    def test_cancelled_transition_exits_before_its_thread_handle_is_replaced(self):
        module = load_motion_module()
        controller = self.controller(module)
        transition = Mock()
        transition.is_alive.return_value = True
        controller.servo_transitioning = True
        controller.servo_transition_thread = transition
        controller._cancel_servo_transition_locked()

        with patch.object(module, "Thread") as thread:
            controller._start_servo_transition_locked()
            thread.assert_not_called()
            self.assertIs(controller.servo_transition_thread, transition)
            self.assertFalse(controller.servo_transitioning)

            transition.is_alive.return_value = False
            controller._start_servo_transition_locked()
            thread.return_value.start.assert_called_once_with()
            self.assertIs(controller.servo_transition_thread, thread.return_value)
            self.assertTrue(controller.servo_transitioning)

    def test_vendor_slew_starts_from_actual_output_after_refused_frames(self):
        module = load_motion_module()
        controller = self.controller(module)
        controller.servo_external_motion = True
        controller.servo_velocity = module.ZERO
        controller.publish = Mock()
        frame = {"seq": 11, "values": [0.3, 0.0, 0.0]}
        with (
            patch.object(module, "validate_frame", return_value=None),
            patch.object(controller, "_servo_ready"),
            patch.object(controller, "input_source"),
        ):
            for seq in (11, 12):
                frame["seq"] = seq
                self.assertFalse(controller.set_servo_velocity(frame, deadline=time.monotonic() + 1)["accepted"])
            controller.publish.assert_not_called()
            self.assertEqual(controller.servo_velocity, module.ZERO)

            controller.servo_external_motion = False
            frame["seq"] = 13
            self.assertTrue(controller.set_servo_velocity(frame, deadline=time.monotonic() + 1)["accepted"])
            controller.publish.assert_called_once_with((0.2, 0.0, 0.0))
            frame["seq"] = 14
            self.assertTrue(controller.set_servo_velocity(frame, deadline=time.monotonic() + 1)["accepted"])
            self.assertEqual(controller.servo_velocity, (0.3, 0.0, 0.0))

    def test_vendor_slew_preserves_the_radial_envelope_and_immediate_zero(self):
        import math

        module = load_motion_module()
        controller = self.controller(module)
        controller.servo_external_motion = False
        controller.servo_velocity = module.ZERO
        controller.publish = Mock()
        targets = ((.3, 0., .3), (.3, 0., .3), (-.21, .21, -.3), (0., -.3, .3))
        with (
            patch.object(module, "validate_frame", return_value=None),
            patch.object(controller, "_servo_ready"),
            patch.object(controller, "input_source"),
        ):
            for seq, target in enumerate(targets, 11):
                previous = controller.servo_velocity
                frame = {"seq": seq, "values": list(target)}
                self.assertTrue(controller.set_servo_velocity(frame, deadline=time.monotonic() + 1)["accepted"])
                self.assertLessEqual(max(abs(value - old) for value, old in zip(controller.servo_velocity, previous)),
                                     module.MAX_ACCEL_STEP + 1e-12)
                self.assertLessEqual(math.hypot(*controller.servo_velocity[:2]), .3 + 1e-12)
            frame = {"seq": 15, "values": [0., 0., 0.]}
            self.assertTrue(controller.set_servo_velocity(frame, deadline=time.monotonic() + 1)["accepted"])
            self.assertEqual(controller.servo_velocity, module.ZERO)
            controller.publish.assert_called_with(module.ZERO)

    def test_servo_source_lease_uses_an_int32_timeout(self):
        motion_module = load_motion_module()
        controller = self.controller(motion_module)
        controller.servo_external_motion = False
        frame = {"seq": 11, "values": [0.2, 0.0, 0.2]}
        with patch.object(controller, "_servo_ready"), \
             patch.object(controller, "input_source") as input_source, \
             patch.object(controller, "_publish_servo_locked"), \
             patch.object(motion_module, "validate_frame", return_value=None):
            result = controller.set_servo_velocity(frame, deadline=time.monotonic() + 1)

        self.assertTrue(result["accepted"])
        input_source.assert_called_once_with(
            motion_module.McInputAction.INPUTACTION_ADD, timeout_ms=300,
            call_timeout_sec=motion_module.SERVO_SOURCE_RPC_TIMEOUT_S)
        self.assertIs(type(input_source.call_args.kwargs["timeout_ms"]), int)

    def test_servo_keeps_the_boundary_deadline_after_acquiring_the_source(self):
        module = load_motion_module()
        for rpc_elapsed, accepted in ((0.01, True), (0.03, False)):
            with self.subTest(rpc_elapsed=rpc_elapsed):
                controller = self.controller(module)
                controller.servo_external_motion = False
                now = [10.0]
                events = []

                def source(action, **options):
                    events.append((action, options))
                    if action == module.McInputAction.INPUTACTION_ADD:
                        now[0] += rpc_elapsed

                controller.input_source = source
                controller.publish = Mock()
                frame = {"seq": 11, "values": [0.2, 0.0, 0.0]}
                with patch.object(controller, "_servo_ready"), \
                     patch.object(module, "validate_frame", return_value=None), \
                     patch.object(module.time, "monotonic", side_effect=lambda: now[0]):
                    result = controller.set_servo_velocity(frame, deadline=10.025)

                self.assertEqual(result["accepted"], accepted)
                self.assertAlmostEqual(events[0][1]["call_timeout_sec"], 0.025)
                if accepted:
                    self.assertEqual(controller.servo_deadline, 10.025)
                    controller.publish.assert_called_once_with((0.2, 0.0, 0.0))
                else:
                    self.assertFalse(controller.servo_active)
                    self.assertTrue(all(call.args[0] == module.ZERO for call in controller.publish.call_args_list))

    def test_servo_source_cleanup_uses_a_short_rpc_timeout(self):
        motion_module = load_motion_module()
        controller = self.controller(motion_module)
        controller.servo_active = True
        controller.publish = lambda _velocity: None
        with patch.object(controller, "input_source") as input_source:
            controller._stop_servo_locked()
        input_source.assert_called_once_with(motion_module.McInputAction.INPUTACTION_DELETE,
                                             missing_ok=True, call_timeout_sec=0.1)


if __name__ == "__main__":
    unittest.main()
