"""Preview-card lifecycle and bridge contracts; ROS is simulated on the Mac."""
from collections import deque
import contextlib
import io
import json
from pathlib import Path
import sys
import tempfile
import threading
import time
import types
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from agibot.A3.teleop_card import TeleopPreviewCard
from agibot.A3.teleop_pipeline import OfflinePipeline
from agibot.A3.teleop_kinematics import A3Kinematics, JOINT_NAMES, WAIST_NAMES
from agibot.A3.teleop_bridge import PreviewBridge, JointSamples, core_environment, serve, subscribe_pnc_raw_monitor
from common.teleop_contract import validate_feedback
import test_teleop_session as fixtures


class FakeBridge:
    def __init__(self):
        self.events = deque()
        self.published = []
        self.closed = False
        self.fault = None

    def drain(self):
        self.check()
        result = list(self.events)
        self.events.clear()
        return result

    def check(self):
        if self.fault:
            raise ValueError(self.fault)

    def publish(self, value):
        self.published.append(value)

    def close(self):
        self.closed = True


class CardTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.kin = A3Kinematics()

    def setUp(self):
        self.input = fixtures.SessionTests()
        self.input.setUp()
        self.bridges = []
        self.sequence = 0
        self.positions = [-.25, .3, .15, .5, .1, -.2, .1,
                          -.25, -.3, -.15, .5, -.1, -.2, -.1]
        self.card = TeleopPreviewCard(clock=lambda: self.input.now, background=False,
            pipeline_factory=lambda **kwargs: OfflinePipeline(**kwargs, solver=self.kin.solve),
            bridge_factory=self.bridge)
        self.card.clock_id = "boot"
        self.addCleanup(self.card.stop)

    def bridge(self):
        value = FakeBridge()
        self.bridges.append(value)
        return value

    def start(self):
        result = self.card.dispatch("start", {"input_topic": "/teleop/command"})
        self.assertEqual(result["state"], "ready", result)

    def frame(self, **kwargs):
        self.card.bridge.events.append({"kind": "input", "data": json.dumps(self.input.frame(**kwargs))})

    def feedback(self):
        self.sequence += 1
        self.card.bridge.events.append({"kind": "feedback", "sequence": self.sequence, "epoch": 1,
            "groups": {"arm": {"name": list(JOINT_NAMES), "position": list(self.positions),
                               "received_ns": self.input.now},
                       "waist": {"name": list(WAIST_NAMES), "position": [0., 0., 0.],
                                 "received_ns": self.input.now}}})

    def engage(self):
        self.start()
        buttons = {"left": ["x"], "right": ["a"]}
        for _ in range(11):
            self.feedback()
            self.frame(buttons=buttons)
            self.card.step()
            self.input.now += 100_000_000
        self.feedback()
        self.frame()
        self.card.step()
        self.frame(grips=(1., 1.))
        self.card.step()
        self.assertTrue(self.card.pipeline.session.engaged)

    def finish_solve(self):
        deadline = time.monotonic()+2
        while not self.card.pipeline.future.done() and time.monotonic() < deadline:
            time.sleep(.001)
        self.assertTrue(self.card.pipeline.future.done())
        self.input.now += 10_000_000
        self.card.step()
        self.input.now += 10_000_000
        self.card.step()

    def test_registration_and_bundle_start_are_inert(self):
        self.assertEqual(self.card.get_tool()["name"], "teleop_control")
        self.assertEqual(self.card.start()["state"], "idle")
        self.assertIsNone(self.card.pipeline)
        self.assertEqual(self.bridges, [])

    def test_solver_acceptance_and_actual_reference_install_are_separate_receipts(self):
        self.engage()
        self.finish_solve()
        value = self.card.info()
        self.assertTrue(value["last_installed_result"]["installed_in_reference_executor"])
        self.assertEqual(value["last_installed_result"]["source_sequence"],
                         self.card.executor.last_target_install["sequence"])
        metrics = value["timing_trace"]["metrics"]
        self.assertIn("poll_to_install", metrics)
        self.assertIn("input_feedback_batch", metrics)
        self.assertIn("feedback_fk", metrics)
        self.assertIn("card_step_wall", metrics)

    def test_scheduler_expiry_during_poll_cannot_rearm_old_session(self):
        self.engage()
        self.finish_solve()
        # Submit a new candidate and make it ready while an older reference
        # remains installed, matching the field sequence 1494 -> candidate 1500.
        self.input.now += 10_000_000
        self.feedback()
        self.frame(grips=(1., 1.))
        self.card.step()
        deadline = time.monotonic()+2
        while not self.card.pipeline.future.done() and time.monotonic() < deadline:
            time.sleep(.001)
        real_poll = self.card.pipeline.poll
        installed_sequence = self.card.executor.target.token.sequence
        def raced_poll():
            result = real_poll()
            self.assertTrue(result["accepted"])
            self.input.now = self.card.executor.target.deadline_ns+1
            self.card.executor.tick()
            self.assertEqual(self.card.executor.state, "fault")
            return result
        with patch.object(self.card.pipeline, "poll", side_effect=raced_poll):
            self.card.step()
        self.assertFalse(self.card.pipeline.session.engaged)
        self.assertFalse(self.card.info()["last_accepted_result"]["installed_in_reference_executor"])
        self.assertEqual(self.card.executor.first_fault["target_sequence"], installed_sequence)
        self.assertIsNone(self.card.executor.lease)

    def test_first_rejection_survives_later_obsolete_result(self):
        self.engage()
        deadline = time.monotonic()+2
        while not self.card.pipeline.future.done() and time.monotonic() < deadline:
            time.sleep(.001)
        self.card.pipeline.poll()
        failed = {"offline": True, "output_active": False, "accepted": False,
                  "joints": None, "reason": "target_unreachable_or_not_converged"}
        with patch.object(self.card.pipeline, "poll", return_value=failed):
            self.card.step()
        self.frame()
        with patch.object(self.card.pipeline, "poll", return_value={
                **failed, "reason": "obsolete_or_expired_result"}):
            self.card.step()
        self.assertEqual(self.card.info()["first_rejection"]["reason"], failed["reason"])
        self.assertEqual(self.card.info()["last_result"]["reason"], "obsolete_or_expired_result")
        self.assertFalse(self.card.info()["session"]["offline_engaged"])

    def test_all_actions_declare_exact_parameter_sets(self):
        schema = self.card.get_tool()["inputSchema"]
        actions = {
            "info": [], "config": [], "start": ["input_topic"], "stop": [],
            "record_start": [], "record_stop": [], "recordings": [], "inspect": ["filename"],
            "start_difference": ["filename"], "play": ["filename", "execute"],
            "action_status": ["action_id"],
        }
        self.assertEqual(schema["properties"]["action"]["enum"], list(actions))
        self.assertEqual({key: value["params"] for key, value in schema["x-action-params"].items()}, actions)
        self.assertEqual(schema["x-action-params"]["play"]["required"], ["filename", "execute"])
        confirm = schema["properties"]["execute"]
        self.assertEqual(confirm["type"], "boolean")
        self.assertEqual(confirm["title"], "确认执行")
        self.assertIs(confirm["default"], False)
        self.assertEqual(schema["required"], ["action"])
        self.assertEqual(schema["x-completion"]["actions"], ["play"])
        self.assertEqual(schema["x-resource"], ["arm_l", "arm_r"])
        self.assertEqual(list(schema["properties"]), ["action", "input_topic", "filename", "execute", "action_id"])
        self.assertEqual(self.card.dispatch("prepare", {})["state"], "error")

    def test_advertised_start_rebuilds_only_a_retired_worker_without_rearming(self):
        self.start()
        worker = types.SimpleNamespace(available=False, prepare=lambda: "new-epoch")
        pipeline = self.card.pipeline
        with patch.object(pipeline, "worker", worker), patch.object(
                pipeline, "prepare_worker", wraps=pipeline.prepare_worker) as prepare:
            self.start()
            self.assertFalse(pipeline.session.engaged)
            self.assertEqual(pipeline.session.reason, "worker_ready_regrip_required")
            self.assertIsNone(self.card.executor.lease)
            worker.available = True
            self.start()
            prepare.assert_called_once()
            self.assertEqual(len(self.bridges), 1)

    def test_actuator_start_and_repeated_start_return_ready_then_stop_idle(self):
        self.assertEqual(self.card.info()["topic_in"], [{"port_id": "command", "format": "data/teleop-cmd"}])
        self.start()
        info = self.card.dispatch("info", {})
        self.assertEqual(info["state"], "ready")
        self.assertEqual(info["topic_in"], [
            {"port_id": "command", "format": "data/teleop-cmd", "topic": "/teleop/command"}])
        self.assertEqual(self.card.dispatch("start", {"input_topic": "/teleop/command"})["state"], "ready")
        self.assertEqual(len(self.bridges), 1)
        stopped = self.card.dispatch("stop", {})
        self.assertEqual(stopped["state"], "idle")
        self.assertEqual(stopped["topic_in"], [{"port_id": "command", "format": "data/teleop-cmd"}])

    def test_missing_input_and_live_request_are_rejected(self):
        self.assertEqual(self.card.dispatch("start", {})["state"], "error")
        self.assertEqual(self.card.dispatch("start", {
            "input_topic": "/teleop/command", "mode": "live", "motion_player_stopped": False})["state"], "error")
        self.assertIsNone(self.card.pipeline)

    def test_preview_card_records_late_frames_instead_of_pausing(self):
        self.engage()
        self.finish_solve()
        self.assertEqual(self.card.executor.gap_policy, "record")
        self.input.now += 38_000_000
        self.feedback()
        self.frame(grips=(1., 1.))
        self.card.step()
        self.assertTrue(self.card.pipeline.session.engaged)
        status = self.card.info()["reference_executor"]
        self.assertEqual(status["gap_counts"]["over_30ms"], 1)
        self.assertFalse(status["output_active"])

    def test_preview_result_never_claims_live_execution(self):
        self.engage()
        self.finish_solve()
        self.assertGreater(self.card.executor.sent_count, 0)
        feedback = self.card.feedback()
        validate_feedback(feedback, instance_id="pico", clock_id="boot", now_ns=self.input.now)
        self.assertEqual(feedback["state"], "hold")
        self.assertEqual(feedback["reason"], "preview_only_no_motion")
        self.assertFalse(feedback["execution"]["output_active"])
        self.assertFalse(feedback["execution"]["ownership_held"])
        json.dumps(self.card.info(), allow_nan=False)

    def test_release_edge_stops_simulation_before_next_tick(self):
        self.engage()
        self.finish_solve()
        count = self.card.executor.sent_count
        self.frame(grips=(0., 1.))
        self.frame(grips=(1., 1.))
        self.input.now += 10_000_000
        self.card.step()
        self.assertEqual(self.card.executor.sent_count, count)
        self.assertFalse(self.card.pipeline.session.engaged)

    def test_stop_closes_all_resources_and_ignores_old_input(self):
        self.engage()
        executor, pipeline, bridge = self.card.executor, self.card.pipeline, self.card.bridge
        self.card.stop()
        self.assertTrue(executor.closed)
        self.assertTrue(pipeline.closed)
        self.assertTrue(bridge.closed)
        count = executor.sent_count
        self.card.receive_json(json.dumps(self.input.frame(grips=(1., 1.))))
        self.card.step()
        self.assertEqual(executor.sent_count, count)

    def test_restart_requires_new_baseline_and_does_not_use_old_result(self):
        self.engage()
        self.card.stop()
        self.start()
        self.feedback()
        self.frame(grips=(1., 1.))
        self.card.step()
        self.assertFalse(self.card.pipeline.session.mapped)
        self.assertEqual(self.card.executor.sent_count, 0)
        self.assertIsNone(self.card.info()["last_result"])

    def test_bad_json_pauses_without_output(self):
        self.engage()
        with self.assertRaises(ValueError):
            self.card.receive_json('{"sequence":1,"sequence":2}')
        self.assertFalse(self.card.pipeline.session.engaged)
        self.assertIsNone(self.card.executor.lease)

    def test_unknown_joint_names_are_not_guessed(self):
        self.start()
        self.feedback()
        event = self.card.bridge.events[0]
        event["groups"]["arm"]["name"][0] = "arm_joint_0"
        with self.assertRaises(KeyError):
            self.card.step()
        self.assertEqual(self.card.executor.sent_count, 0)

    def test_bridge_fault_stops_background_runtime_and_cleans_up(self):
        self.start()
        bridge, executor = self.card.bridge, self.card.executor
        bridge.fault = "preview_input_overflow"
        self.card._run()
        self.assertEqual(self.card.info()["state"], "error")
        self.assertTrue(bridge.closed)
        self.assertTrue(executor.closed)
        self.assertIsNone(self.card.pipeline)

    def test_stop_during_start_cancels_before_runtime_is_installed(self):
        entered, release = threading.Event(), threading.Event()
        old_factory = self.card.pipeline_factory
        def blocked(**kwargs):
            entered.set()
            release.wait(2)
            return old_factory(**kwargs)
        self.card.pipeline_factory = blocked
        results = []
        start = threading.Thread(target=lambda: results.append(
            self.card.dispatch("start", {"input_topic": "/teleop/command"})))
        start.start()
        self.assertTrue(entered.wait(1))
        stop = threading.Thread(target=self.card.stop)
        stop.start()
        self.assertTrue(self.card.cancel.wait(1))
        release.set()
        start.join(3)
        stop.join(3)
        self.assertFalse(start.is_alive())
        self.assertFalse(stop.is_alive())
        self.assertEqual(results[0]["state"], "error")
        self.assertIsNone(self.card.pipeline)
        self.assertFalse(self.card.running)

    def test_background_thread_stops_without_late_runtime(self):
        self.card.background = True
        self.start()
        thread = self.card.thread
        scheduler = self.card.executor._thread
        self.assertTrue(thread.is_alive())
        self.assertTrue(scheduler.is_alive())
        self.card.stop()
        self.assertFalse(thread.is_alive())
        self.assertFalse(scheduler.is_alive())
        self.assertIsNone(self.card.pipeline)

    def test_first_ik_with_80ms_delay_does_not_pause_grip(self):
        entered, release = threading.Event(), threading.Event()
        self.addCleanup(release.set)
        def slow(*args, **kwargs):
            entered.set()
            if not release.wait(2):
                raise RuntimeError("test_wait_failed")
            return self.kin.solve(*args, **kwargs)
        self.card.pipeline_factory = lambda **kwargs: OfflinePipeline(**kwargs, solver=slow)
        self.engage()
        self.assertTrue(entered.wait(1))
        for _ in range(8):
            self.input.now += 10_000_000
            self.feedback()
            self.frame(grips=(1., 1.))
            self.card.step()
        self.assertTrue(self.card.pipeline.session.engaged)
        self.assertEqual(self.card.executor.sent_count, 0)
        release.set()
        self.finish_solve()
        self.assertTrue(self.card.info()["last_result"]["accepted"])
        self.assertTrue(self.card.pipeline.session.engaged)
        self.assertGreater(self.card.executor.sent_count, 0)

    def test_cleanup_failure_does_not_skip_other_resources(self):
        closed = []
        class Resource:
            def __init__(self, name, fail=False):
                self.name, self.fail = name, fail
            def close(self):
                closed.append(self.name)
                if self.fail:
                    raise RuntimeError("test_close_failed")
        with self.assertRaisesRegex(RuntimeError, "preview_cleanup_unconfirmed"):
            self.card._close_resources(Resource("executor"), Resource("bridge", True), Resource("pipeline"))
        self.assertEqual(closed, ["executor", "bridge", "pipeline"])


class BridgeTests(unittest.TestCase):
    def test_input_overflow_latches_fault_instead_of_losing_release_edge(self):
        bridge = object.__new__(PreviewBridge)
        bridge.lock = threading.Lock()
        bridge.events = deque(maxlen=128)
        bridge.fault = None
        bridge.closed = threading.Event()
        bridge.ready = set()
        child = types.SimpleNamespace(stdout=io.StringIO("".join(
            json.dumps({"kind": "input", "data": str(n)})+"\n" for n in range(129))))
        bridge._read(child, "core")
        self.assertEqual(bridge.fault, "preview_input_overflow")
        self.assertEqual(len(bridge.events), 128)
        self.assertEqual(bridge.events[0]["data"], "0")

    def test_core_environment_is_loopback_and_clears_robot_discovery(self):
        profile = io.StringIO("""<dds xmlns="http://www.eprosima.com"><profiles>
          <transport_descriptors><transport_descriptor>
            <transport_id>lo_only</transport_id><type>UDPv4</type>
            <interfaceWhiteList><address>127.0.0.1</address></interfaceWhiteList>
          </transport_descriptor></transport_descriptors>
          <participant is_default_profile="true"><rtps>
            <userTransports><transport_id>lo_only</transport_id></userTransports>
            <useBuiltinTransports>false</useBuiltinTransports>
          </rtps></participant>
        </profiles></dds>""")
        with patch.dict("os.environ", {"ROS_DISCOVERY_SERVER": "robot", "ROS_SUPER_CLIENT": "TRUE"}):
            env = core_environment(profile)
        self.assertEqual(env["ROS_DOMAIN_ID"], "42")
        self.assertNotIn("ROS_DISCOVERY_SERVER", env)
        self.assertNotIn("ROS_SUPER_CLIENT", env)

    def test_non_loopback_profile_is_rejected(self):
        profile = Path(__file__).resolve().parents[1]/"cyclonedds.xml"
        with self.assertRaises(ValueError):
            core_environment(profile)

    def test_bridge_fault_is_not_hidden_as_empty_input(self):
        bridge = object.__new__(PreviewBridge)
        bridge.fault = "preview_input_overflow"
        bridge.children = []
        with self.assertRaisesRegex(ValueError, "preview_input_overflow"):
            bridge.drain()

    def test_ros_roles_do_not_create_robot_command_publishers(self):
        for role in ("core", "robot"):
            pubs, subs = [], []
            class Node:
                def __init__(self, name):
                    pass
                def create_subscription(self, kind, topic, callback, qos):
                    subs.append(topic)
                    return object()
                def create_publisher(self, kind, topic, qos):
                    pubs.append(topic)
                    return types.SimpleNamespace(publish=lambda msg: None)
                def destroy_node(self):
                    pass
            ros = types.ModuleType("rclpy")
            setup = []
            ros.init = lambda: setup.append("ros_init")
            ros.shutdown = lambda: None
            ros.ok = lambda: False
            node = types.ModuleType("rclpy.node")
            node.Node = Node
            qos = types.ModuleType("rclpy.qos")
            qos.QoSProfile = lambda **kwargs: kwargs
            qos.ReliabilityPolicy = types.SimpleNamespace(RELIABLE=1, BEST_EFFORT=2)
            std = types.ModuleType("std_msgs.msg")
            std.String = type("String", (), {})
            sensors = types.ModuleType("sensor_msgs.msg")
            sensors.JointState = type("JointState", (), {})
            with patch.dict(sys.modules, {"rclpy": ros, "rclpy.node": node, "rclpy.qos": qos,
                                         "std_msgs.msg": std, "sensor_msgs.msg": sensors}), \
                    patch("sys.stdin", io.StringIO("")), contextlib.redirect_stdout(io.StringIO()), \
                    patch("common.logsafe.install", side_effect=lambda **kw: setup.append(("logsafe", kw))):
                protocol = types.SimpleNamespace(sendall=lambda data: json.loads(data))
                serve(role, protocol)
            self.assertEqual(setup, [("logsafe", {"check_fd": False}), "ros_init"])
            self.assertEqual(pubs, ["/teleop/state"] if role == "core" else [])
            self.assertEqual(subs, ["/teleop/command"] if role == "core" else [
                "/motion/control/arm_joint_state", "/motion/control/waist_joint_state"])


class JointSamplesTests(unittest.TestCase):
    def setUp(self):
        self.samples = JointSamples()

    def update(self, group="arm", stamp=100, received=1000):
        names = JOINT_NAMES if group == "arm" else WAIST_NAMES
        return self.samples.update(group, names, [0.]*len(names), stamp, received)

    def test_both_groups_required_and_original_receive_times_preserved(self):
        self.update()
        self.assertIsNone(self.samples.snapshot())
        self.update("waist", received=1100)
        value = self.samples.snapshot()
        self.assertEqual(value["groups"]["arm"]["received_ns"], 1000)
        self.assertIsNone(self.samples.snapshot())

    def test_repeated_source_stamp_does_not_refresh_age(self):
        self.update()
        self.update("waist")
        self.samples.snapshot()
        self.assertFalse(self.update(received=2000))
        self.assertIsNone(self.samples.snapshot())
        self.assertEqual(self.samples.groups["arm"]["received_ns"], 1000)

    def test_source_restart_changes_epoch_and_requires_both_groups_again(self):
        self.update()
        self.update("waist")
        self.samples.snapshot()
        self.update(stamp=1)
        self.assertIsNone(self.samples.snapshot())
        self.update("waist", stamp=2)
        self.assertEqual(self.samples.snapshot()["epoch"], 2)

    def test_missing_source_stamp_and_nonfinite_values_rejected(self):
        with self.assertRaisesRegex(ValueError, "joint_source_timestamp_missing"):
            self.update(stamp=0)
        with self.assertRaises(ValueError):
            self.samples.update("arm", JOINT_NAMES, [float("nan")]*14, 1, 1)

    def test_snapshot_is_not_mutable_by_consumer(self):
        self.update()
        self.update("waist")
        value = self.samples.snapshot()
        value["groups"]["arm"]["position"][0] = 100.
        self.assertEqual(self.samples.groups["arm"]["position"][0], 0.)


class LiveTeleopCardTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.kin = A3Kinematics()

    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.input = fixtures.SessionTests()
        self.input.setUp()
        self.bridges = []
        self.published = []
        self.stop_ack = {"confirmed": True, "max_joint_velocity_rad_s": 0.0073,
                         "reason": "measured_joints_settled"}
        self.positions = [-.25, .3, .15, .5, .1, -.2, .1,
                          -.25, -.3, -.15, .5, -.1, -.2, -.1]
        self.feedback_seq = 0
        def make_bridge(*, live=False):
            bridge = FakeBridge()
            bridge.live = live
            bridge.send_arm_reference = lambda names, pos, vel, eff: self.published.append(
                (tuple(names), tuple(pos), tuple(vel), tuple(eff)))
            bridge.stop_arm_output = lambda: dict(self.stop_ack) if self.stop_ack is not None else None
            self.bridges.append(bridge)
            return bridge
        self.card = TeleopPreviewCard(
            pipeline_factory=lambda **kw: OfflinePipeline(**kw, solver=self.kin.solve),
            bridge_factory=make_bridge,
            motion_player_probe=lambda: True,
            default_mode="live",
            clock=lambda: self.input.now,
            background=False,
            recordings_dir=Path(self.tmp.name) / "recordings",
            lock_path=str(Path(self.tmp.name) / "arm.lock"))
        self.card.clock_id = "boot"

    def tearDown(self):
        self.card.stop()
        self.tmp.cleanup()

    def _mode_event(self, motion=True):
        return {"kind": "mode", "received_ns": self.input.now,
                "value": {"header": {"code": "0"}, "info": {
                    "current_action": "MotionControlAction_MOTION" if motion else "MotionControlAction_IDLE",
                    "status": "MotionControlActionStatus_RUNNING"}}}

    def _estop_event(self, active=False):
        return {"kind": "estop", "received_ns": self.input.now,
                "value": {"data": {"wired_emergency_stop": active, "wireless_emergency_stop": False,
                                   "software_emergency_stop": False, "reason": "Reason_UNDEFINED"}}}

    def _feedback_event(self):
        self.feedback_seq += 1
        return {"kind": "feedback", "sequence": self.feedback_seq, "epoch": 1, "groups": {
            "arm": {"name": list(JOINT_NAMES), "position": list(self.positions),
                    "received_ns": self.input.now, "source_stamp_ns": self.input.now},
            "waist": {"name": list(WAIST_NAMES), "position": [0., 0., 0.],
                      "received_ns": self.input.now, "source_stamp_ns": self.input.now}}}

    def _start_live(self):
        res = self.card.dispatch("start", {"input_topic": "/teleop/command"})
        self.assertEqual(res["state"], "ready")
        self.assertEqual(res["mode"], "live")
        self.assertFalse(res["preview_only"])
        self.assertTrue(self.card.bridge.live)

    def _calibrate_and_grip(self, with_conditions=True):
        bridge = self.card.bridge
        buttons = {"left": ["x"], "right": ["a"]}
        for _ in range(11):
            if with_conditions:
                bridge.events.append(self._mode_event(True))
                bridge.events.append(self._estop_event(False))
            bridge.events.append(self._feedback_event())
            bridge.events.append({"kind": "input", "data": json.dumps(self.input.frame(buttons=buttons))})
            self.card.step()
            self.input.now += 100_000_000
        if with_conditions:
            bridge.events.append(self._estop_event(False))
        bridge.events.append(self._feedback_event())
        bridge.events.append({"kind": "input", "data": json.dumps(self.input.frame())})
        self.card.step()
        self.input.now += 10_000_000
        if with_conditions:
            bridge.events.append(self._estop_event(False))
        bridge.events.append(self._feedback_event())
        bridge.events.append({"kind": "input", "data": json.dumps(self.input.frame(grips=(1., 1.)))})
        self.card.step()

    def _live_tick(self, grips=None):
        self.input.now += 10_000_000
        events = self.card.bridge.events
        events.extend([self._estop_event(), self._feedback_event()])
        if grips is not None:
            events.append({"kind": "input", "data": json.dumps(self.input.frame(grips=grips))})
        self.card.step()

    def _capture_live_frames(self):
        self._start_live()
        recording = self.card.dispatch("record_start", {})["recording"]
        self.assertTrue(recording["active"])
        self.assertEqual(recording["frames"], 0)
        self._calibrate_and_grip()
        self.card.pipeline.future.result(timeout=2)
        self._live_tick()  # Install the first target before the next 100 Hz write.
        self._live_tick()
        # A small feedback change must not replace the transmitted reference on disk.
        self.positions[0] += .01
        self._live_tick()
        self.positions[0] -= .01
        self.assertEqual(self.card.info()["recording"]["frames"], 2)
        return {"filename": recording["filename"]}

    def test_recording_survives_input_gap_with_fresh_feedback_until_original_deadline(self):
        args = self._capture_live_frames()
        target = self.card.executor.target
        # 模拟现场约 167 ms 没有新手柄输入，关节反馈和 100 Hz 调度继续。
        for _ in range(14):
            self._live_tick()
        self.assertEqual(self.input.now - target.token.received_ns, 170_000_000)
        self.assertTrue(self.card.info()["recording"]["active"])
        self.assertIs(self.card.executor.target, target)
        self.assertEqual(target.deadline_ns, target.token.received_ns + 300_000_000)
        self._live_tick(grips=(1., 1.))
        self.card.pipeline.future.result(timeout=2)
        self._live_tick()
        self.assertGreater(self.card.executor.target.token.sequence, target.token.sequence)
        self.assertEqual(self.card.info()["recording"]["filename"], args["filename"])
        self.assertEqual(self.card.info()["recording"]["frames"], len(self.published))

    def test_tracking_does_not_emit_or_record_an_expired_target_at_300_ms(self):
        self._capture_live_frames()
        target = self.card.executor.target
        for _ in range(26):
            self._live_tick()
        self.assertEqual(self.input.now - target.token.received_ns, 290_000_000)
        self.assertTrue(self.card.info()["recording"]["active"])
        count = len(self.published)
        self._live_tick()
        info = self.card.info()
        self.assertEqual(info["recording"]["reason"], "executor_target_expired")
        self.assertEqual(len(self.published), count)
        self.assertEqual(info["recording"]["frames"], count)
        self.assertFalse(info["output_active"])

    def test_record_stop_saves_only_sent_arm_frames_and_keeps_live_control(self):
        args = self._capture_live_frames()
        saved = self.card.dispatch("record_stop", {})
        self.assertTrue(saved["complete"], saved)
        self.assertEqual(saved["filename"], args["filename"])
        self.assertIsNone(self.card.info()["recording"])
        self.assertTrue(self.card.info()["output_active"])
        self.assertEqual(self.card.dispatch("recordings", {})["recordings"], [args["filename"]])
        inspected = self.card.dispatch("inspect", args)
        self.assertEqual(inspected["joint_names"], list(JOINT_NAMES))
        self.assertEqual([f["target_q"] for f in inspected["preview"]], [list(f[1]) for f in self.published])
        play = {**args, "execute": True}
        self.assertEqual(self.card.dispatch("play", play)["error"], "stop_following_and_recording_before_replay")
        self.positions[0] += .06
        self._live_tick(grips=(0., 0.))
        delta = self.card.dispatch("start_difference", args)
        self.assertFalse(delta["ready"])
        self.assertAlmostEqual(delta["joint_delta_rad"][0], .06)
        self.assertTrue(delta["can_trial"])
        self.assertEqual(delta["mode"], "move_to_start")
        self.assertEqual(len(self.published), 2)
        self.assertEqual(self.card.dispatch("play", play)["state"], "running")
        self._live_tick()
        self.assertEqual(len(self.published), 3)
        self.assertAlmostEqual(self.published[-1][1][0], self.positions[0] - .001)
        self.assertEqual(self.card.info()["replay"]["reason"], "moving_to_start")

    def _start_teaching_capture(self):
        self._start_live()
        self._calibrate_and_grip()
        mapping = self.card.info()["session"]["mapping_epoch"]
        result = self.card.dispatch("record_start", {"expected_mapping": mapping})
        return {"filename": result["recording"]["filename"], "expected_mapping": mapping}

    def _send_teaching_frames(self):
        self.card.pipeline.future.result(timeout=2)
        self._live_tick()
        self._live_tick()
        self._live_tick()
        self._live_tick(grips=(0., 0.))
        status = self.card.info()["recording"]
        self.assertTrue(status["active"] and status["paused"], status)
        self.assertIsNone(self.card.executor.bus.owner)
        return status

    def test_teaching_can_regrip_and_recalibrate_without_splitting_a_recording(self):
        args = self._start_teaching_capture()
        first = self._send_teaching_frames()
        # Remain idle with fresh input. No held frames should fill the timeline.
        for _ in range(40):
            self._live_tick(grips=(0., 0.))
        self.assertEqual(self.card.info()["recording"], first)
        self._live_tick(grips=(1., 1.))
        second = self._send_teaching_frames()
        self.assertGreater(second["sent_frames"], first["sent_frames"])
        self._calibrate_and_grip()
        third = self._send_teaching_frames()
        self.assertEqual(third["filename"], args["filename"])
        self.assertGreater(third["sent_frames"], second["sent_frames"])
        self.assertLess(third["duration_s"], .4)
        self.assertGreater(self.card.info()["session"]["mapping_epoch"], args["expected_mapping"])
        wrong = dict(args, expected_mapping=args["expected_mapping"] + 1)
        self.assertEqual(self.card.dispatch("finish", wrong)["error"], "teaching_session_changed")
        saved = self.card.dispatch("finish", args)
        self.assertTrue(saved["complete"], saved)
        self.assertEqual(saved["frames"], third["frames"])
        self.assertEqual(self.card.store.names(), [args["filename"]])
        self.assertFalse(self.card.info()["session"]["mapped"])

    def test_teaching_recalibration_before_first_frame_keeps_the_capture(self):
        args = self._start_teaching_capture()
        # The simulated clock advances through X+A faster than the solver
        # thread can run. Deliver the old result only after recalibration.
        previous = self.card.pipeline.future
        with patch.object(previous, "done", return_value=False):
            self._live_tick(grips=(0., 0.))
            self.assertEqual(self.card.info()["recording"]["frames"], 0)
            self._calibrate_and_grip()
        previous.result(timeout=2)
        self._live_tick()
        self.assertEqual(self.card.last_result["reason"], "obsolete_or_expired_result")
        self.assertFalse(self.published)
        self.assertIsNot(self.card.pipeline.future, previous)
        self._send_teaching_frames()
        saved = self.card.dispatch("finish", args)
        self.assertTrue(saved["complete"], saved)
        self.assertEqual(saved["filename"], args["filename"])

    def test_teaching_recalibration_while_paused_can_finish_without_another_grip(self):
        args = self._start_teaching_capture()
        first = self._send_teaching_frames()
        self._calibrate_and_grip()
        self._live_tick(grips=(0., 0.))
        self.assertEqual(self.card.info()["recording"]["sent_frames"], first["sent_frames"])
        saved = self.card.dispatch("finish", args)
        self.assertTrue(saved["complete"], saved)
        self.assertEqual(saved["frames"], first["frames"])

    def test_finish_after_limit_releases_the_mapping_that_continued_recording(self):
        args = self._start_teaching_capture()
        self._send_teaching_frames()
        self._calibrate_and_grip()
        self.card.pipeline.future.result(timeout=2)
        for _ in range(3):
            self._live_tick()
        self.assertTrue(self.card.info()["output_active"])
        self.card.executor.capture.finish("recording_limit")
        self.assertTrue(self.card.dispatch("finish", args)["complete"])
        self.assertIsNone(self.card.executor.bus.owner)
        self.assertFalse(self.card.info()["session"]["mapped"])

    def test_finish_after_limit_does_not_interrupt_an_unrelated_later_mapping(self):
        args = self._start_teaching_capture()
        first = self._send_teaching_frames()
        self.card.executor.capture.finish("recording_limit")
        self._calibrate_and_grip()
        current = self.card.executor.bus.owner
        self.assertIsNotNone(current)
        saved = self.card.dispatch("finish", args)
        self.assertTrue(saved["complete"])
        self.assertEqual(saved["frames"], first["frames"])
        self.assertIs(self.card.executor.bus.owner, current)
        self.assertTrue(self.card.info()["session"]["mapped"])

    def test_teaching_finish_only_stops_its_own_mapping_and_recording(self):
        args = self._capture_live_frames()
        mapping = self.card.info()["session"]["mapping_epoch"]
        finish = {**args, "expected_mapping": mapping}
        for mismatch, reason in (({"expected_mapping": mapping + 1}, "teaching_session_changed"),
                                 ({"filename": "a3-" + "0" * 32 + ".json"}, "teaching_recording_changed")):
            with self.subTest(reason=reason):
                self.assertEqual(self.card.dispatch("finish", {**finish, **mismatch})["error"], reason)
                info = self.card.info()
                self.assertTrue(info["output_active"])
                self.assertTrue(info["recording"]["active"])
                self.assertEqual(info["recording"]["filename"], args["filename"])

        saved = self.card.dispatch("finish", finish)
        self.assertTrue(saved["complete"], saved)
        self.assertIsNone(self.card.executor.bus.owner)
        self.assertTrue(self.card.info()["last_stop"]["confirmed"])
        self._live_tick(grips=(1., 1.))
        info = self.card.info()
        self.assertFalse(info["output_active"])
        self.assertFalse(info["session"]["mapped"])
        self.assertEqual(info["last_recording"], saved)
        self.assertTrue(self.card.dispatch("start_difference", args)["ready"])
        self.assertEqual(self.card.dispatch("inspect", args)["frames"], 2)
        self.assertEqual(len(self.published), 2)

    def test_teaching_finish_can_retry_save_with_arms_released(self):
        args = self._capture_live_frames()
        finish = {**args, "expected_mapping": self.card.info()["session"]["mapping_epoch"]}
        with patch.object(self.card.store, "save", side_effect=OSError("disk_full")):
            self.assertEqual(self.card.dispatch("finish", finish)["error"], "disk_full")
        self.assertIsNone(self.card.executor.bus.owner)
        self.assertFalse(self.card.info()["recording"]["active"])
        self.assertEqual(self.card.store.names(), [])
        self._live_tick(grips=(1., 1.))
        saved = self.card.dispatch("finish", finish)
        self.assertTrue(saved["complete"], saved)
        self.assertEqual(self.card.store.names(), [args["filename"]])
        self.assertIsNone(self.card.info()["recording"])
        self.assertEqual([q for _, q in self.card.store.load(args["filename"])],
                         [frame[1] for frame in self.published])
        self.assertEqual(len(self.published), 2)

    def test_valid_replacement_after_preview_blocks_comparison_and_replay(self):
        from agibot.A3.teleop_trajectory import Capture

        args = self._capture_live_frames()
        self.card.dispatch("finish", args)
        checksum = self.card.dispatch("inspect", args)["sha256"]
        replacement = Capture()
        replacement.filename = args["filename"]
        replacement.frames = self.card.store.load(replacement.filename)
        stamp, target = replacement.frames[-1]
        replacement.frames[-1] = (stamp + 1_000_000, target)
        self.card.store.save(replacement)
        self.assertTrue(self.card.dispatch("start_difference", args)["ready"])
        for action in ("start_difference", "play"):
            result = self.card.dispatch(action, {**args, "expected_checksum": checksum, "execute": True})
            self.assertEqual(result["error"], "recording_changed_record_again")
        self.assertIsNone(self.card.info()["replay"])
        self.assertIsNone(self.card.executor.bus.owner)
        self.assertEqual(len(self.published), 2)

    def test_tracking_feedback_window_does_not_extend_replay_preflight(self):
        args = self._capture_live_frames()
        self.card.dispatch("record_stop", {})
        self._live_tick(grips=(0., 0.))
        self.input.now += 250_000_000
        self.assertTrue(self.card.info()["feedback_fresh"])
        self.assertEqual(self.card.dispatch("start_difference", args)["error"], "feedback_stale")
        self.assertEqual(self.card.dispatch("play", dict(args, execute=True))["error"], "feedback_stale")
        self.assertIsNone(self.card.replay)

    def test_play_requires_explicit_confirmation_before_read_or_arm_output(self):
        args = self._capture_live_frames()
        self.card.dispatch("record_stop", {})
        self._live_tick(grips=(0., 0.))
        with patch.object(self.card.store, "read", wraps=self.card.store.read) as read:
            for extra in ({}, {"execute": False}, {"execute": None}, {"execute": 1}, {"execute": "true"}):
                with self.subTest(extra=extra):
                    result = self.card.dispatch("play", {**args, **extra})
                    self.assertEqual(result["error"], "user_confirmation_required")
            read.assert_not_called()
        self.assertIsNone(self.card.info()["replay"])
        self.assertIsNone(self.card.executor.bus.owner)
        self.assertEqual(len(self.published), 2)
        self.assertEqual(self.card.dispatch("play", dict(args, execute=True))["speed"]["speed_scale"], 1.)

    def test_play_speed_is_checked_before_read_and_retimes_only_the_current_clip(self):
        args = dict(self._capture_live_frames(), execute=True)
        self.card.dispatch("record_stop", {})
        self._live_tick(grips=(0., 0.))
        with patch.object(self.card.store, "read", wraps=self.card.store.read) as read:
            for value in (True, None, "1", float("nan"), .49, 2.01):
                reply = self.card.dispatch("play", dict(args, speed_scale=value))
                self.assertEqual(reply["error"], "invalid_speed_scale")
            read.assert_not_called()
        self.assertIsNone(self.card.replay)
        result = self.card.dispatch("play", dict(args, speed_scale=.5))
        self.assertEqual(result["speed"]["speed_scale"], .5)
        self._live_tick()
        self._live_tick()
        self.assertEqual(self.card.replay.reason, "replaying")
        for action in ("speed_info", "set_speed"):
            self.assertEqual(self.card.dispatch(action, {"speed_scale": 1.})["error"], "unsupported_preview_action")
        self.assertEqual(self.card.replay.speed_info()["speed_scale"], .5)
        self._live_tick()
        self.assertEqual(self.card.replay.reason, "settling")
        self._live_tick()
        self.assertEqual(self.card.replay.reason, "replay_completed")
        self.assertEqual(self.card.dispatch("play", args)["speed"]["speed_scale"], 1.)

    def test_replay_ignores_pico_and_requires_a_new_baseline(self):
        args = self._capture_live_frames()
        mapping = self.card.info()["session"]["mapping_epoch"]
        self.card.dispatch("record_stop", {})
        self._live_tick(grips=(0., 0.))
        self.assertTrue(self.card.dispatch("start_difference", args)["ready"])
        self.assertEqual(self.card.dispatch("play", {**args, "execute": True})["state"], "running")
        self._live_tick(grips=(1., 1.))
        self.assertTrue(self.card.info()["output_active"])
        self.assertTrue(self.card.dispatch("action_status", {})["active"])
        self.assertEqual(self.card.dispatch("record_start", {})["error"], "replay_active")
        self._live_tick()
        self._live_tick()
        info = self.card.info()
        self.assertEqual(info["replay"]["reason"], "replay_completed")
        self.assertEqual(self.card.dispatch("action_status", {}), info["replay"])
        self.assertFalse(info["output_active"])
        self.assertIsNone(self.card.executor.bus.owner)
        self.assertTrue(self.card.executor.bus.last_stop["confirmed"])
        self.assertEqual(self.published[2:], self.published[:2])
        self._live_tick(grips=(1., 1.))
        self.assertFalse(self.card.pipeline.session.mapped)
        self.assertIsNone(self.card.executor.lease)
        self.assertEqual(len(self.published), 4)
        self._calibrate_and_grip()
        session = self.card.info()["session"]
        self.assertTrue(session["mapped"])
        self.assertGreater(session["mapping_epoch"], mapping)

    def test_disk_error_does_not_discard_the_arm_release_receipt(self):
        self._capture_live_frames()
        with patch.object(self.card.store, "save", side_effect=OSError("disk_full")):
            stopped = self.card.dispatch("stop", {})
        self.assertEqual(stopped["error"], "disk_full")
        self.assertTrue(stopped["released"])
        self.assertIsNone(self.card.executor.bus.owner)

    def test_stop_saves_pending_recording_and_cancels_later_replay(self):
        args = self._capture_live_frames()
        stopped = self.card.dispatch("stop", {})
        self.assertEqual(stopped["state"], "idle")
        self.assertTrue(stopped["last_recording"]["complete"])
        self.assertEqual(stopped["last_recording"]["filename"], args["filename"])
        self._start_live()
        self.input.now += 1_000_000_000
        self.card.bridge.events.extend([self._mode_event(), self._estop_event(), self._feedback_event()])
        self.card.step()
        self.assertEqual(self.card.dispatch("play", {**args, "execute": True})["state"], "running")
        self._live_tick()
        bus = self.card.executor.bus
        self.assertTrue(bus.transmitted)
        stopped = self.card.dispatch("stop", {})
        self.assertEqual(stopped["replay"]["reason"], "stopped")
        self.assertFalse(stopped["output_active"])
        self.assertTrue(bus.last_stop["confirmed"])
        self.assertIsNone(bus.owner)
        self.card.step()
        self.assertEqual(len(self.published), 3)

    def test_background_fault_saves_sent_frames_and_preserves_unconfirmed_stop(self):
        args = self._capture_live_frames()
        bus = self.card.executor.bus
        self.addCleanup(bus.lease.release)
        self.stop_ack = {"confirmed": False, "reason": "joints_not_confirmed_settled"}
        self.card.bridge.events.append({"kind": "fault", "reason": "arm_command_write_failed"})
        with patch.object(self.card.store, "save", wraps=self.card.store.save) as save:
            self.card._run()  # Run the fault handler synchronously with the simulated bridge.
            self.assertIsNotNone(bus.owner)
            self.assertEqual(self.card.info()["error"], "arm_stop_unconfirmed")
            self.assertEqual(self.card.dispatch("recordings", {})["recordings"], [args["filename"]])
            inspected = self.card.dispatch("inspect", args)
            self.assertEqual([f["target_q"] for f in inspected["preview"]], [list(f[1]) for f in self.published])
            stopped = self.card.dispatch("stop", {})
            self.assertEqual(stopped["state"], "error")
            self.assertEqual(stopped["error"], "arm_stop_unconfirmed")
            self.assertEqual(stopped["last_recording"]["filename"], args["filename"])
            save.assert_called_once()

    def test_live_mode_cannot_be_overridden_using_unadvertised_parameters(self):
        for extra in ({"mode": "preview"}, {"motion_player_stopped": True}):
            res = self.card.dispatch("start", {"input_topic": "/teleop/command", **extra})
            self.assertEqual(res["error"], "teleop_mode_is_driver_configured")
        self.assertIsNone(self.card.pipeline)

    def test_waist_change_pauses_gracefully_without_crashing_card(self):
        self._start_live()
        self._calibrate_and_grip(with_conditions=True)
        self.input.now += 10_000_000
        self.bridges[0].events.append(self._estop_event(False))
        fb = self._feedback_event()
        fb["groups"]["waist"]["position"] = [0.20, 0., 0.]
        self.bridges[0].events.append(fb)
        self.card.step()
        info = self.card.info()
        self.assertEqual(info["state"], "ready")
        self.assertIsNone(info["error"])
        self.assertFalse(self.card.pipeline.session.engaged)
        self.assertEqual(self.card.pipeline.session.reason, "waist_changed_recalibrate")

    def test_live_mode_halts_when_motion_player_starts_mid_session(self):
        self._start_live()
        self._calibrate_and_grip(with_conditions=True)
        self.input.now += 10_000_000
        self.bridges[0].events.append({
            "kind": "authority", "motion_player_stopped": False, "received_ns": self.input.now})
        self.card.step()
        self.assertFalse(self.card.pipeline.session.engaged)
        self.assertEqual(self.card.pipeline.session.reason, "motion_player_active_detected")
        self.assertIsNone(self.card.executor.lease)

    def test_live_stop_fails_closed_when_bridge_unhealthy(self):
        self._start_live()
        self._calibrate_and_grip(with_conditions=True)
        deadline = time.monotonic() + 2
        while not self.card.pipeline.future.done() and time.monotonic() < deadline:
            time.sleep(.001)
        self.input.now += 10_000_000
        self.bridges[0].events.append(self._estop_event(False))
        self.bridges[0].events.append(self._feedback_event())
        self.card.step()
        self.input.now += 10_000_000
        self.bridges[0].events.append(self._estop_event(False))
        self.bridges[0].events.append(self._feedback_event())
        self.card.step()
        self.assertGreaterEqual(len(self.published), 1)
        # Simulate bridge fault before release: stop_strategy must NOT return confirmed=True.
        self.bridges[0].fault = "robot_live_pipe_broken"
        self.card.executor.pause("operator_not_engaged")
        self.assertEqual(self.card.executor.state, "fault")
        self.assertEqual(self.card.executor.reason, "arm_stop_unconfirmed")
        self.assertIsNotNone(self.card.executor.lease)
        self.bridges[0].fault = None

    def test_live_stop_fails_closed_when_joints_still_moving_or_ack_unconfirmed(self):
        self._start_live()
        self._calibrate_and_grip(with_conditions=True)
        deadline = time.monotonic() + 2
        while not self.card.pipeline.future.done() and time.monotonic() < deadline:
            time.sleep(.001)
        self.input.now += 10_000_000
        self.bridges[0].events.append(self._estop_event(False))
        self.bridges[0].events.append(self._feedback_event())
        self.card.step()
        self.input.now += 10_000_000
        self.bridges[0].events.append(self._estop_event(False))
        self.bridges[0].events.append(self._feedback_event())
        self.card.step()
        self.assertGreaterEqual(len(self.published), 1)
        # Child reports joints still moving (>0.05 rad/s): lease must NOT be released.
        self.stop_ack = {"confirmed": False, "max_joint_velocity_rad_s": 0.25,
                         "reason": "joints_not_confirmed_settled"}
        self.card.executor.pause("operator_not_engaged")
        self.assertEqual(self.card.executor.state, "fault")
        self.assertEqual(self.card.executor.reason, "arm_stop_unconfirmed")
        self.assertIsNotNone(self.card.executor.lease)
        # Restore settled ack for tearDown cleanup.
        self.stop_ack = {"confirmed": True, "max_joint_velocity_rad_s": 0.007,
                         "reason": "measured_joints_settled"}

    def test_live_mode_blocks_output_without_verified_motion_and_estop(self):
        self._start_live()
        self._calibrate_and_grip(with_conditions=False)
        self.assertEqual(self.published, [])
        self.assertFalse(self.card.info()["output_active"])
        self.assertFalse(self.card.pipeline.session.engaged)

    def test_parallel_live_observers_do_not_republish_an_older_authority_sample(self):
        from concurrent.futures import ThreadPoolExecutor

        self._start_live()
        cache = self.card.control_cache
        update = cache.update_authority
        self.input.now += 1_100_000_000
        earlier = self.input.now
        entered, newer_done = threading.Event(), threading.Event()

        def interleave(**kwargs):
            if kwargs["received_ns"] == earlier:
                entered.set()
                # Previously the scheduler could overtake the observer here,
                # after its timestamp check and before the cache write.
                newer_done.wait(.1)
            update(**kwargs)
            if kwargs["received_ns"] > earlier:
                newer_done.set()

        with patch.object(cache, "update_authority", side_effect=interleave), ThreadPoolExecutor(2) as pool:
            first = pool.submit(self.card._live_observation)
            self.assertTrue(entered.wait(1.))
            self.input.now += 1_000_000
            second = pool.submit(self.card._live_observation)
            self.assertTrue(first.result(timeout=2.).external_writer_absent)
            self.assertTrue(second.result(timeout=2.).external_writer_absent)
        self.assertEqual(cache.samples["authority"][1], self.input.now)
        self.assertTrue(newer_done.is_set())
        self.assertEqual(self.card.info()["state"], "ready")

    def test_live_mode_requires_startup_quiet_window_before_authority_clear(self):
        self._start_live()
        self.bridges[0].events.append(self._mode_event(True))
        self.bridges[0].events.append(self._estop_event(False))
        self.card.step()
        # Immediately after start (<1s observed), authority must not be reported clear.
        obs_early = self.card._live_observation()
        self.assertFalse(obs_early.external_writer_absent)
        # After 1s of quiet observation with fresh estop, authority becomes clear.
        self.input.now += 1_000_000_000
        self.bridges[0].events.append(self._estop_event(False))
        self.card.step()
        obs_ready = self.card._live_observation()
        self.assertTrue(obs_ready.external_writer_absent)
        self.assertTrue(obs_ready.motion_player_stopped)

    def test_live_mode_publishes_14_dof_frames_and_supports_release_and_regrip(self):
        self._start_live()
        self._calibrate_and_grip(with_conditions=True)
        deadline = time.monotonic() + 2
        while not self.card.pipeline.future.done() and time.monotonic() < deadline:
            time.sleep(.001)
        self.input.now += 10_000_000
        self.bridges[0].events.append(self._estop_event(False))
        self.bridges[0].events.append(self._feedback_event())
        self.card.step()
        self.input.now += 10_000_000
        self.bridges[0].events.append(self._estop_event(False))
        self.bridges[0].events.append(self._feedback_event())
        self.card.step()
        self.assertGreaterEqual(len(self.published), 1)
        self.assertEqual(self.published[-1][0], JOINT_NAMES)
        self.assertEqual(self.published[-1][2], (0.,)*14)
        self.assertEqual(self.published[-1][3], (0.,)*14)
        info = self.card.info()
        self.assertTrue(info["output_active"])
        self.assertEqual(self.bridges[0].published[-1]["state"], "active")
        self.assertFalse(self.bridges[0].published[-1]["execution"]["synthetic_conditions"])

        # Release grip -> cleanly releases lease via verified CUT stop
        count_before = len(self.published)
        self.input.now += 10_000_000
        self.bridges[0].events.append(self._estop_event(False))
        self.bridges[0].events.append(self._feedback_event())
        self.bridges[0].events.append({"kind": "input", "data": json.dumps(self.input.frame(grips=(0., 0.)))})
        self.card.step()
        self.assertIsNone(self.card.executor.lease)
        self.assertEqual(self.card.executor.state, "hold")
        self.assertEqual(len(self.published), count_before)

        # Re-grip -> smoothly re-arms and publishes again
        self.input.now += 10_000_000
        self.bridges[0].events.append(self._estop_event(False))
        self.bridges[0].events.append(self._feedback_event())
        self.bridges[0].events.append({"kind": "input", "data": json.dumps(self.input.frame(grips=(1., 1.)))})
        self.card.step()
        deadline = time.monotonic() + 2
        while not self.card.pipeline.future.done() and time.monotonic() < deadline:
            time.sleep(.001)
        self.input.now += 10_000_000
        self.bridges[0].events.append(self._estop_event(False))
        self.bridges[0].events.append(self._feedback_event())
        self.card.step()
        self.input.now += 10_000_000
        self.bridges[0].events.append(self._estop_event(False))
        self.bridges[0].events.append(self._feedback_event())
        self.card.step()
        self.assertGreater(len(self.published), count_before)

    def test_live_mode_halts_immediately_on_external_arm_command(self):
        self._start_live()
        self._calibrate_and_grip(with_conditions=True)
        self.input.now += 10_000_000
        self.bridges[0].events.append({"kind": "external_command", "topic": "/motion/control/arm_joint_command", "frame_id": "other"})
        self.card.step()
        self.assertFalse(self.card.pipeline.session.engaged)
        self.assertEqual(self.card.pipeline.session.reason, "external_arm_command_detected")
        self.assertIsNone(self.card.executor.lease)

    def test_live_mode_halts_immediately_on_external_pnc_command(self):
        self._start_live()
        self._calibrate_and_grip(with_conditions=True)
        self.input.now += 10_000_000
        self.bridges[0].events.append({
            "kind": "external_command", "topic": "/motion/control/pnc/arm_joint_command",
            "serialized_bytes": 48})
        self.card.step()
        self.assertFalse(self.card.pipeline.session.engaged)
        self.assertEqual(self.card.pipeline.session.reason, "external_arm_command_detected")
        self.assertIsNone(self.card.executor.lease)

    def test_pnc_raw_monitor_subscribes_raw_and_emits_external_command(self):
        emitted = []
        created = []
        class FakeNode:
            def create_subscription(self, kind, topic, cb, qos, **kw):
                created.append((kind, topic, cb, qos, kw))
                return "sub"
        sub = subscribe_pnc_raw_monitor(FakeNode(), "qos", emitted.append,
                                        get_message=lambda name: ("msg", name))
        self.assertEqual(sub, "sub")
        self.assertEqual(created[0][1], "/motion/control/pnc/arm_joint_command")
        self.assertTrue(created[0][4]["raw"])
        created[0][2](b"raw-cdr-payload")
        self.assertEqual(emitted, [{
            "kind": "external_command",
            "topic": "/motion/control/pnc/arm_joint_command",
            "serialized_bytes": 15}])
        # Missing joint_msgs degrades safely without crashing.
        def missing(name):
            raise ModuleNotFoundError("joint_msgs")
        self.assertIsNone(subscribe_pnc_raw_monitor(FakeNode(), "qos", emitted.append, get_message=missing))

    def test_live_mode_rejects_when_motion_player_port_is_still_listening(self):
        def still_open():
            raise ValueError("motion_player_port_56444_still_listening")
        self.card.motion_player_probe = still_open
        res = self.card.dispatch("start", {"input_topic": "/teleop/command"})
        self.assertEqual(res["state"], "error")
        self.assertIn("motion_player_port_56444_still_listening", res["error"])
        self.assertIsNone(self.card.pipeline)

    def test_live_following_uses_continuous_seed_and_wider_step_limit(self):
        self._start_live()
        self.assertTrue(self.card.pipeline.live_following)
        palms = self.kin.forward(self.positions, waist={"waist_yaw_joint": 0., "waist_roll_joint": 0., "waist_pitch_joint": 0.})
        lifted = [list(palms[0]), list(palms[1])]
        lifted[0][0] += 0.03  # +3 cm forward
        lifted[0][2] += 0.03  # +3 cm up
        res = self.kin.solve_reference(
            lifted, self.positions,
            waist={"waist_yaw_joint": 0., "waist_roll_joint": 0., "waist_pitch_joint": 0.},
            translation_step_limit_m=0.04, rotation_step_limit_rad=0.25)
        self.assertTrue(res.accepted)
        self.assertGreater(res.diagnostics["reference"]["fraction"], 0.8)
        # Verify continuous seed does not chase small gravity droop in feedback
        self._calibrate_and_grip(with_conditions=True)
        deadline = time.monotonic() + 2
        while not self.card.pipeline.future.done() and time.monotonic() < deadline:
            time.sleep(.001)
        self.input.now += 10_000_000
        self.bridges[0].events.append(self._estop_event(False))
        self.bridges[0].events.append(self._feedback_event())
        self.card.step()
        self.assertIsNotNone(self.card.pipeline.commanded_seed)
        saved_seed = self.card.pipeline.commanded_seed
        # Simulate slight gravity droop (-0.015 rad on shoulder_pitch) in feedback
        self.positions[0] -= 0.015
        self.input.now += 10_000_000
        self.bridges[0].events.append(self._estop_event(False))
        self.bridges[0].events.append(self._feedback_event())
        self.bridges[0].events.append({"kind": "input", "data": json.dumps(self.input.frame(grips=(1., 1.)))})
        self.card.step()
        deadline = time.monotonic() + 2
        while not self.card.pipeline.future.done() and time.monotonic() < deadline:
            time.sleep(.001)
        self.input.now += 10_000_000
        self.bridges[0].events.append(self._estop_event(False))
        self.bridges[0].events.append(self._feedback_event())
        self.card.step()
        # Commanded seed remains locked near upright baseline rather than chasing droop
        self.assertAlmostEqual(self.card.pipeline.commanded_seed[0], saved_seed[0], places=3)


if __name__ == "__main__":
    unittest.main()
