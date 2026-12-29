"""Offline standing integration. No ROS graph, SDK or robot connections."""

from concurrent.futures import ThreadPoolExecutor
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import sys
from types import SimpleNamespace as Obj
import unittest
from unittest.mock import Mock, patch

import yaml

from arm_jog import CARD, configured_jog_mode
from device import AdamDeviceBundle
from standing_jog import ELBOW, StandingJogPlugin
from standing_transport import MpcStatus, StandingTransport, JOINT_TYPE, SOURCE, RECEIVER
from test_arm_jog import ACCEPTANCE_CONFIG
from test_arm_jog_real import WORKBENCH_BRIDGE


def config(enabled=True):
    cfg = yaml.safe_load(ACCEPTANCE_CONFIG.read_text())
    cfg["plugins"]["arm_jog"].update(mode="standing", enable_real_motion=enabled, upper_body_domain=0)
    return cfg


def endpoint(name):
    return Obj(node_name=name.lstrip("/"), node_namespace="/", topic_type=JOINT_TYPE)


class StandingTests(unittest.TestCase):
    def setUp(self):
        # Exercise the real transport methods down to rclpy publishers and discovery.
        self.now = 100.
        self.frames = []
        self.sources = [endpoint(SOURCE)]
        self.receivers = [endpoint(RECEIVER)]
        self.writers = []
        self.node = node = Mock()
        node.get_fully_qualified_name.return_value = "/adam_standing_elbow"
        node.get_clock.return_value.now.side_effect = lambda: Obj(
            nanoseconds=int(self.now * 1e9), to_msg=lambda: self.now)
        node.get_publishers_info_by_topic.side_effect = {
            "/robot_states": self.sources, "/joint_states": self.writers,
        }.__getitem__
        node.get_subscriptions_info_by_topic.side_effect = {"/joint_states": self.receivers}.__getitem__
        self.writer = Mock()
        self.writer.get_subscription_count.return_value = 1
        self.writer.publish.side_effect = self.frames.append

        def make_writer(cls, topic, depth):
            self.assertEqual((topic, depth), ("/joint_states", 1))
            self.writers.append(endpoint("/adam_standing_elbow"))
            return self.writer

        node.create_publisher.side_effect = make_writer
        node.destroy_publisher.side_effect = lambda writer: bool(self.writers.pop())
        self.bundle = AdamDeviceBundle(config(), "test", None, None, ros2_enabled=False)
        self.card = self.bundle._tool_map[CARD]
        self.card.clock = lambda: self.now
        self.io = self.card.io
        self.io.node = node
        self.io.message = lambda: Obj(header=Obj())
        self.io.start = Mock()
        self.bundle.start_all()
        self.addCleanup(self.bundle.close_all)
        self.pose = [0.01] * 19 + [0.88] + list(range(100, 112))
        self.pose[8] = -0.4
        self.pose[15] = math.radians(-50)
        self.sample()

    def sample(self, angle=None, *, mode=True, velocity=0., transform=None):
        self.now += .01
        if mode is not None:
            self.card.mode_sample(mode, self.now)
        if angle is not None:
            self.pose[15] = math.radians(angle)
        speed = [0.] * 32
        speed[15] = velocity
        # Deliberately invert feedback order. Commands must use canonical SPPRO order.
        ns = int(self.now * 1e9)
        msg = Obj(header=Obj(stamp=Obj(sec=ns // 10**9, nanosec=ns % 10**9)),
                  name=list(reversed(self.card.names)), position=self.pose[::-1], velocity=speed[::-1])
        if transform:
            transform(msg)
        self.card.observe(msg)
        return msg

    def call(self, action="info", **kwargs):
        return self.bundle.dispatch(CARD, dict(action=action, **kwargs))

    def prepare(self):
        result = self.call("prepare")
        self.assertTrue(result["success"], result)
        self.session = result["session_id"]
        return result

    def jog(self, delta=1, seq=1):
        return self.call("jog", session_id=self.session, seq=seq, joint="right_elbow", delta_deg=delta)

    def test_card_reuses_workbench_and_has_no_arm_controller(self):
        self.assertIsInstance(self.card, StandingJogPlugin)
        self.assertIsNone(self.bundle._arm_control)
        tool, = self.bundle.get_all_tools()
        self.assertEqual(tool["inputSchema"]["x-resource"], ["adam_upper_body"])
        self.assertEqual(self.call("open")["protocol"], "motus.workbench/1")
        self.assertEqual(self.card.names[15], ELBOW)
        self.assertEqual(self.card.names[19], "root_pos/z")
        self.assertEqual(self.call()["joints"]["right_elbow"]["measured_deg"], -50)
        self.node.create_publisher.assert_not_called()
        self.prepare()
        self.assertEqual(self.call("prepare")["code"], "resource_busy")
        self.assertEqual(self.call("stop", session_id="other")["code"], "invalid_session")
        self.assertFalse(self.frames)
        for delta in (0, 2, True, float("nan"), -0.5):
            self.assertEqual(self.jog(delta)["code"], "invalid_step")
        self.assertTrue(self.jog()["success"])
        self.assertEqual(self.jog()["code"], "invalid_sequence")
        self.assertEqual(self.jog(seq=2)["code"], "resource_busy")
        self.assertEqual(len(self.frames), 1)
        self.call("stop", session_id=self.session)
        self.card.tick()
        self.assertFalse(self.writers)
        self.assertEqual(len(self.frames), 1)
        self.assertFalse(self.jog(seq=3)["success"])

    def test_measurement_only_after_publish_and_relative_to_latest(self):
        self.prepare()
        self.sample(-51)
        result = self.jog()
        self.assertFalse(result["measured_arrival"])
        self.assertEqual(result["joints"]["right_elbow"]["measured_deg"], -51)
        frame, = self.frames
        self.assertEqual(frame.name, list(self.card.names))
        self.assertAlmostEqual(frame.position[15], math.radians(-50))
        self.assertEqual(frame.position[:15] + frame.position[16:], self.pose[:15] + self.pose[16:])
        for _ in range(5):
            self.card.tick()
            self.sample(-50, velocity=0.1)
        self.assertFalse(self.call()["measured_arrival"])
        for _ in range(3):
            self.sample(-50.07)
        self.assertTrue(self.call()["measured_arrival"])
        self.assertTrue(self.jog(-1, 2)["success"])
        self.assertAlmostEqual(math.degrees(self.frames[-1].position[15]), -51.07)

    def test_refuse_unknown_short_replayed_and_expired_feedback(self):
        self.sample(transform=lambda m: m.velocity.clear())
        self.assertTrue(self.call()["feedback_fresh"])
        self.assertFalse(self.call("prepare")["success"])
        self.sample(transform=lambda m: m.name.__setitem__(0, "unknown"))
        self.assertFalse(self.call("prepare")["success"])
        self.sample(transform=lambda m: m.position.__setitem__(0, float("nan")))
        self.assertFalse(self.call()["feedback_fresh"])
        self.sample(transform=lambda m: m.name.__setitem__(0, ELBOW))
        self.assertFalse(self.call()["feedback_fresh"])
        msg = self.sample()
        self.card.observe(msg)
        self.assertFalse(self.call()["feedback_fresh"])
        self.sample()
        self.now += .26
        self.assertIsNone(self.call()["joints"]["right_elbow"]["measured_deg"])
        self.assertFalse(self.call("prepare")["success"])
        self.node.create_publisher.assert_not_called()

    def test_read_only_no_writer_and_no_inferred_motion_domain(self):
        for domain in (42, True, -1, 233, None):
            with self.assertRaises(ValueError):
                StandingTransport(domain)
        cfg = config()
        del cfg["plugins"]["arm_jog"]["upper_body_domain"]
        with self.assertRaises(ValueError):
            AdamDeviceBundle(cfg, "test", None, None)
        cfg["plugins"]["arm_jog"]["enable_real_motion"] = False
        card = AdamDeviceBundle(cfg, "test", None, None)._tool_map[CARD]
        self.assertEqual(card.dispatch("prepare", {})["code"], "read_only")
        self.assertIsNone(card.io.writer)

    def test_firmware_bounds_and_receiver_discovery(self):
        self.sample(-0.3)
        self.writer.get_subscription_count.return_value = 0
        self.assertTrue(self.prepare()["initial_hold_pending"])
        self.assertEqual(self.jog()["code"], "not_ready")
        self.writer.get_subscription_count.return_value = 1
        self.assertEqual(self.jog()["code"], "joint_limit")
        self.sample(-114)
        self.assertEqual(self.jog(-1)["code"], "joint_limit")
        self.assertFalse(self.frames)

    def test_stale_mode_or_wrong_endpoint_blocks_acquisition(self):
        self.sample(mode=False)
        self.assertFalse(self.call("prepare")["success"])
        self.now += .26
        self.sample(mode=None)
        self.assertFalse(self.call("prepare")["success"])
        self.sample()
        for endpoints, name in [(self.writers, "other"), (self.receivers, RECEIVER), (self.sources, SOURCE)]:
            endpoints.append(endpoint(name))
            self.assertFalse(self.call("prepare")["success"])
            endpoints.pop()
        self.receivers[0].node_name = "other"
        self.assertFalse(self.call("prepare")["success"])
        self.node.create_publisher.assert_not_called()

    def test_loss_of_standing_cancels_without_resume(self):
        self.prepare()
        self.jog()
        self.sample(mode=False)
        self.sample()
        self.card.tick()
        self.assertEqual(len(self.frames), 1)
        self.assertFalse(self.writers)
        self.assertEqual(self.call()["fault_code"], "interlocks_unverified")
        self.assertFalse(self.call("prepare")["success"])

    def test_publish_failure_never_reports_success(self):
        self.prepare()
        self.writer.publish.side_effect = RuntimeError()
        self.assertEqual(self.jog(), {"success": False, "code": "write_failed"})
        self.assertFalse(self.call()["measured_arrival"])
        self.assertFalse(self.writers)

    def test_non_target_motion_stops_stream(self):
        self.prepare()
        self.jog()
        self.pose[19] -= .05
        self.sample()
        self.card.tick()
        self.assertEqual(self.call()["fault_code"], "non_target_motion")
        self.assertEqual(len(self.frames), 1)

    def test_interrupted_feedback_cannot_resume(self):
        self.prepare()
        self.jog()
        self.now += .26
        self.card.tick()
        self.sample()
        self.card.tick()
        self.assertEqual(len(self.frames), 1)
        self.assertEqual(self.call()["fault_code"], "feedback_stale")

    def test_competing_writer_stops_stream(self):
        self.prepare()
        self.jog()
        self.writers.append(endpoint("unrelated"))
        self.card.tick()
        self.assertEqual(self.call()["fault_code"], "resource_busy")
        self.assertEqual(len(self.frames), 1)

    def test_no_lease_renewal_releases_writer_after_arrival(self):
        self.prepare()
        self.jog()
        for _ in range(302):
            self.sample(-49)
            self.card.tick()
        self.assertEqual(self.call()["fault_code"], "session_timeout")
        self.assertFalse(self.writers)
        self.assertEqual(len(self.frames), 3)

    def test_deadline_even_with_renewals(self):
        self.prepare()
        self.jog()
        for i in range(301):
            self.sample()
            if i in (90, 180, 270):
                self.assertTrue(self.call("renew", session_id=self.session, seq=i)["success"])
        self.assertEqual(self.call()["fault_code"], "motion_timeout")
        self.assertFalse(self.writers)

    @unittest.skipUnless(shutil.which("node"), "requires Node")
    def test_real_workbench_clicks_to_jointstate(self):
        with subprocess.Popen(["node", "-e", WORKBENCH_BRIDGE], cwd=Path(__file__).parent,
                              stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True) as proc:
            def exchange(message):
                proc.stdin.write(json.dumps(message) + "\n")
                proc.stdin.flush()
                return json.loads(proc.stdout.readline())

            try:
                msg = exchange(self.call("open"))
                actions = []
                for button in ("plus", None, None, "minus", None, "stop", None):
                    args = msg["args"]
                    actions.append(args["action"])
                    result = self.bundle.dispatch(CARD, args)
                    self.assertTrue(result["success"], result)
                    msg = exchange({"result": result, "press": button})
                    if button == "minus":
                        self.assertEqual(msg["actual"], "-49.07°")
                    if actions[-1] == "jog":
                        angle = math.degrees(self.frames[-1].position[15]) - .07
                        for _ in range(3):
                            self.sample(angle)
                self.assertEqual(actions, ["info", "prepare", "jog", "info", "jog", "info", "stop"])
                self.assertEqual(len(self.frames), 2)
                self.assertAlmostEqual(math.degrees(self.frames[0].position[15]), -49)
                self.assertAlmostEqual(math.degrees(self.frames[1].position[15]), -50.07)
                self.assertFalse(self.writers)
            finally:
                proc.stdin.close()
                proc.wait(timeout=5)


class StandingStartupTests(unittest.TestCase):
    def test_isolated_boot_never_initializes_sdk_rl_or_pac(self):
        import main
        cfg = config()
        for plugin in ("arm", "hand", "loco", "motion", "tracking_motion", "state", "estop"):
            cfg["plugins"][plugin]["enabled"] = True
            with self.assertRaisesRegex(ValueError, plugin):
                configured_jog_mode(cfg)
            cfg["plugins"][plugin]["enabled"] = False
        channel, rl = Mock(), Mock()
        with (
            patch.dict(sys.modules, {"pndbotics_sdk_py.core.channel": channel,
                                     "grpc_client": rl, "rclpy": None}),
            patch.object(main, "_load_config", return_value=cfg),
            patch.object(main, "_start_registration"),
            patch.object(main, "_bundle", None),
            patch.object(main.signal, "signal"),
            patch.object(main, "ThreadingHTTPServer") as server,
            patch.object(StandingTransport, "start") as start,
        ):
            main.main()
            self.assertEqual(server.call_args.args[0], ("127.0.0.1", 15722))
            self.assertEqual(list(main._bundle._tool_map), [CARD])
            start.assert_called_once()
            self.assertFalse(channel.mock_calls)
            self.assertFalse(rl.mock_calls)

    def test_ros_context_is_scoped_to_vendor_domain(self):
        try:
            import grpc
        except ImportError:
            self.skipTest("requires grpcio")
        ros = Mock()
        context = ros.Context.return_value
        context.get_domain_id.return_value = 0
        modules = {name: ros for name in (
            "rclpy.context", "rclpy.node", "rclpy.qos", "rclpy.executors", "sensor_msgs.msg")}
        transport, card = StandingTransport(0), Mock(enabled=True)
        with (
            patch.dict(os.environ, {"ROS_DOMAIN_ID": "42", "ROS_LOCALHOST_ONLY": "1"}),
            patch.dict(sys.modules, modules),
            patch.object(grpc, "insecure_channel") as channel,
            patch.object(transport, "_launch"),
        ):
            transport.start(card)
            context.init.assert_called_once_with(args=[], initialize_logging=False, domain_id=0)
            self.assertEqual(os.environ["ROS_DOMAIN_ID"], "42")
            self.assertEqual(channel.call_args.args[0], "127.0.0.1:6666")
            node = ros.Node.return_value
            self.assertIs(ros.Node.call_args.kwargs["context"], context)
            node.create_subscription.assert_called_once_with(
                ros.JointState, "/robot_states", card.observe, ros.qos_profile_sensor_data)
            node.create_timer.assert_called_once_with(.01, card.tick)
            node.create_publisher.assert_not_called()
            transport.close()
            context.shutdown.assert_called_once()
            self.assertEqual(os.environ["ROS_DOMAIN_ID"], "42")
            os.environ["ROS_LOCALHOST_ONLY"] = "0"
            with self.assertRaises(RuntimeError):
                transport.start(card)

    def test_mpc_v140_read_only_grpc_against_independent_wire_frames(self):
        try:
            import grpc
        except ImportError:
            self.skipTest("requires grpcio")
        # Wire values are independent of the private descriptor under test.
        # Proto3 omits default control mode 0. Stop / RL mirrors the site snapshot.
        traditional = b"\x08\x01\x12\x0bTraditional"
        stand = b"\x08\x01\x1a\x05Stand"
        replies = {"GetControlState": traditional, "GetRobotState": stand}
        calls = []

        def handler(name):
            def respond(request, context):
                calls.append((name, request))
                return replies[name]
            return grpc.unary_unary_rpc_method_handler(respond)

        with ThreadPoolExecutor(2) as pool:
            server = grpc.server(pool)
            server.add_generic_rpc_handlers((grpc.method_handlers_generic_handler(
                "adam_control.RobotControl", {name: handler(name) for name in replies}),))
            port = server.add_insecure_port("127.0.0.1:0")
            server.start()
            try:
                with grpc.insecure_channel(f"127.0.0.1:{port}", options=(("grpc.enable_http_proxy", 0),)) as channel:
                    grpc.channel_ready_future(channel).result(timeout=3)
                    mpc = MpcStatus(channel)
                    self.assertTrue(mpc.standing())
                    self.assertEqual(calls, [("GetControlState", b""), ("GetRobotState", b"")])
                    replies["GetControlState"] = b"\x08\x01\x12\x02RL\x18\x01"
                    self.assertFalse(mpc.standing())
                    replies["GetControlState"] = b"\x08\x01\x12\x07pending"
                    self.assertFalse(mpc.standing())
                    replies["GetControlState"] = traditional
                    for frame in (b"\x08\x01\x1a\x04Stop", stand + b"\xa0\x01\x01",
                                  stand + b"\x22\x04wave", stand + b"\x90\x01\x01", b""):
                        replies["GetRobotState"] = frame
                        self.assertFalse(mpc.standing())
            finally:
                server.stop(0).wait()
