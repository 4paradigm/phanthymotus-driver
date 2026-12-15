from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import json
import os
import ssl
import sys
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch
import zlib

import yaml

from common.vendor_runtime import DriverBundle, start_registration
from primebot.q1_navi_preview.main import register_preview
from primebot.q1_navi_preview.preview import (
    PLAN_TOPIC,
    VIEW_TOPIC,
    NavigationPreview,
)
from primebot.q1_navi_preview.vendor.plugins.navi import depth, plugin, view


RGB_TOPIC = "/primebot_q1/camera_rgb"
OBJECTS_TOPIC = RGB_TOPIC + "/objects"
DEPTH_TOPIC = RGB_TOPIC + "/visual_depth"


def core_tls_env(**overrides):
    # Windows OpenSSL needs SystemRoot even when the request itself is mocked.
    env = {key: os.environ[key] for key in ("SystemRoot",) if key in os.environ}
    return {**env, "AGENT_CORE_URL": "https://core.example", **overrides}


def depth_message(stamp=100):
    millimetres = (2000).to_bytes(2, "little") * (depth.WIDTH * depth.HEIGHT)
    header = SimpleNamespace(stamp=SimpleNamespace(sec=stamp, nanosec=0))
    return SimpleNamespace(data=zlib.compress(millimetres), header=header)


class NavigationPreviewTest(unittest.TestCase):
    def setUp(self):
        self.executor = Mock()
        self.preview = NavigationPreview(self.executor)
        self.nodes = []
        self.node_factory = Mock(side_effect=self.make_node)
        ros_modules = patch.dict(sys.modules, {
            "rclpy.node": SimpleNamespace(Node=self.node_factory),
            "sensor_msgs.msg": SimpleNamespace(CompressedImage=SimpleNamespace),
            "std_msgs.msg": SimpleNamespace(String=SimpleNamespace),
        })
        sensor_qos = patch.object(plugin, "_sensor_qos", return_value=object())
        for patcher in (ros_modules, sensor_qos):
            patcher.start()
            self.addCleanup(patcher.stop)
        self.bundle = DriverBundle([self.preview])
        self.addCleanup(self.bundle.stop_all)

    def call(self, action, **args):
        return self.bundle.dispatch("navi", {"action": action, **args})

    def make_node(self, name):
        node = Mock(name=name)
        node.get_topic_names_and_types.return_value = []
        node.create_publisher.side_effect = lambda _, topic, _qos: Mock(name=topic)
        self.nodes.append(node)
        return node

    def start_preview(self):
        return self.call("start", input_topics=[RGB_TOPIC, OBJECTS_TOPIC, DEPTH_TOPIC])

    def test_advertises_navigation_velocity_and_debug_streams(self):
        definition, = self.bundle.get_all_tools()
        self.assertEqual((definition["name"], definition["type"]), ("navi", "processor"))
        metadata = Path(__file__).resolve().parents[1] / "driver.yaml"
        self.assertEqual(yaml.safe_load(metadata.read_text(encoding="utf-8"))["cards"],
                         [{"name": "navi", "type": "processor"}])
        self.assertEqual(self.bundle.dispatch("navi", {}), self.call("info"))
        self.assertEqual([(p["topic"], p["format"]) for p in definition["topic_out"]],
                         [(PLAN_TOPIC, "control/velocity"), (VIEW_TOPIC, "image/jpeg")])
        self.assertIn("loco_servo", definition["description"])
        actions = definition["inputSchema"]["x-action-params"]
        self.assertNotIn("preview", actions["start"]["description"].lower())
        self.assertEqual(definition["inputSchema"]["x-completion"],
                         {"actions": ["navigate_to"], "timeout": 300})
        info = self.call("info")
        self.assertTrue(info["preview_only"])
        self.assertEqual(info["topic_out"], definition["topic_out"])

    def test_info_requires_explicit_live_descriptor_to_leave_preview_mode(self):
        cases = (
            ({}, True),
            ({"control_interface": "motus.control/1"}, True),
            ({"dry_run": True}, True),
            ({"dry_run": 0}, True),
            ({"dry_run": False}, False),
        )
        for descriptor, preview_only in cases:
            with self.subTest(descriptor=descriptor):
                self.preview._descriptor = descriptor
                self.assertIs(self.call("info")["preview_only"], preview_only)

    def test_lifecycle_schema_declares_canvas_start_parameters(self):
        definition, = self.bundle.get_all_tools()
        schema = definition["inputSchema"]
        properties = schema["properties"]
        actions = schema["x-action-params"]
        self.assertTrue({"start", "stop"} <= set(properties["action"]["enum"]))
        self.assertEqual(actions["start"]["params"], [
            "input_topic", "input_topics", "control_interface", "camera_info",
            "input_bindings", "odom_interfaces", "odom_interface",
        ])
        self.assertTrue(set(actions["start"]["params"]) <= properties.keys())
        self.assertEqual(actions["stop"]["params"], [])
        self.assertEqual(schema["required"], ["action"])
        self.assertEqual(properties["input_topics"]["items"]["type"], "string")
        for name in ("camera_info", "input_bindings"):
            with self.subTest(name=name):
                self.assertEqual({spec["type"] for spec in properties[name]["anyOf"]},
                                 {"object", "array"})

    def test_refuses_chassis_interface_before_creating_ros_resources(self):
        response = self.call("start", control_interface={"mode": "twist"})
        self.assertEqual(response["state"], "error")
        self.assertEqual(self.call("info")["state"], "idle")
        self.node_factory.assert_not_called()

    def test_capture_timestamp_normalization_preserves_milliseconds_and_ros_header(self):
        self.assertEqual(plugin._capture_stamp_ms({"stamp_ms": 123}), 123)
        self.assertEqual(plugin._capture_stamp_ms({"timestamp": 123.5}), 123500)
        self.assertEqual(plugin._capture_stamp_ms({"sec": 123, "nanosec": 500000000}),
                         123500)
        self.assertEqual(plugin._capture_stamp_ms({}), 0)

    def test_acp_callback_verifies_tls_by_default(self):
        response = Mock()
        response.read.return_value = b"{}"
        with patch.dict("os.environ", core_tls_env(),
                        clear=True), patch("urllib.request.urlopen", return_value=response) as urlopen:
            self.preview._post_acp("action", "completed", {})
        context = urlopen.call_args.kwargs["context"]
        self.assertTrue(context.check_hostname)
        self.assertEqual(context.verify_mode, ssl.CERT_REQUIRED)

    def test_acp_failure_logging_is_sampled_and_omits_exception_details(self):
        error = OSError("peer reply for https://core.example/private")
        with patch.dict("os.environ", core_tls_env(), clear=True), \
                patch("common.vendor_runtime.agent_core_ssl_context"), \
                patch("urllib.request.urlopen", side_effect=error) as urlopen, \
                self.assertLogs(plugin.log, level="WARNING") as logs:
            for i in range(101):
                self.preview._post_acp(str(i), "completed", {})
            urlopen.side_effect = None
            self.preview._post_acp("recovered", "completed", {})
            urlopen.side_effect = error
            self.preview._post_acp("failed-again", "completed", {})

        self.assertEqual([record.getMessage() for record in logs.records], [
            "navi ACP callback failure 1 (OSError)",
            "navi ACP callback failure 100 (OSError)",
            "navi ACP callback failure 1 (OSError)",
        ])

    def test_tick_failure_logging_is_sampled_and_info_keeps_latest_error(self):
        self.assertEqual(self.start_preview()["state"], "running")
        with patch.object(self.preview, "next_command") as next_command, \
                patch.object(self.preview, "_publish_view"), \
                self.assertLogs(plugin.log, level="WARNING") as logs:
            for i in range(101):
                next_command.side_effect = ValueError(f"bad command {i}")
                self.preview._tick()
            self.assertEqual(self.call("info")["error"], "ValueError: bad command 100")
            next_command.side_effect = None
            next_command.return_value = None
            self.preview._tick()
            next_command.side_effect = ValueError("bad command after recovery")
            self.preview._tick()

        self.assertEqual([record.getMessage() for record in logs.records], [
            "navi tick failure 1 (ValueError)",
            "navi tick failure 100 (ValueError)",
            "navi tick failure 1 (ValueError)",
        ])
        self.assertEqual(self.call("info")["error"], "ValueError: bad command after recovery")

    def registration_context(self, register, **env):
        class StopRegistration(BaseException):
            pass

        seen = {}

        def capture_context(_request, *, timeout, context):
            seen["context"] = context
            raise StopRegistration

        with patch.dict("os.environ", core_tls_env(**env),
                        clear=True), \
                patch("common.vendor_runtime.threading.Thread") as thread_factory, \
                patch("urllib.request.urlopen", side_effect=capture_context):
            register()
            registration_loop = thread_factory.call_args.kwargs["target"]
            with self.assertRaises(StopRegistration):
                registration_loop()

        return seen["context"]

    def test_registration_uses_verified_tls_by_default(self):
        context = self.registration_context(register_preview)
        self.assertTrue(context.check_hostname)
        self.assertEqual(context.verify_mode, ssl.CERT_REQUIRED)

    def test_default_deploy_mounts_only_the_public_core_cert(self):
        service_file = Path(__file__).resolve().parents[1] / "deploy" / "service.yml"
        service = yaml.safe_load(service_file.read_text(encoding="utf-8"))[
            "primebot-q1-navi-preview"
        ]
        env = service["environment"]
        self.assertEqual(env["AGENT_CORE_URL"], "${AGENT_CORE_URL:-https://phanthy-motus:15678}")
        self.assertEqual(env["AGENT_CORE_INSECURE_TLS"], "${AGENT_CORE_INSECURE_TLS:-0}")
        self.assertIn("phanthy-motus:127.0.0.1", service["extra_hosts"])
        self.assertIn({
            "type": "bind",
            "source": "${AGENT_CORE_CA_HOST_PATH:-/opt/phanthy-motus/data/certs/cert.pem}",
            "target": env["AGENT_CORE_CA_BUNDLE"],
            "read_only": True,
            "bind": {"create_host_path": False},
        }, service["volumes"])

    def test_registration_tls_insecure_mode_requires_explicit_opt_in(self):
        context = self.registration_context(register_preview, AGENT_CORE_INSECURE_TLS="1")
        self.assertFalse(context.check_hostname)
        self.assertEqual(context.verify_mode, ssl.CERT_NONE)

    def test_legacy_driver_registration_keeps_self_signed_core_compatibility(self):
        context = self.registration_context(
            lambda: start_registration(15787, {"name": "legacy"}, "legacy"),
        )
        self.assertFalse(context.check_hostname)
        self.assertEqual(context.verify_mode, ssl.CERT_NONE)

    def test_planned_twist_uses_standard_control_schema(self):
        values = [0.1, 0, 0, 0, 0, -0.2]
        plan = self.preview._command_message(values, 123.125, 123000)
        self.assertEqual(plan["schema"], "motus.control/1")
        self.assertEqual(plan["mode"], "twist")
        self.assertEqual(plan["dof"], 6)
        self.assertEqual(plan["source"], "mcp__primebot_q1_navi_preview__navi")
        self.assertEqual(plan["seq"], 1)
        self.assertEqual(plan["stamp_ms"], 123125)
        self.assertEqual(plan["obs_stamp_ms"], 123000)
        self.assertEqual(plan["values"], values)
        self.assertNotIn("planned_twist", plan)

    def test_stop_publishes_a_zero_standard_velocity_frame(self):
        self.assertEqual(self.start_preview()["state"], "running")
        publisher = self.preview._publisher
        self.assertEqual(self.call("stop")["state"], "idle")
        publisher.publish.assert_called_once()
        frame = json.loads(publisher.publish.call_args.args[0].data)
        self.assertEqual(frame["schema"], "motus.control/1")
        self.assertEqual(frame["mode"], "twist")
        self.assertEqual(frame["dof"], 6)
        self.assertEqual(frame["source"], "mcp__primebot_q1_navi_preview__navi")
        self.assertEqual(frame["values"], [0.] * 6)

    def test_tick_cannot_publish_after_final_stop_frame(self):
        self.assertEqual(self.start_preview()["state"], "running")
        publisher = self.preview._publisher
        zero_sent = threading.Event()
        tick_finished = threading.Event()
        values = [0.1, 0, 0, 0, 0, 0]

        def record_publish(message):
            if json.loads(message.data)["values"] == [0.] * 6:
                zero_sent.set()
                if not tick_finished.wait(2):
                    raise TimeoutError("concurrent tick did not finish")

        def tick_during_stop():
            try:
                self.assertTrue(zero_sent.wait(2))
                self.preview._tick()
            finally:
                tick_finished.set()

        publisher.publish.side_effect = record_publish
        with patch.object(self.preview, "next_command", return_value={"values": values}), \
                patch.object(self.preview, "_publish_view"), \
                ThreadPoolExecutor(max_workers=1) as pool:
            self.preview._tick()
            competing_tick = pool.submit(tick_during_stop)
            self.assertEqual(self.call("stop")["state"], "idle")
            competing_tick.result(timeout=2)

        self.assertEqual([json.loads(call.args[0].data)["values"]
                          for call in publisher.publish.call_args_list],
                         [values, [0.] * 6])

    def test_start_and_start_error_logs_escape_and_bound_input_topics(self):
        topic = "/unknown\x1b[31m\n" + "x" * 1000
        with self.assertLogs(plugin.log, level="INFO") as logs:
            result = self.call("start", input_topics=[OBJECTS_TOPIC, DEPTH_TOPIC, topic])
        self.assertEqual(result["state"], "running")
        start_message, = [record.getMessage() for record in logs.records
                          if record.getMessage().startswith("navi started:")]
        self.assertLessEqual(len(start_message.split(" inputs=", 1)[1]), 200)
        self.assertNotIn("\x1b", start_message)
        self.assertNotIn("\n", start_message)

        self.call("stop")
        with self.assertLogs(plugin.log, level="WARNING") as logs:
            result = self.call("start", input_topic=topic)
        self.assertEqual(result["state"], "error")
        self.assertIn(topic, result["message"])
        warning, = [record.getMessage() for record in logs.records]
        self.assertLessEqual(len(warning.removeprefix("navi: ")), 200)
        self.assertNotIn("\x1b", warning)
        self.assertNotIn("\n", warning)

    def test_navigation_completion_waits_until_marked_response_is_sent(self):
        self.assertEqual(self.start_preview()["state"], "running")
        response = self.preview._navigate_to({"target": "door"})
        action_id = response["action_id"]
        self.assertIsInstance(action_id, plugin.NavigationAction)
        terminal = SimpleNamespace(status=plugin.policy_mod.ARRIVED,
                                   reason="已到达", distance_m=0.1)
        self.preview._last_decision = terminal

        with patch.object(self.preview, "_post_acp_async") as post:
            self.preview._maybe_complete()
            post.assert_not_called()
            self.assertIn(str(action_id), self.preview._acp_pending)

            self.bundle.action_response_sent(action_id)

        post.assert_called_once_with(str(action_id), "completed", {
            "status": plugin.policy_mod.ARRIVED, "reason": "已到达",
            "target": "door", "distance_m": 0.1,
        })

    def test_card_stop_cancels_navigation_once_with_or_without_ack(self):
        for acknowledged in (True, False):
            with self.subTest(acknowledged=acknowledged):
                self.assertEqual(self.start_preview()["state"], "running")
                action_id = self.call("navigate_to", target="door")["action_id"]
                with patch.object(self.preview, "_post_acp_async") as post:
                    if acknowledged:
                        self.bundle.action_response_sent(action_id)
                    self.assertEqual(self.call("stop")["state"], "idle")
                    self.assertFalse(self.preview._acp_action_id)
                    self.assertFalse(self.preview._state.target)
                    if not acknowledged:
                        post.assert_not_called()
                        self.bundle.action_response_sent(action_id)
                    self.assertEqual(self.call("stop")["state"], "idle")
                    self.preview._maybe_complete()

                post.assert_called_once_with(str(action_id), "failed", {
                    "status": "cancelled", "reason": "Navigation card stopped", "target": "door",
                })
                self.assertNotIn(str(action_id), self.preview._acp_pending)
                self.assertNotIn(str(action_id), self.preview._acp_response_sent)

    def test_velocity_frame_is_not_emitted_without_capture_timestamps(self):
        self.assertEqual(self.start_preview()["state"], "running")
        self.preview._on_string("objects", SimpleNamespace(data='{"objects": []}'))
        self.preview._on_depth_map(depth_message())
        decision = SimpleNamespace(publishes=True, values=[0.1, 0, 0, 0, 0, 0])
        with patch.object(plugin.policy_mod, "step", return_value=decision):
            self.assertIsNone(self.preview.next_command())

    def test_delayed_capture_does_not_emit_a_fresh_velocity_frame(self):
        self.assertEqual(self.start_preview()["state"], "running")
        self.preview._on_string("objects", SimpleNamespace(
            data='{"objects": [], "timestamp": 1}'))
        self.preview._on_depth_map(depth_message(stamp=1))
        decision = SimpleNamespace(publishes=True, values=[0.1, 0, 0, 0, 0, 0])
        with patch.object(plugin.policy_mod, "step", return_value=decision):
            self.assertIsNone(self.preview.next_command())

    def test_pause_resume_warns_before_first_nonzero_command(self):
        self.assertEqual(self.start_preview()["state"], "running")
        self.preview._state.target = "door"
        publisher = self.preview._publisher

        paused = self.call("pause")
        self.assertEqual(paused["state"], "paused")
        stop_frame = json.loads(publisher.publish.call_args.args[0].data)
        self.assertEqual(stop_frame["values"], [0.] * 6)

        events = []
        publisher.publish.side_effect = lambda message: events.append(
            ("publish", json.loads(message.data)))

        def announce(*args):
            self.assertTrue(self.preview._paused)
            events.append(("warning", args))

        planned = {"schema": "motus.control/1", "mode": "twist", "dof": 6,
                   "values": [0.2, 0., 0., 0., 0., 0.]}
        with patch.object(plugin.log, "warning", side_effect=announce), \
                patch.object(self.preview, "next_command", return_value=planned), \
                patch.object(self.preview, "_publish_view"):
            resumed = self.call("resume")
            self.assertEqual(resumed["state"], "running")
            self.assertIn("可能立即恢复移动", resumed["warning"])
            self.assertFalse(self.preview._paused)
            self.preview._tick()

        self.assertEqual([event[0] for event in events], ["warning", "publish"])
        self.assertNotEqual(events[-1][1]["values"], [0.] * 6)

    def test_stop_navigation_publishes_an_immediate_zero_velocity_frame(self):
        self.assertEqual(self.start_preview()["state"], "running")
        publisher = self.preview._publisher

        result = self.call("stop_navigation")

        self.assertEqual(result["state"], "running")
        publisher.publish.assert_called_once()
        frame = json.loads(publisher.publish.call_args.args[0].data)
        self.assertEqual(frame["schema"], "motus.control/1")
        self.assertEqual(frame["mode"], "twist")
        self.assertEqual(frame["dof"], 6)
        self.assertEqual(frame["values"], [0.] * 6)

    def test_shutdown_and_q1_topic_conventions(self):
        self.bundle.start_all()
        self.assertEqual(self.call("stop")["state"], "idle")
        rgb = "/primebot_q1/camera_rgb"
        self.assertEqual(self.preview._role_of(rgb), "image")
        self.assertEqual(self.preview._role_of(rgb + "/objects"), "objects")
        self.assertEqual(self.preview._role_of(rgb + "/visual_depth"), "depth_map")

    def test_stop_joins_view_worker_and_releases_ros_resources_before_restart(self):
        self.assertEqual(self.start_preview()["state"], "running")
        node = self.nodes[0]
        worker = self.preview._view_thread
        view_publisher = self.preview._view_publisher
        stop_event = self.preview._view_stop
        entered_render = threading.Event()
        release_render = threading.Event()
        self.assertTrue(worker.is_alive())

        def render(**_kwargs):
            entered_render.set()
            if not release_render.wait(5):
                raise TimeoutError("test did not release the renderer")
            return object()

        resources_at_destroy = []
        node.destroy_node.side_effect = lambda: resources_at_destroy.append(
            (worker.is_alive(), self.preview._view_publisher)
        )
        with (
            patch.object(view, "render", side_effect=render),
            patch.object(view, "encode", return_value=b"jpeg"),
            ThreadPoolExecutor(max_workers=1) as pool,
        ):
            try:
                self.preview._tick()
                self.assertTrue(entered_render.wait(2))
                stopped = pool.submit(self.call, "stop")
                self.assertTrue(stop_event.wait(2))
                self.assertFalse(stopped.done())
                node.destroy_node.assert_not_called()
                self.assertEqual(self.start_preview()["state"], "error")
                self.node_factory.assert_called_once()
            finally:
                release_render.set()
            self.assertEqual(stopped.result(timeout=2), {"state": "idle"})
            self.assertEqual(self.call("info")["state"], "idle")

        self.assertFalse(worker.is_alive())
        self.assertIsNone(self.preview._view_thread)
        self.assertIsNone(self.preview._view_queue)
        self.assertIsNone(self.preview._view_publisher)
        view_publisher.publish.assert_not_called()
        node.destroy_timer.assert_called_once_with(node.create_timer.return_value)
        self.executor.remove_node.assert_called_once_with(node)
        node.destroy_node.assert_called_once()
        self.assertEqual(resources_at_destroy, [(False, None)])

        self.assertEqual(self.start_preview()["state"], "running")
        restarted = self.preview._view_thread
        self.assertIsNot(restarted, worker)
        self.assertTrue(restarted.is_alive())
        new_publisher = self.preview._view_publisher
        self.assertIsNot(new_publisher, view_publisher)
        frame_published = threading.Event()
        new_publisher.publish.side_effect = lambda _message: frame_published.set()
        with patch.object(view, "render"), patch.object(view, "encode", return_value=b"jpeg"):
            self.preview._tick()
            self.assertTrue(frame_published.wait(2))
        self.bundle.stop_all()
        self.assertFalse(restarted.is_alive())
        self.assertIsNone(self.preview._view_publisher)
        self.nodes[1].destroy_node.assert_called_once()

    def test_stop_cancels_start_and_leaves_cleanup_to_the_start_call(self):
        entered_bind = threading.Event()
        release_bind = threading.Event()
        original_bind = self.preview._bind_inputs

        def bind(*args):
            entered_bind.set()
            if not release_bind.wait(5):
                raise TimeoutError("test did not release input binding")
            return original_bind(*args)

        with patch.object(self.preview, "_bind_inputs", side_effect=bind):
            with ThreadPoolExecutor(max_workers=1) as pool:
                started = pool.submit(self.start_preview)
                try:
                    self.assertTrue(entered_bind.wait(2))
                    worker = self.preview._view_thread
                    self.assertEqual(self.call("stop"), {"state": "idle"})
                    self.nodes[0].destroy_node.assert_not_called()
                    self.assertEqual(self.start_preview()["state"], "error")
                finally:
                    release_bind.set()
                self.assertEqual(started.result(timeout=2)["state"], "idle")
        self.assertFalse(worker.is_alive())
        self.assertIsNone(self.preview._view_publisher)
        self.nodes[0].destroy_node.assert_called_once()
        self.assertEqual(self.start_preview()["state"], "running")

    def test_failed_start_also_cleans_view_worker(self):
        workers = []

        def fail_binding(*_args):
            workers.append(self.preview._view_thread)
            raise RuntimeError("mock subscription failure")

        with patch.object(self.preview, "_bind_inputs", side_effect=fail_binding):
            response = self.start_preview()
        self.assertEqual(response["state"], "error")
        self.assertIn("mock subscription failure", response["message"])
        self.assertFalse(workers[0].is_alive())
        self.assertIsNone(self.preview._view_publisher)
        self.nodes[0].destroy_node.assert_called_once()
        self.assertEqual(self.call("info")["state"], "idle")

    def test_malformed_depth_keeps_last_valid_sample_and_timestamp(self):
        self.preview._on_depth_map(depth_message())
        last_depth = self.preview._depth_map
        last_ms = self.preview._depth_ms
        self.assertEqual(float(last_depth[0, 0]), 2.0)

        for payload in (b"not zlib", zlib.compress(b"short depth map")):
            with self.subTest(payload=payload):
                self.preview._on_depth_map(SimpleNamespace(data=payload))
                self.assertIs(self.preview._depth_map, last_depth)
                self.assertEqual(self.preview._depth_ms, last_ms)
                self.assertIn("深度图解码失败", self.call("info")["error"])

    def test_stale_observations_do_not_publish_planned_twist(self):
        self.preview._view_hz = 0
        self.assertEqual(self.start_preview()["state"], "running")
        self.preview._state.target = "door"
        self.preview._state.missing_frames = self.preview._config.lost_frames
        clock = SimpleNamespace(time=Mock(return_value=100.0), monotonic=time.monotonic)
        with patch.object(plugin, "time", clock):
            self.preview._on_string("objects", SimpleNamespace(
                data='{"objects": [], "timestamp": 100}'))
            self.preview._on_depth_map(depth_message(stamp=100))
            self.preview._tick()
            publisher = self.preview._publisher
            publisher.publish.assert_called_once()
            publisher.reset_mock()

            clock.time.return_value += self.preview._config.max_obs_age_ms / 1000 + 0.1
            self.preview._tick()
            publisher.publish.assert_not_called()
            self.assertEqual(self.call("info")["last"]["status"], "blind")


if __name__ == "__main__":
    unittest.main()
