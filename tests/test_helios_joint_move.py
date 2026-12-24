from collections import deque
from http.client import HTTPConnection
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import queue
import shutil
import ssl
import subprocess
import threading
import time
import unittest
from unittest.mock import patch
from urllib.request import HTTPSHandler, ProxyHandler, Request, build_opener

import pytest

from common.vendor_runtime import DriverBundle, make_handler
from rokae.helios.joint_move import Feedback, HeliosJointMove, LeaseReleaseUnconfirmed, MotionNotSubmitted


class Controller:
    def __init__(self):
        self.state = "idle"
        self.motion_id = None
        self.angles = (5, 10, 15, 20, 25, 30, 35)
        self.target = None
        self.count = 0
        self.commands = []
        self.submitted = threading.Event()
        self.arrive = threading.Event()
        self.freeze = False

    def acquire(self, side):
        self.commands.append(("acquire", side))

    def release(self, side):
        self.commands.append(("release", side))

    def soft_limits(self, _side, _target_side=None):
        return ((-90, 90),) * 7

    def feedback(self, _side):
        if self.state == "running" and self.arrive.is_set():
            self.state = "idle"
            self.angles = self.target
        if not self.freeze:
            self.count += 1
        velocities = ((2,) if self.state == "running" else (0,)) * 7
        return Feedback(self.count, time.monotonic(), self.angles, velocities, self.state, self.motion_id)

    def ready_feedback(self, side):
        return self.feedback(side)

    def completion_feedback(self, side):
        return self.feedback(side)

    def move(self, side, target, velocity, cancel=None):
        self.commands.append(("move", side, target, velocity))
        self.target = target
        self.motion_id = "native-motion"
        self.state = "running"
        self.submitted.set()
        return self.motion_id

    def pause(self, side):
        self.commands.append(("pause", side))
        self.state = "paused"

    def resume(self, side):
        self.commands.append(("resume", side))
        self.state = "running"
        return self.motion_id

    def stop(self, side):
        self.commands.append(("stop", side))
        self.state = "idle"
        self.motion_id = None


def test_acp_completion_trusts_agent_core_certificate_without_san(tmp_path, monkeypatch):
    openssl = shutil.which("openssl")
    if openssl is None:
        pytest.skip("OpenSSL is required for the local Agent Core certificate")
    cert, key = tmp_path / "cert.pem", tmp_path / "key.pem"
    config = tmp_path / "openssl.cnf"
    config.write_text("[req]\ndistinguished_name=dn\n[dn]\n", encoding="utf-8")
    subprocess.run([
        openssl, "req", "-x509", "-newkey", "rsa:2048", "-nodes", "-days", "1",
        "-keyout", str(key), "-out", str(cert), "-config", str(config), "-subj", "/CN=phanthy-motus",
    ], check=True, capture_output=True, timeout=10)
    received = queue.Queue()

    class CoreHandler(BaseHTTPRequestHandler):
        def do_POST(self):
            payload = json.loads(self.rfile.read(int(self.headers["Content-Length"])))
            self.send_response(200)
            self.end_headers()
            self.wfile.write(json.dumps({"ok": True, "action_id": payload["action_id"]}).encode())
            received.put((self.path, payload))

    server_context = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
    server_context.load_cert_chain(cert, key)
    monkeypatch.setenv("AGENT_CORE_CA_CERT", str(cert))
    core_url = "https://phanthy-motus:15678"
    monkeypatch.setenv("AGENT_CORE_URL", core_url)
    card = HeliosJointMove({}, Controller())
    bundle = DriverBundle([card])

    with ThreadingHTTPServer(("127.0.0.1", 0), CoreHandler) as server:
        server.socket = server_context.wrap_socket(server.socket, server_side=True)
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()

        def post_to_loopback(request, *, timeout, context):
            # Route the default Compose endpoint to the fixture without changing trust policy.
            url = request.full_url.replace(core_url, f"https://127.0.0.1:{server.server_port}", 1)
            loopback = Request(url, data=request.data, headers=dict(request.header_items()), method=request.method)
            opener = build_opener(ProxyHandler({}), HTTPSHandler(context=context))
            return opener.open(loopback, timeout=timeout)

        try:
            with patch("rokae.helios.joint_move.urlopen", side_effect=post_to_loopback) as callback:
                card.start()
                try:
                    receipt = bundle.dispatch("arm_control", {
                        "action": "move_j", "side": "left", "joint1_deg": 5, "confirm_move": True,
                    })
                    bundle.action_response_sent(receipt["action_id"])
                    path, payload = received.get(timeout=3)
                finally:
                    card.stop()
                callback.assert_called_once()
                assert callback.call_args.args[0].full_url == core_url + "/api/acp/complete"
                client_context = callback.call_args.kwargs["context"]
                assert client_context.check_hostname is False
                assert client_context.verify_mode == ssl.CERT_REQUIRED
                assert path == "/api/acp/complete"
                assert payload["action_id"] == receipt["action_id"]
                assert payload["tool"] == "arm_control"
                assert payload["status"] == "completed"
        finally:
            server.shutdown()
            thread.join()


class HeliosJointMoveTests(unittest.TestCase):
    def setUp(self):
        self.control = Controller()
        self.results = queue.Queue()
        self.card = HeliosJointMove({"joint_move": {"motion_timeout_s": 0.6}}, self.control,
                                   lambda *result: self.results.put(result))
        self.bundle = DriverBundle([self.card])
        self.card.start()
        self.addCleanup(self.card.stop)

    def call(self, action, **args):
        reply = self.bundle.dispatch("arm_control", dict(action=action, **args))
        if reply.get("state") == "running":
            self.bundle.action_response_sent(reply["action_id"])
        return reply

    def result(self, receipt, status):
        self.assertEqual(receipt["state"], "running")
        action_id, terminal, details = self.results.get(timeout=3)
        self.assertEqual(action_id, receipt["action_id"])
        self.assertEqual(terminal, status, details)
        return details

    def test_fast_completion_waits_until_mcp_sends_action_id(self):
        sending = threading.Event()
        send_reply = threading.Event()
        delivering = threading.Event()
        deliver = self.card._deliver

        def delivery_started(*args):
            delivering.set()
            deliver(*args)

        self.card._deliver = delivery_started
        handler = make_handler(lambda: self.bundle, "helios-test", "helios-test")

        class DelayedResponseHandler(handler):
            def send_json(self, status, payload):
                sending.set()
                send_reply.wait(3)
                super().send_json(status, payload)

        with ThreadingHTTPServer(("127.0.0.1", 0), DelayedResponseHandler) as server:
            thread = threading.Thread(target=server.serve_forever, daemon=True)
            thread.start()
            conn = HTTPConnection(*server.server_address, timeout=5)
            try:
                conn.request("POST", "/mcp", json.dumps({
                    "jsonrpc": "2.0", "id": 1, "method": "tools/call",
                    "params": {"name": "arm_control", "arguments": {
                        "action": "move_j", "side": "left", "joint1_deg": 5, "confirm_move": True,
                    }},
                }), {"Content-Type": "application/json"})
                self.assertTrue(sending.wait(1))
                self.assertTrue(delivering.wait(1))
                with self.assertRaises(queue.Empty):
                    self.results.get(timeout=0.1)

                send_reply.set()
                response = json.load(conn.getresponse())
                receipt = json.loads(response["result"]["content"][0]["text"])
                self.assertEqual(self.result(receipt, "completed")["reason"], "already_at_target")
                self.assertEqual(self.card._responses, {})
            finally:
                send_reply.set()
                conn.close()
                server.shutdown()
                thread.join()

    def test_completion_falls_back_if_mcp_response_hook_is_absent(self):
        with patch("rokae.helios.joint_move.RESPONSE_WAIT_S", 0.05):
            receipt = self.bundle.dispatch("arm_control", {
                "action": "move_j", "side": "right", "joint1_deg": 91, "confirm_move": True,
            })
            self.assertIn("exceeds controller soft limits", self.result(receipt, "error")["reason"])
        self.assertEqual(self.card._responses, {})

    def test_canvas_contract_preserves_motion_actions_and_requires_confirmation(self):
        schema = self.call("info")["inputSchema"]
        self.assertEqual(schema["x-completion"]["actions"],
                         ["move_j", "rel_joint_mov_j", "reset", "stop_motion", "pause", "resume"])
        absolute = schema["x-action-params"]["move_j"]["params"]
        relative = schema["x-action-params"]["rel_joint_mov_j"]["params"]
        self.assertIn("joint7_deg", absolute)
        self.assertIn("joint7_offset_deg", relative)
        self.assertEqual(schema["x-action-params"]["reset"]["params"], ["confirm_move"])
        self.assertNotIn("default", schema["properties"]["confirm_move"])
        self.assertNotIn("acceleration", schema["properties"])
        with self.assertRaisesRegex(ValueError, "confirm_move"):
            self.call("move_j", side="left", joint1_deg=0, confirm_move=1)
        with self.assertRaisesRegex(ValueError, "acceleration is unsupported"):
            self.call("move_j", side="left", joint1_deg=0, acceleration=10, confirm_move=True)
        with self.assertRaisesRegex(ValueError, "confirm_move"):
            self.call("reset")
        self.assertEqual(self.control.commands, [])

    def test_canvas_describes_absolute_and_relative_soft_limits_per_axis(self):
        props = self.call("info")["inputSchema"]["properties"]
        expected = [(-178, 178), (-120, 120), (-178, 178), (-60, 145),
                    (-178, 178), (-60, 60), (-90, 90)]
        for axis, (low, high) in enumerate(expected, 1):
            limit = f"左/右臂软限位 {low}° 至 {high}°"
            self.assertIn(limit, props[f"joint{axis}_deg"]["description"])
            self.assertIn(f"最终角度须符合{limit}", props[f"joint{axis}_offset_deg"]["description"])

    def test_default_driver_exposes_card_without_a_live_backend(self):
        default = DriverBundle([HeliosJointMove({})])
        self.assertEqual(default.get_all_tools()[0]["type"], "actuator")
        self.assertEqual(default.dispatch("arm_control", {"action": "start"})["state"], "unavailable")
        with self.assertRaisesRegex(RuntimeError, "not configured"):
            default.dispatch("arm_control", {"action": "move_j", "side": "left", "joint1_deg": 1,
                                              "confirm_move": True})

    def test_plugin_uses_bundle_unsupported_action_handling(self):
        self.assertEqual(self.card.PREFIX, "arm_control")
        self.assertIsNone(self.bundle.dispatch("arm_control", {"action": "unknown"}))
        self.assertEqual(self.control.commands, [])

    def test_reset_rejects_unsupported_fields_without_acquiring_control(self):
        with self.assertRaisesRegex(ValueError, "reset received unsupported fields: acceleration"):
            self.call("reset", confirm_move=True, side="left", acceleration=15)
        with self.assertRaisesRegex(ValueError, "SafeSkin"):
            self.call("reset", confirm_move=True, detect_collision=True)
        self.assertEqual(self.control.commands, [])

    def test_reset_ignores_hidden_canvas_fields_and_waits_for_right_arm_before_moving_left(self):
        receipt = self.call("reset", confirm_move=True, side="left", joint1_deg=15, joint2_deg=30,
                            joint7_offset_deg=5, velocity=50, detect_collision=False)
        self.assertTrue(self.control.submitted.wait(1))
        right = (-90, 90, 0, 0, 0, 0, 0)
        left = (90, 90, 0, 0, 0, 0, 0)
        self.assertEqual(self.control.commands, [("acquire", "right"), ("move", "right", right, 10)])
        self.control.arrive.set()
        result = self.result(receipt, "completed")
        self.assertEqual(result["reason"], "reset_complete")
        self.assertEqual({arm: outcome["reason"] for arm, outcome in result["arms"].items()},
                         {"right": "target_reached", "left": "target_reached"})
        self.assertEqual(self.control.commands, [
            ("acquire", "right"), ("move", "right", right, 10), ("release", "right"),
            ("acquire", "left"), ("move", "left", left, 10), ("release", "left"),
        ])

    def test_reset_checks_both_arms_limits_before_first_move(self):
        def soft_limits(side, target_side=None):
            if (target_side or side) == "left":
                return ((-90, 89),) * 7
            return ((-90, 90),) * 7

        self.control.soft_limits = soft_limits
        receipt = self.call("reset", confirm_move=True)
        self.assertIn("left arm reset precheck: joint 1", self.result(receipt, "error")["reason"])
        self.assertEqual(self.control.commands, [("acquire", "right"), ("release", "right")])

    def test_reset_does_not_move_left_after_right_arm_failure(self):
        receipt = self.call("reset", confirm_move=True)
        self.assertEqual(self.result(receipt, "error")["active_side"], "right")
        self.assertEqual([command[:2] for command in self.control.commands],
                         [("acquire", "right"), ("move", "right"), ("stop", "right"), ("release", "right")])

    def test_unacknowledged_release_after_a_completed_move_is_only_a_warning(self):
        release = self.control.release

        def slow_release(side):
            release(side)
            raise LeaseReleaseUnconfirmed("iNex did not acknowledge session/release within 12 s")

        self.control.release = slow_release
        self.control.arrive.set()
        receipt = self.call("move_j", side="left", joint1_deg=0, confirm_move=True)
        details = self.result(receipt, "completed")
        self.assertEqual(details["reason"], "target_reached")
        self.assertIn("session/release", details["release_warning"])
        self.assertIsNone(self.card._side)

    def test_reset_does_not_move_left_when_right_lease_release_is_unconfirmed(self):
        release = self.control.release

        def reject_release(side):
            release(side)
            raise RuntimeError("cannot confirm iNex control lease was released")

        self.control.release = reject_release
        self.control.arrive.set()
        receipt = self.call("reset", confirm_move=True)
        self.assertEqual(self.result(receipt, "error")["reason"], "cannot confirm iNex control lease was released")
        self.assertEqual([command[:2] for command in self.control.commands],
                         [("acquire", "right"), ("move", "right"), ("release", "right")])
        self.assertIsNone(self.card._side)

    def test_reset_interrupt_hook_stops_left_arm_after_right_has_finished(self):
        move = self.control.move
        left_submitted = threading.Event()

        def move_with_left_hold(side, target, velocity, cancel):
            if side == "left":
                self.control.arrive.clear()
            motion_id = move(side, target, velocity, cancel)
            if side == "left":
                left_submitted.set()
            return motion_id

        self.control.move = move_with_left_hold
        self.control.arrive.set()
        receipt = self.call("reset", confirm_move=True)
        self.assertTrue(left_submitted.wait(1))
        stop = self.call("stop_motion", confirm_move=True)
        self.assertEqual(self.result(receipt, "cancelled")["active_side"], "left")
        self.assertEqual(self.result(stop, "completed")["reason"], "stopped")
        self.assertEqual(self.control.commands[-2:], [("stop", "left"), ("release", "left")])

    def test_selected_motion_ignores_joint_fields_hidden_by_canvas(self):
        self.control.arrive.set()
        first = self.call("move_j", side="right", joint1_deg=0, joint7_offset_deg=12, confirm_move=True)
        self.assertEqual(self.result(first, "completed")["reason"], "target_reached")
        self.assertIn(("move", "right", (0, 10, 15, 20, 25, 30, 35), 10), self.control.commands)
        second = self.call("rel_joint_mov_j", side="right", joint7_offset_deg=-2, joint7_deg=60,
                           velocity=8, confirm_move=True)
        self.result(second, "completed")
        self.assertIn(("move", "right", (0, 10, 15, 20, 25, 30, 33), 8), self.control.commands)

    def test_hidden_joint_fields_cannot_supply_a_missing_active_axis(self):
        with self.assertRaisesRegex(ValueError, "move_j requires .*joint1_deg.*joint7_deg"):
            self.call("move_j", side="left", joint7_offset_deg=10, confirm_move=True)
        with self.assertRaisesRegex(ValueError, "rel_joint_mov_j requires .*joint1_offset_deg.*joint7_offset_deg"):
            self.call("rel_joint_mov_j", side="left", joint7_deg=0, confirm_move=True)
        self.assertEqual(self.control.commands, [])

    def test_final_target_outside_soft_limits_never_submits_or_stops(self):
        receipt = self.call("rel_joint_mov_j", side="left", joint7_offset_deg=60, confirm_move=True)
        self.assertIn("joint 7", self.result(receipt, "error")["reason"])
        self.assertEqual(self.control.commands, [("acquire", "left"), ("release", "left")])
        with self.assertRaisesRegex(ValueError, "SafeSkin"):
            self.call("move_j", side="left", joint7_deg=40, detect_collision=True, confirm_move=True)

    def test_lease_failure_before_loading_releases_the_session_without_stopping(self):
        move = self.control.move

        def reject_before_loading(*_args):
            raise MotionNotSubmitted("cannot verify iNex control lease")

        self.control.move = reject_before_loading
        receipt = self.call("move_j", side="left", joint7_deg=40, confirm_move=True)
        self.assertEqual(self.result(receipt, "error"), {"reason": "cannot verify iNex control lease"})
        self.assertEqual(self.control.commands, [("acquire", "left"), ("release", "left")])

        self.control.move = move
        self.control.arrive.set()
        receipt = self.call("move_j", side="left", joint7_deg=40, confirm_move=True)
        self.result(receipt, "completed")

    def test_completion_waits_for_consecutive_settled_feedback(self):
        feedback = self.control.feedback
        start = self.control.angles
        target = (*start[:-1], 45)
        positions = deque([start, start, target, start, target, target])

        def settling_feedback(side):
            if self.control.submitted.is_set() and positions:
                self.control.state = "idle"
                self.control.angles = positions.popleft()
            return feedback(side)

        self.control.feedback = settling_feedback
        receipt = self.call("rel_joint_mov_j", side="left", joint7_offset_deg=10, confirm_move=True)
        self.assertEqual(self.result(receipt, "completed")["reason"], "target_reached")
        self.assertFalse(positions)
        self.assertNotIn(("stop", "left"), self.control.commands)

    def test_persistent_target_error_reports_joint_angles_and_stops(self):
        feedback = self.control.feedback
        self.card.timeout = 2.0

        def short_motion_feedback(side):
            if self.control.state == "running":
                self.control.state = "idle"
            return feedback(side)

        self.control.feedback = short_motion_feedback
        receipt = self.call("rel_joint_mov_j", side="left", joint7_offset_deg=10, confirm_move=True)
        result = self.result(receipt, "error")
        self.assertIn("left J7 target 45.000 deg, actual 35.000 deg, error 10.000 deg > 0.5 deg", result["reason"])
        self.assertEqual(self.control.commands[-2:], [("stop", "left"), ("release", "left")])

    def test_pause_resume_keeps_one_controller_task_and_lease(self):
        reading_feedback = threading.Event()
        return_feedback = threading.Event()
        self.addCleanup(return_feedback.set)
        completion_feedback = self.control.completion_feedback

        def wait_during_first_feedback(side):
            if not reading_feedback.is_set():
                reading_feedback.set()
                if not return_feedback.wait(2):
                    raise TimeoutError("test did not unblock the motion worker")
            return completion_feedback(side)

        self.control.completion_feedback = wait_during_first_feedback
        move = self.call("move_j", side="left", joint7_deg=40, confirm_move=True)
        self.assertTrue(reading_feedback.wait(1))
        motion_id = self.control.motion_id
        with self.assertRaisesRegex(RuntimeError, "active"):
            self.call("move_j", side="right", joint7_deg=40, confirm_move=True)
        pause = self.call("pause", side="left", confirm_move=True)
        self.assertEqual([command[0] for command in self.control.commands], ["acquire", "move"])
        return_feedback.set()
        self.result(move, "cancelled")
        self.assertEqual(self.result(pause, "completed")["reason"], "paused")
        self.assertEqual(self.card._paused_id, motion_id)
        self.assertEqual([command[0] for command in self.control.commands], ["acquire", "move", "pause"])
        resume = self.call("resume", side="left", confirm_move=True)
        self.control.arrive.set()
        self.result(resume, "completed")
        self.assertEqual([command[0] for command in self.control.commands],
                         ["acquire", "move", "pause", "resume", "release"])

    def test_pause_cleans_up_unconfirmed_start_instead_of_preserving_a_queue(self):
        waypoint_loaded = threading.Event()

        def load_without_starting(side, target, velocity, cancel):
            self.control.commands.append(("load", side))
            waypoint_loaded.set()
            if not cancel.wait(2):
                raise TimeoutError("test did not interrupt the waypoint load")
            raise RuntimeError("iNex start was not confirmed")

        self.control.move = load_without_starting
        move = self.call("move_j", side="left", joint7_deg=40, confirm_move=True)
        self.assertTrue(waypoint_loaded.wait(1))
        pause = self.call("pause", side="left", confirm_move=True)
        self.assertEqual(self.result(move, "error")["reason"], "iNex start was not confirmed")
        self.assertEqual(self.result(pause, "error")["reason"], "no submitted motion to pause")
        self.assertEqual(self.control.commands,
                         [("acquire", "left"), ("load", "left"), ("stop", "left"), ("release", "left")])

    def test_lifecycle_stop_returns_idle_and_active_motion_can_complete(self):
        self.card.timeout = 2
        move = self.call("move_j", side="right", joint7_deg=40, confirm_move=True)
        self.assertTrue(self.control.submitted.wait(1))
        self.assertEqual(self.call("stop"), {"state": "idle"})
        with self.assertRaisesRegex(RuntimeError, "arm_control is stopped"):
            self.call("move_j", side="right", joint7_deg=45, confirm_move=True)

        self.control.arrive.set()
        self.assertEqual(self.result(move, "completed")["reason"], "target_reached")
        self.assertEqual([command[0] for command in self.control.commands], ["acquire", "move", "release"])
        self.assertEqual(self.call("start"), {"state": "ready"})
        receipt = self.call("move_j", side="right", joint7_deg=40, confirm_move=True)
        self.assertEqual(self.result(receipt, "completed")["reason"], "already_at_target")

    def test_interrupt_hook_can_stop_current_side_after_lifecycle_stop(self):
        move = self.call("move_j", side="right", joint7_deg=40, confirm_move=True)
        self.assertTrue(self.control.submitted.wait(1))
        self.assertEqual(self.call("stop"), {"state": "idle"})
        with self.assertRaisesRegex(ValueError, "confirm_move"):
            self.call("stop_motion")
        stop = self.call("stop_motion", confirm_move=True)
        self.result(move, "cancelled")
        self.assertEqual(self.result(stop, "completed")["reason"], "stopped")
        self.assertEqual(self.control.commands[-2:], [("stop", "right"), ("release", "right")])

    def test_cached_feedback_cannot_confirm_stop_or_release_lease(self):
        move = self.call("move_j", side="right", joint7_deg=40, confirm_move=True)
        self.assertTrue(self.control.submitted.wait(1))
        self.control.freeze = True
        stop = self.call("stop_motion", confirm_move=True)
        self.result(move, "cancelled")
        self.assertIn("fresh feedback", self.result(stop, "error")["reason"])
        self.assertNotIn(("release", "right"), self.control.commands)
        self.control.freeze = False
        self.result(self.call("stop_motion", confirm_move=True), "completed")

    def test_start_reports_missing_host_artifacts_without_failing_the_driver(self):
        """A host without the vendor SDK must still serve every other card.

        The deployment used to bind the SDK, the machine ID and the Core
        certificate with `create_host_path: false`, so a missing artefact kept
        the whole container from starting -- joints, cameras, depth and
        odometry went down with the arm. The bind sources are optional now, so
        the card is the one that has to say what is missing.
        """
        self.control.motion_artifacts = lambda: ["iNex SDK (/opt/helios-inex-sdk/env.sh)"]
        reply = self.call("start")
        self.assertEqual(reply["state"], "unavailable")
        self.assertIn("/opt/helios-inex-sdk/env.sh", reply["reason"])

        self.control.motion_artifacts = lambda: []
        self.assertEqual(self.call("start"), {"state": "ready"})

    def test_start_survives_a_failing_artifact_probe(self):
        def explode():
            raise OSError("permission denied")

        self.control.motion_artifacts = explode
        reply = self.call("start")
        self.assertEqual(reply["state"], "unavailable")
        self.assertIn("permission denied", reply["reason"])
