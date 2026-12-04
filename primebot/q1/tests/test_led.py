"""Local contract/failure tests. No ROS, network, or robot operations."""
import sys
import importlib.util
import threading
import time
import unittest
from pathlib import Path
from types import ModuleType, SimpleNamespace as NS
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from common.vendor_runtime import DriverBundle
from led import EFFECTS, LedCard, command_for
from led_robot import LedTransport, response_result


def response(code=0, status=1):
    return NS(header=NS(header=NS(code=code), status=NS(value=status), message="vendor reply"))


class CommandTests(unittest.TestCase):
    def test_custom_modes_follow_official_period_semantics(self):
        rgb = {"r": 0, "g": 128, "b": 255}
        self.assertEqual(command_for("steady", rgb), {"led_strip_mode": 255, **rgb, "period": 0})
        for action, mode in (("breathe", 254), ("blink", 255)):
            for period in (1, 65535):
                self.assertEqual(command_for(action, {**rgb, "period_ms": period}),
                                 {"led_strip_mode": mode, **rgb, "period": period})
        self.assertEqual(command_for("off", {}), {"led_strip_mode": 0, "r": 0, "g": 0, "b": 0, "period": 0})

    def test_invalid_numbers_never_reach_connection(self):
        card = LedCard("test", None, 93)
        card._connect = Mock(side_effect=AssertionError("must not connect"))
        valid = {"r": 1, "g": 2, "b": 3, "period_ms": 1000}
        for field in valid:
            invalids = (None, True, False, -1, 1.0, "100", float("nan"), float("inf"), [], {})
            invalids += (256,) if field in "rgb" else (0, 65536)
            for value in invalids:
                with self.subTest(field=field, value=value):
                    output = card.dispatch("blink", {**valid, field: value})
                    self.assertEqual(output["code"], "INVALID_ARGUMENT")
                    self.assertFalse(output["command_sent"])
            missing = valid.copy()
            missing.pop(field)
            self.assertEqual(card.dispatch("blink", missing)["code"], "INVALID_ARGUMENT")
        card._connect.assert_not_called()

    def test_system_indicators_and_raw_modes_are_not_selectable(self):
        for effect in (11, "11", "display_fault", "display_charging", None, [], {}):
            with self.subTest(effect=effect), self.assertRaises(ValueError):
                command_for("effect", {"effect": effect})
        self.assertEqual({command_for("effect", {"effect": e})["led_strip_mode"] for e in EFFECTS},
                         {1, 2, 3, 4, 5, 6, 16, 17, 20})

    def test_schema_requires_action_parameters_and_has_no_completion_hook(self):
        import jsonschema
        tool = LedCard("test", None, 93).get_tool()
        self.assertEqual(tool["name"], "light")
        self.assertEqual(tool["type"], "actuator")
        schema = tool["inputSchema"]
        jsonschema.Draft202012Validator.check_schema(schema)
        validator = jsonschema.Draft202012Validator(schema)
        for args in ({"action": "off"}, {"action": "info"},
                     {"action": "blink", "r": 0, "g": 1, "b": 255, "period_ms": 1000}):
            self.assertTrue(validator.is_valid(args))
        for args in ({"action": "blink"}, {"action": "steady", "r": 3},
                     {"action": "effect", "effect": "fault"}):
            self.assertFalse(validator.is_valid(args))
        self.assertNotIn("x-completion", schema)
        self.assertNotIn("x-hooks", schema)


class TransportTests(unittest.TestCase):
    def setUp(self):
        self.transport = object.__new__(LedTransport)
        self.transport.stopping = threading.Event()
        self.transport.rclpy = Mock()
        self.transport.node = Mock()
        self.transport.node.get_clock.return_value.now.return_value.to_msg.return_value = "stamp"
        self.transport.service_type = Mock()
        self.transport.service_type.Request.side_effect = lambda: NS(request=NS(header=NS()))
        self.transport.client = Mock()
        self.transport.client.service_is_ready.return_value = True
        self.command = command_for("steady", {"r": 0, "g": 128, "b": 255})

    def execute(self):
        return self.transport.execute(self.command, time.monotonic() + 5)

    def test_acknowledgement_requires_both_official_success_fields(self):
        for code, status, accepted in ((0, 1, True), (0, 0, False), (1, 1, False), (-1, 0, False)):
            with self.subTest(code=code, status=status):
                out = response_result(response(code, status))
                self.assertIs(out["accepted"], accepted)
                self.assertFalse(out["execution_confirmed"])
                self.assertTrue(out["command_sent"])
                self.assertEqual(out["response"]["code"], code)
        self.assertIsNone(response_result(None)["accepted"])

    def test_one_rpc_has_official_header_and_rgb_fields(self):
        future = self.transport.client.call_async.return_value
        future.done.return_value = True
        future.result.return_value = response()
        out = self.execute()
        self.assertTrue(out["accepted"])
        self.transport.client.call_async.assert_called_once()
        request = self.transport.client.call_async.call_args.args[0]
        self.assertEqual(request.request.header.stamp, "stamp")
        self.assertEqual({k: getattr(request, k) for k in self.command}, self.command)

    def test_discovery_info_never_sends_a_service_request(self):
        self.assertEqual(self.transport.info(), {"service_ready": True})
        self.transport.client.call_async.assert_not_called()

    def test_expired_cancelled_or_absent_service_never_sends(self):
        out = self.transport.execute(self.command, time.monotonic() - 1)
        self.assertFalse(out["command_sent"])
        self.transport.stopping.set()
        self.assertFalse(self.execute()["command_sent"])
        self.transport.client.service_is_ready.return_value = False
        self.assertEqual(self.execute()["state"], "unavailable")
        self.transport.client.call_async.assert_not_called()

    def test_timeout_does_not_retry_and_removes_pending_future(self):
        future = self.transport.client.call_async.return_value
        future.done.return_value = False
        # Advance the clock without sleeping; this is not a hardware simulator.
        clock = iter(i * .25 for i in range(100))
        with patch("led_robot.time.monotonic", side_effect=lambda: next(clock)):
            out = self.transport.execute(self.command, 100)
        self.assertEqual(out["state"], "unknown")
        self.assertIsNone(out["accepted"])
        self.assertTrue(out["command_sent"])
        self.transport.client.call_async.assert_called_once()
        future.cancel.assert_called_once()
        self.transport.client.remove_pending_request.assert_called_once_with(future)

    def test_discovery_matching_and_reply_share_one_short_deadline(self):
        clock = [100.0]
        self.transport.client.service_is_ready.side_effect = lambda: clock[0] >= 100.8
        self.transport.rclpy.spin_once.side_effect = lambda node, timeout_sec: clock.__setitem__(0, clock[0] + timeout_sec)
        future = self.transport.client.call_async.return_value
        future.done.return_value = False
        with patch("led_robot.time.monotonic", side_effect=lambda: clock[0]):
            out = self.transport.execute(self.command, 200)
        self.assertEqual(out["state"], "unknown")
        self.assertLess(clock[0] - 100, 1.6)
        self.transport.client.call_async.assert_called_once()
        future.cancel.assert_called_once()

    def test_transport_exception_does_not_claim_failure_to_deliver(self):
        self.transport.client.call_async.side_effect = RuntimeError("DDS failed")
        out = self.execute()
        self.assertEqual(out["state"], "unknown")
        self.assertIsNone(out["accepted"])
        self.assertIsNone(out["command_sent"])
        self.transport.client.call_async.assert_called_once()


class CardTests(unittest.TestCase):
    def setUp(self):
        self.card = LedCard("test", None, 93)
        self.process, self.channel = Mock(), Mock()
        self.process.is_alive.return_value = True
        self.process.terminate.side_effect = lambda: setattr(self.process.is_alive, "return_value", False)
        self.process.kill.side_effect = lambda: setattr(self.process.is_alive, "return_value", False)
        self.card._worker = (self.process, self.channel, threading.Event())
        self.card._ready = True
        self.card._enabled = True
        self.card._started = time.monotonic()
        self.channel.poll.return_value = True
        self.channel.recv.return_value = {"event": "result", "data": response_result(response())}
        self.rgb = {"r": 0, "g": 128, "b": 255}

    def tearDown(self):
        for name in ("_initializing", "_retiring"):
            pending = getattr(self.card, name, None)
            if pending and pending.get("thread") is not None:
                pending["thread"].join(2)
                self.assertFalse(pending["thread"].is_alive(), name)

    def test_busy_requests_are_rejected_without_queueing(self):
        with self.card._lock:
            out = self.card.dispatch("steady", self.rgb)
        self.assertEqual(out["state"], "busy")
        self.assertFalse(out["command_sent"])
        self.channel.send.assert_not_called()

    def test_initialization_does_not_queue_lighting_commands(self):
        self.card._ready = False
        self.channel.poll.return_value = False
        started = self.card.dispatch("start", {})
        self.assertEqual(started["state"], "ready")
        self.assertEqual(started["connection_state"], "initializing")
        self.assertIsNone(started["service_ready"])
        self.channel.send.assert_not_called()
        out = self.card.dispatch("steady", self.rgb)
        self.assertEqual(out["state"], "initializing")
        self.channel.send.assert_not_called()
        self.assertIsNone(self.card._last)

    def test_ack_is_saved_as_request_not_physical_readback(self):
        sent = self.card.dispatch("steady", self.rgb)
        self.assertTrue(sent["accepted"])
        self.channel.recv.return_value = {"event": "result", "data": {"service_ready": True}}
        status = self.card.dispatch("info", {})
        self.assertEqual(status["last_request"], sent)
        self.assertEqual(status["hardware_state"]["state"], "unknown")
        self.assertIsNone(self.channel.send.call_args.args[0]["command"])

    def test_worker_timeout_and_broken_pipe_never_replay(self):
        for failure in (TimeoutError(), BrokenPipeError()):
            with self.subTest(failure=type(failure).__name__):
                self.setUp()
                self.channel.send.side_effect = failure
                out = self.card.dispatch("steady", self.rgb)
                self.assertEqual(out["state"], "unknown")
                self.assertIsNone(out["accepted"])
                self.assertIsNone(out["command_sent"])
                self.channel.send.assert_called_once()
                self.assertIsNone(self.card._worker)
                self.assertEqual(self.card._last["state"], "unknown")

    def test_missing_worker_reply_is_unknown_and_closes_connection(self):
        self.channel.poll.return_value = False
        out = self.card.dispatch("off", {})
        self.assertEqual(out["state"], "unknown")
        self.channel.send.assert_called_once()
        self.assertIsNone(self.card._worker)

    def test_missing_reply_and_slow_cleanup_stay_below_sync_threshold(self):
        clock = [100.0]
        cleanup_entered, cleanup_release = threading.Event(), threading.Event()
        def poll(timeout=0):
            clock[0] += timeout
            return False
        def cleanup(timeout):
            cleanup_entered.set()
            if not cleanup_release.wait(2):
                raise TimeoutError("cleanup test was not released")
        self.channel.poll.side_effect = poll
        self.process.join.side_effect = cleanup
        try:
            with patch("led.time.monotonic", side_effect=lambda: clock[0]):
                out = self.card.dispatch("off", {})
            self.assertEqual(out["state"], "unknown")
            self.assertFalse(out["execution_confirmed"])
            self.assertLess(clock[0] - 100, 3)
            self.assertTrue(cleanup_entered.wait(1))
            self.assertEqual(self.card._info()["connection_state"], "stopping")
            with patch("led.multiprocessing.get_context") as context:
                self.assertEqual(self.card.dispatch("start", {})["connection_state"], "stopping")
                self.assertEqual(self.card.dispatch("off", {})["state"], "initializing")
                context.assert_not_called()
            self.channel.send.assert_called_once()
            self.assertLess(self.channel.send.call_args.args[0]["deadline"], 102)
            self.assertIsNone(self.card._worker)
        finally:
            self.process.is_alive.return_value = False
            cleanup_release.set()

    def test_slow_connection_exhausts_budget_without_sending_or_queueing(self):
        clock = [100.0]
        def connect():
            clock[0] += 2.1
            return self.channel
        with patch("led.time.monotonic", side_effect=lambda: clock[0]), \
                patch.object(self.card, "_connect", side_effect=connect):
            out = self.card.dispatch("steady", self.rgb)
        self.assertEqual(out["state"], "unavailable")
        self.assertFalse(out["command_sent"])
        self.channel.send.assert_not_called()
        self.assertIsNone(self.card._last)

    def test_slow_process_start_is_background_and_stop_does_not_replay(self):
        self.card._worker = None
        self.card._ready = False
        entered, release = threading.Event(), threading.Event()
        peer = Mock()
        stopping = threading.Event()
        def launch():
            entered.set()
            if not release.wait(2):
                raise TimeoutError("startup test was not released")
        self.process.start.side_effect = launch
        self.process.is_alive.return_value = False
        with patch("led.multiprocessing.get_context") as context:
            context.return_value.Pipe.return_value = (self.channel, peer)
            context.return_value.Event.return_value = stopping
            context.return_value.Process.return_value = self.process
            try:
                began = time.monotonic()
                out = self.card.dispatch("start", {})
                self.assertLess(time.monotonic() - began, 1)
                self.assertEqual(out["state"], "ready")
                self.assertEqual(out["connection_state"], "initializing")
                self.assertTrue(entered.wait(1))
                attempt = self.card._initializing
                self.assertEqual(self.card.dispatch("steady", self.rgb)["state"], "initializing")
                self.assertEqual(self.card.dispatch("stop", {})["connection_state"], "stopping")
                self.assertEqual(self.card.dispatch("start", {})["connection_state"], "stopping")
                context.return_value.Process.assert_called_once()
                self.channel.send.assert_not_called()
            finally:
                release.set()
            attempt["thread"].join(2)
            self.assertFalse(attempt["thread"].is_alive())
            self.assertIsNone(self.card._worker)
            self.assertIsNone(self.card._last)
            self.channel.send.assert_not_called()

    def test_successful_background_start_requires_a_new_explicit_write(self):
        self.card._worker = None
        self.card._ready = False
        entered, release = threading.Event(), threading.Event()
        def launch():
            entered.set()
            if not release.wait(2):
                raise TimeoutError("startup test was not released")
        self.process.start.side_effect = launch
        with patch("led.multiprocessing.get_context") as context:
            context.return_value.Pipe.return_value = (self.channel, Mock())
            context.return_value.Event.return_value = threading.Event()
            context.return_value.Process.return_value = self.process
            try:
                self.assertEqual(self.card.dispatch("steady", self.rgb)["state"], "initializing")
                self.assertTrue(entered.wait(1))
                attempt = self.card._initializing
                self.channel.send.assert_not_called()
            finally:
                release.set()
            attempt["thread"].join(2)
            self.assertFalse(attempt["thread"].is_alive())
            self.assertIsNone(self.card._initializing)
            self.channel.send.assert_not_called()
            self.channel.recv.side_effect = [
                {"event": "ready"}, {"event": "result", "data": response_result(response())},
            ]
            self.assertTrue(self.card.dispatch("steady", self.rgb)["accepted"])
            self.channel.send.assert_called_once()

    def test_start_stop_and_stopped_calls_do_not_change_lights(self):
        self.assertEqual(self.card.dispatch("start", {})["state"], "ready")
        self.assertEqual(self.card.dispatch("start", {})["state"], "ready")
        self.card.start()
        self.channel.send.assert_not_called()
        self.assertEqual(self.card.dispatch("stop", {})["state"], "idle")
        self.assertEqual(self.card.dispatch("stop", {})["state"], "idle")
        self.card.stop()
        self.card.stop()
        self.channel.send.assert_not_called()
        self.assertEqual(self.card.dispatch("steady", self.rgb)["code"], "STOPPED")
        self.assertEqual(self.card.dispatch("info", {})["state"], "stopped")
        self.assertIsNone(self.card._worker)

    def test_stop_waits_for_inflight_dispatch_before_closing(self):
        entered, release, stopped = threading.Event(), threading.Event(), threading.Event()
        def receive():
            entered.set()
            if not release.wait(2):
                raise TimeoutError()
            return {"event": "result", "data": response_result(response())}
        self.channel.recv.side_effect = receive
        request = threading.Thread(target=self.card.dispatch, args=("steady", self.rgb))
        stopper = threading.Thread(target=lambda: (self.card.stop(), stopped.set()))
        request.start()
        try:
            self.assertTrue(entered.wait(1))
            stopper.start()
            self.assertFalse(stopped.wait(.05))
        finally:
            release.set()
            request.join(2)
            if stopper.ident:
                stopper.join(2)
        self.assertTrue(stopped.is_set())
        self.channel.send.assert_called_once()
        self.assertEqual(self.card.dispatch("off", {})["code"], "STOPPED")

    def test_try_it_uses_the_standard_q1_image_command_and_port(self):
        import json
        import yaml

        driver = Path(__file__).resolve().parents[1]

        def read_yaml(path):
            return yaml.safe_load((driver / path).read_text(encoding="utf-8"))

        service = read_yaml("deploy/service.yml")["primebot-q1"]
        self.assertEqual(service["image"], "__IMAGE__")
        self.assertNotIn("entrypoint", service)
        self.assertNotIn("command", service)
        manifest = read_yaml("driver.yaml")
        self.assertEqual(read_yaml("config.yaml")["mcp_port"], 15748)
        self.assertEqual(manifest["port"], 15748)
        self.assertEqual(manifest["mcp_url"], "http://localhost:15748/mcp")

        dockerfile = (driver / "Dockerfile").read_text(encoding="utf-8").splitlines()
        self.assertEqual([line for line in dockerfile if line.startswith("EXPOSE ")], ["EXPOSE 15748"])
        cmd = json.loads(next(line[4:] for line in reversed(dockerfile) if line.startswith("CMD ")))
        self.assertEqual(cmd[:2], ["/bin/bash", "-c"])
        self.assertTrue(cmd[2].endswith("exec /usr/bin/python3 /work/primebot/q1/main.py"))
        self.assertFalse(any("led_debug" in line for line in dockerfile))

    def test_standard_build_context_includes_led_imports(self):
        import yaml

        driver = Path(__file__).resolve().parents[1]
        manifest = yaml.safe_load((driver / "driver.yaml").read_text(encoding="utf-8"))
        extras = {(driver / value).resolve().name: (driver / value).resolve()
                  for value in manifest.get("build_context_extras", [])}

        def context_source(source):
            relative = Path(source)
            root = extras.get(relative.parts[0])
            return root.joinpath(*relative.parts[1:]) if root else driver / relative

        for filename in ("led.py", "led_robot.py", "main.py", "common/vendor_runtime.py",
                         "config.yaml", "deploy/service.yml"):
            self.assertTrue(context_source(filename).is_file(), filename)
        self.assertIn("from led import LedCard", (driver / "main.py").read_text(encoding="utf-8"))
        dockerfile = (driver / "Dockerfile").read_text(encoding="utf-8")
        self.assertIn("led.py led_robot.py", dockerfile)
        self.assertIn("@sha256:", dockerfile)
        for line in dockerfile.splitlines():
            if line.startswith("COPY ") and not line.startswith("COPY --from="):
                for source in line.split()[1:-1]:
                    with self.subTest(source=source):
                        self.assertTrue(context_source(source).exists(), source)

    def test_standard_bundle_exposes_battery_and_light_as_declared(self):
        import yaml

        # Load the actual entry point and light plugin without starting ROS.
        driver = Path(__file__).resolve().parents[1]
        battery_module = ModuleType("battery")
        battery_plugin = NS(get_tool=lambda: {"name": "battery", "type": "sensor"})
        battery_module.BatteryCard = Mock(return_value=battery_plugin)
        spec = importlib.util.spec_from_file_location(
            "q1_light_standard_entry", driver / "main.py")
        entry = importlib.util.module_from_spec(spec)
        with patch.dict(sys.modules, {"battery": battery_module}):
            spec.loader.exec_module(entry)
            bundle = DriverBundle(entry.build_plugins({"ros": {"robot_domain_id": 93}}, "test", None))
        battery_module.BatteryCard.assert_called_once_with("test", None, 93)
        manifest = yaml.safe_load((driver / "driver.yaml").read_text(encoding="utf-8"))
        declared = [(card["name"], card["type"]) for card in manifest["cards"]]
        self.assertIn(("battery", "sensor"), declared)
        self.assertIn(("light", "actuator"), declared)
        self.assertCountEqual([(t["name"], t["type"]) for t in bundle.get_all_tools()], declared)
        self.assertEqual(bundle.dispatch("light", {"action": "info"})["state"], "stopped")
        for alias in ("led", "chest_led"):
            self.assertIsNone(bundle.dispatch(alias, {"action": "info"}))


if __name__ == "__main__":
    unittest.main()
