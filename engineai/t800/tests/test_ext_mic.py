"""T800 ext_mic tests: synthetic PCM through pipes, no audio hardware or ROS needed."""

import os
import struct
import subprocess
import sys
import threading
import time
import unittest
from contextlib import ExitStack
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import ext_mic

DJI = "alsa_input.usb-DJI_Technology_Co.__Ltd._Wireless_Mic_Rx-00.analog-stereo"
SECOND = "alsa_input.usb-Desk_Mic-00.mono-fallback"
SOURCES = f"""Source #0
    Name: alsa_input.platform-internal
    Description: Built-in
Source #6
    Name: alsa_output.usb-Speaker.analog-stereo.monitor
    Description: Monitor of speaker
    Properties:
        device.bus = "usb"
        device.class = "monitor"
Source #12
    State: SUSPENDED
    Name: {DJI}
    Description: DJI Wireless Mic Rx Analog Stereo
    Sample Specification: s16le 2ch 48000Hz
    Mute: yes
    Properties:
        device.class = "sound"
        device.bus = "usb"
        device.product.name = "Wireless Mic Rx"
"""
TWO = SOURCES + f"""Source #15
    Name: {SECOND}
    Description: Desk microphone
"""
FRAME = struct.pack("<512h", *range(-256, 256))


class FakeProcess:
    def __init__(self, command):
        self.command = command
        reader, writer = os.pipe()
        self.stdout = os.fdopen(reader, "rb", buffering=0)
        self.writer = os.fdopen(writer, "wb", buffering=0)
        self.returncode = None

    def poll(self):
        return self.returncode

    def terminate(self):
        self.writer.close()
        self.returncode = -15

    def wait(self, timeout=None):
        return self.returncode


class ExtMicTests(unittest.TestCase):
    def setUp(self):
        stack = ExitStack()
        self.addCleanup(stack.close)
        self.processes = []
        self.audio_ready = threading.Event()
        self.first = FRAME
        self.run = stack.enter_context(patch.object(ext_mic.subprocess, "run"))
        self.run.return_value.stdout = SOURCES
        self.spawn = stack.enter_context(patch.object(ext_mic.subprocess, "Popen", side_effect=self._spawn))
        self.node = Mock()
        self.messages = []
        self.node.return_value.create_publisher.return_value.publish.side_effect = self.messages.append
        self.qos = Mock()
        stack.enter_context(patch.dict(sys.modules, {
            "audio_msgs.msg": SimpleNamespace(AudioChunk=lambda: SimpleNamespace(
                header=SimpleNamespace(stamp=SimpleNamespace()))),
            "rclpy.qos": SimpleNamespace(
                QoSProfile=self.qos, HistoryPolicy=SimpleNamespace(KEEP_LAST="keep_last"),
                ReliabilityPolicy=SimpleNamespace(BEST_EFFORT="best_effort"),
                DurabilityPolicy=SimpleNamespace(VOLATILE="volatile"),
            ),
            "rclpy.node": SimpleNamespace(Node=self.node),
        }))
        self.ros = SimpleNamespace(ctx_core=object())
        self.plugin = ext_mic.ExtMicPlugin({}, "t800", self.ros)
        stack.callback(self.plugin.stop)
        self.plugin.start()

    def _spawn(self, command, **kwargs):
        proc = FakeProcess(command)
        self.processes.append(proc)
        if command[0] == "parec":
            proc.writer.write(self.first)
            self.audio_ready.set()
        return proc

    def call(self, action="start", instance_id="card-a", **args):
        return self.plugin.dispatch(action, {"instance_id": instance_id, **args})

    def wait_for(self, predicate):
        until = time.monotonic() + 2
        while not predicate():
            if time.monotonic() > until:
                self.fail("timed out waiting for simulated capture")
            time.sleep(0.005)

    def fake_mute(self, muted=True, timeout_unmute=False, fail_restore=False):
        changes = []
        self.sources = SOURCES

        def run(command, **kwargs):
            nonlocal muted
            if command == ["pactl", "list", "sources"]:
                text = self.sources if muted else self.sources.replace("Mute: yes", "Mute: no")
                return SimpleNamespace(stdout=text)
            changes.append(command[-1])
            self.assertEqual(["pactl", "set-source-mute", "12"], command[:-1])
            if fail_restore and command[-1] == "1":
                raise subprocess.CalledProcessError(1, command)
            muted = command[-1] == "1"
            if timeout_unmute and not muted:
                raise subprocess.TimeoutExpired(command, 1)
            return SimpleNamespace(stdout="")

        self.run.side_effect = run
        return changes

    def test_auto_unmute_requires_opt_in_for_each_instance(self):
        changes = self.fake_mute()
        prop = self.plugin.get_tool()["configSchema"]["properties"]["auto_unmute"]
        self.assertEqual("instance", prop["scope"])
        self.assertIs(False, prop["default"])
        self.call("config", device_index=DJI, auto_unmute=True)
        self.call("info")
        self.assertEqual("running", self.call(instance_id="card-b")["state"])
        self.call("stop", instance_id="card-b")
        self.assertEqual([], changes)
        self.assertEqual("running", self.call()["state"])
        self.assertEqual("running", self.call()["state"])
        self.assertEqual(["0"], changes)
        self.assertEqual("idle", self.call("stop")["state"])
        self.call("stop")
        self.call("config", device_index=DJI, auto_unmute=False)
        self.assertEqual("running", self.call()["state"])
        self.call("stop")
        self.assertEqual(["0", "1"], changes)

    def test_auto_unmute_leaves_unmuted_source_alone(self):
        changes = self.fake_mute(muted=False)
        self.assertEqual("running", self.call(device_index=DJI, auto_unmute=True)["state"])
        self.plugin.stop()
        self.assertEqual([], changes)

    def test_auto_unmute_is_not_inherited_by_an_overridden_input(self):
        changes = self.fake_mute()
        self.sources = TWO
        self.call("config", device_index=SECOND, auto_unmute=True)
        self.assertFalse(self.call(device_index=DJI)["auto_unmute"])
        self.call("stop")
        self.assertFalse(self.call()["auto_unmute"])
        self.assertEqual([], changes)

    def test_save_while_running_defers_mute_change_and_restores_on_shutdown(self):
        changes = self.fake_mute()
        self.call("config", device_index=DJI, auto_unmute=True)
        self.assertTrue(self.call()["auto_unmute"])
        self.assertTrue(self.call("config", auto_unmute=False)["pending_restart"])
        info = self.call("info")
        self.assertTrue(info["auto_unmute"])
        self.assertTrue(info["pending_restart"])
        self.assertFalse(info["available_devices"][0]["muted"])
        self.assertEqual(["0"], changes)
        self.plugin.stop()
        self.assertEqual(["0", "1"], changes)
        self.assertEqual(0, self.call("status")["chunks_published"])
        self.plugin.start()
        self.assertFalse(self.call()["auto_unmute"])
        self.assertEqual(["0", "1"], changes)

    def test_config_only_unmutes_after_restart_and_can_be_reverted(self):
        changes = self.fake_mute()
        self.assertFalse(self.call()["auto_unmute"])
        self.assertTrue(self.call("config", auto_unmute=True)["pending_restart"])
        self.assertFalse(self.call("config", auto_unmute=False)["pending_restart"])
        self.assertFalse(self.call("info")["pending_restart"])
        self.call("config", auto_unmute=True)
        self.assertFalse(self.call()["auto_unmute"])
        self.assertEqual([], changes)
        self.call("stop")
        self.assertFalse(self.call("info")["pending_restart"])
        self.assertTrue(self.call()["auto_unmute"])
        self.assertEqual(["0"], changes)
        self.call("stop")
        self.assertEqual(["0", "1"], changes)

    def test_config_during_discovery_survives_first_device_claim(self):
        from concurrent.futures import ThreadPoolExecutor

        probing, release = threading.Event(), threading.Event()

        def discover(**kwargs):
            probing.set()
            self.assertTrue(release.wait(timeout=2))
            return ext_mic._usb_inputs(TWO)

        with patch.object(ext_mic, "_discover", side_effect=discover), ThreadPoolExecutor(1) as pool:
            started = pool.submit(self.call, device_index=DJI)
            try:
                self.assertTrue(probing.wait(timeout=2))
                self.assertTrue(self.call("config", device_index=SECOND)["pending_restart"])
                self.assertTrue(self.call("config", auto_unmute=False)["pending_restart"])
            finally:
                release.set()
            self.assertEqual(DJI, started.result()["device_index"])
            self.call("stop")
            self.assertEqual(SECOND, self.call()["device_index"])

    def test_auto_unmute_restores_on_first_frame_timeout(self):
        changes = self.fake_mute()
        self.first = b""
        with patch.object(ext_mic, "_FIRST_FRAME_SEC", 0.05):
            self.assertEqual("error", self.call(device_index=DJI, auto_unmute=True)["state"])
        self.assertEqual(["0", "1"], changes)

    def test_switch_while_running_restores_original_and_does_not_transfer_unmute(self):
        changes = self.fake_mute()
        self.sources = TWO
        self.call("config", device_index=DJI, auto_unmute=True)
        self.assertTrue(self.call()["auto_unmute"])
        self.assertTrue(self.call("config", device_index=SECOND)["pending_restart"])
        self.assertEqual(["0"], changes)
        self.assertEqual("idle", self.call("stop")["state"])
        self.assertEqual(["0", "1"], changes)
        started = self.call()
        self.assertEqual(SECOND, started["device_index"])
        self.assertFalse(started["auto_unmute"])
        self.assertEqual(["0", "1"], changes)
        self.assertTrue(self.call("config", device_index="")["pending_restart"])
        self.call("stop")
        self.assertIn("Select a USB microphone", self.call()["error"])

    def test_auto_unmute_restores_on_capture_failure(self):
        changes = self.fake_mute()
        self.assertEqual("running", self.call(device_index=DJI, auto_unmute=True)["state"])
        self.processes[1].writer.close()
        self.wait_for(lambda: self.call("status")["state"] == "error")
        self.assertEqual(["0", "1"], changes)

    def test_auto_unmute_restores_if_command_timed_out_after_taking_effect(self):
        changes = self.fake_mute(timeout_unmute=True)
        self.assertEqual("error", self.call(device_index=DJI, auto_unmute=True)["state"])
        self.assertEqual(["0", "1"], changes)

    def test_auto_unmute_reports_failed_restore_on_stop(self):
        changes = self.fake_mute(fail_restore=True)
        self.assertEqual("running", self.call(device_index=DJI, auto_unmute=True)["state"])
        with self.assertLogs(ext_mic.__name__, level="ERROR"):
            result = self.call("stop")
            self.assertEqual("error", result["state"])
            self.assertIn("Could not restore", result["error"])
        self.assertEqual(["0", "1"], changes)

    def test_auto_unmute_does_not_restore_on_replacement_source(self):
        changes = self.fake_mute()
        self.assertEqual("running", self.call(device_index=DJI, auto_unmute=True)["state"])
        self.sources = SOURCES.replace("Source #12", "Source #22")
        with self.assertLogs(ext_mic.__name__, level="ERROR"):
            result = self.call("stop")
            self.assertEqual("error", result["state"])
            self.assertIn("replaced", result["error"])
        self.assertEqual(["0"], changes)

    def test_auto_unmute_requires_known_mute_state(self):
        changes = self.fake_mute()
        self.sources = SOURCES.replace("Mute: yes", "")
        self.assertEqual("error", self.call(device_index=DJI, auto_unmute=True)["state"])
        self.assertEqual([], changes)

    def test_auto_unmute_rejects_non_boolean_options(self):
        for action in ("config", "start"):
            with self.assertRaises(ValueError):
                self.call(action, device_index=DJI, auto_unmute="false")
        self.run.assert_not_called()
        self.spawn.assert_not_called()

    def test_hotplug_and_selector_ignore_builtin_and_loopback(self):
        self.run.return_value.stdout = ""
        info = self.call("info")
        self.assertEqual([], info["available_devices"])
        self.assertEqual("/t800/ext_mic/card_a/audio", info["topic_out"][0]["topic"])
        self.run.return_value.stdout = TWO
        self.plugin.refresh_devices()
        self.assertEqual(1, self.run.call_count)
        with patch.object(ext_mic.time, "monotonic", return_value=time.monotonic() + 3):
            self.plugin.refresh_devices()
        tool = self.plugin.get_tool()
        self.assertEqual("audio/pcm-16k", tool["topic_out"][0]["format"])
        prop = tool["configSchema"]["properties"]["device_index"]
        self.assertEqual("instance", prop["scope"])
        self.assertEqual([DJI, SECOND], [o["const"] for o in prop["oneOf"]])
        self.assertIn("Wireless Mic Rx", prop["oneOf"][0]["title"])
        self.assertEqual(2, self.run.call_count)
        self.assertEqual(["pactl", "list", "sources"], self.run.call_args.args[0])
        self.spawn.assert_not_called()

    def test_list_timeout_is_shared_with_info_and_recovers(self):
        self.run.side_effect = subprocess.TimeoutExpired("pactl", 0.6)
        self.plugin.refresh_devices()
        self.assertIn("discovery_error", self.call("info"))
        self.assertIn("discovery_error", self.call("info", instance_id="card-b"))
        self.assertEqual(1, self.run.call_count)
        self.assertEqual(0.6, self.run.call_args.kwargs["timeout"])
        self.run.side_effect = None
        with patch.object(ext_mic.time, "monotonic", return_value=time.monotonic() + 3):
            info = self.call("info")
        self.assertNotIn("discovery_error", info)
        self.assertEqual([DJI], [d["index"] for d in info["available_devices"]])
        self.assertEqual(2, self.run.call_count)
        self.spawn.assert_not_called()

    def test_capture_rechecks_removed_device_despite_recent_listing(self):
        self.plugin.refresh_devices()
        self.run.return_value.stdout = ""
        self.assertIn("unavailable", self.call(device_index=DJI, auto_unmute=True)["error"])
        self.assertEqual(2, self.run.call_count)
        self.assertEqual(1.5, self.run.call_args.kwargs["timeout"])
        self.spawn.assert_not_called()

    def test_onboard_usb_array_is_never_an_external_input(self):
        onboard = """Source #1
    Name: alsa_input.usb-XF_AIUI-USB-MC_000000MCB_1.2.2-00.multichannel-input
    Description: AIUI-USB-MC Multichannel
    Sample Specification: s16le 12ch 16000Hz
    Properties:
        device.class = "sound"
        device.bus = "usb"
        device.product.name = "AIUI-USB-MC"
"""
        self.run.return_value.stdout = onboard
        self.assertEqual([], self.call("info")["available_devices"])
        failed = self.call()
        self.assertEqual("error", failed["state"])
        self.assertEqual("No USB microphone detected", failed["error"])
        self.assertNotIn("isError", failed)
        self.spawn.assert_not_called()
        self.run.return_value.stdout = onboard + SOURCES
        started = self.call()
        self.assertEqual("running", started["state"])
        self.assertEqual(DJI, started["device_index"])
        self.assertEqual([DJI], [d["index"] for d in started["available_devices"]])

    def test_selected_input_pcm_and_restart(self):
        self.run.return_value.stdout = TWO
        self.assertTrue(self.call("config", device_index=DJI)["configured"])
        self.spawn.assert_not_called()
        self.first = FRAME * 2 + b"\x12"
        before = time.time_ns()
        self.assertEqual("running", self.call()["state"])
        self.wait_for(lambda: len(self.messages) == 2)
        audio = self.processes[1]
        self.assertEqual(["pactl", "subscribe"], self.processes[0].command)
        for flag in ("--raw", "--channels=1", "--format=s16le", "--rate=16000", f"--device={DJI}"):
            self.assertIn(flag, audio.command)
        self.node.assert_called_once_with("t800_ext_mic_card_a", context=self.ros.ctx_core)
        self.qos.assert_called_once_with(depth=3, history="keep_last", reliability="best_effort",
                                         durability="volatile")
        self.assertEqual(("/t800/ext_mic/card_a/audio", self.qos.return_value),
                         self.node.return_value.create_publisher.call_args.args[1:])
        for message in self.messages:
            self.assertEqual(FRAME, bytes(message.data))
            self.assertEqual("audio/pcm-16k", message.format)
            stamp = message.header.stamp
            self.assertGreaterEqual(stamp.sec * 10**9 + stamp.nanosec, before - 32_000_000)
        self.assertEqual(2, self.call()["chunks_published"])
        self.assertEqual(2, len(self.processes))
        result = self.call("config", device_index=SECOND)
        self.assertTrue(result["configured"])
        self.assertTrue(result["pending_restart"])
        self.assertEqual(DJI, self.call("info")["device_index"])
        self.assertEqual(DJI, self.call()["device_index"])
        with self.assertRaisesRegex(ValueError, "Stop this instance"):
            self.call("start", device_index=SECOND)
        self.assertEqual("idle", self.call("stop")["state"])
        self.assertTrue(all(p.stdout.closed and p.writer.closed for p in self.processes))
        self.node.return_value.destroy_node.assert_called_once()
        self.assertEqual(SECOND, self.call()["device_index"])
        self.assertFalse(self.call("status")["pending_restart"])
        self.assertIn(f"--device={SECOND}", self.processes[-1].command)
        self.assertEqual("idle", self.call("stop")["state"])
        self.assertEqual("idle", self.call("stop")["state"])

    def test_no_implicit_switch_to_default_or_to_another_source(self):
        self.run.return_value.stdout = TWO
        self.assertEqual("error", self.call()["state"])
        self.call("config", device_index=SECOND)
        self.run.return_value.stdout = SOURCES
        self.assertEqual("error", self.call()["state"])
        self.run.return_value.stdout = ""
        self.assertEqual("error", self.call(instance_id="card-b")["state"])
        for invalid in ("", "bad/path", "bad;id"):
            self.assertEqual("error", self.call(instance_id=invalid)["state"])
        self.run.side_effect = subprocess.TimeoutExpired("pactl", 1)
        self.assertIn("discovery_error", self.call("info"))
        self.assertIn("discovery failed", self.call()["error"])
        self.spawn.assert_not_called()

    def test_shared_default_and_per_instance_selection(self):
        self.run.return_value.stdout = TWO
        self.call("config", instance_id="", device_index=SECOND)
        self.call("config", instance_id="card-b", device_index=DJI)
        self.spawn.assert_not_called()
        self.assertEqual(SECOND, self.call()["device_index"])
        self.assertEqual(DJI, self.call(instance_id="card-b")["device_index"])
        self.assertEqual(2, len(self.call("status")["active_instances"]))

    def test_simultaneous_starts_only_claim_one_input(self):
        from concurrent.futures import ThreadPoolExecutor

        barrier = threading.Barrier(2)

        def probe(*args, **kwargs):
            barrier.wait(timeout=2)
            return SimpleNamespace(stdout=SOURCES)

        self.run.side_effect = probe
        with ThreadPoolExecutor(max_workers=2) as pool:
            results = list(pool.map(lambda key: self.call(instance_id=key), ["card-a", "card-b"]))
        self.assertCountEqual(["running", "error"], [r["state"] for r in results])
        failed, = [r for r in results if r["state"] == "error"]
        self.assertNotIn("isError", failed)
        self.assertIn("in use", failed["error"])
        self.assertEqual(["pactl", "parec"], [proc.command[0] for proc in self.processes])

    def test_instance_isolation_device_conflicts_and_shutdown(self):
        self.run.return_value.stdout = TWO
        self.assertEqual("running", self.call(device_index=DJI)["state"])
        self.assertEqual("error", self.call(instance_id="card-b", device_index=DJI)["state"])
        self.assertEqual("error", self.call(instance_id="card_a", device_index=SECOND)["state"])
        self.call("stop", instance_id="card_a")
        self.assertEqual("running", self.call("status")["state"])
        result = self.call(instance_id="card-b", device_index=SECOND)
        self.assertEqual("/t800/ext_mic/card_b/audio", result["topic_out"][0]["topic"])
        self.assertCountEqual(["card-a", "card-b"], result["active_instances"])
        self.plugin.stop()
        self.assertTrue(all(p.stdout.closed and p.writer.closed for p in self.processes))
        self.assertEqual(2, self.node.return_value.destroy_node.call_count)

    def test_unplug_even_if_server_keeps_audio_pipe_alive(self):
        self.assertEqual("running", self.call()["state"])
        events = self.processes[0].writer
        events.write(b"Event 'remove' on source #123\nEvent 'remove' on source #1")
        events.write(b"2\n")
        self.wait_for(lambda: self.call("status")["state"] == "error")
        self.assertIn("disconnected", self.call("status")["error"])
        self.assertTrue(all(p.stdout.closed for p in self.processes))
        self.run.return_value.stdout = TWO.replace(DJI, "alsa_input.usb-Other")
        self.assertEqual("error", self.call()["state"])

    def test_partial_frame_and_stop_during_start(self):
        self.first = FRAME[:71]
        result = {}
        starter = threading.Thread(target=lambda: result.update(self.call()))
        starter.start()
        self.assertTrue(self.audio_ready.wait(1))
        self.assertEqual("starting", self.call("status")["state"])
        self.assertEqual("idle", self.call("stop")["state"])
        starter.join(timeout=1)
        self.assertFalse(starter.is_alive())
        self.assertEqual("error", result["state"])
        self.assertEqual([], self.messages)
        self.assertTrue(all(p.stdout.closed for p in self.processes))

    def test_partial_reads_and_eof(self):
        self.first = FRAME[:71]
        result = {}
        starter = threading.Thread(target=lambda: result.update(self.call()))
        starter.start()
        self.assertTrue(self.audio_ready.wait(1))
        self.processes[1].writer.write(FRAME[71:])
        starter.join(timeout=1)
        self.assertEqual("running", result["state"])
        self.assertEqual(FRAME, bytes(self.messages[0].data))
        self.processes[1].writer.close()
        self.wait_for(lambda: self.call("status")["state"] == "error")
        self.assertIn("parec", self.call("status")["error"])

    def test_timeout_is_not_a_successful_start(self):
        self.first = b""
        with patch.object(ext_mic, "_FIRST_FRAME_SEC", 0.05):
            self.assertEqual("error", self.call()["state"])
        self.assertEqual([], self.messages)
        self.assertTrue(all(p.stdout.closed for p in self.processes))

    def test_node_creation_failure_releases_capture(self):
        self.node.return_value.create_publisher.side_effect = RuntimeError("ROS unavailable")
        self.assertIn("ROS unavailable", self.call()["error"])
        self.node.return_value.destroy_node.assert_called_once()
        self.assertTrue(all(p.stdout.closed for p in self.processes))


if __name__ == "__main__":
    unittest.main()
