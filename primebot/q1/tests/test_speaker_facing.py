"""Hardware-free audio/video decisions, card lifecycle and DDS motion gates."""
import importlib.util
import json
import os
import struct
import sys
import threading
import time
import unittest
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch

Q1 = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(Q1))
sys.path.insert(0, str(Q1.parents[1]))

from common.vendor_runtime import DriverBundle
from speaker_facing import SpeakerFacingCard
from speaker_fusion import Face, SpeakerFusion
from speaker_sensors import AudioWindow, classify, read_exact


def face(x, i=0):
    return Face(x, .35, .1, .03 + .08 * (i % 2))


class FusionTest(unittest.TestCase):
    def setUp(self):
        self.f = SpeakerFusion()

    def feed(self, n, people, audio="speech"):
        start = (self.f.last or 0) + .07
        return [self.f.update(start + i * .07, people(i), audio) for i in range(n)]

    def test_voice_or_mouth_alone_never_moves(self):
        for sound in ("quiet", "playback", "audio_stale", "unpaired"):
            self.assertFalse(any(d["yaw"] for d in self.feed(12, lambda i: [face(.2, i)], sound)))
        for people in (lambda i: [], lambda i: [face(.25, 1)], lambda i: [face(.25 + i * .01)]):
            self.assertFalse(any(d["yaw"] for d in self.feed(12, people)))

    def test_speaker_beats_center_and_does_not_depend_on_detection_order(self):
        frames = self.feed(12, lambda i: [face(.9, i), face(.5)][::(-1) ** i])
        self.assertTrue(all(not d["yaw"] for d in frames[:5]))
        self.assertEqual(frames[-1]["yaw"], -.32)
        self.assertEqual(frames[-1]["target"], 1)
        self.assertEqual(self.feed(1, lambda i: [face(.5)])[0]["yaw"], 0)

    def test_turn_taking_reconfirms_then_reverses(self):
        a = self.feed(12, lambda i: [face(.15, i), face(.8)])[-1]
        self.assertGreater(a["yaw"], 0)
        self.assertEqual(self.feed(1, lambda i: [], "quiet")[0]["yaw"], 0)
        b = self.feed(12, lambda i: [face(.15), face(.8, i)])
        self.assertTrue(all(d["yaw"] == 0 for d in b[:5]))
        self.assertLess(b[-1]["yaw"], 0)
        self.assertNotEqual(a["target"], b[-1]["target"])

    def test_simultaneous_speakers_and_crossing(self):
        frames = self.feed(13, lambda i: [face(.24, i), face(.71, i)])
        self.assertTrue(all(d["yaw"] == 0 for d in frames))
        self.assertEqual(frames[-1]["reason"], "multiple_speakers")
        self.assertEqual(self.feed(1, lambda i: [face(.4), face(.47)])[0]["reason"],
                         "ambiguous_tracks")

    def test_stale_frame_and_silence_brake(self):
        for reason in ("quiet", "playback", "audio_stale", "unpaired"):
            self.assertGreater(self.feed(11, lambda i: [face(.2, i)])[-1]["yaw"], 0)
            self.assertEqual(self.feed(1, lambda i: [face(.2, i)], reason)[0]["yaw"], 0)
        self.assertEqual(self.f.update(self.f.last, [face(.2)], "speech")["reason"], "old_frame")

    def test_hysteresis(self):
        d = self.feed(12, lambda i: [face(.48, i)])[-1]
        self.assertEqual(d["reason"], "centered")
        for i, x in enumerate((.43, .38, .43, .46, .41)):
            d = self.f.update(self.f.last + .07, [face(x, i)], "speech")
            self.assertEqual(d["yaw"] > 0, i in (1, 2))

    def test_voice_window_rejects_stale_unpaired_and_loopback(self):
        w = AudioWindow()
        for i in range(10):
            w.append(i * .02, True, False)
        self.assertEqual(w.at(.16, .18), "speech")
        self.assertEqual(w.at(-1, .18), "unpaired")
        self.assertEqual(w.at(.16, .45), "audio_stale")
        w.append(.20, True, True)
        self.assertEqual(w.at(.18, .20), "playback")

    @unittest.skipUnless(importlib.util.find_spec("numpy"), "sensor runtime only")
    def test_array_channel_mapping(self):
        vad = Mock()
        vad.is_speech.return_value = True
        raw = struct.pack("<8h", 1000, 10, 0, 0, 100, 200, 0, 0) * 320
        self.assertEqual(classify(raw, vad), (True, True))
        vad.is_speech.assert_called_once_with(struct.pack("<h", 1500) * 320, 16000)
        self.assertEqual(classify(bytes(5120), vad), (False, False))

    def test_reversing_reports_reversing_and_ignores_invalid_faces(self):
        # 步幅仍在 near 阈值内，从左侧移入中心死区应报告 centered。
        self.assertGreater(self.feed(12, lambda i: [face(.38, i)])[-1]["yaw"], 0)
        mid = self.f.update(self.f.last + .07, [face(.44, 0)], "speech")
        self.assertGreater(mid["yaw"], 0)
        cross = self.f.update(self.f.last + .07, [face(.52, 1)], "speech")
        self.assertEqual(cross["yaw"], 0.)
        self.assertEqual(cross["reason"], "centered")

        # 说话人快速跨过中心且超出 0.055 死区，应先过零并报告 reversing 而非 centered。
        self.f = SpeakerFusion()
        big = lambda x, i: Face(x, .35, .25, .03 + .08 * (i % 2))
        self.assertGreater(self.feed(12, lambda i: [big(.38, i)])[-1]["yaw"], 0)
        mid = self.f.update(self.f.last + .07, [big(.44, 0)], "speech")
        self.assertGreater(mid["yaw"], 0)
        rev = self.f.update(self.f.last + .07, [big(.57, 1)], "speech")
        self.assertEqual(rev["yaw"], 0.)
        self.assertEqual(rev["reason"], "reversing")

        # 零尺寸或 NaN 人脸不得导致除零或崩溃。
        bad = self.f.update(self.f.last + .07, [Face(.5, .5, 0., .1), Face(float("nan"), .5, .1, .1)], "speech")
        self.assertEqual(bad["reason"], "no_face")
        self.assertEqual(bad["yaw"], 0.)

    def test_read_exact_handles_short_reads_and_eof(self):
        chunks = iter([b"ab", b"cde", b"f"])
        stream = Mock()
        stream.read.side_effect = lambda n: next(chunks, b"")
        self.assertEqual(read_exact(stream, 6), b"abcdef")
        self.assertIsNone(read_exact(stream, 4))
        partial = Mock()
        partial.read.side_effect = [b"12", b""]
        self.assertIsNone(read_exact(partial, 4))


class CardTest(unittest.TestCase):
    def setUp(self):
        camera = Mock()
        self.link = Mock()
        self.link.request.return_value = {"accepted": True}
        camera.snapshot.side_effect = lambda: (time.monotonic(), str(time.monotonic_ns()).encode())
        self.card = SpeakerFacingCard(camera, self.link, "test", "source")
        self.card.enabled = False
        self.bundle = DriverBundle([self.card])
        self.addCleanup(self.bundle.stop_all)

    def test_registration_does_not_arm_and_requires_dual_confirmation(self):
        self.bundle.start_all()
        self.assertEqual(self.bundle.get_all_tools()[0]["type"], "actuator")
        self.assertEqual(self.bundle.dispatch("speaker_facing", {"action": "start"})["state"], "ready")
        for kwargs in ({"dry_run": False, "confirm_hardware": True}, {"dry_run": "false"},
                       {"seconds": True}, {"seconds": 61}):
            self.assertIn("error", self.card.dispatch("follow", kwargs))
        self.card.enabled = True
        self.assertIn("error", self.card.dispatch("follow", {"dry_run": False}))
        self.assertIn("error", self.card.dispatch("follow", {"dry_run": False, "confirm_hardware": 1}))
        self.link.request.assert_not_called()

    def simulate(self, dry):
        worker = Mock()
        self.link.request.side_effect = [{"accepted": True}, {"accepted": True},
                                         {"state": "stopping"}, {"state": "stopped"}]
        decisions = iter([b"ready\n", json.dumps({"audio": "speech", "yaw": .2,
                                                  "reason": "turn", "target": 1}).encode(),
                          json.dumps({"audio": "quiet", "yaw": 0.}).encode()])
        def read():
            result = next(decisions, None)
            if result is None:
                self.card.cancel.set()
                return b"{}"
            return result
        worker.stdout.readline.side_effect = read
        self.card.enabled = True
        with patch.object(self.card, "_open", return_value=worker):
            self.card.dispatch("follow", {} if dry else {"dry_run": False, "confirm_hardware": True})
            self.card.thread.join(2)
        self.assertEqual(self.card.dispatch("info", {})["state"], "idle")

    def test_default_dry_run_no_motion(self):
        self.simulate(True)
        self.link.request.assert_not_called()

    def test_stop_interrupts_blocked_model_start(self):
        worker = Mock()
        blocked, killed = threading.Event(), threading.Event()

        def wait_ready():
            blocked.set()
            killed.wait(2)
            return b""

        worker.stdout.readline.side_effect = wait_ready
        worker.kill.side_effect = killed.set
        with patch.object(self.card, "_open", return_value=worker):
            self.card.dispatch("follow", {})
            self.assertTrue(blocked.wait(1))
            self.assertIn("error", self.card.dispatch("follow", {}))
            self.assertEqual(self.card.dispatch("stop", {})["state"], "idle")
        self.assertTrue(killed.is_set())
        self.link.request.assert_not_called()

    def test_stale_video_or_unconfigured_audio_rejects_start(self):
        self.card.camera.snapshot.return_value = (time.monotonic() - 1, b"old")
        self.card.camera.snapshot.side_effect = None
        self.assertIn("error", self.card.dispatch("follow", {}))
        self.card.server = ""
        self.assertIn("Q1_MIC_PULSE_SERVER", self.card.dispatch("follow", {})["error"])
        self.link.request.assert_not_called()

    def test_frozen_input_cannot_renew_motion(self):
        worker = Mock()
        worker.stdout.readline.side_effect = [
            b"ready\n", b'{"audio":"speech","reason":"turn","target":1,"yaw":0.25}']
        self.card.camera.snapshot.side_effect = lambda: (time.monotonic(), b"identical")
        self.link.request.side_effect = [{"accepted": True}, {"state": "stopping"}, {"state": "stopped"}]
        self.card.enabled = True
        with patch.object(self.card, "_open", return_value=worker):
            self.card.dispatch("follow", {"dry_run": False, "confirm_hardware": True})
            self.card.thread.join(2)
        self.assertIn("画面未更新", self.card.dispatch("info", {})["error"])
        self.assertEqual([call.args[1][0] for call in self.link.request.call_args_list],
                         ["speaker_begin", "speaker_end", "speaker_end"])

    def test_live_session_emits_zero_and_releases(self):
        self.simulate(False)
        requests = [c.args[1] for c in self.link.request.call_args_list]
        self.assertEqual([a for a, _ in requests], ["speaker_begin", "speaker_update", "speaker_end", "speaker_end"])
        self.assertEqual(requests[1][1]["yaw"], 0)
        self.assertEqual(len({v["session"] for _, v in requests}), 1)

    def test_validation_source_none_stamp_and_stop_clears_error(self):
        tool_def = self.card.get_tool()
        self.assertFalse(tool_def["inputSchema"]["additionalProperties"])
        self.assertIn("error", self.card.dispatch("follow", {"extra": 1}))
        self.assertIn("error", self.card.dispatch("follow", {"confirm_hardware": "yes"}))
        self.card.source = ""
        self.assertIn("Q1_MIC_SOURCE", self.card.dispatch("follow", {})["error"])
        self.card.source = None
        self.assertIn("Q1_MIC_SOURCE", self.card.dispatch("follow", {})["error"])
        self.card.source = "source"
        self.card.camera.snapshot.side_effect = None
        self.card.camera.snapshot.return_value = (None, b"jpeg")
        self.assertIn("error", self.card.dispatch("follow", {}))

        self.card.status = {"state": "error", "error": "old"}
        self.assertEqual(self.card.dispatch("stop", {}), {"state": "idle"})
        self.assertEqual(self.card.dispatch("info", {})["state"], "idle")

    def test_rejected_begin_skips_end_and_invalid_yaw_is_blocked(self):
        worker = Mock()
        worker.stdout.readline.side_effect = [
            b"ready\n", b'{"audio":"speech","reason":"turn","target":1,"yaw":0.25}']
        self.link.request.return_value = {"error": "跟随仅允许在已站稳的行走模式下启动"}
        self.card.enabled = True
        with patch.object(self.card, "_open", return_value=worker):
            self.card.dispatch("follow", {"dry_run": False, "confirm_hardware": True})
            self.card.thread.join(2)
        self.assertEqual([c.args[1][0] for c in self.link.request.call_args_list], ["speaker_begin"])
        self.assertIn("行走模式", self.card.dispatch("info", {})["error"])

        # bool / None yaw 不得绕过校验。
        self.link.request.reset_mock()
        for bad_line in (b'{"audio":"quiet","yaw":false}\n', b'{"audio":"quiet","yaw":null}\n'):
            worker = Mock()
            worker.stdout.readline.side_effect = [b"ready\n", bad_line]
            with patch.object(self.card, "_open", return_value=worker):
                self.card.dispatch("follow", {})
                self.card.thread.join(2)
            self.assertEqual(self.card.dispatch("info", {})["state"], "error")
            self.assertIn("视听决策无效", self.card.dispatch("info", {})["error"])

    def test_already_stopped_end_reply_and_graceful_terminate(self):
        worker = Mock()
        blocked = threading.Event()
        terminated = threading.Event()
        seq = iter([b"ready\n", b'{"audio":"speech","reason":"turn","target":1,"yaw":0.25}'])

        def read():
            val = next(seq, None)
            if val is not None:
                return val
            blocked.set()
            terminated.wait(2)
            return b""

        worker.stdout.readline.side_effect = read
        worker.terminate.side_effect = terminated.set
        self.link.request.side_effect = [{"accepted": True}, {"state": "stopped"}]
        self.card.enabled = True
        with patch.object(self.card, "_open", return_value=worker):
            self.card.dispatch("follow", {"dry_run": False, "confirm_hardware": True})
            deadline = time.monotonic() + 2
            while self.link.request.call_count < 1:
                self.assertLess(time.monotonic(), deadline)
                time.sleep(.01)
            # Stop during the next read, not between frames when a clean exit
            # needs no terminate signal.
            self.assertTrue(blocked.wait(1))
            self.assertEqual(self.card.dispatch("stop", {})["state"], "idle")
        worker.terminate.assert_called()
        worker.kill.assert_not_called()
        self.assertEqual(self.link.request.call_args_list[-1].args[2], 1.0)

    def test_stop_surfaces_release_failure_and_timeout(self):
        # 底层在 stopping 后释放控制权失败返回 failed，上层必须报错而非返回 idle。
        worker = Mock()
        blocked, terminated = threading.Event(), threading.Event()
        seq = iter([b"ready\n", b'{"audio":"speech","reason":"turn","target":1,"yaw":0.25}'])

        def read():
            val = next(seq, None)
            if val is not None:
                return val
            blocked.set()
            terminated.wait(2)
            return b""

        worker.stdout.readline.side_effect = read
        worker.terminate.side_effect = terminated.set
        self.link.request.side_effect = [
            {"accepted": True},
            {"state": "stopping"},
            {"state": "failed", "error": "释放控制权失败", "message": "释放控制权失败"},
        ]
        self.card.enabled = True
        with patch.object(self.card, "_open", return_value=worker):
            self.card.dispatch("follow", {"dry_run": False, "confirm_hardware": True})
            self.assertTrue(blocked.wait(1))
            stopped = self.card.dispatch("stop", {})
        self.assertEqual(stopped["state"], "error")
        self.assertIn("释放控制权失败", stopped["error"])
        self.assertEqual(self.card.dispatch("info", {})["state"], "error")

        # 若一直停留在 stopping 超时未确认释放，也必须报错而非返回 idle。
        self.link.request.reset_mock()
        self.link.request.side_effect = None
        self.link.request.return_value = {"state": "stopping"}
        err = self.card._release_motion("S1", timeout=.08)
        self.assertIn("停止请求未确认", err)


class MotionTest(unittest.TestCase):
    def setUp(self):
        deps = {k: Mock() for k in ("rclpy", "rclpy.executors", "aimdk_msgs.msg", "aimdk_msgs.srv")}
        with patch.dict(sys.modules, deps):
            spec = importlib.util.spec_from_file_location("motion_test", Q1 / "motion.py")
            self.m = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(self.m)
        self.c = self.m.MotionController()
        self.c.publish = Mock()
        self.c.input_source = Mock()
        self.c.publisher.get_subscription_count.return_value = 1
        self.state = NS(action_info=NS(action_desc=self.m.WALK,
                                       status=NS(value=self.m.McActionStatus.RUNNING)),
                        form_state=NS(current_form=self.m.McFormState.BIPEDAL),
                        is_moving=False, lift_state=NS(is_lifted=False), is_fallen=False,
                        posture=NS(pitch=0., roll=0.), motion_status=NS(player_state=NS(value=0)),
                        input_source=NS(name=self.m.SOURCE))
        self.c.observe(self.state)
        self.addCleanup(self.c.close)

    def request(self, action, session="A"):
        return self.c.handle(action, {"_tool_name": "speaker_facing", "session": session,
                                     "stamp": time.monotonic(), "yaw": .25})

    def test_no_auto_mode_transition_or_base_preemption(self):
        self.state.action_info.action_desc = "BIPED_STAND_DEFAULT"
        self.state.action_info.switch_ready = True
        self.assertIn("error", self.request("speaker_begin"))
        self.c.state["busy"] = True
        self.assertIn("error", self.request("speaker_begin"))
        self.c.publish.assert_not_called()

    def test_stale_or_out_of_bounds_command_cannot_acquire_base(self):
        for age, yaw in ((1, .2), (-2, .2), (0, 1.), (0, float("nan")), (0, .1)):
            args = {"_tool_name": "speaker_facing", "session": "A",
                    "stamp": time.monotonic() - age, "yaw": yaw}
            self.assertIn("error", self.c.handle("speaker_begin", args))
        self.c.publish.assert_not_called()

    def test_only_yaw_watchdog_brakes(self):
        self.assertTrue(self.request("speaker_begin")["accepted"])
        self.assertIn("error", self.request("speaker_end", "other"))
        self.assertFalse(self.c.cancel.is_set())
        end = time.monotonic() + .15
        while time.monotonic() < end:
            self.c.observe(self.state)
            time.sleep(.01)
        self.c.worker.join(1)
        self.assertFalse(self.c.worker.is_alive())
        self.assertEqual(self.c.state["state"], "failed")
        self.assertIn("超时", self.c.state["message"])
        frames = [c.args[0] for c in self.c.publish.call_args_list]
        self.assertIn((0., 0., .25), frames)
        self.assertTrue(all(f[:2] == (0., 0.) for f in frames))
        self.assertEqual(frames[-1], self.m.ZERO)
        self.assertIn("error", self.request("speaker_update"))

    def test_fall_and_takeover_stop(self):
        for reason in ("fall", "takeover"):
            self.state.is_fallen = False
            self.state.input_source.name = self.m.SOURCE
            self.c.observe(self.state)
            self.assertTrue(self.request("speaker_begin")["accepted"])
            deadline = time.monotonic() + .2
            while self.c.state["state"] != "publishing":
                self.assertLess(time.monotonic(), deadline)
                self.c.observe(self.state)
                time.sleep(.01)
            if reason == "fall":
                self.state.is_fallen = True
            else:
                self.state.input_source.name = "manual"
            self.c.observe(self.state)
            self.c.worker.join(.5)
            self.assertFalse(self.c.worker.is_alive())
            self.assertEqual(self.c.publish.call_args.args[0], self.m.ZERO)
            self.assertEqual(self.c.state["state"], "failed")

    def test_malformed_speaker_args_and_idempotent_end(self):
        for bad in (
            {"_tool_name": "speaker_facing"},
            {"_tool_name": "speaker_facing", "session": "", "stamp": time.monotonic(), "yaw": .2},
            {"_tool_name": "speaker_facing", "session": "A", "stamp": True, "yaw": .2},
            {"_tool_name": "speaker_facing", "session": "A", "stamp": time.monotonic(), "yaw": False},
            {"_tool_name": "speaker_facing", "session": "A", "stamp": None, "yaw": 0.},
        ):
            self.assertIn("error", self.c.handle("speaker_begin", bad))
        self.assertTrue(self.request("speaker_begin", "S1")["accepted"])
        self.assertEqual(self.request("speaker_end", "S1"), {"state": "stopping"})
        self.c.worker.join(1)
        self.assertEqual(self.request("speaker_end", "S1"), {"state": "stopped"})
        self.assertIn("error", self.request("speaker_end", "other"))

    def test_release_failure_preserves_failed_state_on_speaker_end(self):
        delete_action = self.m.McInputAction.INPUTACTION_DELETE
        calls = []

        def fake_input_source(action, missing_ok=False):
            calls.append((action, missing_ok))
            if action == delete_action and not missing_ok:
                raise RuntimeError("SetMcInputSource(DELETE) 释放失败")

        self.c.input_source = Mock(side_effect=fake_input_source)
        self.assertTrue(self.request("speaker_begin", "S2")["accepted"])
        deadline = time.monotonic() + .5
        while self.c.state["state"] != "publishing":
            self.assertLess(time.monotonic(), deadline)
            self.c.observe(self.state)
            time.sleep(.01)
        self.assertEqual(self.request("speaker_end", "S2"), {"state": "stopping"})
        self.c.worker.join(1)
        self.assertFalse(self.c.worker.is_alive())
        self.assertEqual(self.c.publish.call_args.args[0], self.m.ZERO)
        self.assertEqual(self.c.state["state"], "failed")
        # 释放控制权失败后再次查询停止结果，必须保留 failed 与错误信息，绝不可返回 stopped。
        reply = self.request("speaker_end", "S2")
        self.assertEqual(reply["state"], "failed")
        self.assertIn("释放失败", reply["error"])
        self.assertIn("释放失败", reply["message"])

    def test_card_stop_waits_for_motion_release_and_reports_failure(self):
        delete_action = self.m.McInputAction.INPUTACTION_DELETE
        camera = Mock()
        camera.snapshot.side_effect = lambda: (time.monotonic(), str(time.monotonic_ns()).encode())
        link = Mock()
        link.request.side_effect = lambda _kind, payload, _timeout, cancelled=None: self.c.handle(
            payload[0], dict(payload[1]))

        def run_with_release(release_fn):
            self.c.input_source = Mock(side_effect=release_fn)
            self.c.publish.reset_mock()
            card = SpeakerFacingCard(camera, link, "test", "source")
            card.enabled = True
            worker = Mock()
            blocked, terminated = threading.Event(), threading.Event()
            seq = iter([b"ready\n", b'{"audio":"speech","reason":"turn","target":1,"yaw":0.25}'])

            def read():
                val = next(seq, None)
                if val is not None:
                    return val
                blocked.set()
                terminated.wait(2)
                return b""

            worker.stdout.readline.side_effect = read
            worker.terminate.side_effect = terminated.set
            obs_stop = threading.Event()

            def keep_fresh():
                while not obs_stop.is_set():
                    self.c.observe(self.state)
                    time.sleep(.01)

            obs = threading.Thread(target=keep_fresh, daemon=True)
            obs.start()
            try:
                with patch.object(card, "_open", return_value=worker):
                    card.dispatch("follow", {"dry_run": False, "confirm_hardware": True})
                    self.assertTrue(blocked.wait(1))
                    deadline = time.monotonic() + .5
                    while self.c.state["state"] != "publishing":
                        self.assertLess(time.monotonic(), deadline)
                        time.sleep(.01)
                    return card, card.dispatch("stop", {})
            finally:
                obs_stop.set()
                obs.join(1)

        # 场景 1：释放延迟后成功，stop 等待确认后才返回 idle。
        released = threading.Event()

        def delayed_ok(action, missing_ok=False):
            if action == delete_action and not missing_ok:
                time.sleep(.08)
                released.set()

        card_ok, res_ok = run_with_release(delayed_ok)
        self.assertTrue(released.is_set())
        self.assertEqual(res_ok["state"], "idle")
        self.assertEqual(card_ok.dispatch("info", {})["state"], "idle")

        # 场景 2：底层发零速但释放控制权失败，stop 必须报告 error 而非 idle。
        def fail_delete(action, missing_ok=False):
            if action == delete_action and not missing_ok:
                raise RuntimeError("SetMcInputSource(DELETE) 释放控制权失败")

        card_err, res_err = run_with_release(fail_delete)
        self.assertEqual(self.c.publish.call_args.args[0], self.m.ZERO)
        self.assertEqual(res_err["state"], "error")
        self.assertIn("释放控制权失败", res_err["error"])
        self.assertEqual(card_err.dispatch("info", {})["state"], "error")

    def test_pypi_mirror_only_affects_python_package_layer(self):
        dockerfile = (Q1 / "Dockerfile").read_text(encoding="utf-8")
        mirror = dockerfile.index("ARG PYPI_MIRROR=")
        self.assertGreater(mirror, dockerfile.rindex("apt-get install"))
        self.assertGreater(mirror, dockerfile.index("python3 -m venv /opt/q1-av"))
        self.assertLess(mirror, dockerfile.index("pip_install()"))

    def test_deploy_defaults_disable_live_and_clean_apt(self):
        dockerfile = (Q1 / "Dockerfile").read_text(encoding="utf-8")
        self.assertIn("ARG PYPI_MIRROR=https://pypi.org/simple/", dockerfile)
        self.assertLess(dockerfile.index("FROM ${ROS_BASE_IMAGE}"),
                        dockerfile.index("ARG PYPI_MIRROR=https://pypi.org/simple/"))
        self.assertIn("python3-venv libportaudio2 && \\\n    rm -rf /var/lib/apt/lists/*", dockerfile)
        self.assertIn('--index-url "${PYPI_MIRROR:-https://pypi.org/simple/}"', dockerfile)
        self.assertIn("--timeout 60 --retries 5", dockerfile)
        self.assertIn("--disable-pip-version-check", dockerfile)
        service = (Q1 / "deploy/service.yml").read_text(encoding="utf-8")
        self.assertIn('Q1_SPEAKER_FACING_LIVE: "${Q1_SPEAKER_FACING_LIVE:-0}"', service)
