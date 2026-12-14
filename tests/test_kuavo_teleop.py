"""Real Kuavo model and session tests, runnable without ROS, pytest or a PICO.

python3 -m unittest discover -s tests -p test_kuavo_teleop.py -v
Transport doubles verify ownership/lifecycle only, not actual DDS communication.
"""
from __future__ import annotations

import ast
import copy
import importlib.util
import json
import math
import pathlib
from pathlib import Path
import random
import subprocess
import sys
import threading
import time
import types
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
DRIVER = ROOT / "lejurobot/kuavo5-w"
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(DRIVER))

from common.teleop_contract import validate_feedback
from kuavo_teleop import KuavoTeleopPlugin
from kuavo_teleop.model import (
    PreviewModel, SIDES, axis_rotation, identity, matrix_quaternion, multiply,
    quaternion_matrix, rotation_error, norm, rpy_matrix,
)
from kuavo_teleop.offline import VirtualClock, demo, sample
from kuavo_teleop.session import PreviewSession
from kuavo_teleop.transport import PreviewBus, decode_input


class SessionTest(unittest.TestCase):
    def setUp(self):
        self.clock = VirtualClock()
        self.session = PreviewSession(clock=self.clock, clock_id="offline-demo")
        self.session.start("/teleop/command")
        self.sequence = 0

    def send(self, *, delta=50_000_000, step=True, mutate=None, **options):
        self.clock.now += delta
        self.sequence += 1
        frame = sample(self.sequence, self.clock.now, **options)
        if mutate:
            mutate(frame)
        result = self.session.receive(frame)
        if step:
            self.session.step()
        return result

    def calibrate(self):
        for _ in range(22):
            self.assertTrue(self.send(confirm=True))
        self.assertTrue(self.session.info()["mapped"])
        self.send()

    def engage(self):
        self.calibrate()
        self.send(grip=1.)
        self.assertTrue(self.session.info()["preview_engaged"])

    def test_first_frame_and_grips_do_not_implicitly_calibrate(self):
        self.send(grip=1.)
        self.assertFalse(self.session.info()["mapped"])
        self.assertIsNone(self.session.info()["preview"])

    def test_one_second_confirmation_requires_continuous_fresh_samples(self):
        self.send(confirm=True)
        self.send(delta=1_100_000_000, confirm=True)
        self.assertFalse(self.session.info()["mapped"])

    def test_confirmation_is_cancelled_by_button_release(self):
        for _ in range(12):
            self.send(confirm=True)
        self.send()
        for _ in range(12):
            self.send(confirm=True)
        self.assertFalse(self.session.info()["mapped"])

    def test_confirmation_fires_once_until_buttons_are_released(self):
        for _ in range(50):
            self.send(confirm=True)
        self.assertEqual(self.session.mapping_epoch, 1)
        self.assertFalse(self.session.engaged)

    def test_calibration_requires_a_subsequent_release_and_grip(self):
        for _ in range(22):
            self.send(confirm=True)
        self.assertEqual(self.session.info()["reason"], "release_buttons_then_regrip")
        self.send(grip=1., confirm=True)
        self.assertFalse(self.session.engaged)
        self.send()
        self.send(grip=1.)
        self.assertTrue(self.session.engaged)

    def test_preview_uses_both_arms_and_head_without_claiming_actuation(self):
        self.engage()
        def movement(frame):
            frame["left"]["position"][0] += .02
            frame["right"]["position"][0] += .01
            frame["head_reference"]["orientation_xyzw"] = matrix_quaternion(rpy_matrix(.1, -.1, .2))
        self.send(grip=1., mutate=movement)
        info = self.session.info()
        self.assertFalse(info["actuation_enabled"])
        self.assertEqual(info["reason"], "preview_only_no_motion")
        self.assertEqual(len(info["preview"]["arms"]["left"]["joints"]), 7)
        self.assertEqual(len(info["preview"]["head"]["radians"]), 2)
        for actual, expected in zip(info["preview"]["head"]["radians"], [.2, -.1]):
            self.assertAlmostEqual(actual, expected)

    def test_release_edge_survives_a_burst_before_step(self):
        self.engage()
        self.send(step=False, mutate=lambda f: f["left"].update(grip=0.), grip=1.)
        self.send(grip=1., step=False)
        self.session.step()
        self.assertFalse(self.session.engaged)
        self.assertIsNone(self.session.preview)

    def test_regrip_preserves_the_original_mapping(self):
        self.engage()
        anchor = copy.deepcopy(self.session.anchor)
        self.send()
        self.send(grip=1.)
        self.assertEqual(self.session.anchor, anchor)
        self.assertTrue(self.session.engaged)

    def test_confirmation_clears_preview_before_the_long_press_completes(self):
        self.engage()
        self.assertIsNotNone(self.session.preview)
        self.send(confirm=True)
        self.assertIsNone(self.session.preview)
        self.assertFalse(self.session.engaged)
        self.assertFalse(self.session.feedback()["visualization"]["available"])

    def test_conflicting_or_gripped_chords_require_button_release_then_regrip(self):
        self.engage()
        epoch = self.session.mapping_epoch
        self.send(grip=1., confirm=True, reset=True)
        self.assertFalse(self.session.engaged)
        self.assertIsNone(self.session.preview)
        self.send(grip=1., confirm=True)
        self.assertFalse(self.session.engaged)
        self.send(grip=1.)
        self.assertFalse(self.session.engaged)
        self.send()
        self.send(grip=1.)
        self.assertTrue(self.session.engaged)
        self.assertEqual(self.session.mapping_epoch, epoch)

    def test_mapping_rotates_displacement_out_of_initial_head_yaw(self):
        def initial_heading(frame):
            frame["head_reference"]["orientation_xyzw"] = matrix_quaternion(axis_rotation([0, 0, 1], math.pi/2))
        for _ in range(22):
            self.send(confirm=True, mutate=initial_heading)
        self.send(mutate=initial_heading)
        def movement(frame):
            initial_heading(frame)
            for side in SIDES:
                frame[side]["position"][1] += .02
        self.send(grip=1., mutate=movement)
        self.assertIsNotNone(self.session.preview)
        for side in SIDES:
            origin = self.session.anchor["poses"][side]
            target = self.session.preview["targets"][side]
            self.assertAlmostEqual(target[0]-origin[0], .01)
            self.assertAlmostEqual(target[1]-origin[1], 0.)
        self.assertAlmostEqual(self.session.preview["head"]["radians"][0], 0.)

    def test_reset_clears_the_baseline_without_stopping_the_device_binding(self):
        self.engage()
        for _ in range(22):
            self.send(reset=True)
        self.assertIsNone(self.session.anchor)
        self.assertTrue(self.session.running)
        self.assertEqual(self.session.input_topic, "/teleop/command")

    def test_old_quaternion_or_clock_cannot_feed_the_session(self):
        self.engage()
        for mutate in [lambda f: f.update(clock_id="other-boot"),
                       lambda f: f["left"].update(orientation_xyzw=[0, 0, 0, 0]),
                       lambda f: f.update(received_monotonic_ns=self.clock.now-400_000_000),
                       lambda f: f.update(received_monotonic_ns=self.clock.now+1_000_000)]:
            with self.subTest(mutate=mutate):
                self.assertFalse(self.send(grip=1., mutate=mutate))
                # A bad frame is dropped; it never ends the operator session.
                self.assertTrue(self.session.engaged)

    def test_sequence_and_receive_time_regression_are_rejected(self):
        self.send()
        self.assertFalse(self.send(mutate=lambda f: f.update(sequence=1)))
        self.assertFalse(self.send(mutate=lambda f: f.update(received_monotonic_ns=self.clock.now-150_000_000)))

    def test_source_conflict_is_latched_until_stop_and_start(self):
        self.send()
        self.assertFalse(self.send(mutate=lambda f: f.update(device_id="different-headset")))
        self.assertFalse(self.send())
        self.session.stop()
        self.session.start("/teleop/command")
        self.assertTrue(self.send(mutate=lambda f: f.update(device_id="different-headset")))

    def test_a_new_connection_epoch_reanchors_without_stopping(self):
        self.engage()
        self.assertTrue(self.send(grip=1., mutate=lambda f: f.update(connection_epoch=2, space_epoch=0, sequence=0)))
        self.assertTrue(self.session.engaged, "the session survives a reconnect")
        self.assertFalse(self.send(mutate=lambda f: f.update(connection_epoch=1)))

    def test_new_tracking_space_invalidates_the_baseline(self):
        self.engage()
        self.send(grip=1., mutate=lambda f: f.update(space_epoch=2))
        self.assertIsNone(self.session.anchor)
        self.assertIsNone(self.session.preview)

    def test_prepare_clears_the_mapping_so_the_next_grip_reanchors(self):
        plugin = KuavoTeleopPlugin({}, "test", None, bus_factory=lambda *a: None)
        plugin.session.start("/teleop/command")
        plugin.session.anchor = {"frame": {}, "alignment": [[1.] * 3] * 3, "poses": {}}
        plugin.session.reset_mapping()
        self.assertIsNone(plugin.session.anchor)
        self.assertFalse(plugin.session.engaged)
        self.assertFalse(plugin.session.must_release_buttons if hasattr(plugin.session, 'must_release_buttons') else plugin.session._must_release_buttons)

    def test_chord_can_be_disabled_for_a_plain_double_grip(self):
        from kuavo_teleop.offline import sample, VirtualClock
        clock = VirtualClock()
        session = PreviewSession(clock=clock, clock_id="offline-demo", require_chord=False)
        session.start("/teleop/command")
        seq = 0

        def send(grip=0.):
            nonlocal seq
            seq += 1
            clock.now += 33_000_000
            frame = sample(seq, clock.now, grip=grip)
            frame["received_monotonic_ns"] = clock.now
            return session.receive(frame)

        send()
        session.calibrate()
        send()
        send(grip=1.)
        session.step()
        self.assertTrue(session.engaged)

    def test_double_grip_captures_the_baseline_when_live_has_none(self):
        from kuavo_teleop.offline import sample, VirtualClock
        clock = VirtualClock()
        captures = {'n': 0}

        def provider():
            captures['n'] += 1
            return {'model': PreviewModel(), 'arms': {s: [0.] * 7 for s in SIDES},
                    'head': [0., 0.]}

        session = PreviewSession(clock=clock, clock_id="offline-demo", require_chord=False)
        session.baseline_provider = provider
        session.start("/teleop/command")
        seq = 0

        def send(grip=0.):
            nonlocal seq
            seq += 1
            clock.now += 33_000_000
            frame = sample(seq, clock.now, grip=grip)
            frame["received_monotonic_ns"] = clock.now
            return session.receive(frame)

        send()
        send(grip=1.)
        session.step()
        self.assertEqual(captures['n'], 1)
        self.assertTrue(session.engaged)
        self.assertIsNotNone(session.anchor)

    def test_slow_frames_do_not_clear_the_release_edge(self):
        self.engage()
        self.send(grip=0.)
        self.assertTrue(self.session.release_seen)
        self.clock.now += 400_000_000
        self.send(grip=0.)
        self.session.step()
        self.assertTrue(self.session.release_seen, "a slow frame is not a tracking loss")
        self.send(grip=1.)
        self.session.step()
        self.assertTrue(self.session.engaged)

    def test_tracking_loss_requires_regrip(self):
        self.engage()
        self.send(grip=1., mutate=lambda f: f["left"].update(tracked=False, position=None, orientation_xyzw=None))
        self.send(grip=1.)
        self.assertFalse(self.session.engaged)
        self.send()
        self.send(grip=1.)
        self.assertTrue(self.session.engaged)

    def test_a_paused_input_drops_the_target_but_keeps_the_session(self):
        self.engage()
        stamp = self.session.latest["received_monotonic_ns"]
        self.clock.now += 301_000_000
        self.session.step()
        info = self.session.info()
        self.assertIsNone(info["preview"])
        self.assertEqual(info["reason"], "preview_only_no_motion", "no error surfaces")
        self.assertTrue(self.session.engaged, "no regrip required")
        self.assertEqual(self.session.latest["received_monotonic_ns"], stamp)
        self.send(grip=1.)
        self.session.step()
        self.assertIsNotNone(self.session.preview, "resumes on the next frame")

    def test_unreachable_input_keeps_the_target_and_the_connection(self):
        self.engage()
        held = copy.deepcopy(self.session.preview)
        self.send(grip=1., mutate=lambda f: f["left"]["position"].__setitem__(0, 8.))
        self.session.step()
        info = self.session.info()
        self.assertEqual(info["reason"], "preview_only_no_motion", "no error surfaces")
        self.assertEqual(self.session.preview["arms"], held["arms"])
        self.assertIn("ik_unreachable", self.session.preview)
        self.assertTrue(self.session.engaged)

    def test_following_resumes_after_an_unreachable_frame(self):
        self.engage()
        self.send(grip=1., mutate=lambda f: f["left"]["position"].__setitem__(0, 8.))
        self.session.step()
        self.assertEqual(self.session.reason, "preview_only_no_motion")
        self.send(grip=1.)
        self.session.step()
        self.assertTrue(self.session.engaged)
        self.assertNotIn("ik_unreachable", self.session.preview)

    def test_an_unreachable_target_never_drops_the_session(self):
        self.engage()
        for _ in range(60):
            self.send(grip=1., mutate=lambda f: f["left"]["position"].__setitem__(0, 8.))
            self.session.step()
        self.assertIsNotNone(self.session.preview)
        self.assertTrue(self.session.engaged)

    def test_info_and_feedback_are_detached_and_pass_the_real_pico_validator(self):
        self.engage()
        feedback = self.session.feedback()
        validate_feedback(feedback, instance_id="offline_pico", clock_id="offline-demo", now_ns=self.clock())
        spec = importlib.util.spec_from_file_location("pico_display_validation", ROOT / "pico/4ultra/ext_vr/feedback.py")
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        module.validate_display(feedback)
        self.assertEqual(feedback["visualization"]["measured"], [])
        self.assertTrue(feedback["visualization"]["feedback_fresh"])
        self.assertFalse(feedback["visualization"]["stale"])
        self.assertNotIn("preview", feedback)
        self.assertFalse(feedback["execution"]["armed"])
        self.assertAlmostEqual(feedback["visualization"]["shoulder_height"], 1.19601)
        self.assertEqual(len(feedback["visualization"]["targets"]), 2)
        feedback["visualization"]["targets"][0][0] = 99.
        self.assertNotEqual(self.session.preview["targets"]["left"][0], 99.)

    def test_feedback_carries_the_measured_skeleton_when_execution_reports_it(self):
        self.engage()
        chain = [[0., 0., 1.], [0., .2, 1.], [0., .4, 1.]]
        self.session.set_execution({'measured': [chain, chain],
                                    'measured_monotonic_ns': self.clock(),
                                    'streaming': False, 'calibrated': True, 'faulted': False})
        feedback = self.session.feedback()
        self.assertEqual(feedback['visualization']['measured'], [chain, chain])
        self.assertTrue(feedback['visualization']['feedback_fresh'])

    def test_feedback_marks_itself_stale_once_the_input_ages_out(self):
        self.engage()
        self.clock.now += 301_000_000
        feedback = self.session.feedback()
        self.assertFalse(feedback["visualization"]["feedback_fresh"])
        self.assertTrue(feedback["visualization"]["stale"])
        self.assertFalse(feedback["visualization"]["available"])

    def test_info_alone_detects_expired_input(self):
        self.engage()
        self.clock.now += 301_000_000
        self.assertFalse(self.session.info()["input_fresh"])
        self.assertIsNone(self.session.info()["preview"])

    def test_idempotent_start_and_stopped_generation_fencing(self):
        self.engage()
        old = self.session.run_id
        self.assertEqual(self.session.start("/teleop/command"), old)
        self.assertTrue(self.session.engaged)
        self.session.stop()
        self.assertIsNone(self.session.feedback())
        self.session.start("/renamed/command")
        self.assertFalse(self.session.receive(sample(100, self.clock()), old))
        self.assertEqual(self.session.info()["reason"], "waiting_input")

    def test_missing_or_feedback_alias_topic_is_rejected(self):
        for topic in [None, "", "/teleop/state", "relative", "/bad-name", "/a//b"]:
            with self.subTest(topic=topic), self.assertRaises(ValueError):
                self.session.start(topic)

    def test_late_callbacks_cannot_reject_step_or_publish_for_a_new_run(self):
        self.engage()
        old = self.session.run_id
        self.session.stop()
        self.session.start("/teleop/command")
        self.engage()
        before = self.session.info()
        self.session.reject("late_failure", old)
        self.session.step(old)
        self.assertIsNone(self.session.feedback(old))
        self.assertEqual(self.session.info(), before)

    def test_optional_extensions_do_not_break_input(self):
        self.assertTrue(self.send(mutate=lambda f: f.update(extensions={"future": [1, 2]})))


class OrientationFallbackTest(unittest.TestCase):
    class Model:
        def neutral(self):
            return {s: [0.] * 7 for s in SIDES}

        def forward(self, side, q):
            return [0., 0., 1., 0., 0., 0., 1.], [[0., 0., 1.]] * 3

        def head(self, rotation, seed=None):
            return {"radians": [0., 0.]}

        def solve(self, side, target, seed):
            ok = list(target[3:]) == [0., 0., 0., 1.]
            return {"converged": ok, "joints": list(seed), "points": [[0., 0., 1.]] * 3,
                    "position_error_m": 0., "orientation_error_rad": 0. if ok else 1.}

        def description(self):
            return {}

    def test_unreachable_orientation_falls_back_to_position_only(self):
        from kuavo_teleop.offline import sample, VirtualClock
        from kuavo_teleop.session import PreviewSession
        clock = VirtualClock()
        session = PreviewSession(clock=clock, clock_id="offline-demo", model=self.Model())
        session.start("/teleop/command")
        seq = 0

        def send(grip=0., confirm=False, twist=False):
            nonlocal seq
            seq += 1
            clock.now += 33_000_000
            frame = sample(seq, clock.now, grip=grip, confirm=confirm)
            frame["received_monotonic_ns"] = clock.now
            frame["head_reference"]["orientation_xyzw"] = [0., 0., .3826834, .9238795]
            if twist:
                # 90 degrees about x: the wrist cannot reproduce it.
                for side in SIDES:
                    frame[side]["orientation_xyzw"] = [.7071068, 0., 0., .7071068]
            return session.receive(frame)

        send()
        session.calibrate()
        send(twist=True)
        send(twist=True)
        send(grip=1., twist=True)
        session.step()
        self.assertTrue(session.engaged)
        self.assertIsNotNone(session.preview)
        self.assertTrue(session.preview["orientation_fallback"])


class RecordingTest(unittest.TestCase):
    def test_roundtrip_writes_frames_and_completes_atomically(self):
        import tempfile
        from kuavo_teleop.teach import Recorder, list_recordings, read_recording
        with tempfile.TemporaryDirectory() as folder:
            rec = Recorder(folder)
            rec.start({"model_sha256": "abc"})
            for i in range(5):
                rec.append([0.01 * i] * 14, [0.0, 0.0])
            summary = rec.stop()
            self.assertFalse(summary["error"])
            self.assertEqual(summary["frames"], 5)
            items = list_recordings(folder)
            self.assertEqual(len(items), 1)
            self.assertTrue(items[0]["complete"])
            header, frames = read_recording(folder + "/" + summary["file"])
            self.assertEqual(header["model_sha256"], "abc")
            self.assertEqual(len(frames), 5)
            self.assertAlmostEqual(frames[2]["arms"][0], 0.02)

    def test_recorder_rejects_bad_frames_without_corrupting_the_file(self):
        import tempfile
        from kuavo_teleop.teach import Recorder
        with tempfile.TemporaryDirectory() as folder:
            rec = Recorder(folder)
            rec.start({})
            rec.append([0.0] * 13, [0.0, 0.0])
            self.assertIn("14", rec.status()["error"])
            summary = rec.stop()
            self.assertFalse(summary["file"])
            self.assertTrue(summary["error"])

    def test_playback_slews_a_recorded_step(self):
        import tempfile
        from kuavo_teleop.teach import Player, Recorder
        with tempfile.TemporaryDirectory() as folder:
            rec = Recorder(folder)
            rec.start({})
            rec.append([0.0] * 14, [0.0, 0.0])
            rec.append([0.9] * 14, [0.0, 0.0])
            name = rec.stop()["file"]
            bundle = FakeBundle([0.] * 20)
            player = Player(bundle, folder)
            player.play(name, speed=2.)
            player._thread.join(5)
            positions = [math.radians(e[2]["position"][0])
                         for e in bundle.ros1.published if e[0] == "/kuavo_arm_traj"]
            self.assertEqual(len(positions), 2)
            self.assertLessEqual(abs(positions[1] - positions[0]), 0.02)

    def test_playback_aborts_when_the_robot_does_not_follow(self):
        import json
        import tempfile
        from kuavo_teleop.teach import SCHEMA, Player
        with tempfile.TemporaryDirectory() as folder:
            path = pathlib.Path(folder) / "kuavo5w-manual.jsonl"
            head = {"type": "header", "schema": SCHEMA, "units": {"arms": "rad", "head": "rad"}}
            with path.open("w") as stream:
                stream.write(json.dumps(head) + "\n")
                stream.write(json.dumps({"type": "frame", "t_ns": 0,
                                         "arms": [0.0] * 14, "head": [0.0, 0.0]}) + "\n")
                # 5 s later a 1.4 rad step: the slew allows 1.5 rad, but the robot
                # never moved, so the tracking guard must abort.
                stream.write(json.dumps({"type": "frame", "t_ns": 5_000_000_000,
                                         "arms": [1.4] * 14, "head": [0.0, 0.0]}) + "\n")
                stream.write(json.dumps({"type": "complete", "frames": 2}) + "\n")
            bundle = FakeBundle([0.] * 20)
            player = Player(bundle, folder)
            player.play(path.name, speed=2.)
            player._thread.join(10)
            self.assertIn("playback_tracking_error", player.status()["error"] or "")
            self.assertFalse(bundle.tracker.active)

    def test_latest_recording_prefers_the_newest_complete_file(self):
        import tempfile
        from kuavo_teleop.teach import Recorder, latest_recording
        with tempfile.TemporaryDirectory() as folder:
            self.assertIsNone(latest_recording(folder))
            names = []
            for stamp in (100, 300, 200):
                rec = Recorder(folder)
                rec._clock_fixed = stamp
                rec.start({"created_unix": stamp})
                rec.append([0.0] * 14, [0.0, 0.0])
                rec.append([0.0] * 14, [0.0, 0.0])
                names.append(rec.stop()["file"])
            newest = latest_recording(folder)
            self.assertEqual(newest, names[1])

    def test_player_clamps_the_first_frame_to_the_measured_pose(self):
        import tempfile
        from kuavo_teleop.teach import Player, Recorder
        with tempfile.TemporaryDirectory() as folder:
            rec = Recorder(folder)
            rec.start({})
            rec.append([1.5] * 14, [0.0, 0.0])
            rec.append([1.5] * 14, [0.0, 0.0])
            name = rec.stop()["file"]
            bundle = FakeBundle([0.] * 20)
            player = Player(bundle, folder)
            player.play(name, speed=2.)
            player._thread.join(5)
            first = [e for e in bundle.ros1.published if e[0] == "/kuavo_arm_traj"][0]
            self.assertLessEqual(abs(math.radians(first[2]["position"][0])), .25 + 1e-6)
            self.assertFalse(bundle.tracker.active)
            self.assertIsNone(player.status()["error"])


class TeachingCardTest(unittest.TestCase):
    def make(self, folder):
        from kuavo_teleop.teaching import KuavoTeachingPlugin
        bundle = FakeBundle([0.] * 20)
        return KuavoTeachingPlugin({"recording_dir": folder}, "test", None, bundle=bundle), bundle

    def record(self, plugin, frames=2):
        plugin.recorder.start({})
        for i in range(frames):
            plugin.recorder.append([0.01 * i] * 14, [0.0, 0.0])
        return plugin.recorder.stop()["file"]

    def test_card_face_matches_the_g1_teaching_card(self):
        import tempfile
        with tempfile.TemporaryDirectory() as folder:
            plugin, _ = self.make(folder)
            tool = plugin.get_tool()
            enum = tool["inputSchema"]["properties"]["action"]["enum"]
            self.assertEqual(enum, ["start", "info", "preview", "run", "stop"])
            self.assertEqual(set(tool["inputSchema"]["x-action-params"]), set(enum))
            self.assertEqual(tool["inputSchema"]["x-completion"], {"actions": ["run"], "timeout": 610})
            self.assertIn("x-workbench", tool["inputSchema"])
            self.assertIn("asset_id", tool["inputSchema"]["properties"])

    def test_preview_is_read_only_and_run_needs_a_fresh_token(self):
        import tempfile
        with tempfile.TemporaryDirectory() as folder:
            plugin, bundle = self.make(folder)
            name = self.record(plugin)
            preview = plugin.dispatch("preview", {"asset_id": name})
            self.assertEqual(preview["state"], "preview")
            self.assertEqual(preview["frames"], 2)
            self.assertTrue(preview["confirmation_required"])
            self.assertEqual(bundle.ros1.published, [])
            refused = plugin.dispatch("run", {"asset_id": "kuavo5w-missing.jsonl",
                                              "execute": True, "workspace_clear": True,
                                              "take_control": True, "preview_id": "x"})
            self.assertEqual(refused["state"], "error")
            started = plugin.dispatch("run", {"asset_id": name, "execute": True,
                                              "workspace_clear": True, "take_control": True,
                                              "preview_id": preview["preview_id"]})
            self.assertEqual(started["state"], "playing")
            deadline = time.monotonic() + 3
            while time.monotonic() < deadline and not bundle.ros1.published:
                time.sleep(.02)
            self.assertTrue(bundle.ros1.published)
            plugin.stop()

    def test_run_without_any_preview_is_refused(self):
        import tempfile
        with tempfile.TemporaryDirectory() as folder:
            plugin, _ = self.make(folder)
            name = self.record(plugin)
            result = plugin.dispatch("run", {"asset_id": name, "execute": True,
                                             "workspace_clear": True, "take_control": True,
                                             "preview_id": "x"})
            self.assertEqual(result["state"], "error")
            self.assertIn("preview", result["error"])

    def test_run_accepts_the_recent_preview_for_the_same_asset(self):
        import tempfile
        with tempfile.TemporaryDirectory() as folder:
            plugin, _ = self.make(folder)
            name = self.record(plugin)
            plugin.dispatch("preview", {"asset_id": name})
            result = plugin.dispatch("run", {"asset_id": name, "execute": True,
                                             "workspace_clear": True, "take_control": True,
                                             "preview_id": "mistyped"})
            self.assertEqual(result["state"], "playing")
            plugin.stop()

    def test_run_requires_the_confirmation_flags(self):
        import tempfile
        with tempfile.TemporaryDirectory() as folder:
            plugin, _ = self.make(folder)
            name = self.record(plugin)
            preview = plugin.dispatch("preview", {"asset_id": name})
            for args in ({"execute": True, "workspace_clear": False, "take_control": True},
                         {"execute": True, "workspace_clear": True, "take_control": False},
                         {"execute": False, "workspace_clear": True, "take_control": True}):
                result = plugin.dispatch("run", dict(args, asset_id=name,
                                                     preview_id=preview["preview_id"]))
                self.assertEqual(result["state"], "error")

    def test_unknown_asset_is_rejected(self):
        import tempfile
        with tempfile.TemporaryDirectory() as folder:
            plugin, _ = self.make(folder)
            result = plugin.dispatch("preview", {"asset_id": "kuavo5w-missing.jsonl"})
            self.assertEqual(result["state"], "error")


class ModelTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model = PreviewModel()

    def test_neutral_fk_matches_independent_link_lengths_and_side(self):
        # v63 zero-joint geometry: shoulder 1.19601m; arm/TCP drop 0.7082m.
        # Independent origin sums give x=.093-.46521+.48296=.11075m.
        for side, y in [("left", .253), ("right", -.253)]:
            pose, points = self.model.forward(side, [0.]*7)
            for actual, expected in zip(pose[:3], [.11075, y, .48781]):
                self.assertAlmostEqual(actual, expected, places=7)
            self.assertEqual(len(points), 8)

    def test_jacobian_matches_finite_difference_fk(self):
        q = [.1, .1, -.1, -.6, .2, .2, -.1]
        p, _, _, j = self.model._fk("left", q)
        for column in range(7):
            perturbed = list(q)
            perturbed[column] += 1e-6
            result = self.model.forward("left", perturbed)[0]
            for axis in range(3):
                self.assertAlmostEqual(j[axis][column], (result[axis]-p[axis])/1e-6, places=5)

    def test_reachable_poses_round_trip_on_both_real_urdf_chains(self):
        rng = random.Random(42)
        for side in SIDES:
            seed = self.model.neutral()[side]
            for _ in range(12):
                desired = [v+rng.uniform(-.08, .08) for v in seed]
                target = self.model.forward(side, desired)[0]
                solved = self.model.solve(side, target, seed)
                self.assertTrue(solved["converged"], solved)
                self.assertLess(solved["position_error_m"], .003)
                self.assertLess(solved["orientation_error_rad"], .03)

    def test_unreachable_target_has_explicit_residual_and_bounded_joints(self):
        result = self.model.solve("left", [8., 0., 2., 0., 0., 0., 1.], self.model.neutral()["left"])
        self.assertFalse(result["converged"])
        self.assertGreater(result["position_error_m"], 1.)
        for value, name in zip(result["joints"], self.model.names["left"]):
            self.assertTrue(self.model.limits[name][0] <= value <= self.model.limits[name][1])

    def test_head_joint_order_and_v63_model_ranges(self):
        head = self.model.head(rpy_matrix(.8, -.7, 2.))
        self.assertEqual(head["joint_names"], ["zhead_1_joint", "zhead_2_joint"])
        self.assertEqual(len(head["radians"]), 2)
        self.assertTrue(head["limited"])
        for value, bound in zip(head["radians"], [1.57, -.526]):
            self.assertAlmostEqual(value, bound)
        self.assertAlmostEqual(head["ignored_roll_rad"], .8)

    def test_head_roll_is_not_sent_to_another_axis(self):
        head = self.model.head(rpy_matrix(.3, 0., 0.))
        self.assertEqual(head["radians"], [0., 0.])
        self.assertFalse(head["limited"])
        self.assertAlmostEqual(head["ignored_roll_rad"], .3)

    def test_quaternions_are_stable_at_pi_and_double_cover(self):
        for axis in ([1, 0, 0], [0, 1, 0], [0, 0, 1], [1, 2, 3]):
            for angle in (0., 1e-8, math.pi, math.pi-1e-8, -2.8):
                r = axis_rotation(axis, angle)
                q = matrix_quaternion(r)
                self.assertLess(norm(rotation_error(quaternion_matrix(q), r)), 1e-7)
                self.assertLess(norm(rotation_error(quaternion_matrix([-v for v in q]), r)), 1e-7)

    def test_model_never_claims_measurement_or_collision_validation(self):
        info = self.model.description()
        self.assertFalse(info["hardware_calibrated"])
        self.assertFalse(info["collision_checked"])
        self.assertIn("synthetic", info["baseline"])


class PluginTest(unittest.TestCase):
    def make(self, factory=None):
        return KuavoTeleopPlugin({}, "test", None, bus_factory=factory)

    def test_live_without_bundle_reports_an_error_instead_of_raising(self):
        plugin = KuavoTeleopPlugin({"mode": "live"}, "test", None)
        self.assertTrue(plugin.get_tool()["inputSchema"]["x-is-dangerous"])
        result = plugin.dispatch("start", {"input_topic": "/teleop/command"})
        self.assertEqual(result["state"], "error")
        self.assertIn("live_output_requires_the_robot_bundle", result["error"])
        self.assertEqual(plugin.dispatch("info", {})["mode"], "preview")
        self.assertEqual(plugin.dispatch("calibrate", {"joint": 0})["state"], "error")

    def test_the_card_face_matches_the_g1_teleop_control_card(self):
        plugin = KuavoTeleopPlugin({}, "test", None)
        tool = plugin.get_tool()
        self.assertEqual(tool["inputSchema"]["properties"]["action"]["enum"],
                         ["info", "config", "start", "stop", "record_start", "record_stop",
                          "recordings", "inspect", "start_difference", "play", "action_status"])
        self.assertIn("filename", tool["inputSchema"]["properties"])
        self.assertIn("usage_guide", tool["configSchema"]["properties"])
        self.assertEqual(tool["inputSchema"]["x-completion"], {"actions": ["play"], "timeout": 620})
        self.assertEqual(tool["inputSchema"]["x-resource"], ["arm_l", "arm_r"])

    def test_unknown_mode_is_reported_not_raised(self):
        plugin = KuavoTeleopPlugin({"mode": "turbo"}, "test", None)
        result = plugin.dispatch("start", {"input_topic": "/teleop/command"})
        self.assertEqual(result["state"], "error")
        self.assertIn("teleop_mode_must_be_preview_or_live", result["error"])

    def test_discovery_and_bundle_start_are_inert(self):
        plugin = self.make()
        plugin.start()
        tool = plugin.get_tool()
        self.assertEqual(tool["type"], "actuator")
        self.assertEqual(tool["topic_in"][0]["format"], "data/teleop-cmd")
        self.assertIn("info", tool["inputSchema"]["properties"]["action"]["enum"])
        self.assertFalse(plugin.session.running)
        self.assertIn("usage_guide", tool["configSchema"]["properties"])
        self.assertEqual(plugin.dispatch("info", {})["mode"], "preview")
        plugin.stop()
        plugin.stop()

    def test_start_requires_canvas_input_and_ros(self):
        plugin = self.make()
        self.assertEqual(plugin.dispatch("start", {})["state"], "error")
        self.assertIn("ros2_required", plugin.dispatch("start", {"input_topic": "/teleop/command"})["error"])
        self.assertFalse(plugin.session.running)

    def test_constructor_failure_rolls_back_the_session(self):
        def failure(*args):
            raise ValueError("wrong_ros_domain")
        plugin = self.make(failure)
        self.assertEqual(plugin.dispatch("start", {"input_topic": "/teleop/command"})["state"], "error")
        self.assertFalse(plugin.session.running)

    def test_start_stop_restart_and_rebind_with_a_transport_double(self):
        class Bus:
            def __init__(self, *args): self.closed = False
            def start(self): pass
            def status(self): return {"state": "running"}
            def close(self): self.closed = True
        plugin = self.make(Bus)
        self.assertEqual(plugin.dispatch("start", {"input_topic": "/test/input"})["state"], "ready")
        first = plugin._bus
        plugin.dispatch("start", {"input_topic": "/test/input"})
        self.assertIs(plugin._bus, first)
        self.assertEqual(plugin.dispatch("start", {"input_topic": "/other"})["state"], "error")
        plugin.dispatch("stop", {})
        self.assertTrue(first.closed)
        self.assertEqual(plugin.dispatch("start", {"input_topic": "/other"})["state"], "ready")
        plugin.stop()

    def test_stop_cancels_pending_start_without_stopping_a_new_session(self):
        entered, release = threading.Event(), threading.Event()
        count = [0]
        class Bus:
            def __init__(self, *args):
                count[0] += 1
                self.first = count[0] == 1
            def start(self):
                if self.first:
                    entered.set()
                    release.wait(2)
                    raise RuntimeError("cancelled_old_start")
            def status(self): return {"state": "running"}
            def close(self): pass
        plugin = self.make(Bus)
        results = []
        thread = threading.Thread(target=lambda: results.append(plugin.dispatch("start", {"input_topic": "/old"})))
        thread.start()
        self.assertTrue(entered.wait(2))
        plugin.stop()
        plugin.dispatch("start", {"input_topic": "/new"})
        release.set()
        thread.join(2)
        self.assertFalse(thread.is_alive())
        self.assertTrue(plugin.session.running)
        self.assertEqual(plugin.session.input_topic, "/new")
        self.assertEqual(results[0]["state"], "error")
        plugin.stop()

    def test_real_bundle_discovers_the_card_without_ros_or_vendor_imports(self):
        # Run the real bundle methods, with existing unrelated cards replaced
        # by inert collaborators. No ROS1 publisher or controller can be used.
        import __future__
        class Inert:
            PREFIX = "unrelated"
            enabled = False
            archive = store = preview_pose_updates = provisioner = None
            def __init__(self, *args, **kwargs): pass
            def tools(self): return []
        collaborators = ("KuavoSensors", "StartupChecks", "Peripherals", "Speaker", "Microphones",
                         "RobotState", "ActionTracker", "BaseDrivePlugin", "ArmPlugin",
                         "LowerBodyPlugin", "HeadPlugin", "ControlledSpatialPlugin", "SpatialMap", "BaseServo")
        namespace = {name: Inert for name in collaborators}
        namespace.update(SENSOR_CARDS=(), PERIPHERAL_CARDS=())
        tree = ast.parse((DRIVER / "device.py").read_text())
        node = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == "KuavoBundle")
        node.body = [method for method in node.body if isinstance(method, ast.FunctionDef)
                     and method.name in ("__init__", "get_all_tools", "dispatch")]
        code = compile(ast.Module(body=[node], type_ignores=[]), str(DRIVER / "device.py"), "exec",
                       flags=__future__.annotations.compiler_flag)
        exec(code, namespace)
        ros1 = types.SimpleNamespace(advertise=lambda *args: None)
        bundle = namespace["KuavoBundle"]({"plugins": {"teleop_control": {"enabled": True}}}, "test", ros1, None)
        self.assertEqual([t["name"] for t in bundle.get_all_tools()],
                         ["teleop_control", "kuavo5w_teaching"])
        self.assertEqual(bundle.dispatch("teleop_control", {"action": "info"})["state"], "idle")
        teleop = next(t for t in bundle.plugins if t.PREFIX == "teleop_control")
        self.assertFalse(teleop.session.running)
        self.assertEqual(bundle.dispatch("teleop_control", {"action": "stop"})["state"], "idle")
        disabled = namespace["KuavoBundle"]({"plugins": {"teleop_control": {"enabled": False}}}, "test", ros1, None)
        self.assertEqual(disabled.get_all_tools(), [])


class WireAndOfflineTest(unittest.TestCase):
    def test_duplicate_fields_non_objects_and_oversize_packets_fail(self):
        for text in ['{"sequence":1,"sequence":2}', '[]', 'null', '"x"', 'x'*65537]:
            with self.subTest(text=text[:40]), self.assertRaises(ValueError):
                decode_input(text)

    def test_wrong_domain_is_rejected_before_ros_import(self):
        context = types.SimpleNamespace(get_domain_id=lambda: 0)
        with self.assertRaisesRegex(ValueError, "domain_42"):
            PreviewBus(types.SimpleNamespace(context=context), None, 1)

    def test_complete_synthetic_demo(self):
        result = demo()
        self.assertFalse(result["actuation_enabled"])
        self.assertEqual([v["stage"] for v in result["stages"]], ["input", "mapped", "released", "timeout", "stopped"])

    def test_demo_is_runnable_from_a_clean_process_without_ros(self):
        import os
        env = dict(os.environ, PYTHONPATH=f"{ROOT}:{DRIVER}")
        result = subprocess.run([sys.executable, "-m", "kuavo_teleop.offline", "--demo"],
                                env=env, cwd=ROOT, text=True, capture_output=True, timeout=10)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertTrue(json.loads(result.stdout)["synthetic_input"])

    def test_device_preview_help_and_bad_arguments_need_no_ros(self):
        import os
        env = dict(os.environ, PYTHONPATH=f"{ROOT}:{DRIVER}")
        for options, expected in [(["--help"], 0), (["--duration", "nan"], 2),
                                  (["--status-period", "0"], 2),
                                  (["--input-topic", "/teleop/state"], 2)]:
            with self.subTest(options=options):
                result = subprocess.run([sys.executable, "-m", "kuavo_teleop.preview", *options],
                                        env=env, cwd=ROOT, text=True, capture_output=True, timeout=10)
                self.assertEqual(result.returncode, expected, result.stderr)
                self.assertNotIn("ModuleNotFoundError", result.stderr)


if __name__ == "__main__":
    unittest.main()


class FakeTracker:
    def __init__(self):
        self.lock = threading.RLock()
        self.active = set()
        self.finished = []
        self.next_aid = 0

    def begin(self, channel, tool, notify=True):
        self.next_aid += 1
        self.active.add((channel, self.next_aid))
        self.last_channel = channel
        return (self.next_aid, False)

    def current(self, channel, aid):
        return (channel, aid) in self.active

    def finish(self, channel, aid, tool, state, details=None):
        self.active.discard((channel, aid))
        self.finished.append((channel, aid, tool, state, details))


class FakeSensors:
    def __init__(self, q):
        self.q = list(q)
        self.validated = 0

    def teleop_snapshot(self):
        from kuavo_teleop.model import ARM_NAMES, BODY_NAMES, HEAD_NAMES
        names = (list(BODY_NAMES) + list(ARM_NAMES["left"]) + list(ARM_NAMES["right"])
                 + list(HEAD_NAMES))
        return {"q": list(self.q), "captured_at": time.monotonic(), "capture_ns": time.monotonic_ns(),
                "urdf": URDF_TEXT, "joint_names": names, "model_sha256": "test-sha"}

    def joint_positions(self):
        return (list(self.q), time.monotonic(), time.monotonic_ns())

    def validate_joint_target(self, card, target):
        if len(target) != 14:
            raise ValueError("bad target size")
        self.validated += 1


class FakeROS1:
    def __init__(self):
        self.published = []
        self.connection = (True, 1)

    def publish(self, topic, message_type, payload):
        self.published.append((topic, message_type, payload))


class FakeState:
    motion_blocked = False
    motion_send_uncertain = False

    def require_motion(self, modes):
        return None


class FakeSpatial:
    def unresolved(self):
        return False


class FakeBundle:
    def __init__(self, q):
        self.sensors, self.ros1 = FakeSensors(q), FakeROS1()
        self.tracker, self.state, self.spatial = FakeTracker(), FakeState(), FakeSpatial()
        self._closing, self._transition = False, None
        self.head_zeroed = 0

    def _resume_unresolved(self):
        return False

    def _mode_unresolved(self):
        return False

    def zero_head(self):
        self.head_zeroed += 1

    def start_motion(self, channel, tool, modes, publish, validate=None, notify=True):
        validate and validate()
        publish()
        aid, _ = self.tracker.begin(channel, tool, notify=notify)
        return (aid, False, 1, time.monotonic(), {'automatic': True, 'mode': 3})


URDF_TEXT = (ROOT / "lejurobot/kuavo5-w/resource/kuavo5w_model.urdf").read_text()


class LiveExecutorTest(unittest.TestCase):
    def make(self, q=None, **live):
        from kuavo_teleop.live import LiveExecutor
        bundle = FakeBundle(q if q is not None else [0.] * 20)
        return LiveExecutor(bundle, live), bundle

    def preview(self, value=.2, head=(.1, .05)):
        return {"arms": {side: {"joints": [value] * 7, "converged": True} for side in SIDES},
                "head": {"radians": list(head)},
                "received_monotonic_ns": time.monotonic_ns()}

    def baseline(self, executor):
        executor.baseline()

    def test_live_requires_a_measured_baseline_before_any_output(self):
        executor, bundle = self.make()
        executor.tick(self.preview(), True)
        self.assertEqual(bundle.ros1.published, [])
        self.assertIn("live_baseline_required_recalibrate", executor.status()["error"])

    def test_baseline_reads_measured_joints_and_publishes_degrees(self):
        executor, bundle = self.make()
        self.baseline(executor)
        start = time.monotonic()
        for i in range(120):
            executor.tick(self.preview(.2), True, now_mono=start + i / 20)
        topics = [entry[0] for entry in bundle.ros1.published]
        self.assertIn("/kuavo_arm_traj", topics)
        self.assertIn("/robot_head_motion_data", topics)
        arms = next(e for e in bundle.ros1.published if e[0] == "/kuavo_arm_traj")
        self.assertEqual(len(arms[2]["position"]), 14)
        last = [e for e in bundle.ros1.published if e[0] == "/kuavo_arm_traj"][-1]
        self.assertAlmostEqual(last[2]["position"][0], math.degrees(.2), places=3)
        self.assertEqual(bundle.head_zeroed, 1)

    def test_period_slew_caps_each_joint(self):
        executor, bundle = self.make(max_joint_speed_rad_s=.3, rate_hz=30,
                                     max_engage_jump_rad=.5)
        self.baseline(executor)
        start = time.monotonic()
        executor.tick(self.preview(.4), True, now_mono=start)
        executor.tick(self.preview(.4), True, now_mono=start + 1 / 30)
        arms = [e for e in bundle.ros1.published if e[0] == "/kuavo_arm_traj"]
        first = math.radians(arms[0][2]["position"][0])
        second = math.radians(arms[-1][2]["position"][0])
        self.assertAlmostEqual(first, .3 / 30, places=6)
        self.assertAlmostEqual(second, 2 * .3 / 30, places=6)

    def test_unconverged_ik_never_publishes(self):
        executor, bundle = self.make()
        self.baseline(executor)
        preview = self.preview()
        preview["arms"]["left"]["converged"] = False
        executor.tick(preview, True)
        self.assertEqual(bundle.ros1.published, [])
        self.assertIn("ik_not_converged", executor.status()["error"])

    def test_disengage_finishes_every_lease(self):
        executor, bundle = self.make()
        self.baseline(executor)
        executor.tick(self.preview(), True)
        executor.tick(None, False)
        self.assertFalse(bundle.tracker.active)
        self.assertTrue(bundle.tracker.finished)
        self.assertEqual(bundle.tracker.finished[0][4]["reason"], "disengaged")

    def test_head_target_is_clamped_to_card_limits(self):
        q = [0.] * 20
        q[18], q[19] = .5, .4
        executor, bundle = self.make(q, max_head_speed_rad_s=.6, max_engage_jump_rad=.5)
        self.baseline(executor)
        start = time.monotonic()
        for i in range(200):
            executor.tick(self.preview(head=(3.0, 3.0)), True, now_mono=start + i / 20)
        head = [e for e in bundle.ros1.published if e[0] == "/robot_head_motion_data"][-1]
        yaw, pitch = head[2]["joint_data"]
        self.assertLessEqual(abs(yaw), 30. + 1e-6)
        self.assertLessEqual(abs(pitch), 25. + 1e-6)
        self.assertAlmostEqual(yaw, 30., places=3)

    def test_a_slow_headset_keeps_streaming_without_faulting(self):
        executor, bundle = self.make()
        self.baseline(executor)
        start = time.monotonic()
        executor.tick(self.preview(.1), True, now_mono=start)
        # Next frame arrives 500 ms later: slow, but inside the grace window.
        later = self.preview(.1)
        later["received_monotonic_ns"] = time.monotonic_ns() - 500_000_000
        executor.tick(later, True, now_mono=start + .1)
        self.assertFalse(executor.status()["faulted"])
        self.assertGreaterEqual(executor.status()["published"], 2)

    def test_the_default_output_rate_matches_the_transport_loop(self):
        executor, bundle = self.make()
        self.assertEqual(executor.status()["rate_hz"], 30.)
        self.baseline(executor)
        start = time.monotonic()
        for i in range(10):
            executor.tick(self.preview(.05), True, now_mono=start + i / 30)
        self.assertEqual(executor.status()["published"], 10)

    def test_a_stale_enable_probe_is_recovered_automatically(self):
        executor, bundle = self.make()
        self.baseline(executor)
        calls = {"n": 0}

        def require_motion(modes):
            calls["n"] += 1
            if calls["n"] == 1:
                raise RuntimeError("control-enable verification is missing or stale; "
                                   "wait for read-only probe")

        bundle.state.require_motion = require_motion
        executor.tick(self.preview(.1), True)
        self.assertGreaterEqual(executor.status()["published"], 1)
        self.assertFalse(executor.status()["faulted"])

    def test_the_measured_skeleton_is_refreshed_while_disengaged(self):
        executor, bundle = self.make()
        self.baseline(executor)
        executor.tick(None, False)
        status = executor.status()
        self.assertTrue(status["measured"], "pose is readable without engaging")
        self.assertIsNotNone(status["measured_monotonic_ns"])

    def test_a_feedback_gap_skips_the_period_without_faulting(self):
        executor, bundle = self.make()
        self.baseline(executor)
        original = bundle.sensors.teleop_snapshot
        stale = {"on": True}

        def snapshot():
            value = original()
            if stale["on"]:
                value["captured_at"] = time.monotonic() - 2.0
            return value

        bundle.sensors.teleop_snapshot = snapshot
        executor.tick(self.preview(.1), True, now_mono=1.)
        self.assertFalse(executor.status()["faulted"])
        self.assertEqual(executor.status()["published"], 0)
        stale["on"] = False
        executor.tick(self.preview(.1), True, now_mono=1.1)
        self.assertGreaterEqual(executor.status()["published"], 1)

    def test_first_failure_is_reported_after_the_session_faults(self):
        executor, bundle = self.make()
        self.baseline(executor)
        stale = self.preview()
        stale["received_monotonic_ns"] = time.monotonic_ns() - 2_000_000_000
        executor.tick(stale, True)
        self.assertIn("teleop_target_stale", executor.status()["error"])
        executor.tick(self.preview(), True)
        self.assertGreaterEqual(executor.status()["published"], 1, "recovers on its own")

    def test_prepare_holds_the_measured_pose_and_clears_the_fault(self):
        executor, bundle = self.make()
        result = executor.prepare()
        self.assertTrue(result['prepared'])
        self.assertEqual(result['state'], 'ready')
        arms = [e for e in bundle.ros1.published if e[0] == '/kuavo_arm_traj'][-1]
        self.assertEqual(len(arms[2]['position']), 14)
        self.assertAlmostEqual(arms[2]['position'][0], 0.)
        self.assertFalse(bundle.tracker.active)
        self.assertFalse(executor.status()['faulted'])
        self.assertFalse(executor.status()['calibrated'])

    def test_a_far_operator_target_is_clamped_instead_of_refused(self):
        executor, bundle = self.make(max_engage_jump_rad=.25)
        self.baseline(executor)
        executor.tick(self.preview(1.5), True)
        arms = [e for e in bundle.ros1.published if e[0] == "/kuavo_arm_traj"][-1]
        first = math.radians(arms[2]["position"][0])
        self.assertLessEqual(abs(first), .25 + 1e-6)
        self.assertFalse(executor.status()["faulted"])

    def test_feedback_grace_is_configurable_but_bounded(self):
        from kuavo_teleop.live import LiveExecutor
        with self.assertRaises(ValueError):
            LiveExecutor(FakeBundle([0.] * 20), {"max_feedback_age_s": 20})
        executor, _ = self.make(max_feedback_age_s=2.5)
        self.assertEqual(executor.status()["max_feedback_age_s"], 2.5)

    def test_config_rejects_legacy_sign_mapping(self):
        from kuavo_teleop.live import LiveExecutor
        with self.assertRaisesRegex(ValueError, "raw_runtime_urdf_mapping_required"):
            LiveExecutor(FakeBundle([0.] * 20), {"joint_signs": [-1.] * 14})
