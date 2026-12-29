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
from unittest.mock import Mock, patch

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
    def test_bounded_ik_keeps_real_nonconvergence_and_residuals(self):
        self.calibrate()
        self.session.model.solve_budget_s = .004
        def partial(side, target, seed):
            _, points = self.session.model.forward(side, seed)
            return {'converged': False, 'joints': list(seed), 'points': points,
                    'position_error_m': .04, 'orientation_error_rad': .2}
        with patch.object(self.session.model, 'solve', side_effect=partial):
            self.send(grip=1.)
        for result in self.session.info()['preview']['arms'].values():
            self.assertFalse(result['converged'])
            self.assertTrue(result['target_limited'])
            self.assertEqual(result['position_error_m'], .04)
            self.assertEqual(result['orientation_error_rad'], .2)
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

    def test_live_feedback_shows_current_pose_and_active_alignment_on_pico(self):
        self.engage()
        import importlib.util
        spec = importlib.util.spec_from_file_location('pico_feedback', ROOT/'pico/4ultra/ext_vr/feedback.py')
        pico = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(pico)
        chain = [[0., 0., 1.], [0., .2, 1.], [0., .4, 1.]]
        self.session.set_execution({
            'measured': [chain, chain], 'measured_monotonic_ns': self.clock(),
            'measured_poses': {s: self.session.preview['targets'][s] for s in SIDES},
            'streaming': True, 'calibrated': True, 'faulted': False, 'error': None})
        feedback = self.session.feedback()
        validate_feedback(feedback, instance_id='offline_pico', clock_id='offline-demo', now_ns=self.clock())
        pico.validate_display(feedback)
        self.assertEqual(feedback['state'], 'active')
        self.assertEqual(feedback['alignment']['state'], 'active')
        self.assertTrue(feedback['visualization']['feedback_fresh'])
        self.assertEqual(len(feedback['visualization']['measured']), 2)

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
        for _ in range(34):
            send(confirm=True)
        send(twist=True)
        send(twist=True)
        send(grip=1., twist=True)
        session.step()
        self.assertTrue(session.engaged)
        self.assertIsNotNone(session.preview)
        self.assertTrue(session.preview["orientation_fallback"])


class RecordingTest(unittest.TestCase):
    def test_failed_playback_publish_latches_uncertain_motion_and_blocks_the_next_play(self):
        import tempfile
        from kuavo_teleop.teach import Player, Recorder
        with tempfile.TemporaryDirectory() as folder:
            rec = Recorder(folder)
            rec.start({})
            rec.append([0.] * 14, [0., 0.])
            rec.append([.01] * 14, [0., 0.])
            name = rec.stop()['file']
            bundle = FakeBundle([0.] * 20)
            bundle.ros1.publish = Mock(side_effect=RuntimeError('write outcome unknown'))
            player = Player(bundle, folder)
            player.play(name)
            player._thread.join(2)
            self.assertEqual(player.status()['status'], 'error')
            self.assertTrue(bundle.state.motion_blocked)
            self.assertTrue(bundle.state.motion_send_uncertain)
            self.assertFalse(bundle.tracker.active)
            self.assertEqual(bundle.ros1.publish.call_count, 1)
            with self.assertRaisesRegex(RuntimeError, 'reconciliation_required'):
                player.play(name)
            self.assertEqual(bundle.ros1.publish.call_count, 1)

    def test_player_speed_rejects_invalid_values_before_opening_a_recording(self):
        import tempfile
        from kuavo_teleop.teach import Player
        with tempfile.TemporaryDirectory() as folder:
            player = Player(FakeBundle([0.] * 20), folder)
            for speed in (.1, True, '2', float('nan'), None, 2.1):
                with self.subTest(speed=speed), self.assertRaisesRegex(ValueError, 'invalid_speed_scale'):
                    player.play('missing.jsonl', speed=speed)
    def test_recording_reads_reject_links_even_after_path_validation(self):
        import os
        import tempfile
        from kuavo_teleop.teach import Recorder, Player, recording_path, read_recording, read_recording_bytes
        with tempfile.TemporaryDirectory() as folder:
            rec = Recorder(folder)
            rec.start({})
            rec.append([0.] * 14, [0., 0.])
            rec.append([0.] * 14, [0., 0.])
            path = Path(folder) / rec.stop()['file']
            target = Path(folder) / 'outside.jsonl'
            target.write_bytes(path.read_bytes())
            checked = recording_path(folder, path.name)
            path.unlink()
            path.symlink_to(target)
            for read in (read_recording, read_recording_bytes):
                with self.subTest(read=read.__name__), self.assertRaisesRegex(ValueError, 'invalid_recording_file'):
                    read(checked)
            bundle = FakeBundle([0.] * 20)
            with self.assertRaisesRegex(ValueError, 'invalid_recording_file'):
                Player(bundle, folder).play(path.name)
            self.assertFalse(bundle.tracker.active)
            self.assertEqual(bundle.ros1.published, [])
            for invalid in (Path(folder) / 'directory.jsonl', Path(folder) / 'fifo.jsonl'):
                if invalid.name == 'fifo.jsonl':
                    os.mkfifo(invalid)
                else:
                    invalid.mkdir()
                for read in (read_recording, read_recording_bytes):
                    with self.subTest(path=invalid.name, read=read.__name__), self.assertRaisesRegex(ValueError, 'invalid_recording_file'):
                        read(invalid)

    def test_slow_replay_cannot_outlive_the_completion_budget(self):
        import tempfile
        from kuavo_teleop.teach import Player, Recorder, PLAYBACK_BUDGET_SECONDS
        with tempfile.TemporaryDirectory() as folder:
            rec = Recorder(folder)
            rec.start({})
            rec.append([0.] * 14, [0., 0.])
            rec.append([0.] * 14, [0., 0.])
            path = Path(folder) / rec.stop()['file']
            lines = [json.loads(line) for line in path.read_text().splitlines()]
            duration_ns = int(PLAYBACK_BUDGET_SECONDS * .75 * 1e9)
            lines[2]['t_ns'] = lines[-1]['duration_ns'] = duration_ns
            path.write_text('\n'.join(json.dumps(line) for line in lines) + '\n')
            bundle = FakeBundle([0.] * 20)
            player = Player(bundle, folder)
            with self.assertRaisesRegex(ValueError, 'playback_duration_exceeds_completion_budget'):
                player.play(path.name, speed=.5)
            self.assertEqual(bundle.ros1.published, [])
            self.assertFalse(bundle.tracker.active)

    def test_playback_speed_changes_timing_and_keeps_the_arm_targets_and_step_limit(self):
        import tempfile
        from kuavo_teleop.teach import Player, Recorder, MAX_STEP_RAD
        for speed in (.5, 1., 2.):
            with self.subTest(speed=speed), tempfile.TemporaryDirectory() as folder:
                rec = Recorder(folder)
                rec.start({})
                rec.append([.01] * 14, [0., 0.])
                rec.append([.011] * 14, [0., 0.])
                name = rec.stop()['file']
                path = Path(folder) / name
                lines = [json.loads(line) for line in path.read_text().splitlines()]
                lines[1]['t_ns'], lines[2]['t_ns'] = 0, 1_000_000_000
                lines[-1]['duration_ns'] = 1_000_000_000
                path.write_text('\n'.join(json.dumps(line) for line in lines) + '\n')
                bundle = FakeBundle([0.] * 20)
                player = Player(bundle, folder)
                now, sent = [0.], []
                def advance(seconds):
                    now[0] += seconds
                    return False
                original_publish = bundle.ros1.publish
                def publish(topic, kind, payload):
                    original_publish(topic, kind, payload)
                    sent.append((now[0], [math.radians(v) for v in payload['position']]))
                bundle.ros1.publish = publish
                fake_time = types.SimpleNamespace(monotonic=lambda: now[0], sleep=advance)
                with patch('kuavo_teleop.teach.time', fake_time), patch.object(player._stop, 'wait', side_effect=advance):
                    result = player.play(name, speed=speed)
                    player._thread.join(2)
                self.assertEqual(player.status()['status'], 'completed')
                self.assertEqual(result['speed_scale'], speed)
                self.assertEqual(player.status()['speed_scale'], speed)
                # The two commands approaching .01 rad are always 1/60 s apart.
                self.assertAlmostEqual(sent[1][0], 2/60)
                self.assertAlmostEqual(sent[-1][0] - sent[1][0], 1/speed + 1/60)
                self.assertAlmostEqual(sent[-1][1][0], .011)
                previous = [0.] * 14
                for _, target in sent:
                    self.assertLessEqual(max(abs(a-b) for a,b in zip(target, previous)), MAX_STEP_RAD + 1e-9)
                    previous = target

    def test_playback_repairs_only_six_decimal_rounding_at_runtime_limits(self):
        import tempfile
        from kuavo_teleop.teach import Player, Recorder
        limit = math.radians(20)
        at_limit = [0.] * 14
        at_limit[6] = at_limit[13] = limit
        with tempfile.TemporaryDirectory() as folder:
            rec = Recorder(folder)
            rec.start({})
            rec.append(at_limit, [0., 0.])
            second = list(at_limit)
            second[0] = .005
            rec.append(second, [0., 0.])
            name = rec.stop()['file']
            q = [0.] * 20
            q[4:18] = at_limit
            bundle = FakeBundle(q)
            for joint in (6, 13):
                bundle.sensors.bounds[joint] = (-3., limit)
            player = Player(bundle, folder)
            result = player.play(name)
            player._thread.join(2)
            self.assertEqual(result['rounding_adjustments'], 4)
            self.assertEqual(player.status()['status'], 'completed')
            self.assertIsNone(player.status()['error'])
            last = bundle.ros1.published[-1][2]['position']
            self.assertTrue(all(math.radians(last[joint]) <= limit for joint in (6, 13)))

    def test_material_limit_violation_is_rejected_before_any_playback_motion(self):
        import tempfile
        from kuavo_teleop.teach import Player, Recorder
        with tempfile.TemporaryDirectory() as folder:
            rec = Recorder(folder)
            rec.start({})
            rec.append([0.] * 14, [0., 0.])
            outside = [0.] * 14
            outside[6] = .1
            rec.append(outside, [0., 0.])
            name = rec.stop()['file']
            bundle = FakeBundle([0.] * 20)
            bundle.sensors.bounds[6] = (-3., .05)
            player = Player(bundle, folder)
            with self.assertRaisesRegex(ValueError, 'frame=2,joint=6'):
                player.play(name)
            self.assertEqual(bundle.ros1.published, [])
            self.assertFalse(bundle.tracker.active)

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
            rec.append([0.0] * 14, [0.8, 0.5])
            rec.append([0.9] * 14, [0.8, 0.5])
            name = rec.stop()["file"]
            bundle = FakeBundle([0.] * 20)
            player = Player(bundle, folder)
            player.play(name, speed=2.)
            player._thread.join(5)
            positions = [math.radians(e[2]["position"][0])
                         for e in bundle.ros1.published if e[0] == "/kuavo_arm_traj"]
            self.assertGreater(len(positions), 100)
            self.assertTrue(all(abs(b-a) <= .0050001 for a,b in zip(positions, positions[1:])))
            self.assertAlmostEqual(positions[-1], .9, places=5)
            self.assertIsNone(player.status()['error'])
            self.assertTrue(all(topic != '/robot_head_motion_data'
                                for topic, _, _ in bundle.ros1.published))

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
                stream.write(json.dumps({"type": "complete", "frames": 2, "duration_ns": 5_000_000_000}) + "\n")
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

    def test_player_slews_to_start_with_measured_following(self):
        import tempfile
        from kuavo_teleop.teach import Player, Recorder
        with tempfile.TemporaryDirectory() as folder:
            rec = Recorder(folder)
            rec.start({})
            rec.append([1.5] * 14, [0.0, 0.0])
            rec.append([1.5] * 14, [0.0, 0.0])
            name = rec.stop()["file"]
            bundle = FakeBundle([0.] * 20)
            original_publish = bundle.ros1.publish
            def following_publish(topic, message_type, payload):
                original_publish(topic, message_type, payload)
                if topic == '/kuavo_arm_traj':
                    bundle.sensors.q[4:18] = [math.radians(v) for v in payload['position']]
                elif topic == '/robot_head_motion_data':
                    bundle.sensors.q[18:20] = [math.radians(v) for v in payload['joint_data']]
            bundle.ros1.publish = following_publish
            player = Player(bundle, folder)
            player.play(name, speed=2.)
            player._thread.join(10)
            first = [e for e in bundle.ros1.published if e[0] == "/kuavo_arm_traj"][0]
            self.assertLessEqual(abs(math.radians(first[2]["position"][0])), .25 + 1e-6)
            self.assertLessEqual(abs(math.radians(first[2]["position"][0])), .005 + 1e-6)
            self.assertGreater(len([e for e in bundle.ros1.published if e[0] == '/kuavo_arm_traj']), 200)
            self.assertFalse(bundle.tracker.active)
            self.assertIsNone(player.status()["error"])

    def test_playback_completion_waits_until_the_mcp_reply_is_sent(self):
        import tempfile
        from kuavo_teleop.teach import Player, Recorder
        with tempfile.TemporaryDirectory() as folder:
            rec = Recorder(folder)
            rec.start({})
            rec.append([0.] * 14, [0., 0.])
            rec.append([0.] * 14, [0., 0.])
            name = rec.stop()['file']
            bundle = FakeBundle([0.] * 20)
            player = Player(bundle, folder, tool_name='kuavo5w_teaching', await_response=True)
            result = player.play(name)
            self.assertEqual(result['status'], 'running')
            self.assertTrue(getattr(type(result['action_id']), 'response_mark', None))
            from common.vendor_runtime import jsonable, marked_strings
            self.assertEqual(marked_strings(result), [result['action_id']])
            self.assertNotIn('response_mark', json.dumps(jsonable(result)))
            time.sleep(.05)
            self.assertTrue(bundle.tracker.active)
            player.response_sent(result['action_id'])
            player._thread.join(1)
            self.assertFalse(bundle.tracker.active)
            self.assertEqual(player.status()['status'], 'completed')


class PlaybackLeaseTest(unittest.TestCase):
    """Exercise the real pause, lease and ACP paths with the driver's offline ROS fixture."""

    @classmethod
    def setUpClass(cls):
        spec = importlib.util.spec_from_file_location('kuavo_fixture', DRIVER / 'tests/test_driver.py')
        fixtures = importlib.util.module_from_spec(spec)
        with patch.object(sys, 'path', sys.path.copy()):
            spec.loader.exec_module(fixtures)
        cls.driver_tests = fixtures.DriverContractTests

    def setUp(self):
        import tempfile
        from kuavo_teleop.teach import Player
        self.driver_tests.setUp(self)
        self.addCleanup(self.callback_patch.stop)
        self.addCleanup(self.bundle.close)
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.player = Player(self.bundle, folder.name, tool_name='kuavo5w_teaching', await_response=True)
        self.addCleanup(self.player.stop)

    def start_playback(self, start, end, gap_s=0):
        from kuavo_teleop.teach import Recorder
        clock = VirtualClock()
        rec = Recorder(self.player.directory, clock=clock)
        rec.start()
        rec.append([start] * 14, [0., 0.])
        clock.now += gap_s * 1_000_000_000
        rec.append([end] * 14, [0., 0.])
        self.aid = self.player.play(rec.stop()['file'])['action_id']
        self.player.response_sent(self.aid)

    def assert_terminal(self, expected, published):
        from kuavo_teleop.teach import ARM_TOPIC
        self.player._thread.join(1)
        self.assertFalse(self.player._thread.is_alive(), 'playback did not exit promptly')
        self.bundle.tracker._callbacks.join()
        status = self.player.status()
        self.assertFalse(status['playing'])
        self.assertEqual(status['action_id'], self.aid)
        self.assertEqual(status['status'], expected, status)
        self.assertEqual([event[:3] for event in self.callbacks], [(self.aid, 'kuavo5w_teaching', expected)])
        self.assertFalse(self.bundle.tracker._active)
        self.assertEqual(status['published'], published)
        self.assertEqual(sum(topic == ARM_TOPIC for topic, _, _ in self.ros.published), published)
        if expected == 'cancelled':
            self.assertIsNone(status['error'])
            self.assertFalse(self.bundle.state.motion_send_uncertain)

    def test_pause_during_long_gap_exits_without_waiting_for_the_next_frame(self):
        waiting = threading.Event()

        def sleep(seconds):
            waiting.set()
            time.sleep(seconds)

        with patch('kuavo_teleop.teach.time', wraps=time) as replay_clock:
            replay_clock.sleep.side_effect = sleep
            self.start_playback(.005, .01, gap_s=30)
            self.assertTrue(waiting.wait(1), self.player.status())
            self.assertEqual(self.bundle.pause('operator_pause')['state'], 'paused')
            self.assert_terminal('cancelled', 1)
        self.assertEqual(self.callbacks[0][3]['reason'], 'operator_pause')

    def test_cancel_all_just_before_approach_publish_does_not_turn_into_an_error(self):
        send = self.player._send_checked

        def interrupt(arms):
            self.bundle.tracker.cancel_all('operator_pause')
            send(arms)

        with patch.object(self.player, '_send_checked', side_effect=interrupt):
            self.start_playback(.005, .01)
            self.assert_terminal('cancelled', 0)

    def test_losing_a_private_lease_mid_interpolation_cancels_the_public_action(self):
        send = self.player._send_checked

        def interrupt(arms):
            if self.player.status()['published'] == 1:
                self.bundle.tracker.cancel('base', 'base_lease_lost')
            send(arms)

        with patch.object(self.player, '_send_checked', side_effect=interrupt):
            self.start_playback(0., .015)
            self.assert_terminal('cancelled', 1)

    def test_interrupted_ros_write_is_an_error_not_a_lease_cancellation(self):
        with patch.object(self.ros, 'publish', side_effect=InterruptedError('write outcome unknown')):
            self.start_playback(0., .005)
            self.assert_terminal('error', 0)
        self.assertIn('write outcome unknown', self.player.status()['error'])
        self.assertTrue(self.bundle.state.motion_send_uncertain)
        self.assertTrue(self.bundle.state.motion_blocked)


class TeachingCardTest(unittest.TestCase):
    def test_stop_during_preparation_cancels_before_playback(self):
        import tempfile
        from kuavo_teleop.teach import Player
        with tempfile.TemporaryDirectory() as folder:
            plugin, bundle = self.make(folder)
            player = Player(bundle, folder)
            with self.assertRaisesRegex(RuntimeError, 'playback_cancelled_before_start'):
                player.play(self.record(plugin), prepare=player.stop)
            self.assertFalse(bundle.tracker.active)
            self.assertFalse(bundle.ros1.published)
            self.assertFalse(player.status()['playing'])

    def test_teaching_hint_and_calibration_follow_live_configuration(self):
        import tempfile
        with tempfile.TemporaryDirectory() as folder:
            plugin, bundle = self.make(folder)
            control = plugin.adapter.control
            self.assertIn("X+A", plugin.adapter.info()["teleop_hint"])
            control.session.require_chord = False
            self.assertNotIn("X+A", plugin.adapter.info()["teleop_hint"])
            # Without the teleop card the teaching card offers nothing to run.
            plugin.adapter.control = None
            bundle.plugins = [plugin]
            self.assertFalse(plugin.adapter.info()["can_prepare"])
            self.assertEqual(plugin.adapter.info()["dependency_error"],
                             'teaching_playback_requires_explicit_live_teleop')

    def test_trial_preview_cannot_run_a_saved_asset_for_the_same_clip(self):
        import tempfile
        with tempfile.TemporaryDirectory() as folder:
            plugin, bundle = self.make(folder)
            name = self.record(plugin)
            draft = self.trial(plugin, name)
            saved = plugin.dispatch("save", {"draft_id": draft["id"], "name": "示教",
                "conditions": "路径畅通", "effect_confirmed": True})
            next_draft = plugin.dispatch("new", {"filename": name})
            preview = plugin.dispatch("trial", {"draft_id": next_draft["id"]})
            count = len(bundle.ros1.published)
            result = plugin.dispatch("run", {"asset_id": saved["asset_id"], "execute": True,
                "preview_id": preview["preview_id"], "workspace_clear": True, "take_control": True})
            self.assertIn("teaching_preview_mismatch_or_expired", result["error"])
            self.assertEqual(len(bundle.ros1.published), count)

    def test_replay_rejects_bad_clip_before_preparing_basearm(self):
        import tempfile
        with tempfile.TemporaryDirectory() as folder:
            plugin, bundle = self.make(folder)
            control = plugin.adapter.control
            with patch.object(control._executor, "prepare") as prepare:
                for binding, end, reason in (({"model_sha256": "different"}, 0., "recording_model_changed"),
                                              ({"model_sha256": "test-sha"}, 9., "recording_arm_outside_runtime_limits")):
                    plugin.recorder.start({"binding": binding})
                    plugin.recorder.append([0.] * 14, [0., 0.])
                    plugin.recorder.append([end] * 14, [0., 0.])
                    name = plugin.recorder.stop()["file"]
                    self.assertIn(reason, control.dispatch("play", {"filename": name, "confirm": True})["error"])
                    with self.assertRaisesRegex(ValueError, reason):
                        plugin.adapter.play(name, {})
                prepare.assert_not_called()
                self.assertFalse(bundle.tracker.active)
                self.assertFalse(bundle.ros1.published)

    def test_both_cards_report_active_playback_and_reject_preparation(self):
        import tempfile
        with tempfile.TemporaryDirectory() as folder:
            plugin, bundle = self.make(folder)
            control = plugin.adapter.control
            name = self.record(plugin)
            path = Path(folder) / name
            lines = [json.loads(line) for line in path.read_text().splitlines()]
            lines[1]['t_ns'] = 0
            lines[2]['t_ns'] = lines[-1]['duration_ns'] = 100_000_000_000
            path.write_text('\n'.join(json.dumps(line) for line in lines)+'\n')
            draft = plugin.dispatch('new', {'filename': name})
            try:
                result = control.dispatch('play', {'filename': name, 'confirm': True})
                control.response_sent(result['action_id'])
                info = plugin.dispatch('info', {})
                self.assertTrue(info['busy'])
                self.assertFalse(info['can_prepare'])
                self.assertFalse(info['can_record'])
                checks = {c['id']: c for c in plugin.dispatch('check', {})['checks']}
                self.assertFalse(checks['control']['ok'])
                before = len(bundle.ros1.published)
                self.assertIn('stop_teleop_grips_before_playback', plugin.dispatch('trial', {'draft_id': draft['id']})['error'])
                self.assertEqual(len(bundle.ros1.published), before)
            finally:
                control.stop()
            preview = plugin.dispatch('trial', {'draft_id': draft['id']})
            result = plugin.dispatch('trial', {'draft_id': draft['id'], 'execute': True,
                'preview_id': preview['preview_id'], 'workspace_clear': True, 'take_control': True})
            plugin.response_sent(result['action_id'])
            try:
                before = len(bundle.ros1.published)
                for action in ('record_start', 'play', 'start'):
                    self.assertEqual(control.dispatch(action, {'filename': name, 'confirm': True})['error'], 'robot_busy_wait_for_completion')
                self.assertEqual(len(bundle.ros1.published), before)
            finally:
                plugin.stop()

    def test_preview_and_execution_use_one_verified_recording_snapshot(self):
        import tempfile
        from kuavo_teleop.teaching import read_recording_bytes
        with tempfile.TemporaryDirectory() as folder:
            plugin, bundle = self.make(folder)
            name = self.record(plugin)
            draft = plugin.dispatch('new', {'filename': name})
            with patch('kuavo_teleop.teaching.read_recording_bytes', wraps=read_recording_bytes) as read:
                preview = plugin.adapter.play(name, {'execute': False})
                self.assertEqual(read.call_count, 1)
            prepare = plugin.adapter.control._executor.prepare
            def replace_after_check():
                result = prepare()
                path = Path(folder)/name
                path.write_text(path.read_text().replace('0.01', '0.02'))
                return result
            with patch.object(plugin.adapter.control._executor, 'prepare', side_effect=replace_after_check):
                result = plugin.adapter.play(name, {'execute': True, 'preview_id': preview['preview_id'],
                    'workspace_clear': True, 'take_control': True})
                plugin.response_sent(result['action_id'])
                plugin.adapter.player._thread.join(2)
            self.assertEqual(plugin.adapter.player.status()['status'], 'completed')
            commands = [math.radians(p[2]['position'][0]) for p in bundle.ros1.published]
            self.assertAlmostEqual(commands[-1], .01)
    def make(self, folder):
        from kuavo_teleop.teaching import KuavoTeachingPlugin
        bundle = FakeBundle([0.] * 20)
        control = KuavoTeleopPlugin({'mode': 'live', 'live': {'recording_dir': folder}},
                                   'test', None, bundle=bundle)
        bundle.plugins = [control]
        plugin = KuavoTeachingPlugin({}, "test", None, bundle=bundle, control=control)
        bundle.plugins.append(plugin)
        return plugin, bundle

    def record(self, plugin):
        plugin.recorder.start({})
        plugin.recorder.append([0.] * 14, [0., 0.])
        plugin.recorder.append([.01] * 14, [0., 0.])
        return plugin.recorder.stop()["file"]

    def trial(self, plugin, name):
        draft = plugin.dispatch("new", {"filename": name})
        self.assertNotIn('error', draft)
        args = {'draft_id': draft['id']}
        preview = plugin.dispatch('trial', args)
        self.assertFalse(preview['executed'])
        result = plugin.dispatch('trial', dict(args, execute=True, preview_id=preview['preview_id'],
                                               workspace_clear=True, take_control=True))
        self.assertEqual(result['state'], 'running')
        plugin.response_sent(result['action_id'])
        plugin.workbench.observer.join(3)
        self.assertEqual(plugin.workbench.draft['trial']['status'], 'completed')
        return draft

    def test_card_uses_the_same_workbench_and_public_actions_as_g1(self):
        import tempfile
        from kuavo_teleop.teaching import KuavoTeachingAdapter
        with tempfile.TemporaryDirectory() as folder:
            plugin, bundle = self.make(folder)
            from common.skill_workbench import TeachingPlugin
            schema = plugin.get_tool()['inputSchema']
            public = schema['x-action-params']
            self.assertEqual(set(public), {'start', 'info', 'preview', 'run', 'stop', 'import', 'export'})
            self.assertEqual(schema['properties']['speed_scale']['default'], 1.)
            for action in ('preview', 'run'):
                self.assertIn('speed_scale', public[action]['params'])
                self.assertNotIn('speed_scale', public[action]['required'])
            self.assertEqual(schema['x-workbench']['protocol'], 'motus.workbench/1')
            self.assertEqual(schema['x-workbench']['entry'], 'ui')
            self.assertIn({'const': 'ui', 'title': '录制技能'}, schema['properties']['action']['oneOf'])
            ui = plugin.dispatch('ui', {})
            self.assertEqual(ui['html'], TeachingPlugin(KuavoTeachingAdapter(bundle, plugin.recorder, plugin.adapter.control),
                                                       folder, 'reference').dispatch('ui', {})['html'])
            info = plugin.dispatch('info', {})
            self.assertEqual([g['count'] for g in info['presentation']['joint_groups']], [7, 7])
            self.assertEqual(bundle.ros1.published, [])

    def test_trial_save_preview_and_run_complete_on_the_same_action(self):
        import tempfile
        with tempfile.TemporaryDirectory() as folder:
            plugin, bundle = self.make(folder)
            name = self.record(plugin)
            draft = self.trial(plugin, name)
            saved = plugin.dispatch('save', {'draft_id': draft['id'], 'name': '抬手',
                'conditions': '周围清空', 'effect_confirmed': True})
            self.assertIn('skill', saved)
            count = len(bundle.ros1.published)
            asset_filename = saved['asset_id'] + '.json'
            invalid = plugin.dispatch('preview', {'asset_id': '../' + asset_filename})
            self.assertEqual(invalid['state'], 'error')
            self.assertIn('invalid_teaching_asset_id', invalid['error'])
            preview = plugin.dispatch('preview', {'asset_id': asset_filename})
            self.assertEqual(len(bundle.ros1.published), count)
            self.assertTrue(preview['confirmation_required'])
            self.assertEqual(preview['asset_id'], saved['asset_id'])
            self.assertEqual(preview['execution_arguments']['asset_id'], saved['asset_id'])
            rejected = plugin.dispatch('run', {'asset_id': asset_filename, 'execute': True,
                'preview_id': 'wrong', 'workspace_clear': True, 'take_control': True})
            self.assertEqual(rejected['state'], 'error')
            self.assertIn('teaching_preview_mismatch_or_expired', rejected['error'])
            self.assertEqual(len(bundle.ros1.published), count)
            result = plugin.dispatch('run', {'asset_id': asset_filename, 'execute': True,
                'preview_id': preview['preview_id'], 'workspace_clear': True, 'take_control': True})
            self.assertEqual(result['state'], 'running')
            plugin.response_sent(result['action_id'])
            plugin.workbench.observer.join(3)
            self.assertEqual(plugin.dispatch('info', {})['last_run']['action_id'], result['action_id'])
            self.assertEqual(plugin.dispatch('info', {})['last_run']['status'], 'completed')
            self.assertFalse(bundle.tracker.active)
            plugin.stop()

    def test_teaching_speed_is_bound_to_preview_and_forwarded_to_playback(self):
        import tempfile
        with tempfile.TemporaryDirectory() as folder:
            plugin, bundle = self.make(folder)
            draft = self.trial(plugin, self.record(plugin))
            saved = plugin.dispatch('save', {'draft_id': draft['id'], 'name': '变速',
                'conditions': '路径畅通', 'effect_confirmed': True})
            for scale in (.5, 1., 2.):
                with self.subTest(scale=scale):
                    args = {'asset_id': saved['asset_id'], 'speed_scale': scale}
                    preview = plugin.dispatch('preview', args)
                    self.assertFalse(preview['executed'])
                    self.assertEqual(preview['speed_scale'], scale)
                    execution = dict(preview['execution_arguments'], workspace_clear=True, take_control=True)
                    self.assertEqual(execution['speed_scale'], scale)
                    count = len(bundle.ros1.published)
                    wrong = plugin.dispatch('run', dict(execution, speed_scale=2. if scale != 2. else .5))
                    self.assertEqual(wrong['state'], 'error')
                    self.assertIn('teaching_preview_mismatch_or_expired', wrong['error'])
                    self.assertEqual(len(bundle.ros1.published), count)
                    result = plugin.dispatch('run', execution)
                    self.assertEqual(result['speed_scale'], scale)
                    plugin.response_sent(result['action_id'])
                    plugin.workbench.observer.join(3)
                    self.assertEqual(plugin.dispatch('info', {})['last_run']['status'], 'completed')
            self.assertEqual(plugin.dispatch('preview', {'asset_id': saved['asset_id']})['speed_scale'], 1.)

    def test_teaching_invalid_speed_rejected_before_accessing_robot_and_hidden_speed_ignored(self):
        import tempfile
        with tempfile.TemporaryDirectory() as folder:
            plugin, bundle = self.make(folder)
            with patch.object(plugin.adapter, 'info', side_effect=AssertionError('robot accessed')):
                for value in (True, '2', None, 0, .49, 2.01, float('nan'), float('inf')):
                    for action in ('preview', 'run'):
                        result = plugin.dispatch(action, {'asset_id': 'a' * 32, 'speed_scale': value})
                        self.assertIn('invalid_speed_scale', result['error'])
                self.assertEqual(plugin.dispatch('start', {'speed_scale': 'stale'})['state'], 'ready')
            self.assertNotIn('error', plugin.dispatch('info', {'speed_scale': 'stale'}))
            self.assertEqual(plugin.dispatch('stop', {'speed_scale': 'stale'})['state'], 'idle')
            self.assertEqual(bundle.ros1.published, [])

    def test_preview_only_control_rejects_teaching_playback(self):
        import tempfile
        with tempfile.TemporaryDirectory() as folder:
            plugin, bundle = self.make(folder)
            name = self.record(plugin)
            control = types.SimpleNamespace(PREFIX='teleop_control', mode='preview',
                motion_ready=False, _generation=0,
                session=types.SimpleNamespace(server_epoch=0, run_id=0),
                dispatch=lambda action, args: {'state': 'idle'})
            bundle.plugins = [control]
            plugin.adapter.control = control
            for execute in (False, True):
                with self.assertRaisesRegex(ValueError, 'teaching_playback_requires_explicit_live_teleop'):
                    plugin.adapter.play(name, {'execute': execute, 'preview_id': 'unavailable',
                        'workspace_clear': True, 'take_control': True})
            self.assertEqual(bundle.ros1.published, [])

    def test_run_and_trial_require_a_loaded_live_control_even_after_confirmation(self):
        import tempfile
        with tempfile.TemporaryDirectory() as folder:
            plugin, bundle = self.make(folder)
            name = self.record(plugin)
            draft = self.trial(plugin, name)
            saved = plugin.dispatch('save', {'draft_id': draft['id'], 'name': '测试',
                'conditions': '路径畅通', 'effect_confirmed': True})
            draft = plugin.dispatch('new', {'filename': name})
            bundle.ros1.published.clear()
            bundle.start_motion = Mock(side_effect=AssertionError('must not prepare BaseArm'))
            for mode in (None, 'preview', 'live_without_executor'):
                with self.subTest(mode=mode):
                    bundle.plugins = [plugin]
                    plugin.adapter.control = None
                    if mode is not None:
                        plugin.adapter.control = types.SimpleNamespace(PREFIX='teleop_control',
                            mode='live' if mode == 'live_without_executor' else mode,
                            motion_ready=False, _generation=0,
                            session=types.SimpleNamespace(server_epoch=0, run_id=0),
                            dispatch=lambda action, args: {'state': 'idle'})
                        bundle.plugins.append(plugin.adapter.control)
                    for preview_action, action, args in (
                            ('preview', 'run', {'asset_id': saved['asset_id']}),
                            ('trial', 'trial', {'draft_id': draft['id']})):
                        preview = plugin.dispatch(preview_action, args)
                        self.assertEqual(preview['error'], 'teaching_playback_requires_explicit_live_teleop')
                        result = plugin.dispatch(action, dict(args, execute=True,
                            preview_id='unavailable', workspace_clear=True, take_control=True))
                        self.assertEqual(result['state'], 'error')
                        self.assertEqual(result['error'], 'teaching_playback_requires_explicit_live_teleop')
                        self.assertFalse(plugin.adapter.player.status()['playing'])
                        self.assertFalse(bundle.tracker.active)
                        self.assertEqual(bundle.ros1.published, [])
            bundle.start_motion.assert_not_called()

    def test_http_trial_reply_confirms_playback_and_allows_save(self):
        import io
        import tempfile
        from email.message import Message
        with tempfile.TemporaryDirectory() as folder:
            plugin, bundle = self.make(folder)
            name = self.record(plugin)
            draft = plugin.dispatch('new', {'filename': name})
            preview = plugin.dispatch('trial', {'draft_id': draft['id']})

            # Exercise the real bundle response hook without importing ROS.
            tree = ast.parse((DRIVER / 'device.py').read_text())
            node = next(n for n in tree.body if isinstance(n, ast.ClassDef)
                        and n.name == 'KuavoBundle')
            node.body = [method for method in node.body if isinstance(method, ast.FunctionDef)
                         and method.name == 'action_response_sent']
            namespace = {'_safe_log': str}
            exec(compile(ast.Module(body=[node], type_ignores=[]), str(DRIVER / 'device.py'), 'exec'), namespace)
            bundle.action_response_sent = types.MethodType(
                namespace['KuavoBundle'].action_response_sent, bundle)
            bundle.dispatch = lambda tool, args: plugin.dispatch(
                args['action'], {key: value for key, value in args.items() if key != 'action'})

            spec = importlib.util.spec_from_file_location('kuavo_http_test', DRIVER / 'main.py')
            main = importlib.util.module_from_spec(spec)
            with patch.dict(sys.modules, {'yaml': types.ModuleType('yaml')}):
                spec.loader.exec_module(main)
            main._bundle = bundle
            arguments = {'action': 'trial', 'draft_id': draft['id'], 'execute': True,
                         'preview_id': preview['preview_id'], 'workspace_clear': True,
                         'take_control': True}
            body = json.dumps({'jsonrpc': '2.0', 'id': 1, 'method': 'tools/call',
                               'params': {'name': 'kuavo5w_teaching',
                                          'arguments': arguments}}).encode()
            handler_class = main._handler()
            handler = handler_class.__new__(handler_class)
            handler.client_address = ('127.0.0.1', 12345)
            handler.server = types.SimpleNamespace(server_port=15749)
            handler.path = '/mcp'
            handler.headers = Message()
            handler.headers.add_header('Host', 'localhost:15749')
            handler.headers.add_header('Content-Length', str(len(body)))
            handler.rfile, handler.wfile = io.BytesIO(body), io.BytesIO()
            handler.send_response = lambda status: None
            handler.send_header = lambda *args: None
            handler.end_headers = lambda: None
            handler.do_POST()
            response = json.loads(handler.wfile.getvalue())
            result = json.loads(response['result']['content'][0]['text'])
            self.assertEqual(result['status'], 'running')
            plugin.workbench.observer.join(3)
            self.assertEqual(plugin.workbench.draft['trial']['status'], 'completed')
            self.assertIsNone(plugin.workbench.draft['trial']['result']['reason'])
            saved = plugin.dispatch('save', {'draft_id': draft['id'], 'name': '双臂测试',
                                             'conditions': '活动范围清空',
                                             'effect_confirmed': True})
            self.assertIn('skill', saved)

    def test_trial_refuses_missing_confirmation_and_mistyped_token(self):
        import tempfile
        with tempfile.TemporaryDirectory() as folder:
            plugin, bundle = self.make(folder)
            draft = plugin.dispatch('new', {'filename': self.record(plugin)})
            args = {'draft_id': draft['id']}
            preview = plugin.dispatch('trial', args)
            for extra in ({'preview_id': 'mistyped', 'workspace_clear': True, 'take_control': True},
                          {'preview_id': preview['preview_id'], 'workspace_clear': False, 'take_control': True}):
                result = plugin.dispatch('trial', dict(args, execute=True, **extra))
                self.assertEqual(result['state'], 'error')
                self.assertEqual(bundle.ros1.published, [])

    def test_editing_a_recording_invalidates_the_preview(self):
        import tempfile
        with tempfile.TemporaryDirectory() as folder:
            plugin, bundle = self.make(folder)
            name = self.record(plugin)
            draft = plugin.dispatch('new', {'filename': name})
            args = {'draft_id': draft['id']}
            preview = plugin.dispatch('trial', args)
            path = Path(folder)/name
            path.write_text(path.read_text().replace('0.01', '0.02'))
            result = plugin.dispatch('trial', dict(args, execute=True, preview_id=preview['preview_id'],
                                                   workspace_clear=True, take_control=True))
            self.assertEqual(result['state'], 'error')
            self.assertEqual(bundle.ros1.published, [])

    def test_incomplete_or_external_recordings_are_rejected(self):
        import tempfile
        with tempfile.TemporaryDirectory() as folder:
            plugin, bundle = self.make(folder)
            name = self.record(plugin)
            path = Path(folder)/name
            path.write_text('\n'.join(path.read_text().splitlines()[:-1]))
            for filename in (name, '../outside.jsonl'):
                result = plugin.dispatch('new', {'filename': filename})
                self.assertEqual(result['state'], 'error')
            self.assertEqual(bundle.ros1.published, [])

    def test_import_and_export_preserve_the_recording_and_require_a_trial(self):
        import tempfile
        with tempfile.TemporaryDirectory() as folder:
            plugin, _ = self.make(folder)
            draft = self.trial(plugin, self.record(plugin))
            saved = plugin.dispatch('save', {'draft_id': draft['id'], 'name': '抬手',
                'conditions': '路径畅通', 'effect_confirmed': True})
            exported = plugin.dispatch('export', {'asset_id': saved['asset_id'] + '.json'})
            self.assertTrue(Path(exported['path']).is_file())
            # Import into another local asset directory, as on a second robot.
            other, bundle = self.make(str(Path(folder)/'second'))
            imported = other.dispatch('import', {'package': exported['path']})
            self.assertTrue(imported['requires_local_trial'])
            self.assertIsNone(imported['draft']['trial'])
            self.assertEqual(bundle.ros1.published, [])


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
    def test_failed_bus_close_is_detached_and_retried_before_restart(self):
        buses = []
        class Bus:
            def __init__(self, *args):
                self.stuck = True
                self.calls = 0
                buses.append(self)
            def start(self): pass
            def status(self): return {'state': 'running'}
            def close(self):
                self.calls += 1
                if self.stuck:
                    raise RuntimeError('teleop_transport_stop_timeout')
        plugin = self.make(Bus)
        plugin.dispatch('start', {'input_topic': '/teleop/command'})
        first = buses[0]
        self.assertEqual(plugin.dispatch('stop', {})['error'], 'teleop_transport_stop_timeout')
        self.assertIsNone(plugin._bus)
        self.assertIs(plugin._retired_bus, first)
        self.assertTrue(plugin.dispatch('info', {})['cleanup_pending'])
        self.assertEqual(plugin.dispatch('start', {'input_topic': '/teleop/command'})['error'],
                         'teleop_transport_stop_timeout')
        self.assertEqual(len(buses), 1)
        first.stuck = False
        self.assertNotIn('error', plugin.dispatch('start', {'input_topic': '/new'}))
        self.assertEqual(len(buses), 2)
        self.assertIsNone(plugin._retired_bus)
        self.assertFalse(plugin.dispatch('info', {})['cleanup_pending'])
        buses[1].stuck = False
        plugin.stop()

    def test_unadvertised_control_actions_cannot_prepare_or_calibrate(self):
        for mode in ('preview', 'live'):
            for require_chord in (False, True):
                with self.subTest(mode=mode, require_chord=require_chord):
                    executor = Mock()
                    plugin = KuavoTeleopPlugin({'mode': mode, 'live': {'require_chord': require_chord}},
                        'test', None, bundle=FakeBundle([0.] * 20),
                        executor_factory=lambda *args: executor)
                    with patch.object(plugin.session, '_confirm') as calibrate:
                        for action in ('prepare', 'calibrate'):
                            self.assertNotIn(action, plugin.get_tool()['inputSchema']['properties']['action']['enum'])
                            self.assertNotIn(action, plugin.get_tool()['inputSchema']['x-action-params'])
                            self.assertEqual(plugin.dispatch(action, {'confirm': True})['error'],
                                             'unsupported_teleop_action')
                        executor.prepare.assert_not_called()
                        calibrate.assert_not_called()

    def test_play_requires_boolean_true_before_entering_playback(self):
        plugin = KuavoTeleopPlugin({}, 'test', None)
        with patch.object(plugin, '_play', return_value={'state': 'playing'}) as play:
            invalid = [{}, *({'confirm': value} for value in
                (False, None, 0, 1, 1., -1, 'true', 'false', [], [True], {}, {'confirm': True}))]
            for args in invalid:
                with self.subTest(args=args):
                    result = plugin.dispatch('play', dict(args, filename='clip.jsonl', speed_scale=2.))
                    self.assertEqual(result['state'], 'error')
                    self.assertEqual(result['error'], 'play_requires_explicit_confirmation')
            play.assert_not_called()
            self.assertEqual(plugin.dispatch('play', {'filename': 'clip.jsonl',
                'speed_scale': 2., 'confirm': True}), {'state': 'playing'})
            play.assert_called_once_with('clip.jsonl', 2.)
        # Canvas may retain the confirmation value when changing actions.
        self.assertEqual(plugin.dispatch('info', {'confirm': False})['state'], 'idle')
        self.assertEqual(plugin.dispatch('stop', {'confirm': False})['state'], 'idle')

    def test_inspect_and_start_difference_only_read_local_regular_recordings(self):
        import tempfile
        from kuavo_teleop.teach import Recorder, list_recordings, latest_recording
        with tempfile.TemporaryDirectory() as folder:
            store = Path(folder) / 'recordings'
            bundle = FakeBundle([0.] * 20)
            rec = bundle.teleop_recorder = Recorder(store)
            rec.start({'created_unix': 1})
            rec.append([0.] * 14, [0., 0.])
            rec.append([.01] * 14, [0., 0.])
            name = rec.stop()['file']
            outside = Path(folder) / 'outside.jsonl'
            outside.write_bytes((store / name).read_bytes())
            link = store / 'kuavo5w-link.jsonl'
            link.symlink_to(outside)
            (store / 'kuavo5w-dangling.jsonl').symlink_to(Path(folder) / 'missing.jsonl')
            (store / 'kuavo5w-directory.jsonl').mkdir()
            plugin = KuavoTeleopPlugin({'mode': 'preview'}, 'test', None, bundle=bundle)
            for action in ('inspect', 'start_difference'):
                for filename in ('../outside.jsonl', '../outside', str(outside), './' + name,
                                 'nested/' + name, link.name, 'kuavo5w-dangling.jsonl',
                                 'kuavo5w-directory.jsonl', 123):
                    with self.subTest(action=action, filename=filename):
                        result = plugin.dispatch(action, {'filename': filename})
                        self.assertEqual(result['state'], 'error')
                        self.assertIn('invalid_recording_', result['error'])
                for filename in (name, name[:-6]):
                    result = plugin.dispatch(action, {'filename': filename})
                    self.assertNotIn('error', result)
                    self.assertEqual(result['file'], name)
            self.assertEqual([r['file'] for r in list_recordings(store)], [name])
            self.assertEqual(latest_recording(store), name)
            self.assertEqual(bundle.ros1.published, [])

    def make(self, factory=None):
        return KuavoTeleopPlugin({}, "test", None, bus_factory=factory)

    def test_default_preview_start_never_prepares_robot_control(self):
        import tempfile
        class Bus:
            def __init__(self, *args): pass
            def start(self): pass
            def close(self): pass
            def status(self): return {'state': 'running'}
        with tempfile.TemporaryDirectory() as folder:
            bundle = FakeBundle([0.] * 20)
            factory = Mock()
            plugin = KuavoTeleopPlugin({'live': {'recording_dir': folder}}, 'test', None,
                                       bundle=bundle, bus_factory=Bus, executor_factory=factory)
            result = plugin.dispatch('start', {'input_topic': '/teleop/command'})
            self.assertEqual(result['mode'], 'preview')
            self.assertFalse(result['actuation_enabled'])
            self.assertTrue(result['require_chord'])
            factory.assert_not_called()
            self.assertEqual(bundle.ros1.published, [])
            plugin.stop()

    def test_live_defaults_to_chord_confirmation_before_dual_grip_commands(self):
        import tempfile
        with tempfile.TemporaryDirectory() as folder:
            bundle = FakeBundle([0.] * 20)
            plugin = KuavoTeleopPlugin({'mode': 'live', 'live': {'recording_dir': folder}},
                                       'test', None, bundle=bundle)
            clock = VirtualClock()
            session = plugin.session
            session.clock, session.clock_id = clock, 'offline-demo'
            session.start('/teleop/command')
            sequence = 0
            def send(**options):
                nonlocal sequence
                sequence += 1
                clock.now += 50_000_000
                self.assertTrue(session.receive(sample(sequence, clock.now, **options)))
                session.step()
                preview, engaged = session.output()
                with patch('kuavo_teleop.live.time.monotonic_ns', clock):
                    plugin._executor.tick(preview, engaged)
            for _ in range(5):
                send(grip=1.)
            self.assertFalse(session.engaged)
            self.assertIsNone(session.anchor)
            self.assertEqual(bundle.ros1.published, [])
            for _ in range(22):
                send(confirm=True)
            self.assertIsNotNone(session.anchor)
            self.assertEqual(bundle.ros1.published, [])
            send()
            send(grip=1.)
            self.assertTrue(session.engaged)
            self.assertTrue(bundle.ros1.published)
            self.assertTrue(all(item[0] == '/kuavo_arm_traj' for item in bundle.ros1.published))
            plugin.stop()

    def test_invalid_chord_config_reports_error_without_constructing_executor(self):
        for config in ([], {'require_chord': 'false'}, {'require_chord': 0}):
            with self.subTest(config=config):
                factory = Mock()
                plugin = KuavoTeleopPlugin({'mode': 'live', 'live': config}, 'test', None,
                                           executor_factory=factory)
                result = plugin.dispatch('start', {'input_topic': '/teleop/command'})
                self.assertEqual(result['state'], 'error')
                self.assertTrue(plugin.session.require_chord)
                factory.assert_not_called()

    def test_live_without_bundle_reports_an_error_instead_of_raising(self):
        plugin = KuavoTeleopPlugin({"mode": "live"}, "test", None)
        self.assertTrue(plugin.get_tool()["inputSchema"]["x-is-dangerous"])
        result = plugin.dispatch("start", {"input_topic": "/teleop/command"})
        self.assertEqual(result["state"], "error")
        self.assertIn("live_output_requires_the_robot_bundle", result["error"])
        self.assertEqual(plugin.dispatch("info", {})["mode"], "preview")

    def test_the_card_face_matches_the_g1_teleop_control_card(self):
        plugin = KuavoTeleopPlugin({}, "test", None)
        tool = plugin.get_tool()
        self.assertEqual(tool["inputSchema"]["properties"]["action"]["enum"],
                         ["info", "config", "start", "stop", "record_start", "record_stop",
                          "recordings", "inspect", "start_difference", "play", "action_status"])
        self.assertIn("filename", tool["inputSchema"]["properties"])
        self.assertIn("usage_guide", tool["configSchema"]["properties"])
        from kuavo_teleop.teach import COMPLETION_TIMEOUT
        self.assertEqual(tool["inputSchema"]["x-completion"], {"actions": ["play"], "timeout": COMPLETION_TIMEOUT})
        self.assertEqual(tool['inputSchema']['x-action-params']['play']['params'], ['filename', 'speed_scale', 'confirm'])
        self.assertEqual(tool['inputSchema']['x-action-params']['play']['required'], ['confirm'])
        self.assertEqual(tool['inputSchema']['properties']['confirm']['type'], 'boolean')
        self.assertIs(tool['inputSchema']['properties']['confirm']['default'], False)
        for action, params in tool['inputSchema']['x-action-params'].items():
            if action != 'play':
                self.assertNotIn('confirm', params.get('required', []))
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

    def _bundle_factory_without_ros(self):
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
                         "LowerBodyPlugin", "HeadPlugin", "ControlledSpatialPlugin", "SpatialMap", "BaseServo",
                         "HeadGesturePlugin", "ArmGesturePlugin", "HeadServo", "BootRemote", "ChassisCoordinator")
        namespace = {name: Inert for name in collaborators}
        namespace['UpperVelocityBridge'] = type('InertVelocityBridge', (Inert,), {
            'request_return': lambda self, *args: None,
        })
        namespace.update(SENSOR_CARDS=(), PERIPHERAL_CARDS=())
        tree = ast.parse((DRIVER / "device.py").read_text())
        node = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == "KuavoBundle")
        node.body = [method for method in node.body if isinstance(method, ast.FunctionDef)
                     and method.name in ("__init__", "get_all_tools", "dispatch")]
        code = compile(ast.Module(body=[node], type_ignores=[]), str(DRIVER / "device.py"), "exec",
                       flags=__future__.annotations.compiler_flag)
        exec(code, namespace)
        ros1 = types.SimpleNamespace(advertise=lambda *args: None)
        return namespace['KuavoBundle'], ros1

    def test_teaching_only_configuration_cannot_execute_a_recording(self):
        import tempfile
        bundle_type, ros1 = self._bundle_factory_without_ros()
        for config_key, explicit_disabled in (('kuavo5w_teaching', False), ('kuavo5w_teaching', True)):
            with self.subTest(config_key=config_key, explicit_disabled=explicit_disabled), tempfile.TemporaryDirectory() as folder:
                plugins = {config_key: {'enabled': True, 'recording_dir': folder}}
                if explicit_disabled:
                    plugins['teleop_control'] = {'enabled': False}
                bundle = bundle_type({'plugins': plugins}, 'test', ros1, None)
                self.assertEqual([t['name'] for t in bundle.get_all_tools()], ['kuavo5w_teaching'])
                bundle.sensors, bundle.ros1 = FakeSensors([0.] * 20), FakeROS1()
                bundle.state, bundle.tracker = FakeState(), FakeTracker()
                bundle.start_motion = Mock(side_effect=AssertionError('must not prepare BaseArm'))
                plugin = next(p for p in bundle.plugins if p.PREFIX == 'kuavo5w_teaching')
                self.assertIsNone(plugin.adapter.control)
                info = plugin.dispatch('info', {})
                self.assertFalse(info['motion_available'])
                self.assertEqual(info['dependency_error'], 'teaching_playback_requires_explicit_live_teleop')
                plugin.recorder.start({})
                plugin.recorder.append([0.] * 14, [0., 0.])
                plugin.recorder.append([.01] * 14, [0., 0.])
                name = plugin.recorder.stop()['file']
                draft = plugin.dispatch('new', {'filename': name})
                args = {'draft_id': draft['id']}
                preview = plugin.dispatch('trial', args)
                self.assertEqual(preview['error'], 'teaching_playback_requires_explicit_live_teleop')
                result = plugin.dispatch('trial', dict(args, execute=True,
                    preview_id='unavailable', workspace_clear=True, take_control=True))
                self.assertEqual(result['error'], 'teaching_playback_requires_explicit_live_teleop')
                bundle.start_motion.assert_not_called()
                self.assertEqual(bundle.ros1.published, [])
                self.assertFalse(bundle.tracker.active)

    def test_real_bundle_discovers_the_card_without_ros_or_vendor_imports(self):
        bundle_type, ros1 = self._bundle_factory_without_ros()
        bundle = bundle_type({"plugins": {"teleop_control": {"enabled": True, "mode": "preview"}}}, "test", ros1, None)
        self.assertEqual([t["name"] for t in bundle.get_all_tools()],
                         ["teleop_control", "kuavo5w_teaching"])
        self.assertEqual(bundle.dispatch("teleop_control", {"action": "info"})["state"], "idle")
        teleop = next(t for t in bundle.plugins if t.PREFIX == "teleop_control")
        self.assertFalse(teleop.session.running)
        self.assertEqual(bundle.dispatch("teleop_control", {"action": "stop"})["state"], "idle")
        self.assertIn('playback_requires_explicit_live_teleop',
                      bundle.dispatch('teleop_control', {'action': 'play', 'filename': 'clip.jsonl', 'confirm': True})['error'])
        enabled_without_mode = bundle_type(
            {"plugins": {"teleop_control": {"enabled": True}}}, "test", ros1, None)
        self.assertEqual(enabled_without_mode.dispatch('teleop_control', {'action': 'info'})['mode'], 'preview')
        self.assertIn('playback_requires_explicit_live_teleop',
                      enabled_without_mode.dispatch('teleop_control', {'action': 'play', 'confirm': True})['error'])
        old_config = bundle_type({"plugins": {"arm": {"enabled": True}}}, "test", ros1, None)
        self.assertNotIn('teleop_control', [t['name'] for t in old_config.get_all_tools()])
        self.assertNotIn('kuavo5w_teaching', [t['name'] for t in old_config.get_all_tools()])
        no_plugins = bundle_type({}, "test", ros1, None)
        self.assertFalse(no_plugins._teleop_loaded)
        self.assertFalse(no_plugins._teaching_loaded)
        with self.assertRaisesRegex(ValueError, 'plugins.teleop_control.enabled must be a YAML boolean'):
            bundle_type({"plugins": {"teleop_control": {"enabled": "false"}}}, "test", ros1, None)
        disabled = bundle_type({"plugins": {"teleop_control": {"enabled": False}}}, "test", ros1, None)
        self.assertEqual(disabled.get_all_tools(), [])


class WireAndOfflineTest(unittest.TestCase):
    def test_preview_requires_external_dds_profile_before_importing_ros(self):
        import os
        env = dict(os.environ, PYTHONPATH=f'{ROOT}:{DRIVER}')
        result = subprocess.run([sys.executable, '-m', 'kuavo_teleop.preview',
            '--dds-profile', '/missing/fleet-profile.xml'], env=env, cwd=ROOT,
            text=True, capture_output=True, timeout=10)
        self.assertEqual(result.returncode, 1)
        self.assertIn('missing_fleet_dds_profile', result.stderr)
        self.assertNotIn('No module named', result.stderr)
    def test_repeated_tick_failures_are_sampled_and_status_retains_latest_error(self):
        context = types.SimpleNamespace(get_domain_id=lambda: 42)
        session = types.SimpleNamespace(input_topic='/teleop/command', set_execution=Mock(),
                                        operator_grips=lambda: (0., 0.))
        bus = PreviewBus(types.SimpleNamespace(context=context), session, 1)
        def fail(preview, engaged, **kwargs):
            fail.count += 1
            raise RuntimeError(f'write failed sequence {fail.count}')
        fail.count = 0
        bus.executor = types.SimpleNamespace(tick=fail, status=lambda: {'streaming': False})
        with self.assertLogs('kuavo_teleop.transport', level='WARNING') as logs:
            for _ in range(205):
                bus._tick_executor(None, False)
            status = bus.status()
            self.assertEqual(status['tick_error_count'], 205)
            self.assertIn('sequence 205', status['error'])
            self.assertEqual(status['tick_error'], status['error'])
            self.assertEqual(len(logs.records), 3)
            bus.executor.tick = lambda *args, **kwargs: None
            bus._tick_executor(None, False)
            self.assertIsNone(bus.status()['error'])
            self.assertEqual(bus.status()['tick_error_count'], 0)
            bus.executor.tick = fail
            bus._tick_executor(None, False)
        self.assertEqual(len(logs.records), 4)
        self.assertEqual([record.args[0] for record in logs.records], [1, 100, 200, 1])
        self.assertEqual(session.set_execution.call_count, 207)

    def test_kuavo_http_handler_accepts_import_upload_before_mcp_routing(self):
        import io
        import os
        import tempfile
        from email.message import Message
        from common import file_intake

        spec = importlib.util.spec_from_file_location('kuavo_upload_test', DRIVER / 'main.py')
        main = importlib.util.module_from_spec(spec)
        with patch.dict(sys.modules, {'yaml': types.ModuleType('yaml')}):
            spec.loader.exec_module(main)
        boundary = 'kuavo-import-test'
        data = b'example-action-package'
        body = (f'--{boundary}\r\nContent-Disposition: form-data; name="file"; '
                'filename="demo.motus-skill"\r\nContent-Type: application/octet-stream\r\n\r\n').encode()
        body += data + f'\r\n--{boundary}--\r\n'.encode()
        handler_class = main._handler()
        handler = handler_class.__new__(handler_class)
        handler.client_address = ('127.0.0.1', 12345)
        handler.server = types.SimpleNamespace(server_port=15749)
        handler.path = '/file/upload'
        handler.headers = Message()
        handler.headers.add_header('Host', 'localhost:15749')
        handler.headers.add_header('Content-Type', f'multipart/form-data; boundary={boundary}')
        handler.headers.add_header('Content-Length', str(len(body)))
        handler.headers.add_header('X-Access-Token', 'upload-test-token')
        handler.rfile, handler.wfile = io.BytesIO(body), io.BytesIO()
        handler.send_response = lambda status: None
        handler.send_header = lambda *args: None
        handler.end_headers = lambda: None
        with tempfile.TemporaryDirectory() as folder, \
                patch.dict(os.environ, {'ACCESS_TOKEN': 'upload-test-token'}), \
                patch.object(file_intake, 'DEFAULT_BASE_DIR', folder):
            handler.do_POST()
            result = json.loads(handler.wfile.getvalue())
            self.assertTrue(result['ok'])
            self.assertEqual(Path(result['path']).read_bytes(), data)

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
        runner = '''
import builtins
import runpy
import sys
from common.logsafe import LineAtomicStream
original_import = builtins.__import__
def guarded_import(name, *args, **kwargs):
    if name == 'argparse':
        assert isinstance(sys.stdout, LineAtomicStream), 'stdout is not atomic before CLI imports'
        assert isinstance(sys.stderr, LineAtomicStream), 'stderr is not atomic before CLI imports'
    return original_import(name, *args, **kwargs)
builtins.__import__ = guarded_import
sys.argv = ['kuavo_teleop.preview', *sys.argv[1:]]
runpy.run_module('kuavo_teleop.preview', run_name='__main__')
'''
        for options, expected in [(["--help"], 0), (["--duration", "nan"], 2),
                                  (["--status-period", "0"], 2),
                                  (["--input-topic", "/teleop/state"], 2)]:
            with self.subTest(options=options):
                result = subprocess.run([sys.executable, "-c", runner, *options],
                                        env=env, cwd=ROOT, text=True, capture_output=True, timeout=10)
                self.assertEqual(result.returncode, expected, result.stderr)
                self.assertNotIn("ModuleNotFoundError", result.stderr)


class FakeTracker:
    def __init__(self):
        from common.snapshot_archive import CompletionGate
        self.responses = CompletionGate()
        self.lock = threading.RLock()
        self.active = set()
        self.finished = []
        self.next_aid = 0

    def begin(self, channel, tool, notify=True):
        self.next_aid += 1
        self.active.add((channel, self.next_aid))
        self.last_channel = channel
        return (self.next_aid, False)

    def admit(self, channel, action_id):
        if not self.current(channel, action_id):
            raise InterruptedError('motion stopped before admission')
        self.responses.open(action_id)

    def current(self, channel, aid):
        return (channel, aid) in self.active

    def finish(self, channel, aid, tool, state, details=None):
        self.active.discard((channel, aid))
        self.finished.append((channel, aid, tool, state, details))


class FakeSensors:
    def __init__(self, q):
        self.q = list(q)
        self.validated = 0
        self.bounds = [(-3., 3.)] * 14

    def teleop_snapshot(self):
        from kuavo_teleop.model import ARM_NAMES, BODY_NAMES, HEAD_NAMES
        names = (list(BODY_NAMES) + list(ARM_NAMES["left"]) + list(ARM_NAMES["right"])
                 + list(HEAD_NAMES))
        return {"q": list(self.q), "captured_at": time.monotonic(), "capture_ns": time.monotonic_ns(),
                "urdf": URDF_TEXT, "joint_names": names, "model_sha256": "test-sha"}

    def joint_positions(self):
        return (list(self.q), time.monotonic(), time.monotonic_ns())

    def joint_bounds(self, card):
        if card != 'arm':
            raise ValueError('only arms are used by teleop')
        return list(self.bounds)

    def validate_joint_target(self, card, target):
        if card != 'arm' or len(target) != 14:
            raise ValueError("bad target size")
        if any(not low <= value <= high for value, (low, high) in zip(target, self.bounds)):
            raise ValueError('target outside verified arm limits')
        self.validated += 1


class FakeROS1:
    def __init__(self):
        self.published = []
        self.connection = (True, 1)

    def publish(self, topic, message_type, payload):
        self.published.append((topic, message_type, payload))


class FakeState:
    def verify_enable(self):
        return None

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
        self.head_zeroed = 0
        self.teleop_recorder = None

    def control_blocker(self):
        # Mirrors KuavoBundle.control_blocker for the state this fake models.
        return 'robot_control_reconciliation_required' if self.state.motion_send_uncertain else None

    def zero_head(self):
        self.head_zeroed += 1

    def start_motion(self, channel, tool, modes, publish, validate=None, notify=True):
        validate and validate()
        publish()
        aid, _ = self.tracker.begin(channel, tool, notify=notify)
        return (aid, False, 1, time.monotonic(), {'automatic': True, 'mode': 3})


URDF_TEXT = (ROOT / "lejurobot/kuavo5-w/resource/kuavo5w_model.urdf").read_text()


class LiveExecutorTest(unittest.TestCase):
    def test_partial_ik_requires_finite_residuals_inside_the_explicit_limits(self):
        for position, orientation, allowed in ((.04, .2, True), (.081, .2, False),
                (.04, .51, False), (float('nan'), .2, False), (None, .2, False)):
            with self.subTest(position=position, orientation=orientation):
                executor, bundle = self.make()
                executor.baseline()
                preview = self.preview()
                preview['arms']['left'].update(converged=False, target_limited=True,
                    requested_position_error_m=position, requested_orientation_error_rad=orientation)
                executor.tick(preview, True)
                self.assertEqual(len(bundle.ros1.published), int(allowed))
                self.assertEqual(executor.status()['faulted'], not allowed)

    def test_measured_feedback_uses_monotonic_capture_age_not_vendor_sensor_time(self):
        executor, bundle = self.make()
        original = bundle.sensors.teleop_snapshot
        def snapshot():
            value = original()
            value['capture_ns'] = 1_797_303_632_000_000_000  # Vendor wall/cycle domain.
            value['captured_at'] = time.monotonic() - .1
            return value
        bundle.sensors.teleop_snapshot = snapshot
        executor.tick(None, False)
        session = PreviewSession(clock_id='offline-demo')
        session.start('/teleop/command')
        self.assertTrue(session.receive(sample(1, time.monotonic_ns())))
        session.set_execution(executor.status())
        feedback = session.feedback()
        validate_feedback(feedback, instance_id='offline_pico', clock_id='offline-demo', now_ns=time.monotonic_ns())
        self.assertTrue(feedback['visualization']['feedback_fresh'])
        self.assertEqual(len(feedback['visualization']['measured']), 2)
        self.assertGreaterEqual(feedback['visualization']['feedback_age_ms'], 100.)
        self.assertLess(feedback['visualization']['feedback_age_ms'], 750.)
    def test_play_card_forwards_speed_and_rejects_invalid_values_before_prepare(self):
        import tempfile
        from kuavo_teleop.teach import Recorder
        with tempfile.TemporaryDirectory() as folder:
            bundle = FakeBundle([0.] * 20)
            bundle.teleop_recorder = Recorder(folder)
            bundle.teleop_recorder.start({})
            bundle.teleop_recorder.append([0.] * 14, [0., 0.])
            bundle.teleop_recorder.append([0.] * 14, [0., 0.])
            name = bundle.teleop_recorder.stop()['file']
            executor = types.SimpleNamespace(baseline=lambda: None, prepare=Mock(),
                recorder=bundle.teleop_recorder)
            plugin = KuavoTeleopPlugin({'mode': 'live'}, 'test', None, bundle=bundle,
                executor_factory=lambda *args: executor)
            plugin._player = types.SimpleNamespace(play=Mock(return_value={'state': 'playing'}),
                                                   status=lambda: {'playing': False})
            for value in (True, '2', None, 0, .49, 2.01, float('nan'), float('inf')):
                result = plugin.dispatch('play', {'filename': 'clip.jsonl', 'speed_scale': value, 'confirm': True})
                self.assertIn('invalid_speed_scale', result['error'])
            executor.prepare.assert_not_called()
            plugin._player.play.assert_not_called()
            for scale in (.5, 1., 2.):
                plugin.dispatch('play', {'filename': name, 'speed_scale': scale, 'confirm': True})
                plugin._player.play.assert_called_with(name, speed=scale, prepare=executor.prepare)
            plugin.dispatch('play', {'filename': name, 'confirm': True})
            plugin._player.play.assert_called_with(name, speed=1., prepare=executor.prepare)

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

    def test_action_status_checks_the_requested_playback_id(self):
        executor, bundle = self.make()
        plugin = KuavoTeleopPlugin({'mode': 'live'}, 'test', None,
                                   bundle=bundle, executor_factory=lambda *_: executor)
        plugin._player = types.SimpleNamespace(status=lambda: {
            'state': 'idle', 'status': 'completed', 'action_id': 'play-1'})
        self.assertEqual(plugin.dispatch('action_status', {'action_id': 'play-1'})['status'],
                         'completed')
        self.assertEqual(plugin.dispatch('action_status', {'action_id': 'play-2'})['error'],
                         'action_id_not_current')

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
        self.assertNotIn("/robot_head_motion_data", topics)
        arms = next(e for e in bundle.ros1.published if e[0] == "/kuavo_arm_traj")
        self.assertEqual(len(arms[2]["position"]), 14)
        last = [e for e in bundle.ros1.published if e[0] == "/kuavo_arm_traj"][-1]
        self.assertAlmostEqual(last[2]["position"][0], math.degrees(.2), places=3)
        self.assertEqual(bundle.head_zeroed, 0)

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
        executor.tick(None, False, operator_grips=(0., 0.))
        self.assertFalse(bundle.tracker.active)
        self.assertTrue(bundle.tracker.finished)
        self.assertEqual(bundle.tracker.finished[0][4]["reason"], "disengaged")

    def test_head_outside_card_limits_does_not_block_arm_recording_or_move_head(self):
        import tempfile
        from kuavo_teleop.teach import read_recording
        q = [0.] * 20
        q[18], q[19] = .7, .5  # Valid URDF pose, beyond the old ±30°/±25° card limits.
        with tempfile.TemporaryDirectory() as folder:
            executor, bundle = self.make(q, recording_dir=folder)
            self.baseline(executor)
            plugin = KuavoTeleopPlugin({'mode': 'live'}, 'test', None,
                                       bundle=bundle, executor_factory=lambda *_: executor)
            self.assertEqual(plugin.dispatch('record_start', {})['error'],
                             'start_teleop_control_before_recording')
            plugin.session.start('/teleop/command')
            name = plugin.dispatch('record_start', {})['file']
            start = time.monotonic()
            for i in range(4):
                executor.tick(self.preview(head=(3.0, 3.0)), True, now_mono=start + i/30)
            self.assertEqual(executor.status()['published'], 4)
            self.assertIsNone(executor.status()['error'])
            self.assertTrue(all(channel != 'head' for channel, _ in bundle.tracker.active))
            self.assertTrue(all(topic != '/robot_head_motion_data'
                                for topic, _, _ in bundle.ros1.published))
            self.assertEqual(plugin.dispatch('record_stop', {})['frames'], 4)
            _, frames = read_recording(Path(folder)/name)
            self.assertEqual(frames[0]['head'], [.7, .5])

    def test_ik_target_is_projected_into_runtime_arm_limits_and_keeps_streaming(self):
        executor, bundle = self.make()
        bundle.sensors.bounds = [(-.05, .05)] * 14
        self.baseline(executor)
        start = time.monotonic()
        for i in range(20):
            executor.tick(self.preview(.2), True, now_mono=start + i/30)
        status = executor.status()
        self.assertEqual(status['published'], 20)
        self.assertEqual(status['limited_joints'], 14)
        self.assertIsNone(status['error'])
        last = bundle.ros1.published[-1][2]['position']
        self.assertTrue(all(math.radians(value) <= .05 + 1e-9 for value in last))

    def test_double_grip_streams_both_arms_and_measured_feedback_while_recording(self):
        import tempfile
        q = [0.] * 20
        q[18], q[19] = .7, .5
        with tempfile.TemporaryDirectory() as folder:
            executor, bundle = self.make(q, recording_dir=folder)
            session = PreviewSession(clock_id='offline-demo', require_chord=False)
            session.baseline_provider = executor.baseline
            session.start('/teleop/command')
            plugin = KuavoTeleopPlugin({'mode': 'live'}, 'test', None, session=session,
                                       bundle=bundle, executor_factory=lambda *_: executor)
            started = plugin.dispatch('record_start', {})
            self.assertFalse(started['streaming'])
            start = time.monotonic()
            for i in range(12):
                frame = sample(i + 1, time.monotonic_ns(), grip=1.)
                frame['left']['position'][0] += i * .005
                frame['right']['position'][0] += i * .004
                self.assertTrue(session.receive(frame))
                session.step()
                preview, engaged = session.output()
                executor.tick(preview, engaged, now_mono=start + i/30)
                session.set_execution(executor.status())
            self.assertTrue(session.info()['preview_engaged'])
            self.assertEqual(executor.status()['published'], 12)
            self.assertEqual(len(session.feedback()['visualization']['measured']), 2)
            self.assertTrue(any(abs(value) > .001 for value in
                                bundle.ros1.published[-1][2]['position'][:7]))
            self.assertTrue(any(abs(value) > .001 for value in
                                bundle.ros1.published[-1][2]['position'][7:]))
            self.assertEqual(plugin.dispatch('record_stop', {})['frames'], 12)
            self.assertTrue(all(topic == '/kuavo_arm_traj' for topic, _, _ in bundle.ros1.published))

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

    def test_a_feedback_fault_requires_release_and_regrip_after_feedback_recovers(self):
        executor, bundle = self.make()
        self.baseline(executor)
        original = bundle.sensors.teleop_snapshot
        stale = {"on": False}

        def snapshot():
            value = original()
            if stale["on"]:
                value["captured_at"] = time.monotonic() - 2.0
            return value

        bundle.sensors.teleop_snapshot = snapshot
        executor.tick(self.preview(.1), True, now_mono=1., operator_grips=(1., 1.))
        self.assertEqual(executor.status()['published'], 1)
        stale['on'] = True
        executor.tick(self.preview(.1), True, now_mono=1.1, operator_grips=(1., 1.))
        self.assertTrue(executor.status()["faulted"])
        self.assertEqual(executor.status()["published"], 1)
        stale["on"] = False
        for i in range(5):
            executor.tick(self.preview(.1), True, now_mono=1.1+i/30, operator_grips=(1., 1.))
        self.assertEqual(executor.status()["published"], 1)
        self.assertTrue(executor.status()['resume_required'])
        executor.tick(None, False, operator_grips=(0., 0.))
        self.assertTrue(executor.status()['resume_ready'])
        executor.tick(self.preview(.1), True, now_mono=2., operator_grips=(1., 1.))
        self.assertEqual(executor.status()["published"], 2)
        self.assertFalse(executor.status()['faulted'])

    def test_publish_control_and_tracking_faults_latch_until_both_grips_are_released(self):
        for failure in ('publish', 'control', 'tracking'):
            with self.subTest(failure=failure):
                executor, bundle = self.make()
                self.baseline(executor)
                start = time.monotonic()
                executor.tick(self.preview(.1), True, now_mono=start, operator_grips=(1., 1.))
                count = len(bundle.ros1.published)
                self.assertEqual(count, 1)
                publish, require_motion = bundle.ros1.publish, bundle.state.require_motion
                if failure == 'publish':
                    bundle.ros1.publish = Mock(side_effect=RuntimeError('publish failed'))
                elif failure == 'control':
                    bundle.state.require_motion = Mock(side_effect=RuntimeError('control disabled'))
                else:
                    bundle.sensors.q[4] = 1.5
                executor.tick(self.preview(.1), True, now_mono=start+1/30, operator_grips=(1., 1.))
                fault = executor.status()
                self.assertTrue(fault['faulted'])
                self.assertFalse(fault['streaming'])
                self.assertFalse(bundle.tracker.active)
                # Simulate healthy feedback and reconciled publication, while
                # the operator has not yet acknowledged the fault pause.
                bundle.ros1.publish, bundle.state.require_motion = publish, require_motion
                bundle.state.motion_send_uncertain = bundle.state.motion_blocked = False
                bundle.sensors.q = [0.] * 20
                for i in range(6):
                    executor.tick(self.preview(.1), True, now_mono=start+(i+2)/30,
                                  operator_grips=(1., 1.))
                self.assertEqual(len(bundle.ros1.published), count)
                self.assertEqual(executor.status()['error'], fault['error'])
                executor.tick(None, False)  # Lost input is not an acknowledgement.
                executor.tick(None, False, operator_grips=(0., 1.))
                executor.tick(self.preview(.1), True, operator_grips=(1., 1.))
                self.assertFalse(executor.status()['resume_ready'])
                self.assertEqual(len(bundle.ros1.published), count)
                executor.tick(None, False, operator_grips=(0., 0.))
                self.assertTrue(executor.status()['resume_ready'])
                self.assertTrue(executor.status()['faulted'])
                executor.tick(self.preview(.1), True, now_mono=start+1., operator_grips=(1., 1.))
                self.assertEqual(len(bundle.ros1.published), count+1)
                self.assertFalse(executor.status()['resume_required'])
                # Acknowledgement reacquires from fresh q under the same slew cap.
                self.assertLessEqual(abs(math.radians(bundle.ros1.published[-1][2]['position'][0])), .3/30+1e-9)

    def test_regrip_never_clears_uncertain_control_or_skips_readiness_checks(self):
        executor, bundle = self.make()
        self.baseline(executor)
        executor.tick(self.preview(), True, operator_grips=(1., 1.))
        bundle.state.motion_send_uncertain = True
        executor.tick(self.preview(), True, operator_grips=(1., 1.))
        count = len(bundle.ros1.published)
        executor.tick(None, False, operator_grips=(0., 0.))
        executor.tick(self.preview(), True, operator_grips=(1., 1.))
        self.assertTrue(bundle.state.motion_send_uncertain)
        self.assertTrue(executor.status()['faulted'])
        self.assertFalse(executor.status()['resume_ready'])
        self.assertEqual(len(bundle.ros1.published), count)

    def test_transport_requires_fresh_tracked_both_grip_release_to_resume(self):
        executor, bundle = self.make()
        session = PreviewSession(clock_id='offline-demo', require_chord=False)
        session.baseline_provider = executor.baseline
        run_id = session.start('/teleop/command')
        context = types.SimpleNamespace(get_domain_id=lambda: 42)
        bus = PreviewBus(types.SimpleNamespace(context=context), session, run_id)
        bus.executor = executor
        sequence = [0]
        def push(grip, *, tracked=True):
            sequence[0] += 1
            frame = sample(sequence[0], time.monotonic_ns(), grip=grip)
            frame['left']['tracked'] = tracked
            if not tracked:
                frame['left']['position'] = frame['left']['orientation_xyzw'] = None
            self.assertTrue(session.receive(frame))
            session.step()
            preview, engaged = session.output()
            bus._tick_executor(preview, engaged)
        push(1.)
        count = len(bundle.ros1.published)
        self.assertEqual(count, 1)
        push(1., tracked=False)
        self.assertTrue(executor.status()['faulted'])
        push(1.)
        self.assertEqual(len(bundle.ros1.published), count)
        self.assertIn('请松开双手握把', session.feedback()['reason'])
        self.assertFalse(session.feedback()['execution']['armed'])
        push(0., tracked=False)  # An untracked release cannot acknowledge.
        push(1.)
        self.assertFalse(executor.status()['resume_ready'])
        self.assertEqual(len(bundle.ros1.published), count)
        push(0.)
        self.assertTrue(executor.status()['resume_ready'])
        push(1.)
        self.assertEqual(len(bundle.ros1.published), count+1)
        self.assertFalse(executor.status()['faulted'])

    def test_stale_target_fault_cannot_be_cleared_by_healthy_input_or_automatic_baseline(self):
        executor, bundle = self.make()
        self.baseline(executor)
        stale = self.preview()
        stale["received_monotonic_ns"] = time.monotonic_ns() - 2_000_000_000
        executor.tick(stale, True)
        self.assertIn("teleop_target_stale", executor.status()["error"])
        executor.baseline()
        executor.tick(self.preview(), True, operator_grips=(1., 1.))
        self.assertTrue(executor.status()['faulted'])
        self.assertEqual(executor.status()['published'], 0)
        executor.tick(None, False, operator_grips=(0., 0.))
        executor.tick(self.preview(), True, operator_grips=(1., 1.))
        self.assertEqual(executor.status()['published'], 1)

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


if __name__ == "__main__":
    unittest.main()
