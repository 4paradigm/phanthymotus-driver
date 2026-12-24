"""Exercise the owned continuous-control protocol against a fake native pipe."""

import json
import math

from franka.fr3 import hardware
from franka.fr3.native.test_support import PipeSessionCase, eventually


Q = [0.1, -0.5, 0, -1.6, 0, 1.6, 0]
BACKEND = r'''
import json, os, signal, sys
mode, path = sys.argv[1:]
q = [0, -0.5, 0, -1.6, 0, 1.6, 0]

def emit(**record):
    print(json.dumps(record), flush=True)

def state(servo=True, ready=True):
    emit(q=q, q_d=q, dq=[0]*7, tau_J=[0]*7, robot_mode=1, control_ready=ready,
         capabilities=["joint_position"] + (["joint_servo"] if servo else []))

state(mode != "legacy")
for line in sys.stdin:
    with open(path, "a") as log:
        log.write(line)
    verb, command_id, *fields = line.split()
    if verb in ("SERVO_START", "MOVE"):
        if mode == "closed_input":
            os.close(sys.stdin.fileno())
        if mode in ("lost_capability", "lost_control"):
            state(servo=mode != "lost_capability", ready=mode != "lost_control")
        if mode == "no_start":
            continue
        emit(event="motion", command_id=command_id, status="running")
        if mode == "closed_input":
            signal.pause()
    elif verb == "SERVO_TARGET":
        if mode == "disconnect":
            sys.exit(3)
        if mode == "reject_closed":
            os.close(sys.stdin.fileno())
            emit(event="servo", command_id=command_id, status="rejected")
            signal.pause()
        if mode == "reject":
            emit(event="servo", command_id=command_id, status="rejected", error="bad target")
    elif verb == "STOP":
        if mode in ("ack_only", "reject"):
            emit(event="stop", command_id=command_id, status="stopped")
        else:
            emit(event="motion", command_id=command_id, status="cancelled")
'''


class StreamSessionTests(PipeSessionCase):
    hardware = hardware
    backend = BACKEND
    session_type = hardware.RobotSession
    owner_tool = "servo"
    split_commands = True

    def test_immediate_target_and_owner_release_use_one_native_session(self):
        manager, session, factory, owner = self.session(stale_after=2)
        manager.acquire(session.address, owner, exclusive=True, reason="servo control")
        with self.assertRaisesRegex(RuntimeError, "reserved for servo control"):
            manager.acquire(session.address, "other")
        command = session.start_servo(owner)
        self.assertIsNone(session.motion(command)["target"])
        session.send_servo_target(owner, command, Q)
        eventually(lambda: session.motion(command)["status"] == "running")
        json.dumps(session.snapshot(), allow_nan=False)
        self.assertEqual(session.motion(command)["target"], Q)
        manager.release(session.address, owner)
        self.assertEqual(session.wait(command, 0)["status"], "cancelled")
        start, target, stop = factory.commands()
        self.assertEqual(start[:2], ["SERVO_START", command])
        self.assertEqual(list(map(float, start[2:])), [0.6, 0.5])
        self.assertEqual(target[:2], ["SERVO_TARGET", command])
        self.assertEqual(list(map(float, target[2:])), Q)
        self.assertEqual(stop, ["STOP", command])
        self.assertEqual(len(factory.processes), 1)

    def test_rejects_invalid_settings_and_targets_before_write(self):
        _, session, factory, owner = self.session(stale_after=2)
        for key, values in (("max_speed_rad_s", (0.049, 1.46)), ("watchdog_s", (0.09, 5.01))):
            for value in (*values, True, math.nan, math.inf):
                with self.subTest(key=key, value=value), self.assertRaises(ValueError):
                    session.start_servo(owner, **{key: value})
        for speed, watchdog in ((0.05, 5), (1.45, 0.1)):
            command = session.start_servo(owner, max_speed_rad_s=speed, watchdog_s=watchdog)
            for target in (Q[:6], [math.nan, *Q[1:]], [False, *Q[1:]], [2.9, *Q[1:]]):
                with self.assertRaises(ValueError):
                    session.send_servo_target(owner, command, target)
            self.assertIsNone(session.motion(command)["target"])
            session.stop_motion(owner, command)
            self.assertEqual(session.wait(command, 1)["status"], "cancelled")
            start, stop = factory.commands()[-2:]
            self.assertEqual(list(map(float, start[2:])), [speed, watchdog])
            self.assertEqual(stop, ["STOP", command])
        self.assertEqual(len(factory.commands()), 4)

    def test_only_current_stream_owner_can_update(self):
        manager, session, factory, owner = self.session(stale_after=2)
        manager.acquire(session.address, "other")
        with self.assertRaises(RuntimeError):
            session.start_servo("stranger")
        move = session.move(owner, Q)
        with self.assertRaises(RuntimeError):
            session.send_servo_target(owner, move, Q)
        session._accept_event(dict(event="servo", command_id=move, status="rejected"))
        session.stop_motion(owner, move)
        self.assertEqual(session.wait(move, 1)["status"], "cancelled")
        command = session.start_servo(owner)
        with self.assertRaisesRegex(RuntimeError, "active motion"):
            session.move(owner, Q)
        for card, token in (("stranger", command), ("other", command), (owner, move)):
            with self.assertRaises(RuntimeError):
                session.send_servo_target(card, token, Q)
        session.stop_motion(owner, command)
        self.assertEqual(session.wait(command, 1)["status"], "cancelled")
        with self.assertRaises(RuntimeError):
            session.send_servo_target(owner, command, Q)
        self.assertEqual([c[0] for c in factory.commands()], ["MOVE", "STOP", "SERVO_START", "STOP"])

    def test_joint_control_alone_is_not_servo_capability(self):
        _, session, factory, owner = self.session("legacy")
        with self.assertRaisesRegex(RuntimeError, "joint_servo"):
            session.start_servo(owner)
        self.assertEqual(factory.commands(), [])

    def test_loss_of_fresh_state_or_readiness_prevents_targets_but_not_stop(self):
        for mode, error in (("lost_capability", "joint_servo"), ("lost_control", "joint control"),
                            ("stale", "Fresh robot state")):
            with self.subTest(mode=mode):
                _, session, factory, owner = self.session(mode, stale_after=2)
                command = session.start_servo(owner)
                eventually(lambda: session.motion(command)["status"] == "running")
                if mode == "stale":
                    with session._lock:
                        session._received -= 3
                with self.assertRaisesRegex(RuntimeError, error):
                    session.send_servo_target(owner, command, Q)
                session.stop_motion(owner, command)
                self.assertEqual(session.wait(command, 1)["status"], "cancelled")
                self.assertEqual([c[0] for c in factory.commands()], ["SERVO_START", "STOP"])

    def test_target_rejection_keeps_ownership_until_native_terminal(self):
        _, session, factory, owner = self.session("reject", stale_after=2)
        command = session.start_servo(owner)
        session.send_servo_target(owner, command, Q)
        eventually(lambda: session.motion(command).get("stop_status") == "stopped")
        self.assertEqual(session.motion(command)["status"], "stopping")
        with self.assertRaises(RuntimeError):
            session.send_servo_target(owner, command, Q)
        with self.assertRaisesRegex(RuntimeError, "active motion"):
            session.start_servo(owner)
        session._accept_event(dict(event="motion", command_id=command, status="cancelled"))
        result = session.wait(command, 0)
        self.assertEqual((result["status"], result["error"]), ("rejected", "bad target"))
        self.assertEqual(factory.commands()[-1], ["STOP", command])

    def test_failed_stop_write_on_rejection_restarts_reader(self):
        _, session, factory, owner = self.session("reject_closed", stale_after=2)
        command = session.start_servo(owner)
        session.send_servo_target(owner, command, Q)
        result = session.wait(command, 2)
        self.assertEqual(result["status"], "failed")
        self.assertIn("Native command channel failed", result["error"])
        eventually(lambda: len(factory.processes) > 1 and session.snapshot()["connected"])
        self.assertEqual(len(factory.commands()), 2)

    def test_start_stop_and_stale_feedback_deadlines(self):
        for mode, error in (("ack_only", "stop was not acknowledged"), ("hold", "stale"),
                            ("no_start", "completion was not acknowledged")):
            with self.subTest(mode=mode):
                _, session, _, owner = self.session(mode, motion_stop_timeout=.1, stale_after=.25)
                command = session.start_servo(owner)
                if mode == "ack_only":
                    session.stop_motion(owner, command)
                result = session.wait(command, 2)
                self.assertEqual(result["status"], "failed")
                self.assertIn(error, result["error"])

    def test_disconnect_fails_stream_and_never_replays_target(self):
        _, session, factory, owner = self.session("disconnect", stale_after=2)
        command = session.start_servo(owner)
        session.send_servo_target(owner, command, Q)
        self.assertEqual(session.wait(command, 2)["status"], "failed")
        eventually(lambda: len(factory.processes) > 1 and session.snapshot()["connected"])
        new = session.start_servo(owner)
        session._accept_event(dict(event="servo", command_id=command, status="rejected"))
        with self.assertRaises(RuntimeError):
            session.send_servo_target(owner, command, Q)
        session.stop_motion(owner, new)
        self.assertEqual(session.wait(new, 1)["status"], "cancelled")
        self.assertEqual([c[0] for c in factory.commands()],
                         ["SERVO_START", "SERVO_TARGET", "SERVO_START", "STOP"])

    def test_failed_write_does_not_record_target_as_sent(self):
        _, session, _, owner = self.session("closed_input", stale_after=2)
        command = session.start_servo(owner)
        eventually(lambda: session.motion(command)["status"] == "running")
        with self.assertRaises(hardware.NativeCommandChannelError):
            session.send_servo_target(owner, command, Q)
        result = session.wait(command, 0)
        self.assertEqual(result["status"], "failed")
        self.assertIsNone(result["target"])
