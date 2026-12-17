"""Offline tests for Franka FR3 PS5 DualSense 1 kHz Cartesian-velocity teleop."""

from __future__ import annotations

import asyncio
import copy
import json
import math
import os
from pathlib import Path
import sys
import threading
import time
import types
import unittest
from unittest import mock

import yaml


ROOT = Path(__file__).resolve().parents[1]
FR3 = ROOT / "franka" / "fr3"
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
if str(FR3) not in sys.path:
    sys.path.insert(0, str(FR3))

from franka.fr3 import device, gamepad_teleop, hardware


def make_packet(**overrides):
    axes = {
        "lx": 0.0,
        "ly": 0.0,
        "rx": 0.0,
        "ry": 0.0,
        "l2": 0.0,
        "r2": 0.0,
        "dpad_x": 0.0,
        "dpad_y": 0.0,
    }
    buttons = {
        "cross": False,
        "circle": False,
        "triangle": False,
        "square": False,
        "l1": False,
        "r1": False,
        "l3": False,
        "r3": False,
        "options": False,
        "create": False,
        "ps": False,
    }
    if "axes" in overrides:
        axes.update(overrides.pop("axes"))
    if "buttons" in overrides:
        buttons.update(overrides.pop("buttons"))
    packet = {
        "schema": "motus.gamepad/1",
        "seq": 1,
        "stamp_ms": 1700000000000,
        "mono_ns": 1000000,
        "device": "dualsense-0",
        "connected": True,
        "active": True,
        "deadman_left": False,
        "deadman_right": False,
        "boost": False,
        "axes": axes,
        "buttons": buttons,
    }
    packet.update(overrides)
    return packet


class FakeSubscriber:
    def __init__(self, topic, callback):
        self.topic = topic
        self.callback = callback
        self.closed = 0

    def close(self):
        self.closed += 1


class FakeCartSession:
    """In-memory stand-in for RobotSession recording Cartesian-velocity lifecycle calls."""

    def __init__(self, address, **options):
        self.address = address
        self.owners = set()
        self.closed = 0
        self.close_deadline = 0.5
        self._stop = threading.Event()
        self._active = None
        self._motions = {}
        self.events = []
        self.twists = []
        self._seq = 0
        self.value = {
            "robot_ip": address,
            "state": "connected",
            "connected": True,
            "control_ready": True,
            "control_error": None,
            "data_age_ms": 5,
            "q": [0.0, 0.0, 0.0, -1.5, 0.0, 1.5, 0.0],
        }

    def snapshot(self):
        return copy.deepcopy(self.value)

    def register_owner(self, owner):
        self.owners.add(owner)

    def release_owner(self, owner):
        self.owners.discard(owner)

    def begin_close(self):
        self._stop.set()

    @property
    def stopping(self):
        return self._stop.is_set()

    @property
    def stopped(self):
        return self.closed > 0

    def close(self):
        self._stop.set()
        self.closed += 1

    def motion(self, command_id=None):
        cid = command_id or self._active
        if cid is None:
            return {"status": "idle"}
        return copy.deepcopy(self._motions[cid])

    def start_cartesian_vel(self, owner, max_lin_m_s=0.18, max_ang_rad_s=0.65, watchdog_ms=150.0):
        if self._active is not None:
            raise RuntimeError("This robot already has an active motion; stop it before another move")
        self._seq += 1
        cid = f"cv_{self._seq}"
        self._active = cid
        self._motions[cid] = {
            "command_id": cid,
            "status": "running",
            "owner": owner,
            "max_lin_m_s": max_lin_m_s,
            "max_ang_rad_s": max_ang_rad_s,
            "watchdog_ms": watchdog_ms,
        }
        self.events.append(("start", cid, max_lin_m_s, max_ang_rad_s, watchdog_ms))
        return cid

    def send_cartesian_vel(self, owner, command_id, vx, vy, vz, wx, wy, wz):
        if self._active != command_id:
            raise RuntimeError("Cartesian velocity stream is not active")
        rec = self._motions[command_id]
        ml, ma = rec["max_lin_m_s"], rec["max_ang_rad_s"]
        clamped = (
            max(-ml, min(ml, float(vx))),
            max(-ml, min(ml, float(vy))),
            max(-ml, min(ml, float(vz))),
            max(-ma, min(ma, float(wx))),
            max(-ma, min(ma, float(wy))),
            max(-ma, min(ma, float(wz))),
        )
        self.twists.append(clamped)
        self.events.append(("vel", command_id, clamped))
        return clamped

    def stop_cartesian_vel(self, owner, command_id=None):
        cid = command_id or self._active
        if cid is None:
            return {"status": "idle"}
        self._motions[cid]["status"] = "cancelled"
        if self._active == cid:
            self._active = None
        self.events.append(("stop_cart", cid))
        return copy.deepcopy(self._motions[cid])

    def stop_motion(self, owner=None, command_id=None):
        cid = command_id or self._active
        if cid is None:
            return {"status": "idle"}
        self._motions[cid]["status"] = "cancelled"
        if self._active == cid:
            self._active = None
        self.events.append(("stop_motion", cid))
        return copy.deepcopy(self._motions[cid])


class GamepadValidationTests(unittest.TestCase):
    def test_valid_packet_passes_and_clamps_axes(self):
        pkt = gamepad_teleop.validate_gamepad_packet(
            make_packet(axes={"lx": 1.5, "ly": -2.0, "l2": -0.3, "r2": 1.8, "dpad_x": -1})
        )
        self.assertEqual(pkt["axes"]["lx"], 1.0)
        self.assertEqual(pkt["axes"]["ly"], -1.0)
        self.assertEqual(pkt["axes"]["l2"], 0.0)
        self.assertEqual(pkt["axes"]["r2"], 1.0)
        self.assertEqual(pkt["axes"]["dpad_x"], -1.0)

    def test_invalid_packets_rejected(self):
        bad_cases = [
            "not-a-dict",
            make_packet(schema="motus.gamepad/2"),
            make_packet(connected="yes"),
            make_packet(axes={"lx": math.nan}),
            make_packet(axes={"ly": math.inf}),
            make_packet(axes={"rx": True}),
            make_packet(axes={"dpad_x": 0.5}),
            make_packet(buttons={"ps": 1}),
        ]
        for bad in bad_cases:
            with self.subTest(bad=bad):
                with self.assertRaises(ValueError):
                    gamepad_teleop.validate_gamepad_packet(bad)


class GamepadTeleopBehaviorTests(unittest.TestCase):
    def setUp(self):
        self.now = 100.0
        self.subscribers = []
        self.manager = hardware.SessionManager(session_factory=FakeCartSession)

    def _sub_factory(self, topic, cb):
        sub = FakeSubscriber(topic, cb)
        self.subscribers.append(sub)
        return sub

    def _make_plugin(self, config, *, gripper_executor=None):
        plugin = gamepad_teleop.GamepadTeleopPlugin(
            config,
            manager=self.manager,
            subscriber_factory=self._sub_factory,
            gripper_executor=gripper_executor,
            clock=lambda: self.now,
        )
        self.addCleanup(plugin.stop)
        return plugin

    def test_axis_mapping_default_and_boost_and_triangle_toggle(self):
        plugin = self._make_plugin({})
        plugin.dispatch(
            "start",
            {"_tool_name": "gamepad_teleop", "input_topic": "/gamepad/cmd", "robot_ip": "172.16.0.3"},
        )
        session = self.manager._sessions["172.16.0.3"][0]

        # Default speed: 0.08 m/s linear, 0.35 rad/s angular
        plugin.on_packet(
            make_packet(
                deadman_left=True,
                axes={"ly": 1.0, "lx": 0.5, "r2": 0.75, "l2": 0.25, "dpad_x": -1, "ry": 1.0, "rx": -0.5},
            )
        )
        self.assertEqual(len(session.twists), 1)
        vx, vy, vz, wx, wy, wz = session.twists[-1]
        self.assertAlmostEqual(vx, 0.08)
        self.assertAlmostEqual(vy, -0.04)
        self.assertAlmostEqual(vz, 0.04)
        self.assertAlmostEqual(wx, -0.35)
        self.assertAlmostEqual(wy, 0.35)
        self.assertAlmostEqual(wz, -0.175)

        # Hold boost (L3/R3) -> 0.18 m/s, 0.65 rad/s
        plugin.on_packet(
            make_packet(
                deadman_left=True,
                boost=True,
                axes={"ly": 1.0, "lx": -1.0, "r2": 1.0, "l2": 0.0, "dpad_x": 1, "ry": -1.0, "rx": 1.0},
            )
        )
        vx, vy, vz, wx, wy, wz = session.twists[-1]
        self.assertAlmostEqual(vx, 0.18)
        self.assertAlmostEqual(vy, 0.18)
        self.assertAlmostEqual(vz, 0.18)
        self.assertAlmostEqual(wx, 0.65)
        self.assertAlmostEqual(wy, -0.65)
        self.assertAlmostEqual(wz, 0.65)

        # Triangle rising edge toggles boost ON; holding triangle does not re-toggle
        plugin.on_packet(make_packet(deadman_left=True, axes={"ly": 1.0}, buttons={"triangle": True}))
        self.assertAlmostEqual(session.twists[-1][0], 0.18)
        plugin.on_packet(make_packet(deadman_left=True, axes={"ly": 1.0}, buttons={"triangle": True}))
        self.assertAlmostEqual(session.twists[-1][0], 0.18)

        # Release triangle then press again -> toggles boost OFF
        plugin.on_packet(make_packet(deadman_left=True, axes={"ly": 1.0}, buttons={"triangle": False}))
        self.assertAlmostEqual(session.twists[-1][0], 0.18)
        plugin.on_packet(make_packet(deadman_left=True, axes={"ly": 1.0}, buttons={"triangle": True}))
        self.assertAlmostEqual(session.twists[-1][0], 0.08)

    def test_speed_hard_ceiling_rejects_above_cpp_limit(self):
        with self.assertRaises(ValueError):
            self._make_plugin({"gamepad_teleop": {"boost_linear_m_s": 0.25}})
        with self.assertRaises(ValueError):
            self._make_plugin({"gamepad_teleop": {"boost_angular_rad_s": 0.80}})

    def test_deadman_release_and_inactive_zeroes_and_stops(self):
        plugin = self._make_plugin({})
        plugin.dispatch(
            "start",
            {"_tool_name": "gamepad_teleop", "input_topic": "/gamepad/cmd", "robot_ip": "172.16.0.3"},
        )
        session = self.manager._sessions["172.16.0.3"][0]

        # Single-arm accepts either L1 or R1
        plugin.on_packet(make_packet(deadman_right=True, axes={"ly": 1.0}))
        self.assertIsNotNone(session._active)
        self.assertAlmostEqual(session.twists[-1][0], 0.08)

        # Releasing deadman immediately sends zero velocity and stops cleanly
        plugin.on_packet(make_packet(deadman_right=False, axes={"ly": 1.0}))
        self.assertIsNone(session._active)
        self.assertEqual(session.twists[-1], (0.0, 0.0, 0.0, 0.0, 0.0, 0.0))
        self.assertEqual(session.events[-1][0], "stop_cart")

        # Re-engage then set connected=False -> zeroes and stops
        plugin.on_packet(make_packet(deadman_left=True, axes={"ly": 0.5}))
        self.assertIsNotNone(session._active)
        plugin.on_packet(make_packet(deadman_left=True, connected=False, axes={"ly": 0.5}))
        self.assertIsNone(session._active)
        self.assertEqual(session.twists[-1], (0.0, 0.0, 0.0, 0.0, 0.0, 0.0))

    def test_stale_packet_watchdog_stops_after_150ms(self):
        plugin = self._make_plugin({})
        plugin.dispatch(
            "start",
            {"_tool_name": "gamepad_teleop", "input_topic": "/gamepad/cmd", "robot_ip": "172.16.0.3"},
        )
        session = self.manager._sessions["172.16.0.3"][0]

        plugin.on_packet(make_packet(deadman_left=True, axes={"ly": 1.0}), now_mono=self.now)
        self.assertIsNotNone(session._active)

        # 100 ms later: still fresh
        self.now += 0.100
        self.assertFalse(plugin.check_watchdog())
        self.assertIsNotNone(session._active)

        # 160 ms after last packet: watchdog trips, sends zero and stops
        self.now += 0.060
        self.assertTrue(plugin.check_watchdog())
        self.assertIsNone(session._active)
        self.assertEqual(session.twists[-1], (0.0, 0.0, 0.0, 0.0, 0.0, 0.0))
        self.assertEqual(plugin.dispatch("info", {"_tool_name": "gamepad_teleop"})["stats"]["watchdog_trips"], 1)

    def test_dual_arm_l1_r1_routing(self):
        plugin = self._make_plugin({"motion_arm_ips": {"left": "172.16.0.3", "right": "172.16.0.2"}})
        plugin.dispatch("start", {"_tool_name": "gamepad_teleop", "input_topic": "/gamepad/cmd"})
        left = self.manager._sessions["172.16.0.3"][0]
        right = self.manager._sessions["172.16.0.2"][0]

        # L1 drives left only
        plugin.on_packet(make_packet(deadman_left=True, deadman_right=False, axes={"ly": 1.0}))
        self.assertIsNotNone(left._active)
        self.assertIsNone(right._active)

        # Switch to R1: left stops, right starts
        plugin.on_packet(make_packet(deadman_left=False, deadman_right=True, axes={"ly": -1.0}))
        self.assertIsNone(left._active)
        self.assertEqual(left.twists[-1], (0.0,) * 6)
        self.assertIsNotNone(right._active)
        self.assertAlmostEqual(right.twists[-1][0], -0.08)

        # Both L1 & R1 drive both arms
        plugin.on_packet(make_packet(deadman_left=True, deadman_right=True, axes={"ly": 0.5}))
        self.assertIsNotNone(left._active)
        self.assertIsNotNone(right._active)

    def test_gripper_edge_triggers_are_non_blocking(self):
        calls = []
        release_blocker = threading.Event()
        started_blocker = threading.Event()

        def slow_gripper(side, address, action):
            calls.append((side, address, action))
            started_blocker.set()
            release_blocker.wait(timeout=1.0)

        plugin = self._make_plugin({}, gripper_executor=slow_gripper)
        plugin.dispatch(
            "start",
            {"_tool_name": "gamepad_teleop", "input_topic": "/gamepad/cmd", "robot_ip": "172.16.0.3"},
        )

        t0 = time.monotonic()
        # Rising edge of cross triggers close asynchronously
        plugin.on_packet(make_packet(deadman_left=True, axes={"ly": 0.5}, buttons={"cross": True}))
        elapsed = time.monotonic() - t0
        self.assertLess(elapsed, 0.05, "Velocity feed must not block on gripper execution")
        self.assertTrue(started_blocker.wait(timeout=0.5))
        self.assertEqual(calls, [("single", "172.16.0.3", "close")])

        # Holding cross does not re-trigger
        plugin.on_packet(make_packet(deadman_left=True, axes={"ly": 0.5}, buttons={"cross": True}))
        release_blocker.set()
        # Wait briefly for worker to finish
        deadline = time.monotonic() + 0.5
        while plugin.dispatch("info", {"_tool_name": "gamepad_teleop"})["arms"]["single"]["gripper_busy"]:
            if time.monotonic() > deadline:
                self.fail("Gripper worker did not finish")
            time.sleep(0.01)

        # Release cross then press again -> toggles to open
        plugin.on_packet(make_packet(deadman_left=True, buttons={"cross": False}))
        plugin.on_packet(make_packet(deadman_left=True, buttons={"cross": True}))
        deadline = time.monotonic() + 0.5
        while len(calls) < 2 and time.monotonic() < deadline:
            time.sleep(0.01)
        self.assertEqual(calls[-1][2], "open")

        # Circle opens, square closes
        while plugin.dispatch("info", {"_tool_name": "gamepad_teleop"})["arms"]["single"]["gripper_busy"]:
            time.sleep(0.01)
        plugin.on_packet(make_packet(deadman_left=True, buttons={"square": True}))
        deadline = time.monotonic() + 0.5
        while len(calls) < 3 and time.monotonic() < deadline:
            time.sleep(0.01)
        self.assertEqual(calls[-1][2], "close")

    def test_ps_button_triggers_immediate_abort_until_rearmed(self):
        plugin = self._make_plugin({})
        plugin.dispatch(
            "start",
            {"_tool_name": "gamepad_teleop", "input_topic": "/gamepad/cmd", "robot_ip": "172.16.0.3"},
        )
        session = self.manager._sessions["172.16.0.3"][0]

        plugin.on_packet(make_packet(deadman_left=True, axes={"ly": 1.0}))
        self.assertIsNotNone(session._active)

        # PS pressed -> emergency stop_motion & aborted state
        plugin.on_packet(make_packet(deadman_left=True, axes={"ly": 1.0}, buttons={"ps": True}))
        self.assertIsNone(session._active)
        self.assertEqual(session.events[-1][0], "stop_motion")
        info = plugin.dispatch("info", {"_tool_name": "gamepad_teleop"})
        self.assertEqual(info["state"], "aborted")
        self.assertTrue(info["aborted"])

        # Subsequent deadman packet stays ignored while aborted
        plugin.on_packet(make_packet(deadman_left=True, axes={"ly": 1.0}, buttons={"ps": False}))
        self.assertIsNone(session._active)

        # Re-arming via start clears abort
        plugin.dispatch(
            "start",
            {"_tool_name": "gamepad_teleop", "input_topic": "/gamepad/cmd", "robot_ip": "172.16.0.3"},
        )
        session2 = self.manager._sessions["172.16.0.3"][0]
        plugin.on_packet(make_packet(deadman_left=True, axes={"ly": 1.0}))
        self.assertIsNotNone(session2._active)

    def test_stop_inside_asyncio_event_loop_does_not_block(self):
        plugin = self._make_plugin({})
        plugin.dispatch(
            "start",
            {"_tool_name": "gamepad_teleop", "input_topic": "/gamepad/cmd", "robot_ip": "172.16.0.3"},
        )

        async def _shutdown():
            t0 = time.monotonic()
            plugin.stop()
            return time.monotonic() - t0

        elapsed = asyncio.run(_shutdown())
        self.assertLess(elapsed, 0.2)
        self.assertEqual(self.subscribers[0].closed, 1)


class RobotSessionMutualExclusionTests(unittest.TestCase):
    """Verify real RobotSession enforces single-owner mutual exclusion between joint_control and gamepad_teleop."""

    def _make_pipe_session(self):
        read_fd, write_fd = os.pipe()
        reader = os.fdopen(read_fd, "rb")
        writer = os.fdopen(write_fd, "wb")
        os.set_blocking(write_fd, False)
        self.addCleanup(reader.close)
        self.addCleanup(writer.close)

        session = object.__new__(hardware.RobotSession)
        session.address = "172.16.0.3"
        session._stale_after = 2.0
        session._motion_stop_timeout = 3.0
        session._lock = threading.Lock()
        session._changed = threading.Condition(session._lock)
        session._stop = threading.Event()
        session._closing = False
        session._connection_broken = False
        session._had_motion = False
        session._owners = {("joint_control", "jc"), ("gamepad_teleop", "left")}
        session._motions = {}
        session._active = None
        session._latest_motion = None
        session._state = "connected"
        session._error = None
        session._received = time.monotonic()
        session._sample = {
            "q": [0.0, 0.0, 0.0, -1.5, 0.0, 1.5, 0.0],
            "control_ready": True,
            "control_error": None,
        }
        session._process = types.SimpleNamespace(stdin=writer)
        return session, reader

    def test_cartesian_vel_blocks_joint_move_and_clamps_wire_commands(self):
        session, reader = self._make_pipe_session()

        cid = session.start_cartesian_vel(("gamepad_teleop", "left"), 0.18, 0.65, 150.0)
        start_parts = reader.readline().decode("ascii").strip().split()
        self.assertEqual(start_parts[:2], ["CART_VEL_START", cid])
        self.assertAlmostEqual(float(start_parts[2]), 0.18)
        self.assertAlmostEqual(float(start_parts[3]), 0.65)
        self.assertAlmostEqual(float(start_parts[4]), 150.0)

        # Joint move from joint_control must be rejected while cartesian_vel is active
        with self.assertRaisesRegex(RuntimeError, "already has an active motion"):
            session.move(("joint_control", "jc"), [0.0, 0.0, 0.0, -1.5, 0.0, 1.5, 0.0])

        # Out-of-range twist is strictly clamped on the wire
        clamped = session.send_cartesian_vel(("gamepad_teleop", "left"), cid, 0.9, -0.9, 0.05, 2.0, -2.0, 0.1)
        self.assertEqual(clamped, (0.18, -0.18, 0.05, 0.65, -0.65, 0.1))
        vel_parts = reader.readline().decode("ascii").strip().split()
        self.assertEqual(vel_parts[0], "CART_VEL")
        for actual, expected in zip((float(x) for x in vel_parts[1:]), (0.18, -0.18, 0.05, 0.65, -0.65, 0.1)):
            self.assertAlmostEqual(actual, expected)

        # NaN rejected
        with self.assertRaises(ValueError):
            session.send_cartesian_vel(("gamepad_teleop", "left"), cid, math.nan, 0, 0, 0, 0, 0)

        # Wrong owner cannot stop
        with self.assertRaisesRegex(RuntimeError, "belongs to another control card"):
            session.stop_cartesian_vel(("joint_control", "jc"), cid)

        # Proper stop writes CART_VEL_STOP
        session.stop_cartesian_vel(("gamepad_teleop", "left"), cid)
        stop_line = reader.readline().decode("ascii").strip()
        self.assertEqual(stop_line, f"CART_VEL_STOP {cid}")

        # Once backend emits cancelled event, joint_control can move again
        session._accept_event({"event": "motion", "command_id": cid, "status": "cancelled"})
        move_cid = session.move(("joint_control", "jc"), [0.0, 0.0, 0.0, -1.5, 0.0, 1.5, 0.0])
        self.assertIsNotNone(move_cid)
        # And gamepad_teleop is now blocked while joint_control owns the motion lock
        with self.assertRaisesRegex(RuntimeError, "already has an active motion"):
            session.start_cartesian_vel(("gamepad_teleop", "left"), 0.18, 0.65, 150.0)

    def test_cartesian_vel_survives_more_than_256_deadman_cycles(self):
        session, reader = self._make_pipe_session()
        owner = ("gamepad_teleop", "left")
        for _ in range(300):
            cid = session.start_cartesian_vel(owner, 0.18, 0.65, 150.0)
            reader.readline()
            session.stop_cartesian_vel(owner, cid)
            reader.readline()
            session._accept_event({"event": "motion", "command_id": cid, "status": "cancelled"})
        self.assertLessEqual(len(session._motions), 65)
        # Joint move still succeeds after 300 deadman cycles
        move_cid = session.move(("joint_control", "jc"), [0.0, 0.0, 0.0, -1.5, 0.0, 1.5, 0.0])
        self.assertIsNotNone(move_cid)


class ManifestAndDockerfileTests(unittest.TestCase):
    def test_driver_yaml_registers_gamepad_teleop(self):
        manifest = yaml.safe_load((FR3 / "driver.yaml").read_text(encoding="utf-8"))
        self.assertIn({"name": "gamepad_teleop", "type": "actuator"}, manifest["cards"])

    def test_dockerfile_copies_and_import_checks_without_new_pip_deps(self):
        dockerfile = (FR3 / "Dockerfile").read_text(encoding="utf-8")
        self.assertIn("gamepad_teleop.py", dockerfile)
        self.assertIn("import hardware, device, gamepad_teleop", dockerfile)
        pip_lines = [line for line in dockerfile.splitlines() if "pip install" in line]
        self.assertEqual(len(pip_lines), 1)

    def test_build_plugins_exposes_gamepad_teleop_contract(self):
        cards = device.build_plugins(
            {"motion_arm_ips": {"left": "172.16.0.3", "right": "172.16.0.2"}},
            "franka",
            None,
            access_configured=lambda: False,
        )
        for card in (*cards[:4], cards[-1]):
            self.addCleanup(card.stop)
        tools = {t["name"]: t for card in cards for t in card.get_tools()}
        self.assertIn("gamepad_teleop", tools)
        teleop_tool = tools["gamepad_teleop"]
        self.assertEqual(teleop_tool["type"], "actuator")
        self.assertEqual(teleop_tool["topic_in"][0]["format"], "data/gamepad-cmd")


if __name__ == "__main__":
    unittest.main()
