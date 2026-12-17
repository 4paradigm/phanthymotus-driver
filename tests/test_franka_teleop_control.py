"""Offline & cross-end tests for unified Franka FR3 `teleop_control` card."""

from __future__ import annotations

import asyncio
import copy
import importlib.util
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
DUALSENSE = ROOT / "sony" / "dualsense"
for _p in (str(ROOT), str(FR3)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from common.teleop_contract import (
    COMMAND_SCHEMA,
    GAMEPAD_AXES,
    GAMEPAD_BUTTONS,
    GAMEPAD_FORMAT,
    GAMEPAD_TOPIC,
    MAX_GAMEPAD_AGE_NS,
    build_gamepad_input,
    host_clock_id,
)
from franka.fr3 import device, hardware, teleop_control


def _load_dualsense_reader():
    spec = importlib.util.spec_from_file_location("sony_dualsense_evdev_reader", DUALSENSE / "evdev_reader.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


TEST_CLOCK_ID = "boot-fr3-test"


def make_packet(seq=1, *, now_ns=100_000_000_000, connection_epoch=1, clock_id=TEST_CLOCK_ID, **overrides):
    axes = {k: 0.0 for k in GAMEPAD_AXES}
    buttons = {k: False for k in GAMEPAD_BUTTONS}
    if "axes" in overrides:
        axes.update(overrides.pop("axes"))
    if "buttons" in overrides:
        buttons.update(overrides.pop("buttons"))
    return build_gamepad_input(
        instance_id=overrides.pop("instance_id", "teleop_device"),
        device_id=overrides.pop("device_id", "sony_dualsense"),
        clock_id=clock_id,
        sequence=seq,
        connection_epoch=connection_epoch,
        space_epoch=overrides.pop("space_epoch", 0),
        received_monotonic_ns=overrides.pop("received_monotonic_ns", now_ns),
        last_event_monotonic_ns=overrides.pop("last_event_monotonic_ns", now_ns),
        connected=overrides.pop("connected", True),
        active=overrides.pop("active", True),
        deadman_left=overrides.pop("deadman_left", False),
        deadman_right=overrides.pop("deadman_right", False),
        boost=overrides.pop("boost", False),
        axes=axes,
        buttons=buttons,
    )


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
        self.delay_send_event = None
        self.enter_send_event = None
        self.keep_stopping_on_stop = False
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
        if self.enter_send_event is not None:
            self.enter_send_event.set()
        if self.delay_send_event is not None:
            self.delay_send_event.wait(timeout=2.0)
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
        if self.keep_stopping_on_stop:
            self._motions[cid]["status"] = "stopping"
        else:
            self._motions[cid]["status"] = "cancelled"
            if self._active == cid:
                self._active = None
        self.events.append(("stop_cart", cid))
        return copy.deepcopy(self._motions[cid])

    def finish_stopping(self, cid):
        self._motions[cid]["status"] = "cancelled"
        if self._active == cid:
            self._active = None

    def stop_motion(self, owner=None, command_id=None):
        cid = command_id or self._active
        if cid is None:
            return {"status": "idle"}
        self._motions[cid]["status"] = "cancelled"
        if self._active == cid:
            self._active = None
        self.events.append(("stop_motion", cid))
        return copy.deepcopy(self._motions[cid])


class TeleopControlBehaviorTests(unittest.TestCase):
    def setUp(self):
        self.now_ns = 100_000_000_000
        self.seq = 0
        self.subscribers = []
        self.manager = hardware.SessionManager(session_factory=FakeCartSession)

    def _next_pkt(self, **kwargs):
        self.seq += 1
        return make_packet(self.seq, now_ns=self.now_ns, **kwargs)

    def _sub_factory(self, topic, cb):
        sub = FakeSubscriber(topic, cb)
        self.subscribers.append(sub)
        return sub

    def _make_plugin(self, config, *, gripper_executor=None, clock_id=TEST_CLOCK_ID):
        plugin = teleop_control.TeleopControlPlugin(
            config,
            manager=self.manager,
            subscriber_factory=self._sub_factory,
            gripper_executor=gripper_executor,
            clock_ns=lambda: self.now_ns,
            clock_id=clock_id,
        )
        self.addCleanup(plugin.stop)
        return plugin

    def _feed(self, plugin, pkt):
        plugin.on_packet(pkt, now_ns=self.now_ns)
        plugin.process_once(now_ns=self.now_ns)

    def test_cross_end_dualsense_producer_to_fr3_consumer(self):
        evdev_reader = _load_dualsense_reader()
        state = evdev_reader.DualSenseState(deadzone=0.08, reader_watchdog_ms=500.0)
        state.mark_connected(True, now_mono=100.0)
        state.feed_bytes(
            evdev_reader.INPUT_EVENT_STRUCT.pack(1, 0, evdev_reader.EV_KEY, evdev_reader.BTN_TL, 1)
            + evdev_reader.INPUT_EVENT_STRUCT.pack(1, 0, evdev_reader.EV_ABS, evdev_reader.ABS_Y, 0),
            now_mono=100.01,
        )
        raw_json = json.dumps(state.snapshot(seq=1, now_mono=100.02))

        self.now_ns = int(100.02 * 1_000_000_000)
        plugin = self._make_plugin({}, clock_id=host_clock_id())
        plugin.dispatch(
            "start",
            {"_tool_name": "teleop_control", "input_topic": GAMEPAD_TOPIC, "robot_ip": "172.16.0.3"},
        )
        plugin.on_raw_message(raw_json)
        plugin.process_once(now_ns=self.now_ns)

        session = self.manager._sessions["172.16.0.3"][0]
        self.assertIsNotNone(session._active)
        self.assertAlmostEqual(session.twists[-1][0], 0.08)

    def test_config_schema_and_action_params_expose_all_configurable_fields(self):
        # Single-arm mode
        single = self._make_plugin({})
        tool_single = single.get_tools()[0]
        cfg_single = tool_single["configSchema"]["properties"]
        x_single = tool_single["inputSchema"]["x-action-params"]
        expected_single = {
            "robot_ip",
            "linear_speed_m_s",
            "angular_speed_rad_s",
            "boost_linear_m_s",
            "boost_angular_rad_s",
        }
        self.assertEqual(set(cfg_single.keys()), expected_single)
        for field, spec in cfg_single.items():
            self.assertEqual(spec["scope"], "instance", f"{field} missing instance scope")
        self.assertEqual(set(x_single["config"]["params"]), expected_single)
        self.assertEqual(set(x_single["start"]["params"]), expected_single | {"input_topic"})
        self.assertNotIn("arm", cfg_single)

        # Dual-arm mode
        dual = self._make_plugin({"motion_arm_ips": {"left": "172.16.0.3", "right": "172.16.0.2"}})
        tool_dual = dual.get_tools()[0]
        cfg_dual = tool_dual["configSchema"]["properties"]
        x_dual = tool_dual["inputSchema"]["x-action-params"]
        expected_dual = {
            "arm",
            "linear_speed_m_s",
            "angular_speed_rad_s",
            "boost_linear_m_s",
            "boost_angular_rad_s",
        }
        self.assertEqual(set(cfg_dual.keys()), expected_dual)
        self.assertEqual(cfg_dual["arm"]["enum"], ["both", "left", "right"])
        for field, spec in cfg_dual.items():
            self.assertEqual(spec["scope"], "instance", f"{field} missing instance scope")
        self.assertEqual(set(x_dual["config"]["params"]), expected_dual)
        self.assertEqual(set(x_dual["start"]["params"]), expected_dual | {"input_topic"})

    def test_axis_mapping_default_and_boost_and_triangle_toggle(self):
        plugin = self._make_plugin({})
        plugin.dispatch(
            "start",
            {"_tool_name": "teleop_control", "input_topic": GAMEPAD_TOPIC, "robot_ip": "172.16.0.3"},
        )
        session = self.manager._sessions["172.16.0.3"][0]

        self._feed(
            plugin,
            self._next_pkt(
                deadman_left=True,
                axes={"ly": 1.0, "lx": 0.5, "r2": 0.75, "l2": 0.25, "dpad_x": -1, "ry": 1.0, "rx": -0.5},
            ),
        )
        vx, vy, vz, wx, wy, wz = session.twists[-1]
        self.assertAlmostEqual(vx, 0.08)
        self.assertAlmostEqual(vy, -0.04)
        self.assertAlmostEqual(vz, 0.04)
        self.assertAlmostEqual(wx, -0.35)
        self.assertAlmostEqual(wy, 0.35)
        self.assertAlmostEqual(wz, -0.175)

        self._feed(
            plugin,
            self._next_pkt(
                deadman_left=True,
                boost=True,
                axes={"ly": 1.0, "lx": -1.0, "r2": 1.0, "l2": 0.0, "dpad_x": 1, "ry": -1.0, "rx": 1.0},
            ),
        )
        vx, vy, vz, wx, wy, wz = session.twists[-1]
        self.assertAlmostEqual(vx, 0.18)
        self.assertAlmostEqual(vy, 0.18)
        self.assertAlmostEqual(vz, 0.18)
        self.assertAlmostEqual(wx, 0.65)
        self.assertAlmostEqual(wy, -0.65)
        self.assertAlmostEqual(wz, 0.65)

        # Rising edge of triangle toggles boost ON; holding does not double-toggle
        self._feed(plugin, self._next_pkt(deadman_left=True, axes={"ly": 1.0}, buttons={"triangle": True}))
        self.assertAlmostEqual(session.twists[-1][0], 0.18)
        self._feed(plugin, self._next_pkt(deadman_left=True, axes={"ly": 1.0}, buttons={"triangle": True}))
        self.assertAlmostEqual(session.twists[-1][0], 0.18)
        self._feed(plugin, self._next_pkt(deadman_left=True, axes={"ly": 1.0}, buttons={"triangle": False}))
        self._feed(plugin, self._next_pkt(deadman_left=True, axes={"ly": 1.0}, buttons={"triangle": True}))
        self.assertAlmostEqual(session.twists[-1][0], 0.08)

    def test_sequence_and_epoch_monotonicity_enforced(self):
        plugin = self._make_plugin({})
        plugin.dispatch(
            "start",
            {"_tool_name": "teleop_control", "input_topic": GAMEPAD_TOPIC, "robot_ip": "172.16.0.3"},
        )
        session = self.manager._sessions["172.16.0.3"][0]

        self._feed(plugin, make_packet(5, now_ns=self.now_ns, connection_epoch=1, deadman_left=True, axes={"ly": 1.0}))
        self.assertEqual(len(session.twists), 1)
        # Duplicate / older sequence rejected
        self._feed(plugin, make_packet(5, now_ns=self.now_ns, connection_epoch=1, deadman_left=True, axes={"ly": 0.5}))
        self._feed(plugin, make_packet(4, now_ns=self.now_ns, connection_epoch=1, deadman_left=True, axes={"ly": 0.5}))
        self.assertEqual(len(session.twists), 1)
        # Newer connection_epoch resets sequence cursor cleanly
        self._feed(plugin, make_packet(1, now_ns=self.now_ns, connection_epoch=2, deadman_left=True, axes={"ly": 0.5}))
        self.assertEqual(len(session.twists), 2)
        self.assertAlmostEqual(session.twists[-1][0], 0.04)

    def test_speed_hard_ceiling_rejects_above_cpp_limit(self):
        with self.assertRaises(ValueError):
            self._make_plugin({"teleop_control": {"boost_linear_m_s": 0.25}})
        with self.assertRaises(ValueError):
            self._make_plugin({"teleop_control": {"boost_angular_rad_s": 0.80}})

    def test_deadman_release_and_benign_ramp_down_repress(self):
        plugin = self._make_plugin({})
        plugin.dispatch(
            "start",
            {"_tool_name": "teleop_control", "input_topic": GAMEPAD_TOPIC, "robot_ip": "172.16.0.3"},
        )
        session = self.manager._sessions["172.16.0.3"][0]
        session.keep_stopping_on_stop = True

        self._feed(plugin, self._next_pkt(deadman_right=True, axes={"ly": 1.0}))
        cid1 = session._active
        self.assertIsNotNone(cid1)

        # Release deadman -> CART_VEL_STOP sent; status remains "stopping" during ramp-down
        self._feed(plugin, self._next_pkt(deadman_right=False, axes={"ly": 1.0}))
        self.assertEqual(session.motion(cid1)["status"], "stopping")

        # Re-press deadman mid-ramp -> benign wait, NO error surfaced in info()
        self._feed(plugin, self._next_pkt(deadman_right=True, axes={"ly": 0.5}))
        info = plugin.dispatch("info", {"_tool_name": "teleop_control"})
        self.assertIsNone(info["error"])

        # Ramp-down completes -> next tick starts a fresh stream cleanly
        session.finish_stopping(cid1)
        self._feed(plugin, self._next_pkt(deadman_right=True, axes={"ly": 0.5}))
        self.assertIsNotNone(session._active)
        self.assertNotEqual(session._active, cid1)

    def test_stale_packet_watchdog_stops_after_150ms(self):
        plugin = self._make_plugin({})
        plugin.dispatch(
            "start",
            {"_tool_name": "teleop_control", "input_topic": GAMEPAD_TOPIC, "robot_ip": "172.16.0.3"},
        )
        session = self.manager._sessions["172.16.0.3"][0]

        self._feed(plugin, self._next_pkt(deadman_left=True, axes={"ly": 1.0}))
        self.assertIsNotNone(session._active)

        # 100 ms later: still fresh
        self.now_ns += 100_000_000
        self.assertFalse(plugin.check_watchdog(now_ns=self.now_ns))
        self.assertIsNotNone(session._active)

        # 160 ms after last packet: watchdog trips, sends zero and stops
        self.now_ns += 60_000_000
        self.assertTrue(plugin.check_watchdog(now_ns=self.now_ns))
        self.assertIsNone(session._active)
        self.assertEqual(session.twists[-1], (0.0,) * 6)
        self.assertEqual(
            plugin.dispatch("info", {"_tool_name": "teleop_control"})["stats"]["watchdog_trips"],
            1,
        )

    def test_ros_callback_and_info_never_block_on_slow_robot_session_io(self):
        plugin = self._make_plugin({})
        plugin.dispatch(
            "start",
            {"_tool_name": "teleop_control", "input_topic": GAMEPAD_TOPIC, "robot_ip": "172.16.0.3"},
        )
        session = self.manager._sessions["172.16.0.3"][0]
        entered = threading.Event()
        release = threading.Event()
        session.enter_send_event = entered
        session.delay_send_event = release

        try:
            # First packet wakes worker thread which blocks inside send_cartesian_vel
            plugin.on_packet(self._next_pkt(deadman_left=True, axes={"ly": 1.0}), now_ns=self.now_ns)
            self.assertTrue(entered.wait(timeout=1.0), "Control worker did not enter RobotSession I/O")

            # While RobotSession I/O is blocked, both info() and on_packet() must return immediately!
            t0 = time.monotonic()
            info = plugin.dispatch("info", {"_tool_name": "teleop_control"})
            plugin.on_packet(self._next_pkt(deadman_left=True, axes={"ly": 0.5}), now_ns=self.now_ns)
            elapsed = time.monotonic() - t0
            self.assertLess(elapsed, 0.05, "info() or on_packet() blocked on RobotSession I/O")
            self.assertEqual(info["state"], "running")
        finally:
            release.set()

    def test_dual_arm_l1_r1_routing(self):
        plugin = self._make_plugin({"motion_arm_ips": {"left": "172.16.0.3", "right": "172.16.0.2"}})
        plugin.dispatch("start", {"_tool_name": "teleop_control", "input_topic": GAMEPAD_TOPIC})
        left = self.manager._sessions["172.16.0.3"][0]
        right = self.manager._sessions["172.16.0.2"][0]

        self._feed(plugin, self._next_pkt(deadman_left=True, deadman_right=False, axes={"ly": 1.0}))
        self.assertIsNotNone(left._active)
        self.assertIsNone(right._active)

        self._feed(plugin, self._next_pkt(deadman_left=False, deadman_right=True, axes={"ly": -1.0}))
        self.assertIsNone(left._active)
        self.assertEqual(left.twists[-1], (0.0,) * 6)
        self.assertIsNotNone(right._active)
        self.assertAlmostEqual(right.twists[-1][0], -0.08)

    def test_gripper_non_blocking_join_on_stop_and_grasp_hold_preserved(self):
        calls = []
        started = threading.Event()
        release = threading.Event()

        def slow_gripper(side, address, action):
            calls.append((side, address, action))
            started.set()
            release.wait(timeout=1.0)

        plugin = self._make_plugin({}, gripper_executor=slow_gripper)
        plugin.dispatch(
            "start",
            {"_tool_name": "teleop_control", "input_topic": GAMEPAD_TOPIC, "robot_ip": "172.16.0.3"},
        )

        t0 = time.monotonic()
        self._feed(plugin, self._next_pkt(deadman_left=True, axes={"ly": 0.5}, buttons={"cross": True}))
        self.assertLess(time.monotonic() - t0, 0.05)
        self.assertTrue(started.wait(timeout=0.5))
        self.assertEqual(calls, [("single", "172.16.0.3", "close")])

        # Release worker and stop -> grasp state preserved across re-arm!
        release.set()
        plugin.dispatch("stop", {"_tool_name": "teleop_control"})
        plugin.dispatch(
            "start",
            {"_tool_name": "teleop_control", "input_topic": GAMEPAD_TOPIC, "robot_ip": "172.16.0.3"},
        )
        info = plugin.dispatch("info", {"_tool_name": "teleop_control"})
        self.assertTrue(info["arms"]["single"]["gripper_closed"])

    def test_ps_button_triggers_immediate_abort_until_rearmed(self):
        plugin = self._make_plugin({})
        plugin.dispatch(
            "start",
            {"_tool_name": "teleop_control", "input_topic": GAMEPAD_TOPIC, "robot_ip": "172.16.0.3"},
        )
        session = self.manager._sessions["172.16.0.3"][0]

        self._feed(plugin, self._next_pkt(deadman_left=True, axes={"ly": 1.0}))
        self.assertIsNotNone(session._active)

        self._feed(plugin, self._next_pkt(deadman_left=True, axes={"ly": 1.0}, buttons={"ps": True}))
        self.assertIsNone(session._active)
        self.assertEqual(session.events[-1][0], "stop_motion")
        info = plugin.dispatch("info", {"_tool_name": "teleop_control"})
        self.assertEqual(info["state"], "aborted")
        self.assertTrue(info["aborted"])

        self._feed(plugin, self._next_pkt(deadman_left=True, axes={"ly": 1.0}, buttons={"ps": False}))
        self.assertIsNone(session._active)

        plugin.dispatch(
            "start",
            {"_tool_name": "teleop_control", "input_topic": GAMEPAD_TOPIC, "robot_ip": "172.16.0.3"},
        )
        session2 = self.manager._sessions["172.16.0.3"][0]
        self._feed(plugin, self._next_pkt(deadman_left=True, axes={"ly": 1.0}))
        self.assertIsNotNone(session2._active)

    def test_stop_inside_asyncio_event_loop_does_not_block(self):
        plugin = self._make_plugin({})
        plugin.dispatch(
            "start",
            {"_tool_name": "teleop_control", "input_topic": GAMEPAD_TOPIC, "robot_ip": "172.16.0.3"},
        )

        async def _shutdown():
            t0 = time.monotonic()
            plugin.stop()
            return time.monotonic() - t0

        elapsed = asyncio.run(_shutdown())
        self.assertLess(elapsed, 0.2)
        self.assertEqual(self.subscribers[0].closed, 1)

    def test_native_failure_is_captured_survives_stop_and_applies_cooldown(self):
        plugin = self._make_plugin({})
        plugin.dispatch(
            "start",
            {"_tool_name": "teleop_control", "input_topic": GAMEPAD_TOPIC, "robot_ip": "172.16.0.3"},
        )
        session = self.manager._sessions["172.16.0.3"][0]

        self._feed(plugin, self._next_pkt(deadman_left=True, axes={"ly": 1.0}))
        cid1 = session._active
        self.assertIsNotNone(cid1)

        # Simulate native backend failing the active Cartesian velocity motion
        session._motions[cid1]["status"] = "failed"
        session._motions[cid1]["error"] = "communication_constraints_violation"
        session._active = None

        # Next packet observes terminal failure, records error, and enters 250 ms cooldown
        self.now_ns += 20_000_000
        self._feed(plugin, self._next_pkt(deadman_left=True, axes={"ly": 1.0}))
        info = plugin.dispatch("info", {"_tool_name": "teleop_control"})
        self.assertEqual(info["error"], "communication_constraints_violation")
        arm_info = info["arms"]["single"]
        self.assertEqual(arm_info["last_motion_status"], "failed")
        self.assertEqual(arm_info["last_motion_error"], "communication_constraints_violation")
        self.assertEqual(arm_info["motion_failures"], 1)
        self.assertEqual(arm_info["motion_starts"], 1)
        self.assertIsNone(session._active)
        self.assertTrue(
            any(
                ev["event"] == "cart_vel_terminal"
                and ev.get("error") == "communication_constraints_violation"
                for ev in info["recent_events"]
            )
        )

        # Within 250 ms cooldown: 5 consecutive 20 ms packets must NOT spin a retry storm
        for _ in range(5):
            self.now_ns += 20_000_000
            self._feed(plugin, self._next_pkt(deadman_left=True, axes={"ly": 1.0}))
        self.assertIsNone(session._active)
        self.assertEqual(plugin.dispatch("info", {"_tool_name": "teleop_control"})["arms"]["single"]["motion_starts"], 1)

        # Diagnostics survive stop()
        stopped = plugin.dispatch("stop", {"_tool_name": "teleop_control"})
        self.assertEqual(stopped["state"], "idle")
        self.assertEqual(stopped["error"], "communication_constraints_violation")
        self.assertEqual(stopped["arms"]["single"]["last_motion_error"], "communication_constraints_violation")
        self.assertTrue(any(ev["event"] == "cart_vel_terminal" for ev in stopped["recent_events"]))
        self.assertTrue(any(ev["event"] == "stopped" for ev in stopped["recent_events"]))

        # After cooldown elapses on a fresh run, motion starts cleanly again
        plugin.dispatch(
            "start",
            {"_tool_name": "teleop_control", "input_topic": GAMEPAD_TOPIC, "robot_ip": "172.16.0.3"},
        )
        self.now_ns += 300_000_000
        self._feed(plugin, self._next_pkt(deadman_left=True, axes={"ly": 0.5}))
        session2 = self.manager._sessions["172.16.0.3"][0]
        self.assertIsNotNone(session2._active)


class RobotSessionMutualExclusionTests(unittest.TestCase):
    """Verify real RobotSession enforces single-owner mutual exclusion and prunes deadman cycles."""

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
        session._owners = {("joint_control", "jc"), ("teleop_control", "left")}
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

        cid = session.start_cartesian_vel(("teleop_control", "left"), 0.18, 0.65, 150.0)
        start_parts = reader.readline().decode("ascii").strip().split()
        self.assertEqual(start_parts[:2], ["CART_VEL_START", cid])
        self.assertAlmostEqual(float(start_parts[2]), 0.18)
        self.assertAlmostEqual(float(start_parts[3]), 0.65)
        self.assertAlmostEqual(float(start_parts[4]), 150.0)

        with self.assertRaisesRegex(RuntimeError, "already has an active motion"):
            session.move(("joint_control", "jc"), [0.0, 0.0, 0.0, -1.5, 0.0, 1.5, 0.0])

        clamped = session.send_cartesian_vel(("teleop_control", "left"), cid, 0.9, -0.9, 0.05, 2.0, -2.0, 0.1)
        self.assertEqual(clamped, (0.18, -0.18, 0.05, 0.65, -0.65, 0.1))
        vel_parts = reader.readline().decode("ascii").strip().split()
        self.assertEqual(vel_parts[0], "CART_VEL")
        for actual, expected in zip((float(x) for x in vel_parts[1:]), (0.18, -0.18, 0.05, 0.65, -0.65, 0.1)):
            self.assertAlmostEqual(actual, expected)

        with self.assertRaises(ValueError):
            session.send_cartesian_vel(("teleop_control", "left"), cid, math.nan, 0, 0, 0, 0, 0)

        with self.assertRaisesRegex(RuntimeError, "belongs to another control card"):
            session.stop_cartesian_vel(("joint_control", "jc"), cid)

        session.stop_cartesian_vel(("teleop_control", "left"), cid)
        self.assertEqual(reader.readline().decode("ascii").strip(), f"CART_VEL_STOP {cid}")

        session._accept_event({"event": "motion", "command_id": cid, "status": "cancelled"})
        move_cid = session.move(("joint_control", "jc"), [0.0, 0.0, 0.0, -1.5, 0.0, 1.5, 0.0])
        self.assertIsNotNone(move_cid)
        with self.assertRaisesRegex(RuntimeError, "already has an active motion"):
            session.start_cartesian_vel(("teleop_control", "left"), 0.18, 0.65, 150.0)

    def test_cartesian_vel_survives_more_than_256_deadman_cycles(self):
        session, reader = self._make_pipe_session()
        owner = ("teleop_control", "left")
        for _ in range(300):
            cid = session.start_cartesian_vel(owner, 0.18, 0.65, 150.0)
            reader.readline()
            session.stop_cartesian_vel(owner, cid)
            reader.readline()
            session._accept_event({"event": "motion", "command_id": cid, "status": "cancelled"})
        self.assertLessEqual(len(session._motions), 65)
        move_cid = session.move(("joint_control", "jc"), [0.0, 0.0, 0.0, -1.5, 0.0, 1.5, 0.0])
        self.assertIsNotNone(move_cid)


class ManifestAndDockerfileTests(unittest.TestCase):
    def test_driver_yaml_registers_teleop_control(self):
        manifest = yaml.safe_load((FR3 / "driver.yaml").read_text(encoding="utf-8"))
        self.assertIn({"name": "teleop_control", "type": "actuator"}, manifest["cards"])

    def test_dockerfile_copies_and_import_checks_without_new_pip_deps(self):
        dockerfile = (FR3 / "Dockerfile").read_text(encoding="utf-8")
        self.assertIn("teleop_control.py", dockerfile)
        self.assertIn(
            'PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=/work:/work/franka/fr3 python3 -c "import common.teleop_contract, hardware, device, teleop_control"',
            dockerfile,
        )
        pip_lines = [line for line in dockerfile.splitlines() if "pip install" in line]
        self.assertEqual(len(pip_lines), 1)

    def test_build_plugins_exposes_teleop_control_contract(self):
        with mock.patch.dict(sys.modules, {"device": device, "hardware": hardware}):
            cards = device.build_plugins(
                {"motion_arm_ips": {"left": "172.16.0.3", "right": "172.16.0.2"}},
                "franka",
                None,
                access_configured=lambda: False,
            )
        for card in (*cards[:4], cards[-1]):
            self.addCleanup(card.stop)
        tools = {t["name"]: t for card in cards for t in card.get_tools()}
        self.assertIn("teleop_control", tools)
        teleop_tool = tools["teleop_control"]
        self.assertEqual(teleop_tool["type"], "actuator")
        self.assertEqual(teleop_tool["topic_in"][0]["format"], GAMEPAD_FORMAT)
        self.assertEqual(teleop_tool["topic_in"][0]["schema"], COMMAND_SCHEMA)


if __name__ == "__main__":
    unittest.main()
