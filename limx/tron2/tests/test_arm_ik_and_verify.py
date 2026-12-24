"""Offline Sprint 1 checks: actual DACH FK, Shanghai scene, MCP and captured motor transport."""
import asyncio
from copy import copy
from itertools import product
import json
import math
from pathlib import Path
import unittest
from unittest.mock import patch

from aiohttp import web
from aiohttp.test_utils import TestClient, TestServer
import numpy as np

from arm_ik import (check_support_trajectory, compute_adaptive_side_grasp_rot, plan_bottle_pick_and_place,
                    plan_bottle_return_to_low_table, solve_tcp_ik)
from common.control.collision_guard import ContactableObject
from device import Adapter
from intrusion import DynamicIntrusionMonitor
from safety_model import DEFAULT_SCENE, build_guard
from test_loco_servo_arm import feed, message, real_transport_plugin
from test_sensors import settings
from tools import verify_safety_guard


GRID = tuple(product((.33, .37, .409, .45), (-.02, .04, .10, .161, .22)))
RADIUS, HEIGHT = .0335, .231
LOW_Z = -.435 + HEIGHT / 2
HIGH = (.56, .12, -.09 + HEIGHT / 2)
OFFSET = (0., 0., -.041)


class MonitorTests(unittest.TestCase):
    def test_sources_clear_independently_and_expire_on_monotonic_clock(self):
        now = [10.]
        monitor = DynamicIntrusionMonitor(clock=lambda: now[0])
        monitor.update(True, "front", .18, ttl_s=2.)
        monitor.update(True, "side", .12, ttl_s=1.)
        self.assertEqual(monitor(), {"intruded": True, "source": "side", "min_distance_m": .12})
        monitor.update(False, "side", 1.)
        self.assertEqual(monitor(), {"intruded": True, "source": "side", "min_distance_m": .12})
        now[0] += 1.
        self.assertEqual(monitor()["source"], "front")
        now[0] += 1.
        self.assertFalse(monitor()["intruded"])

    def test_real_alarm_cannot_be_shortened_but_healthy_heartbeat_outlasts_it(self):
        now = [10.]
        monitor = DynamicIntrusionMonitor(fail_closed_on_stale=True, clock=lambda: now[0])
        monitor.update(True, "front", .12, ttl_s=5.)
        now[0] = 11.
        monitor.update(True, "front", .75, ttl_s=1.)
        now[0] = 13.
        self.assertEqual(monitor(), {"intruded": True, "source": "front", "min_distance_m": .12})
        monitor.update(False, "front", 1., ttl_s=5.)
        self.assertTrue(monitor()["intruded"])
        now[0] = 15.
        self.assertEqual(monitor(), {"intruded": False, "source": "front", "min_distance_m": 1.})
        now[0] = 18.
        self.assertEqual(monitor()["source"], "stale:front")

    def test_verification_can_clear_early_without_registering_a_sensor(self):
        now = [10.]
        monitor = DynamicIntrusionMonitor(fail_closed_on_stale=True, clock=lambda: now[0])
        source = "verify_safety_guard:" + "a" * 32
        monitor.update(True, source, .08)
        self.assertTrue(monitor()["intruded"])
        monitor.update(False, source, .08)
        self.assertFalse(monitor()["intruded"])
        now[0] += 2.
        self.assertFalse(monitor()["intruded"])

    def test_strict_staleness_requires_first_heartbeat_and_fresh_clear(self):
        now = [10.]
        monitor = DynamicIntrusionMonitor(fail_closed_on_stale=True, clock=lambda: now[0])
        self.assertFalse(monitor()["intruded"])
        monitor.update(False, "front", 1., ttl_s=1.)
        now[0] += 1.
        monitor.update(False, "side", 1.)
        self.assertTrue(monitor()["intruded"])
        self.assertIn("front", monitor()["source"])
        monitor.update(False, "front", 1.)
        self.assertFalse(monitor()["intruded"])


class VerifyTests(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        card, self.socket = real_transport_plugin()
        self.adapter = Adapter(None, settings(enabled_cards=["loco_servo_arm", "safety_guard"]),
                               reader=card.reader)
        self.servo = self.adapter.arm_servo
        self.servo.publisher = card.publisher
        self.safety = self.adapter.safety
        self.calls = []
        self.output_counts = []

        async def capture(request):
            body = await request.json()
            if body["method"] == "tools/call":
                params = body["params"]
                self.calls.append((params["name"], params["arguments"]))
            reply = await self.adapter.rpc(request)
            if self.servo.running:
                self.output_counts.append(self.servo.info()["counters"])
            return reply

        app = web.Application()
        app.router.add_post("/mcp", capture)
        self.client = TestClient(TestServer(app))
        await self.client.start_server()
        self.addAsyncCleanup(self.client.close)
        self.addAsyncCleanup(self.adapter.motion.close)
        self.addAsyncCleanup(self.servo.close)

    async def guard(self, action, **args):
        params = {"name": "safety_guard", "arguments": dict(action=action, **args)}
        body = {"jsonrpc": "2.0", "method": "tools/call", "id": 1, "params": params}
        async with self.client.post("/mcp", json=body) as response:
            result = (await response.json())["result"]
        self.assertFalse(result["isError"], result)
        return json.loads(result["content"][0]["text"])

    async def test_concurrent_start_never_loses_watchdog_to_verification_teardown(self):
        owner = {"verify_only": True, "input_topic": "/verify_safety_guard/v" + "a" * 32}
        await self.servo.call(dict(owner, action="start", dry_run=True))
        stop = dict(owner, action="stop")
        start = {"action": "start", "input_topic": "/test/ordinary"}
        stopped, started = await asyncio.gather(self.servo.call(stop), self.servo.call(start),
                                                return_exceptions=True)
        self.assertIsInstance(stopped, dict)
        if isinstance(started, ValueError):
            self.assertFalse(self.servo.running)
            await self.servo.call(start)
        else:
            self.assertIsInstance(started, dict)
        with self.assertRaises(ValueError):
            await self.servo.call(stop)  # stale verification owner
        self.assertEqual(self.servo.input_topic, start["input_topic"])
        self.assertTrue(self.servo.running)
        self.assertIsNotNone(self.servo.watchdog_task)
        self.assertFalse(self.servo.watchdog_task.done())
        self.assertEqual(self.socket.packets, [])

    async def test_report_holds_stream_until_clear_and_fresh_command(self):
        await self.servo.call({"action": "start", "input_topic": "/test/heartbeat"})
        now = [10.]
        self.safety.intrusion._clock = lambda: now[0]
        self.assertFalse(self.safety.intrusion()["intruded"])
        hazard = {"source": "front", "min_distance_m": .12, "ttl_s": 5.}
        state = await self.guard("report_intrusion", intruded=True, **hazard)
        self.assertTrue(state["intrusion"]["intruded"])
        result = await self.guard("check_safety", q_waypoints=[[0.] * 16])
        self.assertEqual(result["kind"], "dynamic_intrusion")
        await feed(self.servo, message())
        self.assertEqual(self.servo.last_outcome["verdict"], "dropped")
        self.assertIsNone(self.safety.status()["last_abort"])
        self.assertFalse(self.safety.busy)
        state = await self.guard("report_intrusion", intruded=False, **hazard)
        self.assertTrue(state["intrusion"]["intruded"])
        now[0] += 5.
        self.assertEqual(self.safety.intrusion()["source"], "stale:front")
        result = await self.guard("check_safety", q_waypoints=[[0.] * 16])
        self.assertEqual(result["kind"], "dynamic_intrusion")
        state = await self.guard("report_intrusion", intruded=False, **hazard)
        self.assertFalse(state["intrusion"]["intruded"])
        self.assertEqual(self.socket.packets, [])
        await feed(self.servo, message(seq=2))
        self.assertTrue(any(p["title"] == "request_servoj" for p in self.socket.packets))

    async def verify(self, mode):
        args = ["--mcp-url", str(self.client.make_url("/mcp")), "--report-out", "verify.json"]
        if mode != "readonly":  # also exercise the safe default
            args += ["--mode", mode]
        with patch.object(Path, "write_text") as write:
            code = await asyncio.to_thread(verify_safety_guard.main, args)
        self.assertEqual(code, 0)
        write.assert_called_once()
        report = json.loads(write.call_args.args[0])
        self.assertTrue(report["ok"], report)
        self.assertEqual(report["mode"], mode)
        latency = report["latency_ms"]
        self.assertEqual(latency["count"], 500)
        for key in ("mean", "p50", "p95", "p99"):
            self.assertTrue(math.isfinite(latency[key]) and latency[key] > 0.)
        self.assertLessEqual(latency["p50"], latency["p95"])
        self.assertLessEqual(latency["p95"], latency["p99"])
        self.assertEqual(len(report["cases"]), 10)
        for case in report["cases"]:
            self.assertTrue(case["ok"], case)
            self.assertIn(case["kind"], ("self_collision", "external_collision", "held_object_collision"))
            self.assertEqual(len(case["closest_pair"]), 2)
        self.assertTrue(report["nominal_ok"])
        checks = [a for _, a in self.calls if a["action"] == "check_safety"]
        self.assertGreaterEqual(len(checks), 513)
        self.assertEqual(checks[:500], [checks[0]] * 500)
        self.assertIn(["d405_L_Link", "head_pitch_Link"],
                      [sorted(c["closest_pair"]) for c in report["cases"]])
        self.assertEqual(self.socket.packets, [])
        return report

    async def test_readonly_uses_only_private_guard_queries(self):
        before = self.safety.status()
        await self.verify("readonly")
        for name, args in self.calls:
            self.assertEqual(name, "safety_guard")
            self.assertIn(args["action"], ("status", "check_safety"))
        self.assertEqual(self.safety.status(), before)
        self.assertFalse(self.servo.running)

    async def test_dry_run_uses_isolated_topic_and_clears_own_report(self):
        report = await self.verify("dry-run-servo")
        self.assertTrue(report["dry_run_ok"])
        commands = [args for name, args in self.calls if name == "loco_servo_arm"]
        actions = [a["action"] for a in commands]
        self.assertEqual([a for a in actions if a != "info"], ["start", "stop"])
        start, stop = commands[actions.index("start")], commands[actions.index("stop")]
        self.assertIs(start["dry_run"], True)
        self.assertTrue(start["input_topic"].startswith("/verify_safety_guard/"))
        self.assertEqual(stop["input_topic"], start["input_topic"])
        for name, args in self.calls:
            if args["action"] not in ("status", "info", "check_safety"):
                self.assertIs(args["verify_only"], True)
        reports = [a for _, a in self.calls if a["action"] == "report_intrusion"]
        self.assertEqual([a["intruded"] for a in reports], [True, False])
        self.assertEqual(reports[0]["source"], reports[1]["source"])
        self.assertEqual(start["input_topic"], "/verify_safety_guard/v" + reports[0]["source"].split(":")[1])
        clear = [a for _, a in self.calls if a["action"] == "clear_latch"]
        self.assertEqual(len(clear), 1)
        self.assertIs(clear[0]["confirm_scene_safe"], True)
        self.assertTrue(self.output_counts)
        self.assertFalse(any(any(snapshot.values()) for snapshot in self.output_counts))
        self.assertFalse(self.safety.intrusion()["intruded"])
        self.assertFalse(self.servo.running)
        self.assertIsNone(self.safety.status()["last_abort"])


class ShanghaiGridTests(unittest.TestCase):
    def test_adaptive_grasp_ik_reaches_every_low_table_target(self):
        guard = build_guard()
        for index, (x, y) in enumerate(GRID):
            with self.subTest(x=x, y=y):
                seed = [0.] * 7 + [.02, -.02, .01, 0., .02, -.03, .02, .01 * (index - 10), .12]
                rot = compute_adaptive_side_grasp_rot((x, y), arm="left")
                forward = np.array([x, y - .16758, 0.])
                np.testing.assert_allclose(-rot[:, 2], forward / np.linalg.norm(forward), atol=1e-6)
                np.testing.assert_allclose(rot[:, 0], [0., 0., 1.], atol=1e-6)
                target = np.array([x, y, LOW_Z]) - rot @ OFFSET
                guard.set_contactable([ContactableObject("water", (x, y, LOW_Z), (RADIUS, HEIGHT))])
                result = solve_tcp_ik("left", target, rot, seed, collision_guard=guard)
                self.assertTrue(result.success, result.reason)
                self.assertTrue(guard.check_pose(result.q).safe)
                self.assertTrue(np.all(result.q >= guard.fk.ik_lower))
                self.assertTrue(np.all(result.q <= guard.fk.ik_upper))
                np.testing.assert_array_equal(result.q[7:], seed[7:])
                tcp = guard.fk(result.q)["left_tcp"]
                position = np.linalg.norm(tcp[:3, 3] - target)
                angle = np.arccos(np.clip((np.trace(rot.T @ tcp[:3, :3]) - 1.) / 2., -1., 1.))
                self.assertLess(position, .004)
                self.assertLess(angle, .03)
                self.assertAlmostEqual(result.pos_error_m, position, places=6)
                self.assertAlmostEqual(result.rot_error_rad, angle, places=6)

    def check_support(self, guard, stage, center):
        held, path = stage.holding, stage.support_waypoints
        surface = center[2] - HEIGHT / 2
        np.testing.assert_allclose(stage.support_xyz_m, (*center[:2], surface), atol=1e-7)
        result = check_support_trajectory(guard, path, held, stage.support_xyz_m)
        self.assertTrue(result.safe, result)
        # Replay as a flat cylinder in base_Link independently of the planner.
        # The centreline endpoints alone miss penetration due to tilted bases.
        bottoms = []
        for a, b in zip(path, path[1:]):
            steps = max(1, math.ceil(np.max(np.abs(np.subtract(a, b))) / .01))
            for q in np.linspace(a, b, steps + 1):
                tcp = guard.fk(q)[held.arm + "_tcp"]
                p = tcp[:3, 3] + tcp[:3, :3] @ held.offset_in_tcp
                axis_z = tcp[2, 0]  # TRON2 grasped bottle axis = TCP +X
                self.assertGreaterEqual(axis_z, math.cos(.002))
                self.assertLessEqual(np.linalg.norm(p[:2] - center[:2]), .0005)
                tilt = RADIUS * math.sqrt(max(0., 1 - axis_z**2))
                bottoms.append(p[2] - HEIGHT / 2 * axis_z - tilt - surface)
        self.assertGreaterEqual(min(bottoms), 0.)
        if stage.support_steps < 0:
            bottoms.reverse()
            path = path[::-1]
        self.assertLessEqual(bottoms[0], .0005)
        self.assertLessEqual(bottoms[-1], .065)
        self.assertTrue(np.all(np.diff(bottoms) >= -1e-7))
        # Standalone actuator M0 must still reject the unsupported capsule model.
        raw = guard.check_pose(path[0], holding=held)
        self.assertEqual(raw.kind, "held_object_collision", raw)
        self.assertIn("low_table" if surface < -.2 else "marble_overhang", raw.closest_pair[1])

    def replay(self, plan, start, source, dest, *, guard=None, arm="left"):
        self.assertTrue(plan.success, plan.reason)
        self.assertFalse(plan.driver_authorized)
        self.assertEqual([stage.name for stage in plan.stages], [
            "pre_grasp", "grasp", "lift_clear_overhang", "over_high_counter", "place", "retreat"])
        guard = build_guard() if guard is None else copy(guard)
        active = slice(0, 7) if arm == "left" else slice(7, 14)
        fixed = np.r_[7:16] if arm == "left" else np.r_[0:7, 14:16]
        previous = start
        for stage in plan.stages:
            path = stage.q_waypoints
            np.testing.assert_array_equal(path[0], previous)
            self.assertEqual(len(path[0]), 16)
            qs = np.asarray(path)
            self.assertTrue(np.all(qs[:, fixed] == np.asarray(start)[fixed]))
            # The first row is the supplied seed or the preceding endpoint.
            q = qs[1:, active]
            slack = np.minimum(q - guard.fk.ik_lower[active], guard.fk.ik_upper[active] - q)
            self.assertGreaterEqual(slack.min(), .04 - 1e-9, stage.name)
            previous = path[-1]
            guard.set_contactable(stage.contactable)
            held = stage.holding
            if stage.name in ("lift_clear_overhang", "over_high_counter", "place"):
                self.assertEqual(held.arm, arm)
                self.assertEqual((held.radius, held.half_length), (RADIUS, HEIGHT / 2))
                np.testing.assert_allclose(held.offset_in_tcp, OFFSET)
                if held.axis_in_tcp is not None:
                    np.testing.assert_allclose(held.axis_in_tcp, (1., 0., 0.))
            else:
                self.assertIsNone(held)
                center = dest if stage.name == "retreat" else source
                self.assertTrue(any(np.allclose(obj.center, center) for obj in stage.contactable))
            transit = stage.transit_waypoints
            if stage.name == "lift_clear_overhang":
                self.assertGreater(stage.support_steps, 0)
                self.assertEqual(stage.support_waypoints[-1], transit[0])
                self.assertEqual(stage.support_waypoints[:-1] + transit, path)
                self.check_support(guard, stage, source)
            elif stage.name == "place":
                self.assertLess(stage.support_steps, 0)
                self.assertEqual(transit[-1], stage.support_waypoints[0])
                self.assertEqual(transit + stage.support_waypoints[1:], path)
                self.check_support(guard, stage, dest)
            else:
                self.assertEqual(transit, path)
            result = guard.check_trajectory(transit, holding=held or False)
            self.assertTrue(result.safe, (stage.name, result))
        return previous

    @staticmethod
    def calibrated_guard():
        # Keep every wall, skirt and margin. Rebuild all 24 marble OBBs via the scene loader.
        scene = json.loads(DEFAULT_SCENE.read_text(encoding="utf-8"))
        table = next(o for o in scene["static_obstacles"] if o["name"] == "low_table")
        table["center"][2] = -.460
        scene["counter"].update(z_m=[-.225, -.175], radius_m=[2.13, 2.47])
        with patch.object(Path, "read_text", return_value=json.dumps(scene)):
            return build_guard(DEFAULT_SCENE)

    def test_mirrored_roundtrips_follow_scene_and_avoid_wrist_stops(self):
        start = [0.] * 14 + [.1, .15]
        default, site = build_guard(DEFAULT_SCENE), self.calibrated_guard()
        # Each high placement straddles an internal seam between marble sectors.
        for arm, sign in (("left", 1), ("right", -1)):
            for guard, x, table, marble in ((default, .56, -.435, -.09),
                                             (site, .60, -.440, -.175),
                                             (site, .61, -.440, -.175)):
                with self.subTest(arm=arm, x=x):
                    low = (.409, sign * .161, table + HEIGHT / 2)
                    high = (x, sign * .12, marble + HEIGHT / 2)
                    # Check automatic heights and the explicit override API on actual geometry.
                    kwargs = dict(low_table_z_m=table, high_surface_z_m=marble) if x == .61 else {}
                    forward = plan_bottle_pick_and_place(low, high, start, guard, arm=arm, **kwargs)
                    retreat = self.replay(forward, start, low, high, guard=guard, arm=arm)
                    reverse = plan_bottle_return_to_low_table(high, low[:2], retreat, guard, arm=arm, **kwargs)
                    self.replay(reverse, retreat, high, low, guard=guard, arm=arm)
                    self.assertFalse(guard.contactable)
                    self.assertIsNone(guard.held_object)

    def test_stale_support_calibration_returns_no_stages(self):
        guard = self.calibrated_guard()
        start = [0.] * 16
        low = (.409, .161, -.440 + HEIGHT / 2)
        high = (.60, .12, -.175 + HEIGHT / 2)
        # Explicit numbers agree with the input centre, but not the actual table/counter.
        for plan in (plan_bottle_pick_and_place((*low[:2], LOW_Z), high, start, guard, low_table_z_m=-.435),
                     plan_bottle_return_to_low_table((*high[:2], HIGH[2]), low[:2], start, guard,
                                                     high_surface_z_m=-.09),
                     plan_bottle_pick_and_place(low, (.58, .12, high[2]), start, guard)):
            self.assertFalse(plan.success)
            self.assertTrue(plan.reason)
            self.assertEqual(plan.stages, ())

    def test_full_size_bottle_roundtrip_at_every_grid_point(self):
        guard = build_guard()
        start = [0.] * 16
        for x, y in GRID:
            with self.subTest(x=x, y=y):
                low = (x, y, LOW_Z)
                forward = plan_bottle_pick_and_place(low, HIGH, start, guard)
                retreat = self.replay(forward, start, low, HIGH)
                reverse = plan_bottle_return_to_low_table(HIGH, (x, y), retreat, guard)
                self.replay(reverse, retreat, HIGH, low)
                self.assertFalse(guard.contactable)
                self.assertIsNone(guard.held_object)
