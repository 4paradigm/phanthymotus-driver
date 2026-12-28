"""Offline DACH TRON2A geometry, real guards and captured vendor packets."""
import asyncio
import json
import os
from pathlib import Path
from tempfile import TemporaryDirectory
import time
import unittest
from unittest.mock import AsyncMock, Mock, patch

import numpy as np

from common.control.collision_guard import ContactableObject, HeldObjectSpec
import safety_guard
import safety_model
from safety_model import build_guard
from test_loco_servo_arm import feed, message, real_transport_plugin
from vendor import MoveError, safety_for


# Native radians, L7 + R7 + pitch,yaw. Fixed offline URDF IK fixtures, not a
# search using the guard under test. Never send these configurations to hardware.
TORSO = [-0.077, 0.426, -1.542, -2.268, 0, -0.129, -0.186] + [0.] * 9
HEAD = [-1.885, -0.236, -0.533, -2.048, 0, -0.047, 0.103] + [0.] * 9
CLASH = [-1.068, 0.051, -0.748, -1.811, 0, -0.002, 0.06] + [-1.068, -0.051, 0.748, -1.811, 0, -0.002, -0.06] + [0.] * 2
CROSS = [-1.197, -0.239, -1.373, -1.927, -0.628, -0.089, -0.644, -1.715, 0, 0, -0.5, 0, 0, 0] + [0.] * 2
TABLE = [-0.419, 0.318, -1.032, -0.91, 0, 0.174, -0.008] + [0.] * 9
LIP = [-0.936, 0.373, -0.804, -1.095, 0, 0.146, 0.044] + [0.] * 9

# Side grasp, TCP X upright: approach x=.30 -> .40 m, lift 7 cm,
# Held capsule bottom at -.415: 20 mm above the low table, not a resting
# release or a test of physical grasp. Translate y=.20 -> .30 m, lower and withdraw. Other arm at rest.
APPROACH = [0.5431, 0.20812, -0.08526, -1.84554, 0.12576, -0.28274, 0.1911] + [0.] * 9
PICK = [0.25065, 0.19357, -0.10215, -1.71596, 0.15948, -0.12444, 0.15014] + [0.] * 9
LIFT = [0.24865, 0.21065, -0.07316, -2.00076, 0.18507, 0.16055, 0.17574] + [0.] * 9
CARRY = [0.29259, 0.42658, 0.10904, -1.89747, 0.43611, 0.0503, 0.06396] + [0.] * 9
PLACE = [0.26757, 0.38282, 0.04057, -1.61874, 0.38535, -0.20691, 0.00359] + [0.] * 9
RETREAT = [0.57765, 0.39414, 0.09167, -1.74662, 0.39502, -0.37797, 0.03595] + [0.] * 9
BELOW = [-0.24898, 0.13295, -0.13865, -1.22026, 0.16037, -0.11833, 0.06266] + [0.] * 9
ABOVE = [-1.02291, 0.52254, -0.63336, -2.04018, 1.32165, 0.7854, 1.10741] + [0.] * 9
CLIP = [-0.26803, 0.1537, -0.11459, -1.58753, 0.18107, 0.26455, 0.09606] + [0.] * 9
SIDE = [-0.31605, 0.39389, -0.01372, -0.97869, 0.38545, -0.24047, -0.21728] + [0.] * 9
HELD = HeldObjectSpec("left", (0., 0., -.030), .065, .03)


def bottle(y):
    return ContactableObject("water", (.4, y, -.32), (.03, .19))


class GuardedTransportTests(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        self.card, self.socket = real_transport_plugin()
        self.reader = self.card.reader
        self.safety = safety_for(self.reader)
        self.socket.feedback.q = [0.] * 16
        self.reader.head_control_status = AsyncMock(return_value={"vr_head_follow": False})

    async def send(self, q):
        with self.reader.pose_servo({}) as token:
            await self.reader.send_arm_servoj(q, token)

    async def assert_blocked(self, start, target, kind, *parts):
        self.socket.feedback.q = start
        guard = self.safety.guard
        self.assertTrue(guard.check_pose(start).safe)
        result = guard.check_trajectory([start, target])
        self.assertFalse(result.safe, result)
        self.assertEqual(result.kind, kind, result)
        self.assertLessEqual(result.min_clearance_m, 0.)
        for part in parts:
            self.assertIn(part, " ".join(result.closest_pair))
        with self.assertRaises(MoveError):
            await self.send(target)
        self.assertEqual(self.socket.packets, [])
        abort = self.safety.status()["last_abort"]
        self.assertEqual(abort["kind"], kind)
        self.assertEqual(tuple(abort["closest_pair"]), result.closest_pair)

    async def test_arm_torso(self):
        await self.assert_blocked(APPROACH, TORSO, "self_collision", "base_")

    async def test_arm_head(self):
        await self.assert_blocked(ABOVE, HEAD, "self_collision", "head_")

    async def test_arm_arm(self):
        start = CLASH.copy()
        start[1], start[8] = .8, -.8
        await self.assert_blocked(start, CLASH, "self_collision", "_L_", "_R_")

    async def test_wrist_upper_arm(self):
        start = CROSS.copy()
        start[2] -= .2
        await self.assert_blocked(start, CROSS, "self_collision", "wrist_roll_L", "proximal_yaw_R")

    async def test_low_table(self):
        await self.assert_blocked(PICK, TABLE, "external_collision", "low_table")

    async def test_marble_lip(self):
        await self.assert_blocked(ABOVE, LIP, "external_collision", "marble_overhang")

    async def test_contactable_does_not_exempt_wrist(self):
        self.assertTrue(self.safety.check_trajectory([SIDE, BELOW]).safe)
        self.safety.set_contactable([ContactableObject("water", (.34, .24, -.34), (.03, .19))])
        await self.assert_blocked(SIDE, BELOW, "external_collision", "wrist_", "water")

    async def test_swept_marble_safe_endpoints(self):
        self.assertTrue(self.safety.guard.check_pose(ABOVE).safe)
        await self.assert_blocked(BELOW, ABOVE, "external_collision", "marble_overhang")
        self.assertGreater(self.safety.status()["last_abort"]["violating_step"], 0)

    async def test_held_bottle_hits_marble_with_links_clear(self):
        self.assertTrue(self.safety.check_trajectory([BELOW, CLIP]).safe)
        self.safety.set_holding(HELD)
        await self.assert_blocked(BELOW, CLIP, "held_object_collision", "marble_overhang")

    async def test_intrusion_holds_stream_and_resumes_on_fresh_target(self):
        hazard = {"intruded": True, "source": "person", "min_distance_m": .08}
        self.safety.guard.dynamic_intrusion_provider = lambda: hazard
        await self.card.call({"action": "start", "input_topic": "/test/safety"})
        self.addAsyncCleanup(self.card.close)
        await feed(self.card, message())
        self.assertEqual(self.card.last_outcome["verdict"], "dropped")
        self.assertEqual(self.socket.packets, [])
        self.assertIsNone(self.safety.status()["last_abort"])
        hazard["intruded"] = False
        await feed(self.card, message(seq=2))
        self.assertTrue(any(p["title"] == "request_servoj" for p in self.socket.packets))

    async def test_pick_carry_and_place(self):
        self.socket.feedback.q = APPROACH
        self.safety.set_contactable([bottle(.2)])
        result = self.safety.guard.check_pose(PICK)
        self.assertTrue(result.safe and result.in_contactable_approach, result)
        self.assertEqual(result.recommended_speed_scale, .35)
        self.assertEqual(result.max_gripper_force, 40)
        await self.send(PICK)
        self.safety.set_contactable([])
        self.safety.set_holding(HELD)
        for q in (LIFT, CARRY, PLACE):
            await self.send(q)
        self.safety.set_holding(None)
        self.safety.set_contactable([bottle(.3)])
        await self.send(RETREAT)
        self.assertEqual([p["data"]["q"] for p in self.socket.packets],
                         [PICK, LIFT, CARRY, PLACE, RETREAT])

    async def test_moveh_rejects_wrist_camera_collision(self):
        self.socket.feedback.q = [-1.532, .075, -.574, -2.045, .542, .294, .515] + [0.] * 8 + [-1.5]
        self.assertTrue(self.safety.guard.check_pose(self.socket.feedback.q).safe)
        with self.assertRaises(MoveError):
            await self.reader.send_moveh([0., 0.], 3.)
        self.assertEqual(set(self.safety.status()["last_abort"]["closest_pair"]),
                         {"d405_L_Link", "head_pitch_Link"})
        self.assertEqual(self.socket.packets, [])

    async def test_discrete_movej_preflights_entire_sweep(self):
        self.socket.feedback.q = BELOW
        with self.assertRaises(MoveError):
            await self.reader.send_movej(ABOVE[:14], 3.)
        self.assertEqual(self.safety.status()["last_abort"]["kind"], "external_collision")
        self.assertEqual(self.socket.packets, [])

    async def test_pose_servoj_preflights_entire_sweep(self):
        self.socket.feedback.q = BELOW
        with self.reader.pose_servo({}) as token, self.assertRaises(MoveError):
            await self.reader.send_pose_servoj(ABOVE, token)
        self.assertEqual(self.safety.status()["last_abort"]["kind"], "external_collision")
        self.assertEqual(self.socket.packets, [])

    def guard_call(self, action, **args):
        result = safety_guard.call(self.safety, dict(action=action, **args))
        return json.loads(json.dumps(result, allow_nan=False))

    def report(self, intruded):
        return self.guard_call("report_intrusion", source="front", intruded=intruded,
                               min_distance_m=.04, ttl_s=1.)

    def assert_hard_latch(self):
        state = self.safety.status()
        self.assertEqual(state["recovery"], "hard_latch", state)
        self.assertTrue(state["busy"])
        self.assertTrue(state["reason"])
        self.assertTrue(state["manual_unload_required"])
        self.assertEqual(state["last_abort"]["kind"], "dynamic_intrusion")
        self.assertEqual(self.safety.protected_arm, "left")

    @patch.dict("os.environ", SAFETY_OPERATOR_TOKEN="fixture-key")
    async def test_loaded_report_stops_stream_until_clear_heartbeat_and_operator(self):
        self.card.adapter.arm_servo = self.card
        self.safety.adapter = self.card.adapter
        self.socket.feedback.q = BELOW
        self.safety.set_holding(HELD)
        await self.card.call({"action": "start", "input_topic": "/test/loaded"})
        self.addAsyncCleanup(self.card.close)
        self.card.target, self.card.gripper_target = BELOW, (.4, .5)
        clear = dict(confirm_scene_safe=True, operator_token="fixture-key")
        clock = self.safety.intrusion._clock = Mock(return_value=1.)
        self.report(True)
        self.assert_hard_latch()
        self.assertTrue(self.card.paused)
        self.assertIsNone(self.card.target)
        self.assertIsNone(self.card.gripper_target)
        self.assertIsNone(self.safety._task)  # No automatic retraction.
        await self.card.call({"action": "stop"})
        with self.assertRaises(ValueError):
            self.guard_call("clear_latch", **clear)
        self.report(True)
        clock.return_value += 1.1
        self.assertTrue(self.safety.intrusion()["intruded"])  # Expired, not a fresh clear.
        self.assertFalse(self.report(False)["intrusion"]["intruded"])
        self.assert_hard_latch()
        for action, args in (("set_holding", {"holding": None}), ("reload_scene", {}),
                             ("set_contactable", {"objects": []}),
                             ("clear_latch", {"confirm_scene_safe": True}),
                             ("clear_latch", {"confirm_scene_safe": True, "verify_only": True})):
            with self.assertRaises(ValueError):
                self.guard_call(action, **args)
        with self.assertRaises(MoveError):
            await self.send(BELOW)
        self.assert_hard_latch()
        self.assertEqual(self.socket.packets, [])
        self.guard_call("clear_latch", **clear)
        self.assertFalse(self.safety.busy)
        self.assertIsNone(self.safety.guard.held_object)
        await self.send(BELOW)
        self.assertEqual([p["title"] for p in self.socket.packets], ["request_servoj"])

    async def test_stale_loaded_preview_is_read_only_but_live_preflight_latches(self):
        self.socket.feedback.q = BELOW
        self.safety.set_holding(HELD)
        with patch.object(self.safety.intrusion, "_clock", return_value=1.) as clock:
            self.report(False)
            clock.return_value += 1.1
            preview = self.guard_call("check_safety", q_waypoints=[BELOW])
            self.assertEqual(preview["kind"], "dynamic_intrusion")
            self.assertFalse(self.safety.busy)
            self.assertIsNone(self.safety.status()["last_abort"])
            with self.assertRaises(MoveError) as error:
                await self.send(BELOW)
            self.assertEqual(error.exception.code, "dynamic_intrusion")
        self.assert_hard_latch()
        self.assertEqual(self.socket.packets, [])

    async def test_loaded_stale_stream_pauses_before_any_output(self):
        self.card.adapter.arm_servo = self.card
        self.safety.adapter = self.card.adapter
        self.safety.set_holding(HELD)
        await self.card.call({"action": "start", "input_topic": "/test/stale"})
        self.addAsyncCleanup(self.card.close)
        with patch.object(self.safety.intrusion, "_clock", return_value=1.) as clock:
            self.report(False)
            clock.return_value += 1.1
            await feed(self.card, message())
        self.assert_hard_latch()
        self.assertTrue(self.card.paused)
        self.assertEqual(self.socket.packets, [])

    def test_empty_or_verification_report_does_not_latch(self):
        with patch.object(self.safety.intrusion, "_clock", return_value=1.) as clock:
            self.assertTrue(self.report(True)["intrusion"]["intruded"])
            self.assertFalse(self.safety.busy)
            clock.return_value += 1.1
            self.report(False)
            self.safety.set_holding(HELD)
            # Exercise the runtime exclusion independently of MCP ownership checks.
            self.safety.report_intrusion(True, "verify_safety_guard:" + "1" * 32, .04)
            self.assertTrue(self.safety.intrusion()["intruded"])
            self.assertFalse(self.safety.busy)
            self.assertIsNone(self.safety.status()["last_abort"])
            self.assertEqual(self.socket.packets, [])

    def test_mcp_flat_bottle_preserves_table_margin_and_capsule_default(self):
        payload = dict(arm="left", offset_in_tcp=[.01675, 0., -.03], half_length=.11575, radius=.032)
        cylinder = dict(payload, shape="cylinder")
        query = dict(q_waypoints=[PICK])
        capsule = self.guard_call("check_safety", holding=payload, **query)
        self.assertEqual(capsule["kind"], "held_object_collision")
        self.assertEqual(capsule, self.guard_call("check_safety", holding=dict(payload, shape="capsule"), **query))
        # At PICK the TCP +X axis points up. The base clears the table by
        # 16 or 14 mm (within 5 microns due to rounded q), before its 15 mm margin.
        for x, safe in ((.01675, True), (.01475, False)):
            spec = dict(cylinder, offset_in_tcp=[x, 0., -.03])
            result = self.guard_call("check_safety", holding=spec, **query)
            self.assertEqual(result["closest_pair"], ["held_object", "low_table"])
            self.assertEqual(result["kind"], "safe" if safe else "held_object_collision")
            self.assertIs(result["safe"], safe)
            self.assertAlmostEqual(result["min_clearance_m"], .001 if safe else -.001, delta=5e-6)
        for invalid in (None, True, 0, "Cylinder", "box", [], {}):
            bad = dict(cylinder, shape=invalid)
            with self.assertRaises(ValueError):
                self.guard_call("set_holding", holding=bad)
            with self.assertRaises(ValueError):
                self.guard_call("check_safety", holding=bad, **query)
        self.assertIsNone(self.safety.guard.held_object)
        state = self.guard_call("set_holding", holding=cylinder)
        self.assertEqual(state["holding"]["shape"], "cylinder")
        self.assertTrue(self.guard_call("check_safety", **query)["safe"])
        self.assertEqual(self.socket.packets, [])

    async def test_main_accepts_64_waypoint_guard_request_but_limits_body_size(self):
        from aiohttp.test_utils import TestClient, TestServer
        from device import Adapter
        from main import make_app
        from test_sensors import settings

        adapter = Adapter(None, settings(enabled_cards=["safety_guard"]), reader=self.reader)
        path = [list(np.asarray(PICK) + step) for step in np.linspace(.001, .005, 64)]
        args = {"action": "check_safety", "q_waypoints": path}
        request = {"jsonrpc": "2.0", "id": 1, "method": "tools/call",
                   "params": {"name": "safety_guard", "arguments": args}}
        body = json.dumps(request, separators=(",", ":")).encode()
        self.assertGreater(len(body), 16 * 1024)
        async with TestClient(TestServer(make_app(adapter))) as client:
            response = await client.post("/mcp", data=body)
            self.assertEqual(response.status, 200)
            result = (await response.json())["result"]
            self.assertFalse(result["isError"], result)
            self.assertTrue(json.loads(result["content"][0]["text"])["safe"])
            # Padding with whitespace leaves the same valid JSON request.
            oversized = await client.post("/mcp", data=body.ljust(64 * 1024 + 1))
            self.assertEqual(oversized.status, 413)
        self.assertEqual(self.socket.packets, [])

    def test_flat_bottle_lifts_from_table_and_marble_only_on_a_clearing_path(self):
        # Fixed DACH IK: lift 35 mm from a 0.35 mm gap, TCP +X up. No planner search.
        holding = dict(arm="left", shape="cylinder", offset_in_tcp=[0., 0., -.041],
                       half_length=.11575, radius=.032)

        def check(*path):
            return self.guard_call("check_safety", holding=holding, q_waypoints=list(path))

        for support, q0, q1 in (
                ("low_table",
                 [0.19553281, 0.29998413, -0.40711265, -1.73061451, 0.19113633, -0.13939674, 0.43962551],
                 [0.19808085, 0.31716924, -0.39597362, -1.87776107, 0.20652556, -0.00258336, 0.46065863]),
                ("marble_overhang",
                 [-1.1350129, 0.57539001, -0.53133136, -1.14718891, 0.7772725, 0.48216331, -1.11964874],
                 [-1.21058746, 0.57023558, -0.53449882, -1.14925107, 0.78548174, 0.55720087, -1.11502475]),
        ):
            with self.subTest(support=support):
                start, end = q0 + [0.] * 9, q1 + [0.] * 9
                before = check(start)
                self.assertEqual(before["kind"], "held_object_collision")
                self.assertIn(support, before["closest_pair"][1])
                self.assertAlmostEqual(before["min_clearance_m"], -.01465, delta=.00005)
                self.assertTrue(check(end)["safe"])
                lift = check(start, end)
                self.assertTrue(lift["safe"], lift)
                self.assertGreater(lift["min_clearance_m"], 0.)
                self.assertFalse(check(start, start)["safe"])
                self.assertFalse(check(end, start)["safe"])
                self.assertFalse(check(start, end, start, end)["safe"])
                self.assertEqual(check(start), before)
                self.assertIsNone(self.safety.guard.held_object)
        self.assertEqual(self.socket.packets, [])

    def test_scene_override_reload(self):
        key = "TRON2_SAFETY_SCENE"
        self.assertEqual(safety_model.SCENE_ROOTS, (Path("/config/tron2"), Path("/work")))
        with TemporaryDirectory() as tmp, patch.dict(os.environ):
            os.environ.pop(key, None)
            self.safety.reload_scene()
            self.assertIs(self.safety.status()["calibration_verified"], False)
            default = self.safety.status()["static_obstacles"]
            self.assertIn("low_table", default)
            self.safety.set_holding(HELD)
            base = Path(tmp).resolve()
            roots = (base / "config/tron2", base / "work")
            scene = json.loads(safety_model.DEFAULT_SCENE.read_text())
            with patch.object(safety_model, "SCENE_ROOTS", roots):
                for root in roots:
                    root.mkdir(parents=True)
                    scene["static_obstacles"][0]["name"] = root.name
                    path = root / "site.json"
                    path.write_text(json.dumps(scene))
                    os.environ[key] = str(path)
                    self.safety.reload_scene()
                    self.assertIn(root.name, self.safety.status()["static_obstacles"])
                    self.assertIs(self.safety.status()["calibration_verified"], False)
                    self.assertIs(self.safety.guard.held_object, HELD)
                    self.assertIs(self.safety.guard.dynamic_intrusion_provider, self.safety.intrusion)
                os.environ[key] = ""
                self.safety.reload_scene()
                self.assertEqual(self.safety.status()["static_obstacles"], default)
                self.assertIs(self.safety.status()["calibration_verified"], False)

    def test_calibration_follows_only_validated_scene_override(self):
        with TemporaryDirectory() as tmp, patch.dict(os.environ):
            root = Path(tmp).resolve()
            path = root / "site.json"
            os.environ["TRON2_SAFETY_SCENE"] = str(path)
            scene = json.loads(safety_model.DEFAULT_SCENE.read_text())
            with patch.object(safety_model, "SCENE_ROOTS", (root,)):
                for flag in (False, None, 1, "true", [True], {"verified": True}, True):
                    with self.subTest(flag=flag):
                        scene["calibration_verified"] = flag
                        path.write_text(json.dumps(scene))
                        self.safety.reload_scene()
                        self.assertIs(self.safety.status()["calibration_verified"], flag is True)
                self.assertIs(build_guard(path).calibration_verified, False)
                verified = self.safety.guard
                path.write_text("{")
                with self.assertRaises(ValueError):
                    self.safety.reload_scene()
                self.assertIs(self.safety.guard, verified)
                self.assertIs(self.safety.status()["calibration_verified"], True)
                del scene["calibration_verified"]
                path.write_text(json.dumps(scene))
                self.safety.reload_scene()
                self.assertIs(self.safety.status()["calibration_verified"], False)

    def test_scene_override_rejects_escapes_without_replacing_guard(self):
        with TemporaryDirectory() as tmp, patch.dict(os.environ):
            base = Path(tmp).resolve()
            root, outside, alias = base / "work", base / "work-other", base / "config"
            root.mkdir()
            outside.mkdir()
            alias.symlink_to(outside, target_is_directory=True)
            valid = safety_model.DEFAULT_SCENE.read_text()
            (outside / "scene.json").write_text(valid)
            (root / "scene.json").write_text(valid)
            (root / "bad.json").write_text("{")
            (root / "empty.json").write_text("{}")
            reduced = json.loads(valid)
            reduced["static_obstacles"][0]["margin_m"] = .001
            (root / "reduced.json").write_text(json.dumps(reduced))
            (root / "link").symlink_to(outside, target_is_directory=True)
            (root / "escape.json").symlink_to(outside / "scene.json")
            original = self.safety.guard
            with patch.object(safety_model, "SCENE_ROOTS", (root, alias)):
                for path in ("scene.json", " ", outside / "scene.json", alias / "scene.json",
                             root / "../work/scene.json", root / "link/scene.json", root / "escape.json",
                             root / "missing.json", root, root / "bad.json",
                             root / "empty.json", root / "reduced.json"):
                    with self.subTest(path=path):
                        os.environ["TRON2_SAFETY_SCENE"] = str(path)
                        with self.assertRaises(ValueError):
                            self.safety.reload_scene()
                        self.assertIs(self.safety.guard, original)
                # A trusted caller may still explicitly select a file outside these roots.
                self.assertTrue(build_guard(outside / "scene.json").static_obstacles)

    def test_mcp_dry_run_and_scene(self):
        call = self.guard_call

        self.assertIsNone(call("status")["last_abort"])
        obj = {"name": "water", "center": [.4, .2, -.32],
               "half_extents_or_radius_height": [.03, .19]}
        call("set_contactable", objects=[obj])
        self.assertTrue(call("check_safety", q_waypoints=[PICK])["in_contactable_approach"])
        call("set_contactable", objects=[])
        call("set_holding", holding={"arm": "left", "offset_in_tcp": [0., 0., -.030],
                                     "half_length": .065, "radius": .03})
        self.assertEqual(call("check_safety", q_waypoints=[BELOW, CLIP])["kind"],
                         "held_object_collision")
        call("set_holding", holding=None)
        call("reload_scene")
        self.assertTrue(call("check_safety", q_waypoints=[BELOW, CLIP])["safe"])
        for args in ({"action": "reload_scene", "path": "custom.json"},
                     {"action": "check_safety", "q_waypoints": [PICK[:14]]}):
            with self.assertRaises(ValueError):
                safety_guard.call(self.safety, args)
        self.assertIsNone(call("status")["last_abort"])
        self.assertEqual(self.socket.packets, [])

    async def test_stream_rejects_collision_before_servo_or_grippers(self):
        # The first velocity-limited step must cross the lip, not start inside it.
        self.socket.feedback.q = [a + .12 * (b - a) for a, b in zip(BELOW, ABOVE)]
        self.assertTrue(self.safety.guard.check_pose(self.socket.feedback.q).safe)
        await self.card.call({"action": "start", "input_topic": "/test/safety"})
        self.addAsyncCleanup(self.card.close)
        msg = message()
        msg["values"] = ABOVE[:7] + [.2] + ABOVE[7:14] + [.8] + ABOVE[14:]
        await feed(self.card, msg)
        outcome = self.card.last_outcome
        self.assertEqual(outcome["verdict"], "aborted", outcome)
        self.assertEqual(outcome["collision"]["kind"], "external_collision")
        self.assertEqual(self.socket.packets, [])

    async def test_normal_placement_can_open_declared_hand_with_caps(self):
        self.socket.feedback.q = PLACE
        self.safety.set_holding(HELD)
        self.safety.set_contactable([bottle(.3)])
        await self.reader.send_gripper({"left_opening": 94, "left_speed": 70, "left_force": 50})
        with self.reader.pose_servo({}) as token:
            await self.reader.send_arm_grippers((1., .5), token)
        direct, paired = [packet["data"] for packet in self.socket.packets]
        self.assertEqual(direct, {"left_opening": 94, "left_speed": 35, "left_force": 40})
        self.assertEqual((paired["left_opening"], paired["right_opening"]), (100, 50))
        for side in ("left", "right"):
            self.assertEqual((paired[side + "_speed"], paired[side + "_force"]), (35, 40))
        self.assertIsNotNone(self.safety.guard.held_object)

    async def test_manual_unload_after_abort_protects_only_loaded_hand(self):
        self.socket.feedback.q = BELOW
        self.safety.set_holding(HELD)
        with self.assertRaises(MoveError):
            await self.send(CLIP)
        self.assertTrue(self.safety.status()["manual_unload_required"])
        # A stale/missing payload projection must not unprotect the latched hand.
        self.safety.guard.set_holding(None)
        self.safety._manual = False  # Only the pinned arm remains.
        with self.assertRaises(ValueError):
            self.safety.set_holding(None)
        with self.assertRaises(MoveError):
            await self.send(TORSO)  # Another abort cannot overwrite the pin.
        self.assertTrue(self.safety.status()["manual_unload_required"])
        self.assertEqual(self.safety.protected_arm, "left")
        request = {"left_opening": 94, "left_speed": 70, "left_force": 30}
        with self.assertRaises(MoveError) as error:
            await self.reader.send_gripper(request)
        self.assertEqual(error.exception.code, "gripper_holding")
        self.assertIs(error.exception.motion_sent, False)
        self.assertEqual(self.socket.packets, [])
        with self.reader.pose_servo({}) as token:
            await self.reader.send_arm_grippers((1., .5), token)
        self.assertEqual(self.socket.packets[-1]["data"],
                         {"right_opening": 50, "right_speed": 100, "right_force": 50})
        self.safety.clear_latch(True)
        await self.reader.send_gripper(request)
        self.assertEqual(self.socket.packets[-1]["data"], request)

    async def test_servoj_fast_path_and_measured_breadcrumb(self):
        guard, history = self.safety.guard, self.safety.retractor
        for send in (self.reader.send_arm_servoj, self.reader.send_pose_servoj):
            for delta in ((.05,), (.051,), (.03, .03)):
                with (
                    self.subTest(writer=send.__name__, delta=delta),
                    self.reader.pose_servo({}) as token,
                    patch.object(guard, "check_pose", wraps=guard.check_pose) as pose,
                    patch.object(guard, "check_trajectory", wraps=guard.check_trajectory) as sweep,
                    patch.object(history, "record", wraps=history.record) as record,
                ):
                    start = self.socket.feedback.q = [0.] * 16
                    target = list(delta) + start[len(delta):]
                    await send(target, token)
                    self.assertEqual(self.socket.packets[-1]["data"]["q"], target)
                    self.assertEqual(list(record.call_args.args[0]), start)
                    if sum(delta) <= .05:
                        sweep.assert_not_called()
                        pose.assert_called_once()
                        self.assertEqual(list(pose.call_args.args[0]), target)
                    else:
                        sweep.assert_called_once()

    async def test_servoj_short_step_still_checks_freshness_and_held_collision(self):
        self.safety.set_holding(HELD)
        # Consecutive samples straddle the marble lip inside the L1 fast path.
        start, target = np.linspace(BELOW, CLIP, 21)[14:16].tolist()
        self.assertLessEqual(np.sum(np.abs(np.subtract(start, target))), .05)
        self.assertTrue(self.safety.guard.check_pose(start).safe)
        self.socket.feedback.q = start
        for send in (self.reader.send_arm_servoj, self.reader.send_pose_servoj):
            with self.subTest(writer=send.__name__), self.reader.pose_servo({}) as token:
                self.socket.feedback.age = 4.
                with self.assertRaises(MoveError) as stale:
                    await send(target, token)
                self.assertEqual(stale.exception.code, "safety_feedback")
                self.socket.feedback.age = .001
                with self.assertRaises(MoveError) as collision:
                    await send(target, token)
                self.assertEqual(collision.exception.code, "held_object_collision")
                self.assertEqual(self.safety.status()["last_abort"]["kind"], "held_object_collision")
        self.assertEqual(len(self.safety.retractor), 0)
        self.assertEqual(self.socket.packets, [])

    async def test_motion_uncertainty_requires_ambiguous_submission(self):
        from aiohttp import WSMsgType

        for name, args in (("send_movej", ([0.] * 14, 1.)), ("send_moveh", ([0., 0.], 1.)),
                           ("send_gripper", ({"left_opening": 94, "left_speed": 70, "left_force": 30},))):
            for failure, error, uncertain in (("pre_send", ValueError, False),
                                              ("pre_send", RuntimeError, False),
                                              ("rejected", MoveError, False),
                                              ("notify_invalid_request", MoveError, False),
                                              ("malformed", MoveError, True),
                                              ("disconnect", MoveError, True),
                                              ("cancel", asyncio.CancelledError, True)):
                with self.subTest(writer=name, failure=failure, error=error):
                    card, socket = real_transport_plugin()
                    reader = card.reader
                    reader.head_control_status = AsyncMock(return_value={"vr_head_follow": False})

                    async def send(packet):
                        if failure == "pre_send":
                            raise error("serialization failed")
                        socket.packets.append(packet)
                        if failure == "disconnect":
                            raise OSError("connection lost")
                        if failure == "cancel":
                            raise asyncio.CancelledError
                        reply = dict(packet, title=packet["title"].replace("request_", "response_"),
                                     data={"result": "rejected"} if failure == "rejected" else {})
                        if failure == "notify_invalid_request":
                            reply["title"] = failure
                        socket.receive = AsyncMock(return_value=Mock(type=WSMsgType.TEXT, data=json.dumps(reply)))
                        await reader.receive(socket, time.monotonic() + 1.)

                    socket.send_json = send
                    paired = name == "send_gripper" and failure == "notify_invalid_request"
                    with self.assertRaises(error) as raised:
                        if paired:
                            with reader.pose_servo({}) as token:
                                await reader.send_arm_grippers((.2, .8), token)
                        else:
                            await getattr(reader, name)(*args)
                    if paired:
                        self.assertIsNone(token["error"])
                    if failure in ("rejected", "notify_invalid_request"):
                        self.assertEqual(raised.exception.code, "vendor_rejected")
                    self.assertEqual(len(socket.packets), 0 if failure == "pre_send" else 1)
                    self.assertIs(reader.motion_uncertain, uncertain)

    def assert_gripper_caps(self):
        packet = next(p for p in self.socket.packets if p["title"] == "request_set_limx_2fclaw_cmd")
        for side in ("left", "right"):
            self.assertEqual(packet["data"][side + "_speed"], 35)
            self.assertEqual(packet["data"][side + "_force"], 40)

    async def test_gripper_caps_at_measured_contact(self):
        self.safety.set_contactable([bottle(.2)])
        self.socket.feedback.q = PICK
        with self.reader.pose_servo({}) as token:
            await self.reader.send_arm_grippers((.2, .8), token)
        self.assert_gripper_caps()

    async def test_stream_caps_grippers_before_reaching_contact(self):
        self.safety.set_contactable([bottle(.2)])
        start = APPROACH.copy()
        start[0] += .006  # Just outside approach, within one velocity-limited step.
        self.socket.feedback.q = start
        self.assertFalse(self.safety.guard.check_pose(start).in_contactable_approach)
        await self.card.call({"action": "start", "input_topic": "/test/gripper_limits"})
        self.addAsyncCleanup(self.card.close)
        msg = message()
        msg["values"] = PICK[:7] + [.2] + PICK[7:14] + [.8] + PICK[14:]
        await feed(self.card, msg)
        self.assertFalse(self.safety.guard.check_pose(self.socket.feedback.q).in_contactable_approach)
        self.assert_gripper_caps()

    async def assert_resume_direction(self, *, intrusion):
        hazard = {"intruded": False, "source": "person", "min_distance_m": .1}
        self.safety.guard.dynamic_intrusion_provider = lambda: hazard
        await self.card.call({"action": "start", "input_topic": "/test/rebase"})
        self.addAsyncCleanup(self.card.close)
        await feed(self.card, message(seq=1, offset=.08))
        self.assertTrue(self.socket.packets)
        if intrusion:
            hazard["intruded"] = True
            await asyncio.wait_for(self.card.output_task, timeout=1.)
            self.assertEqual(self.card.last_outcome["verdict"], "dropped")
            hazard["intruded"] = False
        else:
            await self.card.call({"action": "pause"})
        # An independent manual adjustment during the hold. Even a small
        # command towards -.034 must not accelerate back toward the old +.08.
        self.socket.feedback.q[0] = -.03
        if not intrusion:
            await self.card.call({"action": "resume"})
        fresh = message(seq=2, offset=-.034)
        # Deterministic elapsed interval: test slew direction, not velocity refusal.
        now = self.card.sink._last_apply_ms + 80
        self.card.sink._clock = lambda: now
        fresh["values"][16:] = self.socket.feedback.q[14:]
        fresh["values"][7], fresh["values"][15] = .8, .2
        self.card.publisher.callback(json.dumps(fresh))
        await asyncio.sleep(0)
        self.assertIn(self.card.last_outcome["verdict"], ("applied", "clamped"))
        self.assertLess(self.card.target[0], -.03)
        self.assertEqual(self.card.gripper_target, (.8, .2))

    async def test_pause_rebases_from_feedback(self):
        await self.assert_resume_direction(intrusion=False)

    async def test_dynamic_hold_rebases_from_feedback(self):
        await self.assert_resume_direction(intrusion=True)

    async def test_observation_expiry_limits_motor_output_not_just_ingress(self):
        await self.card.call({"action": "start", "input_topic": "/test/expiry"})
        self.addAsyncCleanup(self.card.close)
        msg = message(ttl=180)
        msg["obs_stamp_ms"] = msg["stamp_ms"] - 270  # 30 ms left of the 300 ms observation lease
        with patch("arm_servo.time", wraps=time) as clock:
            clock.time.return_value = msg["stamp_ms"] / 1000
            clock.monotonic.return_value = 10.
            self.card.sink._wall_clock = lambda: msg["stamp_ms"]
            self.card.sink._clock = lambda: clock.monotonic() * 1000
            self.card.publisher.callback(json.dumps(msg))
            await asyncio.sleep(0)  # drain mailbox, before first ServoJ cycle
            self.assertIn(self.card.last_outcome["verdict"], ("applied", "clamped"))
            clock.monotonic.return_value = 10.04
            await asyncio.sleep(0)
            self.assertIsNone(self.card.target)
            self.assertEqual(self.socket.packets, [])

    async def test_pose_stop_during_vr_probe_cancels_pending_moveh(self):
        from completion import ArmCompletion
        from head import HeadCompletion
        from pose import Pose

        motion = ArmCompletion(self.reader, AsyncMock())
        motion.pose_head = HeadCompletion(self.reader, AsyncMock())
        pose = Pose(self.reader, motion, Mock())

        async def probe():
            self.assertTrue(pose.stop()["cancel_requested"])
            return {"vr_head_follow": False}

        self.reader.head_control_status.side_effect = probe
        self.socket.feedback.q = [0.] * 14 + [.1, -.2]
        plan = {"start_q": [0.] * 14, "home_q": [0.] * 14, "start_head_q": [.1, -.2],
                "preset": "wave", "side": "right", "motion_tool": "pose",
                "frames": [{"kind": "head", "label": "center", "joint": [0.] * 14,
                            "head_joint": [0., 0.], "time": 1., "hold": 0.}]}
        with self.assertRaises(MoveError) as error:
            await motion.dispatch_sequence(plan, AsyncMock())
        self.assertEqual(error.exception.code, "pose_cancelled")
        self.reader.head_control_status.assert_awaited_once()
        self.assertEqual(self.socket.packets, [])
        self.assertIsNone(motion.active)

    async def test_stale_joint_state_blocks_movej_even_when_sensor_is_available(self):
        self.socket.feedback.age = 4.
        self.assertTrue(self.reader.sample("joint_state")["available"])
        with self.assertRaises(MoveError) as error:
            await self.reader.send_movej([0.] * 14, 1.)
        self.assertEqual(error.exception.code, "safety_feedback")
        self.assertEqual(self.socket.packets, [])

    async def test_fresh_reception_does_not_mask_frozen_robot_time(self):
        self.socket.feedback.frozen = True
        with patch("safety.time", wraps=time) as clock:
            clock.monotonic.return_value = 10.
            self.safety.current_q()
            clock.monotonic.return_value = 11.
            with self.assertRaises(MoveError) as error:
                await self.send([0.] * 16)
        self.assertEqual(error.exception.code, "safety_feedback")
        self.assertEqual(self.socket.packets, [])

    async def retract_holding(self, interrupt=None):
        self.card.adapter.arm_servo = self.card
        self.safety.adapter = self.card.adapter
        home = BELOW.copy()
        home[1] += .045
        self.safety.reset = Mock()
        self.safety.reset.call.return_value = {"target_q": home[:14]}
        self.socket.feedback.q = BELOW
        self.safety.set_holding(HELD)
        self.safety.record(home)
        self.safety.record(BELOW)
        if interrupt == "pause":
            await self.card.call({"action": "start", "input_topic": "/test/interrupt"})
            self.addAsyncCleanup(self.card.close)
        with self.assertRaises(MoveError):
            await self.send(CLIP)
        # Advance only the recovery module clock. Host scheduling must not
        # manufacture a >50 ms servo gap or bypass the actual gap checks.
        clock = Mock()
        clock.monotonic.return_value = 0.

        checkpoint = asyncio.Event()

        async def advance(seconds):
            # Pause in initial standstill, or stop immediately after first write.
            if interrupt in ("pause", "alarm_before") or (
                    interrupt in ("stop", "alarm_after") and self.socket.packets):
                checkpoint.set()
                await asyncio.Event().wait()  # must be cancelled by the lifecycle hook
            clock.monotonic.return_value += seconds
            await asyncio.sleep(0)

        with patch("safety.time", clock), patch("safety.asyncio", wraps=asyncio) as loop:
            loop.CancelledError = asyncio.CancelledError
            loop.sleep = advance
            task = self.safety._task
            if interrupt:
                await asyncio.wait_for(checkpoint.wait(), timeout=3.)
                self.assertFalse(task.done())
                self.assertEqual(self.safety.protected_arm, "left")
                before = len(self.socket.packets)
                with self.assertRaises(MoveError):
                    await self.reader.send_gripper({"left_opening": 94, "left_speed": 70, "left_force": 30})
                self.assertEqual(len(self.socket.packets), before)
                if interrupt in ("alarm_before", "alarm_after"):
                    self.report(True)
                    self.assert_hard_latch()
                    await asyncio.wait_for(asyncio.gather(task, return_exceptions=True), timeout=1.)
                else:
                    await asyncio.wait_for(self.card.call({"action": interrupt}), timeout=1.)
                self.assertTrue(task.done(), "returned while recovery still owned transport")
                self.assertIsNone(self.reader._pose_servo)
            else:
                await asyncio.wait_for(task, timeout=5.)
        return home

    async def test_loaded_alarm_cancels_recovery_before_first_packet(self):
        await self.retract_holding(interrupt="alarm_before")
        self.assert_hard_latch()
        self.assertEqual(self.socket.packets, [])

    async def test_loaded_alarm_cancels_recovery_without_losing_latch_on_cleanup(self):
        await self.retract_holding(interrupt="alarm_after")
        await self.safety.cancel_and_wait()
        self.safety.cancel()
        self.assert_hard_latch()
        self.assertEqual([p["title"] for p in self.socket.packets], ["request_servoj"])

    async def test_motion_interrupt_drains_recovery_before_first_write(self):
        hooks = self.card.get_tool()["inputSchema"]["x-hooks"]
        action = hooks["on_interrupt_motion"]["action"]
        self.assertEqual(action, "pause")
        await self.retract_holding(interrupt=action)
        self.assertEqual(self.safety.status()["recovery"], "refused")
        self.assertEqual(self.socket.packets, [])

    async def test_stop_idle_stream_drains_active_recovery_after_submission(self):
        await self.retract_holding(interrupt="stop")
        self.assertEqual(self.safety.status()["recovery"], "unconfirmed")
        self.assertEqual([p["title"] for p in self.socket.packets], ["request_servoj"])

    async def test_uncertain_transport_prevents_replay(self):
        self.reader.motion_uncertain = True
        await self.retract_holding()
        self.assertEqual(self.safety.status()["recovery"], "refused")
        self.assertEqual(self.socket.packets, [])

    async def test_completed_loaded_recovery_pins_arm_until_operator_clear(self):
        await self.retract_holding()
        safety = self.safety
        self.assertEqual(safety.status()["recovery"], "completed")
        guard = safety.guard
        right = HeldObjectSpec("right", HELD.offset_in_tcp, HELD.half_length, HELD.radius)
        for setter, args in ((safety.set_holding, (None,)), (safety.set_holding, (right,)),
                             (safety.set_contactable, ([bottle(.2)],)), (safety.reload_scene, ())):
            with self.subTest(setter=setter.__name__, args=args), self.assertRaisesRegex(
                    ValueError, "manual unload required; operator clear_latch required"):
                setter(*args)
        for invalid in (False, 1, "true", None):
            with self.assertRaises(ValueError):
                safety.clear_latch(invalid)
        with self.reader.pose_servo({}), self.assertRaises(ValueError):
            safety.clear_latch(True)
        safety.clear_latch(True, verify_only=True)
        self.assertIs(safety.guard, guard)
        self.assertEqual(guard.held_object, HELD)
        self.assertTrue(safety.status()["manual_unload_required"])
        self.assertEqual(safety.protected_arm, "left")
        safety.clear_latch(True)
        self.assertFalse(safety.status()["manual_unload_required"])
        self.assertIsNone(safety.protected_arm)
        self.assertIsNone(safety.guard.held_object)
        self.assertEqual(guard.held_object, HELD)  # Existing readers keep their snapshot.

    async def test_verified_home_retraction_never_opens(self):
        home = await self.retract_holding()
        status = self.safety.status()
        self.assertEqual(status["recovery"], "completed", status)
        self.assertTrue(status["manual_unload_required"])
        self.assertTrue(self.socket.packets)
        for packet in self.socket.packets:
            self.assertEqual(packet["title"], "request_servoj")
            self.assertTrue(self.safety.guard.check_pose(packet["data"]["q"]).safe)
        np.testing.assert_allclose(self.socket.feedback.q, home, atol=.01)


class ShanghaiModelTests(unittest.TestCase):
    def test_tcp_and_grasp_axis(self):
        frames = build_guard().fk(PICK)
        tcp = frames["left_tcp"]
        grasper = frames["grasper_L_Link"]
        np.testing.assert_allclose(tcp[:3, 3], (grasper @ [0., 0., -.131, 1.])[:3], atol=1e-6)
        np.testing.assert_allclose(tcp[:3, 0], [0., 0., 1.], atol=1e-4)
        np.testing.assert_allclose((tcp @ [0., 0., -.030, 1.])[:3], [.4, .2, -.32], atol=1e-4)

    def test_full_scene_mean_below_one_millisecond(self):
        guard = build_guard()
        guard.set_contactable([bottle(.2)])
        poses = np.linspace(APPROACH, PICK, 1500).tolist()
        for q in poses[:20]:
            guard.check_pose(q)
        start = time.perf_counter()
        results = [guard.check_pose(q) for q in poses]
        mean_ms = (time.perf_counter() - start) * 1000 / len(results)
        print(f"Shanghai check_pose: mean {mean_ms:.3f} ms, n={len(results)}")
        self.assertTrue(all(r.safe for r in results))
        self.assertLess(mean_ms, 1., f"Shanghai check_pose mean {mean_ms:.3f} ms")
