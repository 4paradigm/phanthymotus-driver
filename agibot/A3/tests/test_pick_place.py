"""Offline tests: no ROS, network, publishers or physical completion."""
import base64
from copy import deepcopy
from pathlib import Path
import sys
import threading
import unittest
import zlib

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT))
from agibot.A3.pick_place import PickPlacePlugin
from agibot.A3.pick_place.demo import fixture
from agibot.A3.pick_place.geometry import backproject_rectified, transform_point


class Instant:
    def step(self, phase, plan, cancel):
        return not cancel.is_set()


class Blocking:
    def __init__(self):
        self.arrived = threading.Event()
        self.calls = []

    def step(self, phase, plan, cancel):
        self.calls.append(phase)
        if phase == "lifting":
            self.arrived.set()
            cancel.wait(2)
        return not cancel.is_set()


class PickPlaceTests(unittest.TestCase):
    def setUp(self):
        self.now = 100.
        self.plugin = PickPlacePlugin(clock=lambda: self.now, backend=Instant())
        self.data = fixture(self.now)
        self.addCleanup(self.plugin.stop)

    def preview(self):
        return self.plugin.dispatch("preview", self.data)

    def simulate(self, plan=None, request_id="r1"):
        plan = plan or self.preview()
        return self.plugin.dispatch("simulate", {"plan_id": plan["plan_id"],
            "request_id": request_id, "startup_id": self.plugin.startup_id})

    def test_known_depth_point_and_explicit_limits(self):
        result = self.preview()
        self.assertEqual(result["surface_point_base_m"], [0, 0, 1])
        self.assertFalse(result["motion_ready"])
        self.assertIn("A3_IK", result["unchecked"])

    def test_target_label_selects_and_ambiguity_is_exposed(self):
        data = deepcopy(self.data)
        data.pop("target_id")
        data["target_label"] = "FIXTURE"
        self.assertEqual(self.plugin.dispatch("preview", data)["target_id"], "object-1")
        data["target_label"] = "cup"
        self.assertEqual(self.plugin.dispatch("preview", data)["code"], "TARGET_NOT_FOUND")
        data["target_label"] = "fixture"
        other = deepcopy(data["observation"]["objects"][0])
        other["id"] = "object-2"
        data["observation"]["objects"].append(other)
        ambiguous = self.plugin.dispatch("preview", data)
        self.assertEqual(ambiguous["code"], "TARGET_AMBIGUOUS")
        self.assertEqual(len(ambiguous["candidates"]), 2)
        data["target_id"] = "object-2"
        self.assertEqual(self.plugin.dispatch("preview", data)["target_id"], "object-2")

    def test_geometry_reuse_and_invalid_transform(self):
        self.assertEqual(backproject_rectified([1, 1], 1000, self.data["profile"]["K"], depth_scale_m=.001), (0, 0, 1))
        matrix = deepcopy(self.data["profile"]["T_base_camera"])
        matrix[0][0] = -1
        with self.assertRaises(ValueError):
            transform_point(matrix, [0, 0, 1])

    def test_invalid_observation_contract(self):
        for key, value in [("rectified", False), ("rgb_depth_registered", False),
                           ("calibration_id", "different"), ("captured_at_s", 90),
                           ("width", True), ("objects", [None])]:
            with self.subTest(key=key):
                data = deepcopy(self.data)
                data["observation"][key] = value
                self.assertFalse(self.plugin.dispatch("preview", data)["ok"])

    def test_bad_depth_shape_and_holes(self):
        for raw in [b"bad", bytes(18), bytes(10000)]:
            data = deepcopy(self.data)
            data["observation"]["depth_zlib_base64"] = base64.b64encode(zlib.compress(raw)).decode()
            self.assertFalse(self.plugin.dispatch("preview", data)["ok"])

    def test_ambiguous_object_and_workspace(self):
        self.data["observation"]["objects"] *= 2
        self.assertFalse(self.preview()["ok"])
        self.data = fixture(100)
        self.data["profile"]["places"]["tray"] = [100, 0, 1]
        self.assertFalse(self.preview()["ok"])

    def test_preview_copies_inputs_and_outputs(self):
        before = deepcopy(self.data)
        result = self.preview()
        result["waypoints_m"]["grasp"][0] = 100
        self.assertEqual(self.data, before)
        self.assertEqual(self.plugin.plan["waypoints_m"]["grasp"][0], 0)

    def test_simulation_not_physical_success(self):
        self.simulate()
        self.plugin.worker.join(1)
        result = self.plugin.dispatch("status", {})
        self.assertEqual(result["state"], "simulation_completed")
        self.assertEqual(result["hardware_commands_sent"], 0)
        self.assertEqual(result["verification_level"], "offline_simulation_only")

    def test_hardware_requires_explicit_supervision_and_dependencies(self):
        self.assertEqual(self.plugin.dispatch("execute", {})["code"], "HARDWARE_EXECUTION_DISABLED")
        self.plugin.config["hardware_execution_enabled"] = True
        self.assertEqual(self.plugin.dispatch("execute", {})["code"], "SUPERVISION_CONFIRMATION_REQUIRED")
        result = self.plugin.dispatch("execute", {"confirm": "SOFT_OBJECT_SUPERVISED",
                                                   "trajectory_id": "not-prepared"})
        self.assertEqual(result["code"], "HARDWARE_DEPENDENCIES_UNAVAILABLE")

    def test_idempotency_and_conflict(self):
        plan = self.preview()
        accepted = self.simulate(plan)
        self.plugin.worker.join(1)
        duplicate = self.simulate(plan)
        self.assertEqual(accepted["task_id"], duplicate["task_id"])
        self.assertEqual(duplicate["state"], "simulation_completed")
        self.assertEqual(self.simulate({"plan_id": "different"})["code"], "REQUEST_CONFLICT")

    def test_expired_plan_and_restart(self):
        plan = self.preview()
        self.now = 106
        self.assertEqual(self.simulate(plan)["code"], "PLAN_EXPIRED_OR_UNKNOWN")
        result = self.plugin.dispatch("simulate", {"startup_id": "old", "request_id": "r", "plan_id": "old"})
        self.assertEqual(result["code"], "STALE_STARTUP")

    def test_cancel_after_close_blocks_transfer_and_retains_simulated_hold(self):
        backend = Blocking()
        self.plugin.backend = backend
        plan = self.preview()
        self.simulate(plan)
        self.assertTrue(backend.arrived.wait(1))
        self.assertEqual(self.simulate(plan, request_id="r2")["code"], "BUSY")
        self.plugin.dispatch("cancel", {})
        self.plugin.worker.join(1)
        result = self.plugin.dispatch("status", {})
        self.assertEqual(result["state"], "simulation_cancelled")
        self.assertEqual(result["control_state"], "simulated_holding")
        self.assertNotIn("transferring", backend.calls)
        self.assertEqual(self.plugin.dispatch("preview", self.data)["code"], "BUSY")
        self.plugin.dispatch("reset_simulation", {})
        self.assertTrue(self.preview()["ok"])

    def test_backend_failure_gates_later_steps(self):
        class Failure:
            def step(self, phase, plan, cancel):
                raise RuntimeError("injected failure")
        self.plugin.backend = Failure()
        self.simulate()
        self.plugin.worker.join(1)
        result = self.plugin.dispatch("status", {})
        self.assertEqual(result["state"], "simulation_failed")
        self.assertEqual(result["evidence"], [])

    def test_schema_and_stop(self):
        self.assertEqual(self.plugin.dispatch("start", {})["state"], "ready")
        self.assertEqual(self.plugin.dispatch("stop", {})["state"], "idle")
        schema = self.plugin.get_tool()["inputSchema"]
        self.assertIn("hand_r", schema["x-resource"])
        self.assertEqual(set(schema["x-action-params"]), set(schema["properties"]["action"]["enum"]))
        self.plugin.stop()
        self.assertEqual(self.preview()["code"], "PLUGIN_STOPPED")

    def test_mcp_stop_cancels_blocking_simulation_and_start_reopens(self):
        backend = Blocking()
        self.plugin.backend = backend
        accepted = self.simulate()
        worker = self.plugin.worker
        self.assertTrue(backend.arrived.wait(1))
        old_startup_id = self.plugin.startup_id
        self.assertEqual(self.plugin.dispatch("stop", {}), {"state": "idle"})
        worker.join(1)
        self.assertFalse(worker.is_alive())
        status = self.plugin.dispatch("status", {})
        self.assertEqual(status["task_id"], accepted["task_id"])
        self.assertEqual(status["state"], "simulation_cancelled")
        self.assertNotIn("transferring", backend.calls)
        self.assertEqual(self.preview()["code"], "PLUGIN_STOPPED")
        self.assertEqual(self.plugin.dispatch("start", {}), {"state": "ready"})
        self.assertNotEqual(self.plugin.startup_id, old_startup_id)
        self.assertEqual(self.plugin.dispatch("status", {})["state"], "idle")
        self.assertTrue(self.preview()["ok"])

    def test_invalid_new_preview_invalidates_previous_plan(self):
        old = self.preview()
        self.data["observation"]["rectified"] = False
        self.assertFalse(self.preview()["ok"])
        self.assertEqual(self.simulate(old)["code"], "PLAN_EXPIRED_OR_UNKNOWN")

    def test_a3_bundle_registration_uses_existing_offline_fakes(self):
        from test_device import build_bundle_plugins
        disabled, _ = build_bundle_plugins({"plugins": {}})
        self.assertNotIn("vision_pick_and_drop", disabled)
        enabled, _ = build_bundle_plugins({"plugins": {"vision_pick_and_drop": {"enabled": True}}})
        card = enabled["vision_pick_and_drop"]
        self.addCleanup(card.stop)
        self.assertEqual(card.PREFIX, "vision_pick_and_drop")
        self.assertEqual(card.get_tool()["name"], card.PREFIX)
        self.assertFalse(card.dispatch("inspect", {})["hardware_execution_enabled"])

    def test_bundle_injects_existing_motion_cards_without_reimplementing_them(self):
        from test_device import build_bundle_plugins
        enabled, _ = build_bundle_plugins({"plugins": {
            "vision_pick_and_drop": {"enabled": True},
            "mc_mode": {"enabled": True},
            "arm_control": {"enabled": True},
            "hand_control": {"enabled": True},
        }})
        card = enabled["vision_pick_and_drop"]
        self.addCleanup(card.stop)
        self.assertIs(card.mode_control, enabled["mc_mode"])
        self.assertIs(card.arm_control, enabled["arm_control"])
        self.assertIs(card.hand_control, enabled["hand_control"])

    def test_metadata_and_container_packaging(self):
        import yaml
        a3 = ROOT / "agibot/A3"
        config = yaml.safe_load((a3 / "config.yaml").read_text(encoding="utf-8"))
        self.assertFalse(config["plugins"]["vision_pick_and_drop"]["enabled"])
        metadata = yaml.safe_load((a3 / "driver.yaml").read_text(encoding="utf-8"))
        self.assertIn("vision_pick_and_drop", [v["name"] for v in metadata["cards"]])
        dockerfile = (a3 / "Dockerfile").read_text(encoding="utf-8")
        package_copies = [line for line in dockerfile.splitlines() if line.startswith("COPY pick_place")]
        self.assertEqual(package_copies, ["COPY pick_place/*.py /work/agibot/A3/pick_place/"])


if __name__ == "__main__":
    unittest.main()
