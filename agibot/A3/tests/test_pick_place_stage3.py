"""Offline raw-state unit conversion, sample integrity and deterministic replay."""
from copy import deepcopy
from pathlib import Path
import json
import math
import subprocess
import sys
import tempfile
from types import SimpleNamespace
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from agibot.A3.pick_place import PickPlacePlugin
from agibot.A3.pick_place.joints import normalize_joints
from agibot.A3.pick_place.model import A3Model
from agibot.A3.pick_place.samples import synthetic_files, decode, encode, record_sample, load_sample, replay_sample, record_cached
from agibot.A3.latest_frames import LatestFrameCache


class RawJointTests(unittest.TestCase):
    def setUp(self):
        self.files = synthetic_files()
        self.packet = decode(self.files["joints.json"])
        self.model = A3Model()

    def test_merged_model_and_derived_joints(self):
        result = normalize_joints(self.packet, now=100.)
        self.assertEqual(result["independent_joints"], 51)
        self.assertEqual(result["derived_mimic_joints"], 12)
        self.assertEqual(len(result["joint_state"]), 63)
        self.assertNotIn("left_hand_joint_0", result["joint_state"])
        self.model.forward(result["joint_state"])
        self.assertFalse(result["hardware_mapping_verified"])

    def test_hand_endpoint_direction_and_velocity(self):
        hand = self.packet["groups"]["hand"]
        hand["message"]["position"][0] = 0
        hand["message"]["position"][2] = 4096
        hand["message"]["velocity"] = [10.] * 20
        hand["velocity_unit"] = "count/s"
        result = normalize_joints(self.packet, now=100.)
        self.assertAlmostEqual(result["joint_state"]["L_thumb_roll_joint"], -1.1213740444063567)
        self.assertEqual(result["joint_state"]["L_thumb_mcp_joint"], 0.)
        self.assertAlmostEqual(result["joint_velocity"]["L_index_pip_joint"], -10 * 1.4835298641951802 / 4096)
        self.assertAlmostEqual(result["joint_state"]["L_index_dip_joint"], result["joint_state"]["L_index_pip_joint"] * 1.097)

    def test_degrees_are_explicit_and_not_double_converted(self):
        arm = self.packet["groups"]["arm"]
        index = arm["message"]["name"].index("left_shoulder_pitch_joint")
        arm["unit"] = "deg"
        arm["message"]["position"][index] = 30.
        arm["message"]["velocity"] = [6.] * len(arm["message"]["name"])
        arm["velocity_unit"] = "deg/s"
        result = normalize_joints(self.packet, now=100.)
        self.assertAlmostEqual(result["joint_state"]["left_shoulder_pitch_joint"], math.pi / 6)
        self.assertAlmostEqual(result["joint_velocity"]["left_shoulder_pitch_joint"], math.pi / 30)

    def test_explicit_body_alias_and_hand_vendor_alias(self):
        arm = self.packet["groups"]["arm"]
        canonical = arm["message"]["name"][0]
        arm["message"]["name"][0] = "arm_joint_0"
        arm["aliases"] = {"arm_joint_0": canonical}
        self.packet["groups"]["hand"]["message"]["name"][0] = "left_thumb_roration_0"
        self.assertIn("L_thumb_roll_joint", normalize_joints(self.packet, now=100.)["joint_state"])

    def test_declared_pressure_tail_preserved_and_not_used_as_angles(self):
        before = normalize_joints(self.packet, now=100.)["joint_state"]
        hand = self.packet["groups"]["hand"]
        hand["message"]["position"] += [9000.] * 260
        with self.assertRaises(ValueError):
            normalize_joints(self.packet, now=100.)
        hand["trailing_positions"] = "unparsed_nonjoint"
        result = normalize_joints(self.packet, now=100.)
        self.assertEqual(result["joint_state"], before)
        self.assertEqual(result["ignored_trailing_positions"]["hand"], 260)
        self.assertEqual(len(hand["message"]["position"]), 280)

    def test_missing_group_and_missing_measurement_rejected(self):
        for modify in (lambda p: p["groups"].pop("waist"),
                       lambda p: p["groups"]["hand"]["message"]["position"].pop(),
                       lambda p: p["groups"]["hand"].pop("layout")):
            packet = deepcopy(self.packet)
            modify(packet)
            with self.assertRaises(ValueError):
                normalize_joints(packet, now=100.)

    def test_no_silent_clamp_or_unknown_hand_type(self):
        for value in (-1, 4097, math.nan, True):
            with self.subTest(value=value):
                packet = deepcopy(self.packet)
                packet["groups"]["hand"]["message"]["position"][0] = value
                with self.assertRaises(ValueError):
                    normalize_joints(packet, now=100.)
        self.packet["groups"]["hand"]["message"]["header"]["frame_id"] = "AgiHand"
        with self.assertRaises(ValueError):
            normalize_joints(self.packet, now=100.)

    def test_duplicate_alias_unknown_unit_and_time_skew(self):
        for modify in (lambda p: p["groups"]["hand"]["message"]["name"].__setitem__(1, "left_thumb_rotation_0"),
                       lambda p: p["groups"]["arm"].__setitem__("unit", "unknown"),
                       lambda p: p["groups"]["waist"].__setitem__("captured_at_s", 99.9)):
            packet = deepcopy(self.packet)
            modify(packet)
            with self.assertRaises(ValueError):
                normalize_joints(packet, now=100.)

    def test_mimic_state_cannot_be_independently_changed(self):
        q = normalize_joints(self.packet, now=100.)["joint_state"]
        q["L_index_dip_joint"] += .01
        with self.assertRaises(ValueError):
            self.model.forward(q)

    def test_card_normalize_action_has_no_hardware_path(self):
        plugin = PickPlacePlugin(clock=lambda: 100.)
        result = plugin.dispatch("normalize_joints", {"joint_snapshot": self.packet})
        self.assertTrue(result["ok"])
        self.assertEqual(len(result["joint_state"]), 63)
        self.assertEqual(plugin.dispatch("execute", {})["code"], "HARDWARE_EXECUTION_UNAVAILABLE")


class SampleTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.output = Path(self.temp.name) / "sample"
        self.files = synthetic_files()

    def record(self):
        return record_sample(self.output, self.files, origin="synthetic")

    def test_record_and_replay_original_times_and_bytes(self):
        self.record()
        files, manifest = load_sample(self.output)
        self.assertEqual(files, self.files)
        self.assertEqual(manifest["origin"], "synthetic")
        result = replay_sample(self.output)
        self.assertEqual(result["replay_time_s"], 100.)
        self.assertEqual(result["hardware_commands_sent"], 0)
        self.assertFalse(result["motion_ready"])
        self.assertEqual(len(result["normalized_joints"]["joint_state"]), 63)

    def test_tampered_payload_is_rejected(self):
        self.record()
        (self.output / "rgb.jpg").write_bytes(b"tampered")
        with self.assertRaises(ValueError):
            replay_sample(self.output)

    def test_unsafe_manifest_path_rejected(self):
        self.record()
        path = self.output / "manifest.json"
        manifest = decode(path.read_bytes())
        manifest["files"]["../outside"] = {"bytes": 0, "sha256": "none"}
        path.write_bytes(encode(manifest))
        with self.assertRaises(ValueError):
            load_sample(self.output)

    def test_existing_record_not_overwritten(self):
        self.record()
        before = (self.output / "manifest.json").read_bytes()
        with self.assertRaises(ValueError):
            self.record()
        self.assertEqual((self.output / "manifest.json").read_bytes(), before)

    def test_incomplete_or_nonfinite_json_does_not_create_sample(self):
        self.files.pop("joints.json")
        with self.assertRaises(ValueError):
            self.record()
        self.assertFalse(self.output.exists())

    def test_invalid_semantic_record_can_be_retained_for_debug(self):
        joints = decode(self.files["joints.json"])
        joints["groups"].pop("arm")
        self.files["joints.json"] = encode(joints)
        self.record()
        with self.assertRaises(ValueError):
            replay_sample(self.output)

    def test_cache_record_hook_does_not_start_nodes(self):
        cache = LatestFrameCache(clock=lambda: 0.)
        nodes = SimpleNamespace(latest_frames=cache)
        from agibot.A3.pick_place.inputs import CachedInputs
        CachedInputs(nodes)
        cache.put("camera_chest_front_d457_rgb", self.files["rgb.jpg"])
        cache.put("camera_chest_front_d457_depth", self.files["depth.zlib"])
        record_cached(self.output, nodes, decode(self.files["vop.json"]), decode(self.files["provenance.json"]),
                      decode(self.files["profile.json"]), decode(self.files["joints.json"]), clock=lambda: 100.)
        self.assertEqual(replay_sample(self.output)["sample_origin"], "recorded_unverified")

    def test_model_version_mismatch_not_silently_replayed(self):
        self.record()
        path = self.output / "manifest.json"
        manifest = decode(path.read_bytes())
        manifest["model_identity"]["merged_urdf_sha256"] = "wrong-model"
        path.write_bytes(encode(manifest))
        with self.assertRaises(ValueError):
            replay_sample(self.output)

    def test_nonfinite_json_not_recorded(self):
        self.files["profile.json"] = b'{"invalid": NaN}'
        with self.assertRaises(ValueError):
            self.record()
        self.assertFalse(self.output.exists())

    def test_cli_make_demo_and_record(self):
        repo = Path(__file__).resolve().parents[3]
        command = [sys.executable, "-m", "agibot.A3.pick_place.samples"]
        created = subprocess.run(command + ["make-demo", "--output", str(self.output)],
                                 cwd=repo, capture_output=True, text=True, check=False)
        self.assertEqual(created.returncode, 0, created.stderr)
        self.assertEqual(json.loads(created.stdout)["origin"], "synthetic")
        imported = self.output.parent / "imported"
        result = subprocess.run(command + ["record", "--source", str(self.output), "--output", str(imported)],
                                cwd=repo, capture_output=True, text=True, check=False)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(load_sample(imported)[0], self.files)

    def test_cli_rejected_motion_checks_are_nonzero(self):
        profile = decode(self.files["profile.json"])
        profile.update(root_frame="pelvis_link", tip_link="right_hand_palm_Link")
        self.files["profile.json"] = encode(profile)
        self.files["scene.json"] = encode({"spheres": [{"id": "palm", "link": "right_hand_palm_Link", "center_m": [0,0,0], "radius_m": .005}],
                                         "self_pairs": [], "table_plane": [0,0,1,100], "boxes": [], "margin_m": 0})
        self.record()
        result = subprocess.run([sys.executable, "-m", "agibot.A3.pick_place.samples", "replay", str(self.output), "--check-motion"],
                                cwd=Path(__file__).resolve().parents[3], capture_output=True, text=True, check=False)
        self.assertEqual(result.returncode, 2, result.stderr)
        self.assertFalse(json.loads(result.stdout)["checks"]["checks_passed"])

    def test_cli_replay_and_failure_exit_codes(self):
        self.record()
        command = [sys.executable, "-m", "agibot.A3.pick_place.samples", "replay", str(self.output)]
        repo = Path(__file__).resolve().parents[3]
        result = subprocess.run(command, cwd=repo, capture_output=True, text=True, check=False)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(json.loads(result.stdout)["sample_origin"], "synthetic")
        (self.output / "depth.zlib").write_bytes(b"invalid")
        rejected = subprocess.run(command, cwd=repo, capture_output=True, text=True, check=False)
        self.assertEqual(rejected.returncode, 1)
        self.assertFalse(json.loads(rejected.stdout)["ok"])


if __name__ == "__main__":
    unittest.main()
