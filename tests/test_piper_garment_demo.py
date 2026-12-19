import json
import math
from pathlib import Path
import tempfile
import unittest
from types import SimpleNamespace
from unittest.mock import patch

from agilex.piper.garment_demo import (ArmControlClient, DemoRecorder, SCHEMA, _analyze_pickup_live,
                                      _capture_wrist_frames, _segment_timeline,
                                      _close_gripper_with_contact, _open_gripper_with_tolerance,
                                      build_replay_plan, clamp_gripper_width, clamp_joint_target,
                                      compact_session, recover_session,
                                      parse_joint_message, pickup_gate, read_gripper_width,
                                      replay_demo, runtime_endpoint, wait_arm_action)


def demo_result(confidence, bbox=(10, 10, 500, 400)):
    return {"image_size": [640, 480], "objects": [{
        "category": "short_sleeved_shirt", "confidence": confidence,
        "bbox_xyxy": list(bbox)}]}


class GarmentDemoTests(unittest.TestCase):
    @staticmethod
    def complete_events():
        return [{"timestamp_ms": stamp, "event": name}
                for stamp, name in zip((1050, 1250, 1750, 2200, 2600, 2900),
                                       ("pregrasp", "gripper_close", "lifted",
                                        "fold_start", "fold_end", "gripper_open"))]

    def test_parse_deployed_ros_joint_payload(self):
        payload = {"timestamp_ms": 1234, "format": "sensor/skeleton",
                   "position_unit": "rad", "joints": [
                       {"idx": i, "name": f"joint{i + 1}", "q": i / 10}
                       for i in reversed(range(6))]}
        result = parse_joint_message(json.dumps(payload))
        self.assertEqual(result["joints_rad"], [i / 10 for i in range(6)])

    def test_recording_keeps_joint_and_gripper_events_and_wrist_frames(self):
        with tempfile.TemporaryDirectory() as tmp:
            recorder = DemoRecorder(Path(tmp), "A")
            session = recorder.start()
            recorder.sample({"timestamp_ms": 1000, "joints_rad": [0.] * 6}, b"jpeg1")
            recorder.mark("pregrasp")
            recorder.sample({"timestamp_ms": 1250, "joints_rad": [.1] * 6}, b"jpeg2")
            recorder.mark("gripper_close", 15)
            recorder.sample({"timestamp_ms": 1500, "joints_rad": [.2] * 6}, b"jpeg3")
            path = recorder.stop()
            data = json.loads(path.read_text(encoding="utf-8"))
            self.assertEqual(data["schema"], SCHEMA)
            self.assertEqual(data["events"][1]["gripper_width_mm"], 15)
            self.assertEqual(len(data["wrist_frames"]), 3)
            self.assertTrue((session / data["wrist_frames"][0]["file"]).is_file())

    def test_pickup_gate_requires_persistent_post_lift_evidence_and_change(self):
        before = [demo_result(.7)] * 3
        after = [demo_result(.8)] * 3
        result = pickup_gate(before, after)
        self.assertTrue(result["passed"])
        self.assertEqual(result["status"], "likely_picked")
        self.assertFalse(pickup_gate(before, [demo_result(.72)] * 5)["passed"])
        self.assertFalse(pickup_gate([], [demo_result(.8)] * 2)["passed"])

    def test_replay_plan_bounds_per_waypoint_change_and_default_is_preview(self):
        data = {"schema": SCHEMA, "position_unit": "rad",
                "samples": [{"timestamp_ms": 1000, "joints_rad": [0.] * 6},
                            {"timestamp_ms": 2000, "joints_rad": [.5] * 6}],
                "events": self.complete_events()}
        plan = build_replay_plan(data)
        joints = [item["target_deg"] for item in plan if item["type"] == "joints"]
        self.assertGreater(len(joints), 2)
        self.assertTrue(all(max(abs(a-b) for a, b in zip(x, y)) <= 6.000001
                            for x, y in zip(joints, joints[1:])))
        preview = replay_demo(data, move_joints=lambda _: None,
                              set_gripper=lambda _: None, pickup_check=lambda: True)
        self.assertFalse(preview["executed"])

    def test_replay_stops_before_fold_when_wrist_pickup_check_fails(self):
        data = {"schema": SCHEMA, "position_unit": "rad",
                "samples": [{"timestamp_ms": 1000, "joints_rad": [0.] * 6},
                            {"timestamp_ms": 2000, "joints_rad": [.05] * 6},
                            {"timestamp_ms": 3000, "joints_rad": [.1] * 6}],
                "events": self.complete_events()}
        moves = []
        with self.assertRaisesRegex(RuntimeError, "pickup check failed"):
            replay_demo(data, move_joints=moves.append, set_gripper=lambda _: None,
                        pickup_check=lambda: False, execute=True,
                        workspace_clear=True, operator_present=True)
        self.assertEqual(len(moves), 1)

    def test_execute_requires_attended_clear_workspace(self):
        data = {"schema": SCHEMA, "position_unit": "rad",
                "samples": [{"timestamp_ms": 1000, "joints_rad": [0.] * 6},
                            {"timestamp_ms": 2000, "joints_rad": [.01] * 6}],
                "events": self.complete_events()}
        with self.assertRaisesRegex(RuntimeError, "attended, clear workspace"):
            replay_demo(data, move_joints=lambda _: None, set_gripper=lambda _: None,
                        pickup_check=lambda: True, execute=True)

    def test_replay_plan_rejects_missing_lift_gate_marks(self):
        data = {"schema": SCHEMA, "position_unit": "rad",
                "samples": [{"timestamp_ms": 1000, "joints_rad": [0.] * 6},
                            {"timestamp_ms": 2000, "joints_rad": [.01] * 6}],
                "events": [{"timestamp_ms": 1100, "event": "gripper_close"}]}
        with self.assertRaisesRegex(ValueError, "marks must be ordered"):
            build_replay_plan(data)

    def test_arm_runtime_wait_handles_async_completion_and_timeout(self):
        class FakeClient:
            def __init__(self, states):
                self.states = list(states)
                self.calls = []

            def arm(self, **arguments):
                self.calls.append(arguments)
                return self.states.pop(0)

        client = FakeClient([{"state": "moving", "task": {"state": "moving"}},
                             {"state": "completed",
                              "task": {"state": "completed", "result": {"executed": True}}}])
        self.assertEqual(wait_arm_action(client, {"state": "running"})["executed"], True)
        self.assertEqual(client.calls[0]["action"], "get_status")

        timeout_client = FakeClient([{"state": "moving"}, {"state": "moving"}])
        with self.assertRaises(TimeoutError):
            wait_arm_action(timeout_client, {"state": "running"}, timeout=0)
        self.assertEqual(timeout_client.calls[-1]["action"], "stop_motion")

    def test_arm_runtime_failed_action_is_not_retried(self):
        class FakeClient:
            def arm(self, **arguments):
                raise AssertionError("no further command expected")

        with self.assertRaisesRegex(RuntimeError, "controller rejected"):
            wait_arm_action(FakeClient(), {"state": "failed", "error": "controller rejected"})

    def test_capture_auto_reads_gripper_width_without_motion(self):
        class FakeClient:
            def __init__(self, endpoint, timeout=3):
                self.endpoint = endpoint

            def arm(self, **arguments):
                if arguments.get("action") != "read_feedback":
                    raise AssertionError("capture must only read feedback")
                return {"state": "ok", "gripper": {"width_mm": 17.25}}

        self.assertEqual(runtime_endpoint("A"), "http://127.0.0.1:15741/mcp")
        self.assertEqual(runtime_endpoint("B"), "http://127.0.0.1:15742/mcp")
        self.assertEqual(read_gripper_width("A", FakeClient), 17.25)

    def test_remote_pickup_analysis_attaches_stdin_and_fails_without_lift_evidence(self):
        with tempfile.TemporaryDirectory() as tmp:
            session = Path(tmp)
            demo = {"schema": SCHEMA, "position_unit": "rad",
                    "events": [{"event": "pregrasp", "timestamp_ms": 1000},
                               {"event": "lifted", "timestamp_ms": 2000}],
                    "wrist_frames": []}
            (session / "demo.json").write_text(json.dumps(demo), encoding="utf-8")
            (session / "lift_check").mkdir()
            weights = session / "weights.pt"
            weights.write_bytes(b"")
            fake = SimpleNamespace(returncode=0,
                                   stdout='RESULT_JSON:{"before":[],"after":[]}',
                                   stderr="")
            with patch("subprocess.run", return_value=fake) as run:
                report = _analyze_pickup_live(session, demo, weights=weights,
                                              r2_image="image", min_confidence=.2,
                                              min_frames=1)
            self.assertIn("-i", run.call_args.args[0])
            self.assertFalse(report["passed"])
            self.assertTrue((session / "pickup_check.json").is_file())

    def test_incremental_capture_survives_interruption_and_wide_gripper_open(self):
        with tempfile.TemporaryDirectory() as tmp:
            recorder = DemoRecorder(Path(tmp), "A")
            session = recorder.start()
            recorder.sample({"timestamp_ms": 1000, "joints_rad": [0.] * 6}, b"jpeg1")
            recorder.sample({"timestamp_ms": 1250, "joints_rad": [.1] * 6}, b"jpeg2")
            recorder.mark("gripper_open", 101.1)
            # Simulate a crash before stop(): the incremental logs still recover.
            recovered = recover_session(session)
            data = json.loads(recovered.read_text(encoding="utf-8"))
            self.assertTrue(data["recovered"])
            self.assertEqual(len(data["samples"]), 2)
            self.assertEqual(data["events"][0]["gripper_width_mm"], 101.1)
            self.assertEqual(len(data["wrist_frames"]), 2)
            self.assertEqual(clamp_gripper_width(101.1, 0.0, 70.0), 70.0)

    def test_replay_plan_drops_stationary_wait_samples(self):
        samples = [{"timestamp_ms": 1000 + i * 250, "joints_rad": [0.] * 6}
                   for i in range(20)]
        samples.append({"timestamp_ms": 7000, "joints_rad": [.2] * 6})
        data = {"schema": SCHEMA, "position_unit": "rad", "samples": samples,
                "events": self.complete_events()}
        plan = build_replay_plan(data, sample_period_ms=250)
        joints = [x for x in plan if x["type"] == "joints"]
        self.assertLessEqual(len(joints), 3)
        self.assertEqual(joints[-1]["target_deg"], [math.degrees(.2)] * 6)

    def test_pickup_gate_accepts_other_deepfashion2_garment_classes(self):
        def result(category, confidence):
            return {"image_size": [640, 480], "objects": [{
                "category": category, "confidence": confidence,
                "bbox_xyxy": [40, 40, 500, 400]}]}
        before = [result("long_sleeved_outwear", .2)] * 5
        after = ([result("sling_dress", .26), result("vest_dress", .31),
                  result("trousers", .33)] * 2)[:5]
        report = pickup_gate(before, after, min_confidence=.2)
        self.assertTrue(report["passed"])
        self.assertEqual(report["after_positive_frames"], 5)

    def test_joint_targets_can_be_clamped_to_runtime_limits(self):
        bounds = [[-150, 150], [0, 180], [-170, 0], [-100, 100],
                  [-69.901, 69.901], [-120, 120]]
        target, changed = clamp_joint_target([1.0, 135.0, -140.0, 12.0, 75.35, -18.0], bounds)
        self.assertEqual(changed, 1)
        self.assertAlmostEqual(target[4], 69.401)
        self.assertEqual(target[:4], [1.0, 135.0, -140.0, 12.0])

    def test_wrist_capture_script_keeps_timestamp_list_untouched(self):
        captured = {}
        def fake_run(command, **kwargs):
            captured["command"] = command
            captured["script"] = kwargs["input"]
            return SimpleNamespace(returncode=0, stdout="WRIST_FRAMES:0", stderr="")
        with tempfile.TemporaryDirectory() as tmp, patch("subprocess.run", side_effect=fake_run):
            session = Path(tmp)
            frames = _capture_wrist_frames("A", session, count=5)
        self.assertEqual(frames, [])
        self.assertIn("-i", captured["command"])
        self.assertNotIn("last=-1.", captured["script"])
        self.assertIn("last=[0.]", captured["script"])

    def test_dual_replay_segments_events_in_order(self):
        timeline = [{"t_ms": 0, "type": "joints"},
                    {"t_ms": 1, "type": "gripper_close"},
                    {"t_ms": 2, "type": "joints"},
                    {"t_ms": 3, "type": "lifted"},
                    {"t_ms": 4, "type": "fold_start"},
                    {"t_ms": 5, "type": "joints"},
                    {"t_ms": 6, "type": "gripper_open"},
                    {"t_ms": 7, "type": "complete"}]
        segments = _segment_timeline(timeline)
        self.assertEqual([x["t_ms"] for x in segments["approach"]], [0])
        self.assertEqual([x["t_ms"] for x in segments["after_close"]], [2])
        self.assertEqual([x["t_ms"] for x in segments["fold"]], [4, 5])
        self.assertEqual([x["t_ms"] for x in segments["finish"]], [7])

    def test_compact_session_keeps_keyframes_and_backup(self):
        with tempfile.TemporaryDirectory() as tmp:
            session = Path(tmp)
            samples = [{"timestamp_ms": 1000 + i * 100,
                        "joints_rad": [math.sin(i / 10) * .02] + [0.] * 5}
                       for i in range(50)]
            data = {"schema": SCHEMA, "position_unit": "rad", "samples": samples,
                    "events": self.complete_events(), "wrist_frames": []}
            (session / "demo.json").write_text(json.dumps(data), encoding="utf-8")
            (session / "samples.jsonl").write_text("\n".join(json.dumps(x) for x in samples),
                                                    encoding="utf-8")
            result = compact_session(session, 1.0)
            compacted = json.loads((session / "demo.json").read_text(encoding="utf-8"))
            self.assertTrue((session / "demo.full.json.gz").is_file())
            self.assertTrue((session / "samples.full.jsonl.gz").is_file())
            self.assertLess(result["retained_samples"], result["original_samples"])
            self.assertEqual(compacted["events"], data["events"])
            self.assertEqual(compacted["samples"][0], samples[0])
            self.assertEqual(compacted["compacted"]["original_samples"], 50)

    def test_contact_limited_gripper_close_and_near_limit_open_are_accepted(self):
        class FakeClient:
            def __init__(self, width):
                self.width = width
                self.calls = []

            def arm(self, **kwargs):
                self.calls.append(kwargs)
                if kwargs["action"] == "get_status":
                    return {"snapshot": {"gripper": {"width_mm": self.width,
                                                      "enabled": True, "error_code": 0}}}
                return {"state": "running"}

        error = RuntimeError("Gripper target was not reached; check for contact or obstruction.")
        close_client = FakeClient(3.0)
        with patch("agilex.piper.garment_demo.wait_arm_action", side_effect=error):
            report = _close_gripper_with_contact(close_client, "A", 2.0, (0, 70))
        self.assertTrue(report["contact_limited"])
        self.assertEqual(report["measured_width_mm"], 3.0)
        open_client = FakeClient(68.4)
        with patch("agilex.piper.garment_demo.wait_arm_action", side_effect=error):
            report = _open_gripper_with_tolerance(open_client, "B", 72.6, (0, 70))
        self.assertTrue(report["near_limit"])
        self.assertEqual(report["measured_width_mm"], 68.4)


if __name__ == "__main__":
    unittest.main()
