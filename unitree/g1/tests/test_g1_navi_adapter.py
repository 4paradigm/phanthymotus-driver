"""Offline unit tests for Unitree G1 Navi adaptation:
  1. `camera_specs.py` (`motus.camera/1`, `motus.camera_mount/1`, K scaling, floor-plane fitting)
  2. `motus.odom/1` twist extraction & `odom_interface` contract (`device.py`)
  3. `loco_servo.py` safety gates, measured footprint, `min_vx`/`min_wz`, and `loco` arbitration
  4. Optional cross-check against official main `navi/camera.py` when present.

Runs completely offline without ROS2 (`rclpy`), `pyrealsense2`, or Unitree hardware.
"""
from __future__ import annotations

import importlib.util
import json
import math
from pathlib import Path
import sys
import threading
import time
import types
import unittest

import numpy as np

# Ensure src/g1 and common/ are importable regardless of working directory.
_THIS_DIR = Path(__file__).resolve().parent
_G1_DIR = _THIS_DIR.parent
if str(_G1_DIR) not in sys.path:
    sys.path.insert(0, str(_G1_DIR))

# Allow running from repo root (../../common), container (/work/common), or local staging.
for _candidate in (_G1_DIR, _G1_DIR.parent.parent, _G1_DIR.parent.parent / "orig" / "g1"):
    if (_candidate / "common").is_dir() and str(_candidate) not in sys.path:
        sys.path.insert(0, str(_candidate))

import camera_specs
from common.camera_info import parse as parse_camera_info, resolve_half_fov
from common.control import parse_descriptor
from common.odom import build_interface as build_odom_interface
from common.odom import build_sample, mean_twist, parse_interface as parse_odom_interface
import loco_servo


def _load_navi_camera_module():
    for path in (
        _G1_DIR.parent.parent / "orig" / "navi" / "camera.py",
        Path("/tmp/navi_camera.py"),
    ):
        if path.is_file():
            spec = importlib.util.spec_from_file_location("official_navi_camera", path)
            mod = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(mod)
            return mod
    return None


def _load_device_helpers():
    """Extract `_ErrorLogThrottle` and `_extract_body_twist` from `device.py` without importing rclpy."""
    dev_path = _G1_DIR / "device.py"
    if not dev_path.is_file():
        dev_path = Path("/work/device.py")
    source = dev_path.read_text(encoding="utf-8")
    start = source.index("class _ErrorLogThrottle:")
    end = source.index("\n\nclass _LocoStateNode", start)
    ns = {"math": math}
    exec(source[start:end], ns)
    return ns["_ErrorLogThrottle"], ns["_extract_body_twist"]


def _load_extract_body_twist():
    return _load_device_helpers()[1]


class TestCameraSpecs(unittest.TestCase):
    def setUp(self):
        # Typical RealSense D435i 1920x1080 color factory intrinsics
        self.color_intr = camera_specs.Intrinsics(
            width=1920,
            height=1080,
            fx=1385.0,
            fy=1384.0,
            cx=962.5,
            cy=538.2,
            coeffs=(0.0, 0.0, 0.0, 0.0, 0.0),
            frame_id=camera_specs.COLOR_OPTICAL_FRAME,
            serial="243322071234",
        )

    def test_intrinsics_scaling_preserves_normalized_rays(self):
        scaled = self.color_intr.scaled(640, 480)
        self.assertEqual((scaled.width, scaled.height), (640, 480))
        self.assertAlmostEqual(scaled.half_fov_rad, self.color_intr.half_fov_rad, places=9)
        self.assertAlmostEqual(scaled.half_fov_v_rad, self.color_intr.half_fov_v_rad, places=9)
        # Same normalized pixel (u/W, v/H) maps to identical 3D optical ray (x/z, y/z)
        for un, vn in ((0.15, 0.2), (0.5, 0.5), (0.85, 0.9)):
            uc, vc = un * 1920.0, vn * 1080.0
            ud, vd = un * 640.0, vn * 480.0
            self.assertAlmostEqual(
                (uc - self.color_intr.cx) / self.color_intr.fx,
                (ud - scaled.cx) / scaled.fx,
                places=9,
            )
            self.assertAlmostEqual(
                (vc - self.color_intr.cy) / self.color_intr.fy,
                (vd - scaled.cy) / scaled.fy,
                places=9,
            )

    def test_declarations_pass_common_camera_info_and_official_navi(self):
        rgb_list = camera_specs.declare_color("/ubuntu/camera/rgb", self.color_intr)
        depth_list = camera_specs.declare_depth(
            "/ubuntu/camera/depth",
            body_mount_topic="/ubuntu/camera/depth/body_mount",
            intrinsics=self.color_intr,
            registered_to_color=True,
            mount_cfg={"x": -0.03, "y": 0.0, "z": 1.30, "pitch_deg": 8.0, "accuracy_validated": False},
        )
        self.assertEqual(len(rgb_list), 1)
        self.assertEqual(len(depth_list), 1)
        rgb, depth = rgb_list[0], depth_list[0]

        # Must pass strict driver-side schema validator
        parsed_rgb = parse_camera_info(rgb)
        parsed_depth = parse_camera_info(depth)
        self.assertEqual(resolve_half_fov(parsed_depth)[1], "derived-from-K")

        # Shared camera id required by Navi `_adopt_camera`
        self.assertEqual(rgb["id"], camera_specs.CAMERA_ID)
        self.assertEqual(depth["id"], rgb["id"])
        self.assertEqual(depth["vendor"]["registration_to_color"], "registered")
        self.assertEqual(depth["vendor"]["frame_id"], camera_specs.COLOR_OPTICAL_FRAME)
        self.assertEqual(depth["vendor"]["body_mount"]["origin"], "ground_projected")

        # Unknown-intrinsics fallback before camera starts must also be valid
        parse_camera_info(camera_specs.declare_color("/ubuntu/camera/rgb", None)[0])
        parse_camera_info(
            camera_specs.declare_depth(
                "/ubuntu/camera/depth",
                body_mount_topic="/ubuntu/camera/depth/body_mount",
                intrinsics=None,
            )[0]
        )

        # Cross-check against official main Navi `camera.py` if present
        navi_cam = _load_navi_camera_module()
        if navi_cam is not None:
            self.assertEqual(navi_cam.camera_id(rgb), navi_cam.camera_id(depth))
            self.assertIsNotNone(navi_cam.horizontal_intrinsics(depth))
            self.assertIsNotNone(navi_cam.vertical_intrinsics(depth))
            hfov, src = navi_cam.half_fov(depth)
            self.assertEqual(src, "derived-from-K")
            self.assertAlmostEqual(hfov, self.color_intr.half_fov_rad, places=6)

            vendor = depth["vendor"]
            self.assertEqual(navi_cam.mount_topic(vendor), "/ubuntu/camera/depth/body_mount")
            parsed = navi_cam.capture_mount(vendor, dict(vendor["body_mount"]))
            self.assertIsNotNone(parsed)
            stamp_ns, mat, validated = parsed
            self.assertEqual(stamp_ns, 0)
            self.assertFalse(validated)
            self.assertAlmostEqual(float(mat[2, 3]), 1.30, places=6)

            # Once accuracy_validated=True, Navi reports validated=True
            depth_val = camera_specs.declare_depth(
                "/ubuntu/camera/depth",
                body_mount_topic="/ubuntu/camera/depth/body_mount",
                intrinsics=self.color_intr,
                mount_cfg={"accuracy_validated": True},
            )[0]
            _, _, validated2 = navi_cam.capture_mount(depth_val["vendor"], dict(depth_val["vendor"]["body_mount"]))
            self.assertTrue(validated2)

    def test_body_from_optical_matrix_geometry(self):
        mat = np.array(
            camera_specs.body_from_optical_matrix(
                -0.03, 0.0, 1.30, pitch_rad=math.radians(8.0), roll_rad=0.0, yaw_rad=0.0
            )
        )
        rot = mat[:3, :3]
        self.assertTrue(np.allclose(rot.T @ rot, np.eye(3), atol=1e-9))
        self.assertAlmostEqual(float(np.linalg.det(rot)), 1.0, places=9)
        # Optical center ray (0, 0, 1) tilts slightly down (-Z in body) and mostly forward (+X)
        ray_body = rot @ np.array([0.0, 0.0, 1.0])
        self.assertAlmostEqual(ray_body[0], math.cos(math.radians(8.0)), places=6)
        self.assertAlmostEqual(ray_body[1], 0.0, places=6)
        self.assertAlmostEqual(ray_body[2], -math.sin(math.radians(8.0)), places=6)
        # Optical +X (right) maps to body -Y (right)
        right_body = rot @ np.array([1.0, 0.0, 0.0])
        self.assertTrue(np.allclose(right_body, [0.0, -1.0, 0.0], atol=1e-9))

    def test_fit_floor_plane_recovers_height_pitch_and_roll(self):
        scaled = self.color_intr.scaled(640, 480)
        z_true = 1.30
        pitch_true = 8.5
        roll_true = 1.8
        mat = np.array(
            camera_specs.body_from_optical_matrix(
                -0.03, 0.0, z_true,
                pitch_rad=math.radians(pitch_true),
                roll_rad=math.radians(roll_true),
            )
        )
        # Body z = 0 floor plane in optical coordinates: mat[2, :3] @ p_opt + z_true = 0
        # i.e. (-mat[2, :3]) @ p_opt = z_true
        n_down = -mat[2, :3]
        h, w = 480, 640
        vv, uu = np.mgrid[0:h, 0:w].astype(np.float64)
        rx = (uu - scaled.cx) / scaled.fx
        ry = (vv - scaled.cy) / scaled.fy
        denom = n_down[0] * rx + n_down[1] * ry + n_down[2]
        depth_m = np.where(denom > 0.05, z_true / np.maximum(denom, 1e-6), 0.0)
        depth_mm = np.clip(np.round(depth_m * 1000.0), 0, 65535).astype(np.uint16)
        # Inject an obstacle patch (chair leg) on the lower-left to test IRLS robustness
        depth_mm[380:430, 140:200] = 1100

        fit = camera_specs.fit_floor_plane(depth_mm, scaled)
        self.assertIsNotNone(fit)
        self.assertAlmostEqual(fit["z_m"], z_true, delta=0.005)
        self.assertAlmostEqual(fit["pitch_deg"], pitch_true, delta=0.15)
        self.assertAlmostEqual(fit["roll_deg"], roll_true, delta=0.15)


class TestMotusOdom(unittest.TestCase):
    def setUp(self):
        self.extract = _load_extract_body_twist()

    def test_extract_body_twist_passthrough_and_world_rotation(self):
        # Body frame passthrough: unmeasured axes MUST stay None (never 0.0)
        row = self.extract([0.35, -0.05, 0.0], 0.42, yaw_rad=math.pi / 2, rotate_world=False)
        self.assertAlmostEqual(row[0], 0.35)
        self.assertAlmostEqual(row[1], -0.05)
        self.assertIsNone(row[2])
        self.assertIsNone(row[3])
        self.assertIsNone(row[4])
        self.assertAlmostEqual(row[5], 0.42)

        # World-to-body rotation when robot faces +Y_world (yaw = +pi/2) and moves at v_world = (0, 0.5)
        row_rot = self.extract([0.0, 0.5, 0.0], -0.2, yaw_rad=math.pi / 2, rotate_world=True)
        self.assertAlmostEqual(row_rot[0], 0.5, places=6)   # body +X forward
        self.assertAlmostEqual(row_rot[1], 0.0, places=6)   # body +Y lateral
        self.assertIsNone(row_rot[2])
        self.assertAlmostEqual(row_rot[5], -0.2, places=6)

        # Non-finite input produces None rather than NaN
        row_nan = self.extract([float("nan"), 0.1, 0.0], float("inf"))
        self.assertIsNone(row_nan[0])
        self.assertAlmostEqual(row_nan[1], 0.1)
        self.assertIsNone(row_nan[5])

    def test_odom_interface_and_sample_pass_common_odom_validation(self):
        iface = build_odom_interface(
            provides=("vx", "vy", "wz"),
            rate_hz=10.0,
            frame="body",
            pose_drift="unbounded",
            timing={"stamp_source": "received", "max_measurement_delay_ms": 150.0},
        )
        iface["topic"] = "/ubuntu/state/odom"
        parsed = parse_odom_interface(iface)
        self.assertEqual(parsed.rate_hz, 10.0)
        self.assertEqual(parsed.provides, ("vx", "vy", "wz"))

        avg = mean_twist([
            [0.20, 0.0, None, None, None, 0.2],
            [0.30, 0.0, None, None, None, 0.4],
        ])
        sample = build_sample(
            stamp_ms=int(time.time() * 1000),
            twist=avg,
            vendor={"source": "unitree_g1/odommodestate"},
        )
        self.assertEqual(sample["schema"], "motus.odom/1")
        self.assertAlmostEqual(sample["twist"][0], 0.25)
        self.assertIsNone(sample["twist"][2])
        self.assertAlmostEqual(sample["twist"][5], 0.30)


class _FakeLocoClient:
    def __init__(self):
        self.vel_calls = []
        self.stop_calls = 0

    def SetVelocity(self, vx, vy, wz, duration):
        self.vel_calls.append((vx, vy, wz, duration))
        return 0

    def StopMove(self):
        self.stop_calls += 1
        return 0


class _FakeSubNode:
    def __init__(self):
        self.destroyed = False

    def destroy_timer(self, _t):
        pass

    def destroy_node(self):
        self.destroyed = True


class _FakeExecutor:
    def add_node(self, _n):
        pass

    def remove_node(self, _n):
        pass


class _TestableServo(loco_servo.G1LocoServoPlugin):
    """Subclass overriding ROS2 node creation so tests run offline without rclpy."""

    def _open(self, topic: str):
        self._sub_node = _FakeSubNode()
        self._ticker = object()


class TestG1LocoServo(unittest.TestCase):
    def _make_cmd(self, seq: int, vx: float = 0.0, vy: float = 0.0, wz: float = 0.0,
                  age_ms: int = 10) -> types.SimpleNamespace:
        now_ms = int(time.time() * 1000)
        payload = {
            "schema": "motus.control/1",
            "mode": "twist",
            "dof": 6,
            "seq": seq,
            "stamp_ms": now_ms,
            "obs_stamp_ms": now_ms - age_ms,
            "ttl_ms": 300,
            "source": "navi",
            "priority": 50,
            "values": [vx, vy, 0.0, 0.0, 0.0, wz],
        }
        return types.SimpleNamespace(data=json.dumps(payload))

    def test_descriptor_measured_footprint_and_step_limits(self):
        raw = loco_servo.build_descriptor(
            expected_hz=10.0,
            min_vx=0.20,
            min_wz=0.30,
            footprint_half_width=0.30,
            footprint_source="measured",
        )
        desc = parse_descriptor(raw)
        self.assertEqual(raw["footprint"]["half_width"], 0.30)
        self.assertEqual(raw["footprint"]["source"], "measured")
        # Step limit must be >= standstill deadband
        self.assertGreaterEqual(raw["limits"]["max_delta_per_step"][0], 0.20)
        self.assertGreaterEqual(raw["limits"]["max_delta_per_step"][5], 0.30)
        self.assertEqual(desc.dof, 6)

        # Verify SI acceleration / expected_hz derivation (when deadband floor is below accel/hz)
        raw_5hz = loco_servo.build_descriptor(expected_hz=5.0, min_vx=0.05, min_wz=0.05)
        raw_10hz = loco_servo.build_descriptor(expected_hz=10.0, min_vx=0.05, min_wz=0.05)
        self.assertAlmostEqual(raw_5hz["limits"]["max_delta_per_step"][0], loco_servo.VX_ACCEL_MPS2 / 5.0)
        self.assertAlmostEqual(raw_10hz["limits"]["max_delta_per_step"][0], loco_servo.VX_ACCEL_MPS2 / 10.0)
        self.assertAlmostEqual(raw_5hz["limits"]["max_delta_per_step"][5], loco_servo.WZ_ACCEL_RADPS2 / 5.0)
        self.assertAlmostEqual(raw_10hz["limits"]["max_delta_per_step"][5], loco_servo.WZ_ACCEL_RADPS2 / 10.0)

    def test_dry_run_default_and_live_safety_gates(self):
        client = _FakeLocoClient()
        fsm = {"fsm_id": 500, "ts": time.time()}
        servo = _TestableServo(
            {"dry_run": True, "cmd_duration_s": 0.5},
            "ubuntu", _FakeExecutor(), client, lambda: fsm,
        )
        start_res = servo.dispatch("start", {"input_topic": "/actucore/navi/cmd"})
        self.assertEqual(start_res["state"], "ready")
        self.assertEqual(start_res["stream_state"], "running")
        self.assertTrue(start_res["dry_run"])
        self.assertTrue(start_res["control_interface"]["dry_run"])

        # Dry run accepts command without calling SDK
        servo._on_message(self._make_cmd(100, vx=0.15, wz=0.20))
        self.assertEqual(len(client.vel_calls), 0)
        self.assertEqual(servo._info()["applied"], 1)

        # Switch to live + standing FSM 500 -> bounded SetVelocity(duration=0.5)
        res_live = servo.dispatch("config", {"dry_run": False, "confirm": True})
        self.assertTrue(res_live["ok"])
        servo._on_message(self._make_cmd(101, vx=0.15, wz=0.20))
        self.assertEqual(len(client.vel_calls), 1)
        vx, vy, wz, dur = client.vel_calls[-1]
        self.assertAlmostEqual(vx, 0.15)
        self.assertAlmostEqual(wz, 0.20)
        self.assertAlmostEqual(dur, 0.5)

        # Non-standing FSM (1 = Damp) refuses SDK dispatch AND actively brakes
        # the preceding live velocity lease once on the posture transition.
        stops_before_fsm = client.stop_calls
        fsm["fsm_id"] = 1
        servo._on_message(self._make_cmd(102, vx=0.15, wz=0.20))
        self.assertEqual(len(client.vel_calls), 1)
        self.assertEqual(client.stop_calls, stops_before_fsm + 1)
        self.assertGreaterEqual(servo._info()["refused"], 1)
        # Subsequent rejected commands in the same bad posture do not spam StopMove.
        servo._on_message(self._make_cmd(103, vx=0.15, wz=0.20))
        self.assertEqual(client.stop_calls, stops_before_fsm + 1)

        # Restore standing + rotate_only zeros translation
        fsm["fsm_id"] = 500
        servo.dispatch("config", {"rotate_only": True})
        servo._on_message(self._make_cmd(104, vx=0.15, wz=0.25))
        vx, vy, wz, _ = client.vel_calls[-1]
        self.assertEqual((vx, vy), (0.0, 0.0))
        self.assertAlmostEqual(wz, 0.25)

        # Switching live -> dry_run while running triggers active StopMove brake
        stops_before = client.stop_calls
        servo.dispatch("config", {"dry_run": True})
        self.assertEqual(client.stop_calls, stops_before + 1)

    def test_watchdog_invalidates_queued_apply_before_sdk_lock(self):
        """Deterministic regression test: a pre-watchdog _apply() blocked on
        _sdk_lock must never issue SetVelocity() after watchdog StopMove()."""
        events = []

        class _OrderClient:
            def SetVelocity(self, vx, vy, wz, duration):
                events.append(("SetVelocity", vx, vy, wz, duration))
                return 0

            def StopMove(self):
                events.append(("StopMove",))
                return 0

        client = _OrderClient()
        fsm = {"fsm_id": 500, "ts": time.time()}
        servo = _TestableServo(
            {"dry_run": False, "cmd_duration_s": 0.5},
            "ubuntu", _FakeExecutor(), client, lambda: fsm,
        )
        self.assertEqual(
            servo.dispatch("start", {"input_topic": "/actucore/navi/cmd"})["state"],
            "ready",
        )

        # Wrap _sdk_lock acquire via a hook so we know deterministically when
        # _apply() has captured epoch and reached the _sdk_lock boundary.
        apply_reached_lock = threading.Event()
        real_lock = servo._sdk_lock

        class _InstrumentedLock:
            def __enter__(self):
                if threading.current_thread().name == "apply_worker":
                    apply_reached_lock.set()
                real_lock.acquire()
                return self

            def __exit__(self, *exc):
                real_lock.release()

        servo._sdk_lock = _InstrumentedLock()

        with real_lock:
            epoch_before = servo._epoch
            t_apply = threading.Thread(
                target=servo._apply,
                args=([0.20, 0.0, 0.0, 0.0, 0.0, 0.25],),
                name="apply_worker",
            )
            t_apply.start()
            self.assertTrue(apply_reached_lock.wait(timeout=2.0))

            # Fire watchdog while _sdk_lock is still held; _hold() must bump
            # _epoch under _lock before blocking on _sdk_lock.
            t_wd = threading.Thread(target=servo._on_watchdog, name="watchdog_worker")
            t_wd.start()
            deadline = time.monotonic() + 2.0
            while servo._epoch == epoch_before and time.monotonic() < deadline:
                time.sleep(0.002)
            self.assertGreater(servo._epoch, epoch_before)

        t_apply.join(timeout=2.0)
        t_wd.join(timeout=2.0)
        self.assertFalse(t_apply.is_alive())
        self.assertFalse(t_wd.is_alive())
        self.assertEqual(events, [("StopMove",)])

    def test_tool_schema_x_action_params_and_stop_lifecycle(self):
        client = _FakeLocoClient()
        fsm = {"fsm_id": 500, "ts": time.time()}
        servo = _TestableServo(
            {"dry_run": False},
            "ubuntu", _FakeExecutor(), client, lambda: fsm,
        )
        tool = servo.get_tool()
        self.assertNotIn("topic_out", tool)
        schema = tool["inputSchema"]
        actions = schema["properties"]["action"]["enum"]
        x_params = schema["x-action-params"]
        # Every declared action must have an x-action-params entry whose params exist in properties.
        self.assertEqual(set(actions), set(x_params.keys()))
        self.assertIn("input_topic", x_params["start"]["params"])
        self.assertIn("confirm", x_params["start"]["params"])
        self.assertIn("confirm", x_params["config"]["params"])
        self.assertEqual(x_params["stop"]["params"], [])
        for act, spec in x_params.items():
            for param in spec["params"]:
                self.assertIn(param, schema["properties"], msg=f"{act} references unknown param {param}")

        # Lifecycle: start -> stop must return state="ready", then tear down node,
        # brake hardware, and return state="idle".
        start_res = servo.dispatch("start", {"input_topic": "/actucore/navi/cmd"})
        self.assertEqual(start_res["state"], "ready")
        self.assertEqual(start_res["stream_state"], "running")
        sub_node = servo._sub_node
        self.assertIsNotNone(sub_node)
        stops_before = client.stop_calls
        stop_res = servo.dispatch("stop", {})
        self.assertEqual(stop_res["state"], "idle")
        self.assertEqual(client.stop_calls, stops_before + 1)
        self.assertTrue(sub_node.destroyed)
        self.assertIsNone(servo._sub_node)
        self.assertEqual(servo._info()["state"], "idle")

    def test_zero_command_stops_immediately_without_slew_clamp(self):
        """Regression test: after high nonzero vx (0.6 m/s), a single valid
        zero twist command must bypass max_delta_per_step and call StopMove()
        immediately without issuing another SetVelocity()."""
        client = _FakeLocoClient()
        fsm = {"fsm_id": 500, "ts": time.time()}
        servo = _TestableServo(
            {"dry_run": False},
            "ubuntu", _FakeExecutor(), client, lambda: fsm,
        )
        self.assertTrue(servo._descriptor.zero_immediate)
        self.assertEqual(
            servo.dispatch("start", {"input_topic": "/actucore/navi/cmd"})["state"],
            "ready",
        )

        # Ramp up to full vx=0.6 m/s in 4 valid steps (0.15 -> 0.30 -> 0.45 -> 0.60)
        for seq, vx in enumerate((0.15, 0.30, 0.45, 0.60), start=1):
            servo._on_message(self._make_cmd(seq, vx=vx, wz=0.0))
        self.assertEqual(len(client.vel_calls), 4)
        self.assertAlmostEqual(client.vel_calls[-1][0], 0.60)

        # One valid zero command must stop immediately (no ramped SetVelocity(0.45, ...))
        stops_before = client.stop_calls
        servo._on_message(self._make_cmd(5, vx=0.0, wz=0.0))
        self.assertEqual(len(client.vel_calls), 4)
        self.assertEqual(client.stop_calls, stops_before + 1)
        self.assertEqual(servo._info()["last_twist"], [0.0, 0.0, 0.0])

    def test_live_transition_requires_explicit_confirm(self):
        """Regression test: disabling dry_run or require_standing via either
        config or start without confirm=True must be rejected and must not
        permit SetVelocity()."""
        client = _FakeLocoClient()
        fsm = {"fsm_id": 500, "ts": time.time()}
        servo = _TestableServo(
            {"dry_run": True},
            "ubuntu", _FakeExecutor(), client, lambda: fsm,
        )

        # Unconfirmed start(dry_run=False) is rejected and card stays idle.
        bad_start = servo.dispatch("start", {
            "input_topic": "/actucore/navi/cmd",
            "dry_run": False,
        })
        self.assertEqual(bad_start["code"], "CONFIRM_REQUIRED")
        self.assertTrue(servo._dry_run)
        self.assertEqual(servo._info()["state"], "idle")

        # Start normally in dry_run=True, then attempt unconfirmed live config.
        self.assertEqual(
            servo.dispatch("start", {"input_topic": "/actucore/navi/cmd"})["state"],
            "ready",
        )
        bad_cfg = servo.dispatch("config", {"dry_run": False})
        self.assertEqual(bad_cfg["code"], "CONFIRM_REQUIRED")
        self.assertTrue(servo._dry_run)

        # Unconfirmed require_standing=False is also rejected.
        bad_gate = servo.dispatch("config", {"require_standing": False})
        self.assertEqual(bad_gate["code"], "CONFIRM_REQUIRED")
        self.assertTrue(servo._require_standing)

        # Incoming twist after unconfirmed transition still cannot call SetVelocity.
        servo._on_message(self._make_cmd(200, vx=0.15, wz=0.20))
        self.assertEqual(len(client.vel_calls), 0)

        # Explicit confirm=True enables live control.
        ok_cfg = servo.dispatch("config", {"dry_run": False, "confirm": True})
        self.assertTrue(ok_cfg["ok"])
        self.assertFalse(servo._dry_run)
        servo._on_message(self._make_cmd(201, vx=0.15, wz=0.20))
        self.assertEqual(len(client.vel_calls), 1)

    def test_base_arbitration_blocks_start_and_resume_when_loco_busy(self):
        client = _FakeLocoClient()
        base_state = {"available": False, "reason": "底盘正在执行显式移动（move）"}
        servo = _TestableServo(
            {"dry_run": True},
            "ubuntu", _FakeExecutor(), client,
            lambda: {"fsm_id": 500, "ts": time.time()},
            can_start=lambda: base_state,
        )
        # Start refused while loco owns base
        res = servo.dispatch("start", {"input_topic": "/actucore/navi/cmd"})
        self.assertEqual(res["state"], "error")
        self.assertIn("显式移动", res["message"])

        # Base becomes free -> start succeeds (actuator lifecycle returns state="ready")
        base_state["available"] = True
        res2 = servo.dispatch("start", {"input_topic": "/actucore/navi/cmd"})
        self.assertEqual(res2["state"], "ready")
        self.assertEqual(res2["stream_state"], "running")

        # Pause then loco grabs base -> resume refused
        servo.dispatch("pause", {})
        base_state["available"] = False
        res3 = servo.dispatch("resume", {})
        self.assertEqual(res3["state"], "error")
        self.assertEqual(servo._info()["state"], "paused")

        # Base free again -> resume succeeds
        base_state["available"] = True
        res4 = servo.dispatch("resume", {})
        self.assertEqual(res4["state"], "running")

    def test_watchdog_recovery_announces_resume_once(self):
        """Regression test: after a watchdog hold, the first subsequent live
        velocity command must emit a one-time unthrottled resume announcement."""
        import contextlib
        import io

        client = _FakeLocoClient()
        fsm = {"fsm_id": 500, "ts": time.time()}
        servo = _TestableServo(
            {"dry_run": False},
            "ubuntu", _FakeExecutor(), client, lambda: fsm,
        )
        self.assertEqual(
            servo.dispatch("start", {"input_topic": "/actucore/navi/cmd"})["state"],
            "ready",
        )
        servo._on_message(self._make_cmd(300, vx=0.15, wz=0.0))
        servo._on_watchdog()
        self.assertTrue(servo._watchdog_held)

        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            servo._on_message(self._make_cmd(301, vx=0.15, wz=0.0))
            servo._on_message(self._make_cmd(302, vx=0.15, wz=0.0))
        out = buf.getvalue()
        self.assertFalse(servo._watchdog_held)
        self.assertEqual(out.count("resuming live motion after watchdog/abort hold"), 1)

    def test_posture_rejection_rebases_slew_baseline_before_recovery(self):
        """Regression test: moving at 0.6 m/s -> one invalid-FSM command brakes
        and rebases to zero -> valid-FSM recovery command at 0.6 m/s must be
        slew-clamped from zero (0.15 m/s), never jumping straight to 0.6 m/s."""
        client = _FakeLocoClient()
        fsm = {"fsm_id": 500, "ts": time.time()}
        servo = _TestableServo(
            {"dry_run": False},
            "ubuntu", _FakeExecutor(), client, lambda: fsm,
        )
        self.assertEqual(
            servo.dispatch("start", {"input_topic": "/actucore/navi/cmd"})["state"],
            "ready",
        )
        for seq, vx in enumerate((0.15, 0.30, 0.45, 0.60), start=400):
            servo._on_message(self._make_cmd(seq, vx=vx, wz=0.0))
        self.assertAlmostEqual(client.vel_calls[-1][0], 0.60)

        # Invalid FSM brakes once and never commits 0.60 as the sink baseline.
        stops_before = client.stop_calls
        fsm["fsm_id"] = 1
        servo._on_message(self._make_cmd(404, vx=0.60, wz=0.0))
        self.assertEqual(client.stop_calls, stops_before + 1)
        self.assertEqual(len(client.vel_calls), 4)

        # Once FSM recovers, a 0.60 m/s command must ramp from 0.0 -> 0.15 m/s.
        fsm["fsm_id"] = 500
        servo._on_message(self._make_cmd(405, vx=0.60, wz=0.0))
        self.assertEqual(len(client.vel_calls), 5)
        self.assertAlmostEqual(client.vel_calls[-1][0], 0.15)

    def test_mid_submit_fsm_flip_rebases_slew_baseline_to_zero(self):
        """Deterministic regression test: FSM is valid during _on_message()
        pre-check, then flips invalid before _apply() runs inside submit();
        post-submit rebase must clear the committed baseline so recovery ramps
        from 0.0 -> 0.15 m/s."""
        client = _FakeLocoClient()
        fsm_reads = [0]
        flip_on_read = [None]
        fsm = {"fsm_id": 500, "ts": time.time()}

        def reading_fsm():
            fsm_reads[0] += 1
            if flip_on_read[0] is not None and fsm_reads[0] == flip_on_read[0]:
                fsm["fsm_id"] = 1
            return fsm

        servo = _TestableServo(
            {"dry_run": False},
            "ubuntu", _FakeExecutor(), client, reading_fsm,
        )
        self.assertEqual(
            servo.dispatch("start", {"input_topic": "/actucore/navi/cmd"})["state"],
            "ready",
        )
        for seq, vx in enumerate((0.15, 0.30, 0.45, 0.60), start=500):
            servo._on_message(self._make_cmd(seq, vx=vx, wz=0.0))
        self.assertAlmostEqual(client.vel_calls[-1][0], 0.60)

        # Next _on_message reads FSM twice: pre-check (valid 500) then _apply() (flips to 1).
        flip_on_read[0] = fsm_reads[0] + 2
        stops_before = client.stop_calls
        servo._on_message(self._make_cmd(504, vx=0.60, wz=0.0))
        self.assertEqual(len(client.vel_calls), 4)
        self.assertEqual(client.stop_calls, stops_before + 1)
        self.assertEqual(servo._info()["last"]["verdict"], "REFUSED")

        # FSM recovers -> next 0.60 m/s command MUST be clamped from zero (0.15 m/s).
        flip_on_read[0] = None
        fsm["fsm_id"] = 500
        servo._on_message(self._make_cmd(505, vx=0.60, wz=0.0))
        self.assertEqual(len(client.vel_calls), 5)
        self.assertAlmostEqual(client.vel_calls[-1][0], 0.15)

    def test_servo_client_calls_init_before_set_timeout(self):
        """Regression test: LocoClient.Init() resets timeout to 5s, so
        SetTimeout(0.05) must always be called after Init()."""
        calls = []

        class _RecordingClient:
            def Init(self):
                calls.append(("Init",))

            def SetTimeout(self, timeout_s):
                calls.append(("SetTimeout", timeout_s))

        client = loco_servo.create_servo_client(_RecordingClient, 0.05)
        self.assertIsInstance(client, _RecordingClient)
        self.assertEqual(calls, [("Init",), ("SetTimeout", 0.05)])

        main_path = _G1_DIR / "main.py"
        if not main_path.is_file():
            main_path = Path("/work/main.py")
        self.assertIn("create_servo_client(LocoClient, 0.05)", main_path.read_text(encoding="utf-8"))

    def test_switch_mode_expert_pauses_loco_servo_before_fsm_rpc(self):
        dev_path = _G1_DIR / "device.py"
        if not dev_path.is_file():
            dev_path = Path("/work/device.py")
        src = dev_path.read_text(encoding="utf-8")
        branch = src[src.index('elif action == "switch_mode_expert":'):]
        branch = branch[:branch.index('elif action == "set_stand_height":')]
        pause_idx = branch.index("self._pause_loco_servo()")
        rpc_idx = branch.index("self._client.SetFsmId(")
        self.assertLess(pause_idx, rpc_idx)


class TestErrorLogThrottling(unittest.TestCase):
    def test_camera_worker_error_throttle_logs_transition_and_samples(self):
        throttle_cls, _ = _load_device_helpers()
        throttle = throttle_cls(every=100)

        emitted = []
        for _ in range(250):
            should_log, count = throttle.record_error()
            if should_log:
                emitted.append(count)
        # Transition (1st error) + periodic 100th samples only — never per-frame spam.
        self.assertEqual(emitted, [1, 100, 200])

        # Recovery resets the streak so a later error transition logs unthrottled again.
        self.assertEqual(throttle.record_success(), 250)
        self.assertEqual(throttle.record_error(), (True, 1))
        self.assertEqual(throttle.record_error(), (False, 2))

    def test_realsense_workers_use_throttled_error_logging(self):
        dev_path = _G1_DIR / "device.py"
        if not dev_path.is_file():
            dev_path = Path("/work/device.py")
        src = dev_path.read_text(encoding="utf-8")
        rs_section = src[src.index("def run_realsense_process("):]
        for attr in ("_depth_err_log", "_color_err_log", "_frame_err_log",
                     "_capture_err_log", "_reconnect_err_log"):
            self.assertIn(f"self.{attr}.record_error()", rs_section)
            self.assertIn(f"self.{attr}.record_success()", rs_section)


if __name__ == "__main__":
    unittest.main(verbosity=2)
