"""Verify preview deployment with ROS2 topics and the real MCP HTTP transport."""

from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import hashlib
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import threading
import time
from types import SimpleNamespace
import urllib.error
import urllib.request

import cv2
import numpy as np
import pytest
import yaml

from agilex.piper.device import build_plugins
from agilex.piper.vision_rgbd import ObservationSource, RgbdUnavailable
from common.vendor_runtime import DriverBundle
from test_piper_intent import IntentDriver
from test_piper_unified import fast_execute

ROOT = Path(__file__).resolve().parents[1]
TOOL = "vision_pick_and_drop"
TRANSFER = {
    "workspace_mm": [[0, 800], [-100, 100], [10, 320]], "pick_tcp_offset_mm": [0, 0, -5],
    "drop_tcp_xyz_mm": [250, 60, 30], "tool_rpy_deg": [180, 0, 90], "transit_z_mm": 300,
    "gripper_open_close_mm": [60, 5], "contact_width_mm": [15, 30],
    "min_contact_effort_nm": .2, "speed_percent": 1,
}


def rpc(port, method, **params):
    req = urllib.request.Request(f"http://127.0.0.1:{port}/mcp", data=json.dumps({
        "jsonrpc": "2.0", "id": 1, "method": method, "params": params
    }).encode(), headers={"Content-Type": "application/json"})
    with urllib.request.urlopen(req, timeout=2) as response:
        return json.load(response)


def call(port, action, **args):
    response = rpc(port, "tools/call", name=TOOL, arguments={"action": action, **args})
    if "error" in response:
        raise RuntimeError(response["error"]["message"])
    return json.loads(response["result"]["content"][0]["text"])


def test_canvas_card_registers_and_plans_with_wrist_rgbd(tmp_path, monkeypatch):
    rclpy = pytest.importorskip("rclpy")
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo, CompressedImage, Image
    from std_msgs.msg import String

    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    with socket.socket() as listener:
        listener.bind(("127.0.0.1", 0))
        port = listener.getsockname()[1]
    config = tmp_path / "preview.yaml"
    model_path = ROOT / "agilex/piper/resource/upstream/piper_description.urdf"
    vision = {
        "enabled": True, "camera_topic_base": "/test_camera",
        "calibration": {
            "id": "test-wrist", "arm_can_interface": "can0", "optical_frame_id": "test_camera_optical",
            "reference_frame": "link6", "rotation": np.eye(3).tolist(), "translation_mm": [0, 0, 0],
            "arm_urdf_sha256": hashlib.sha256(model_path.read_bytes()).hexdigest(),
        },
    }
    config.write_text(yaml.safe_dump({
        "mcp_port": port, "ros": {"robot_domain_id": 207, "core_domain_id": 208},
        "vision_pick": vision, "data_dir": str(tmp_path),
        "intent_control": {"tcp_verified": False},
    }))
    registration = []

    class Receiver(BaseHTTPRequestHandler):
        def do_POST(self):
            registration.append((self.path, json.loads(self.rfile.read(int(self.headers["Content-Length"])))))
            self.send_response(200)
            self.end_headers()

    core_http = ThreadingHTTPServer(("127.0.0.1", 0), Receiver)
    http_thread = threading.Thread(target=core_http.serve_forever, daemon=True)
    http_thread.start()
    camera, core = Context(), Context()
    rclpy.init(context=camera, domain_id=207)
    rclpy.init(context=core, domain_id=208)
    station = rclpy.create_node("synthetic_station", context=camera)
    detector = rclpy.create_node("synthetic_vop", context=core)
    detector_executor = SingleThreadedExecutor(context=core)
    detector_executor.add_node(detector)
    qos = qos_profile_sensor_data
    rgb_out = station.create_publisher(CompressedImage, "/test_camera/color/image_raw/compressed", qos)
    depth_out = station.create_publisher(Image, "/test_camera/aligned_depth_to_color/image_raw", qos)
    info_out = station.create_publisher(CameraInfo, "/test_camera/aligned_depth_to_color/camera_info", qos)
    preview_rgb = "/isolated_piper_test/piper/vision_pick/rgb"
    objects_out = detector.create_publisher(String, preview_rgb + "/objects", qos)
    detector.create_subscription(CompressedImage, preview_rgb, lambda _: objects_out.publish(String(data=json.dumps(
        {"timestamp": time.time(), "latency_ms": 0, "objects": [{"name": "orange", "position": [0, 0]}]}
    ))), qos)

    output = tmp_path / "preview.log"
    env = {**os.environ, "PIPER_MOTION_ENABLED": "0",
           "ROS_NAMESPACE": "isolated_piper_test", "CONFIG_PATH": str(config),
           "AGENT_CORE_URL": f"http://127.0.0.1:{core_http.server_port}"}
    launch = """
import runpy
import time
from agilex.piper.runtime import PiperRuntime

def read_recorded_joints(self):
    last = time.time_ns()
    return [0.0] * 6, last - 2_000_000, last

PiperRuntime.read_cached_joint_feedback = read_recorded_joints
runpy.run_module("agilex.piper.main", run_name="__main__")
"""
    with output.open("wb") as log:
        child = subprocess.Popen([sys.executable, "-c", launch], cwd=ROOT,
                                 env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            _, jpg = cv2.imencode(".jpg", np.zeros((12, 16, 3), dtype=np.uint8))
            depth = np.full((12, 16), 600, dtype="<u2").tobytes()
            deadline = time.monotonic() + 18
            while time.monotonic() < deadline and child.poll() is None:
                now = station.get_clock().now()
                rgb = CompressedImage(format="jpeg", data=jpg.tobytes())
                image = Image(width=16, height=12, encoding="16UC1", step=32, data=depth)
                info = CameraInfo(width=16, height=12, k=[100., 0., 8., 0., 100., 6., 0., 0., 1.])
                for msg in (rgb, image, info):
                    msg.header.stamp, msg.header.frame_id = now.to_msg(), "test_camera_optical"
                rgb_out.publish(rgb)
                depth_out.publish(image)
                info_out.publish(info)
                detector_executor.spin_once(timeout_sec=.1)
                try:
                    observation = call(port, "observe")
                    if observation["objects"] and registration:
                        break
                except (urllib.error.URLError, RuntimeError):
                    time.sleep(.1)
            else:
                pytest.fail(output.read_text(encoding="utf-8"))
            assert registration[0][0] == "/api/mcp"
            assert registration[0][1]["id"] == "agilex-piper-driver"
            assert registration[0][1]["url"] == f"http://localhost:{port}/mcp"
            assert observation["objects"] == [{"name": "orange", "position": [0, 0]}]
            assert call(port, "info")["source"]["joint_feedback_source"] == "can"
            result = call(port, "plan_pick", observation_id=observation["observation_id"],
                          start_point_x=0, start_point_y=0)
            assert result["camera_xyz_mm"] == pytest.approx([0, 0, 600], abs=.001)
            assert result["base_xyz_mm"] == pytest.approx([653.85, 0, 265.47], abs=.2)
            assert result["executed"] is False
            assert "plan_id" not in result and "calibrated" in result["transfer_setup_error"]
            tool = next(tool for tool in rpc(port, "tools/list")["result"]["tools"] if tool["name"] == TOOL)
            assert tool["title"] == TOOL and tool["type"] == "actuator"
            assert call(port, "info")["topic_out"] == tool["topic_out"]
            assert call(port, "cancel")["state"] == "idle"
            assert "grab_to" not in tool["inputSchema"]["properties"]["action"]["enum"]
            with pytest.raises(RuntimeError, match="not calibrated"):
                call(port, "grab_to", plan_id="unavailable", confirm_motion=True)
        finally:
            os.killpg(child.pid, signal.SIGTERM)
            child.wait(timeout=10)
            detector_executor.shutdown()
            station.destroy_node()
            detector.destroy_node()
            camera.try_shutdown()
            core.try_shutdown()
            core_http.shutdown()
            core_http.server_close()


def test_source_readiness_requires_a_synchronized_pair_in_the_camera_frame():
    def message(stamp, frame, width=16):
        sec, nanosec = divmod(stamp, 1_000_000_000)
        return SimpleNamespace(width=width, height=12, header=SimpleNamespace(
            stamp=SimpleNamespace(sec=sec, nanosec=nanosec), frame_id=frame))

    source = ObservationSource(None, {}, "/vision/rgb")
    now = time.time_ns()
    source.info = message(now, "color")
    source.rgb.append(message(now, "color"))
    source.depth.append(message(now, "depth"))
    assert source.status()["depth_fresh"]
    assert not source.status()["rgbd_ready"]
    source.depth.append(message(now - 300_000_000, "color"))
    assert not source.status()["rgbd_ready"]
    source.depth.append(message(now, "color", width=18))
    assert not source.status()["rgbd_ready"]
    source.depth.append(message(now, "color"))
    assert source.status()["rgbd_ready"]


@pytest.mark.parametrize("interruption", [None, "scene_changed", "gripper_closed", "camera_stalled",
                                          "cancel_during_lift", "retract_failed"])
def test_canvas_transfer_checks_scene_and_reports_gripper_state(tmp_path, monkeypatch, interruption):
    config = {
        "data_dir": str(tmp_path),
        "intent_control": {"tcp_verified": True, "tcp_offset_mm_deg": [0] * 6},
        "vision_pick": {"enabled": True, "transfer": TRANSFER, "calibration": {
            "id": "fixed", "arm_can_interface": "can0", "optical_frame_id": "optical",
            "reference_frame": "base_link", "rotation": [[1, 0, 0], [0, -1, 0], [0, 0, -1]],
            "translation_mm": [220, 0, 550],
        }},
    }
    plugins = build_plugins(config, "test", None)
    bundle = DriverBundle(plugins)
    runtime, card = plugins[0], plugins[-1]
    runtime.factory = IntentDriver
    runtime.motion_enabled = True
    receipts = []
    monkeypatch.setattr(runtime, "acp_complete", lambda *args: receipts.append(args))
    sdk = runtime.connected().arm
    sdk.pose = (200000, 0, 300000, 180000, 0, 90000)
    sdk.gripper_enabled = True
    sdk.width = 60.
    send_gripper = sdk.GripperCtrl

    def grip_with_object(width, effort, enabled, zero):
        send_gripper(width, effort, enabled, zero)
        sdk.width = max(sdk.width, 20.)

    monkeypatch.setattr(sdk, "GripperCtrl", grip_with_object)
    info = SimpleNamespace(width=8, height=8, header=SimpleNamespace(frame_id="optical"),
                           k=[200., 0., 4., 0., 200., 4., 0., 0., 1.], d=[], distortion_model="plumb_bob")
    fixed_stamp = None

    def snapshot(*, after_ns=0):
        descent = after_ns and move_count == 1
        if descent and interruption == "camera_stalled":
            raise RgbdUnavailable("Camera stopped after approach")
        stamp = fixed_stamp if fixed_stamp is not None else max(time.time_ns(), after_ns + 1)
        if stamp <= after_ns:
            raise RgbdUnavailable("Camera observation did not advance")
        distance = .45 if descent and interruption == "scene_changed" else .5
        return {"info": info, "depth": np.full((8, 8), distance), "rgb_stamp_ns": stamp,
                "depth_stamp_ns": stamp, "objects": []}

    monkeypatch.setattr(card.source, "snapshot", snapshot)
    monkeypatch.setattr("agilex.piper.vision_pick.FRESH_FRAME_WAIT_S", .05)

    lift_started = threading.Event()
    move_count = 0

    def execute_target(*args, **kwargs):
        nonlocal move_count
        move_count += 1
        if move_count == 3 and interruption == "cancel_during_lift":
            lift_started.set()
            assert runtime.cancel.wait(2)
            kwargs["require_permission"]()
        if move_count == 6 and interruption == "retract_failed":
            raise RuntimeError("Retract rejected")
        result = fast_execute(*args, **kwargs)
        if move_count == 1 and interruption == "gripper_closed":
            sdk.width = 20.
        return result

    monkeypatch.setattr("agilex.piper.vision_transfer.execute_target", execute_target)

    def preview():
        observed = bundle.dispatch(TOOL, {"action": "observe"})
        return bundle.dispatch(TOOL, {"action": "plan_pick", "observation_id": observed["observation_id"],
                                      "start_point_x": 0, "start_point_y": 0})

    def execute(plan):
        return bundle.dispatch(TOOL, {"action": "grab_to", "plan_id": plan["plan_id"], "confirm_motion": True})

    def submit(plan=None):
        response = execute(plan or preview())
        assert response["state"] == "running"
        if interruption == "cancel_during_lift":
            assert lift_started.wait(3)
            assert bundle.dispatch("arm_control", {"action": "stop_motion"})["operation_stopping"]
        runtime.completions.wait(6)
        result = bundle.dispatch(TOOL, {"action": "info"})["last_transfer"]
        action_id, status, terminal, tool = receipts[-1]
        assert (action_id, tool) == (response["action_id"], TOOL)
        assert status == {"completed": "completed", "failed": "error", "cancelled": "cancelled"}[result["state"]]
        assert terminal == result
        assert terminal["observation_required"] is True
        return result

    try:
        if interruption is not None:
            result = submit()
            assert result["recovery_required"] is True
            if interruption in ("scene_changed", "gripper_closed", "camera_stalled"):
                assert move_count == 1
                assert result["holding_object_possible"] is False
                assert result["grasp_confirmed"] is False
                assert result["state"] == "failed"
                messages = {"scene_changed": "Pick point moved", "gripper_closed": "empty gripper",
                            "camera_stalled": "No fresh aligned RGB-D"}
                assert messages[interruption] in result["error"]
            elif interruption == "cancel_during_lift":
                assert result["state"] == "cancelled"
                assert result["holding_object_possible"] is True
                assert result["grasp_confirmed"] is True
                assert result["release_confirmed"] is False
            else:
                assert result["state"] == "failed"
                assert result["holding_object_possible"] is False
                assert result["release_confirmed"] is True
                assert result["stage"] == "above_drop"
            with pytest.raises(RuntimeError, match="Recover the arm"):
                execute(preview())
            return
        assert bundle.dispatch(TOOL, {"action": "info"})["state"] == "idle"
        with monkeypatch.context() as camera:
            camera.setattr(card.source, "start", lambda: None)
            camera.setattr(card.source, "status", lambda: {
                "subscribed": True, "rgbd_ready": False, "joints_fresh": False})
            assert bundle.dispatch(TOOL, {"action": "start"})["state"] == "ready"
            assert bundle.dispatch(TOOL, {"action": "info"})["state"] == "awaiting_feedback"

        fixed_stamp = time.time_ns()
        assert "newer RGB-D pair" in submit()["error"]
        assert not sdk.calls
        fixed_stamp = None
        sdk.width = 20.
        assert "empty gripper" in submit()["error"]
        assert not sdk.calls
        sdk.width = 60.
        sdk.pose_frozen = True
        assert "End-effector feedback is stale" in submit()["error"]
        assert not sdk.calls
        sdk.pose_frozen = False
        plan = preview()
        with runtime.operation("arm_control", "pose"):
            with pytest.raises(RuntimeError):
                execute(plan)
        result = submit(plan)
        assert result["state"] == "completed"
        assert result["grasp_feedback"]["width_mm"] == 20.
        assert result["release_confirmed"] is True
        assert [entry[1][:3] for entry in sdk.calls if entry[0] == "end_pose"] == [
            (220000, 0, 300000), (220000, 0, 45000), (220000, 0, 300000),
            (250000, 60000, 300000), (250000, 60000, 30000), (250000, 60000, 300000),
        ]
        with runtime.operation(TOOL, "grab_to"):
            stopped = bundle.dispatch("arm_control", {"action": "stop_motion"})
            assert stopped["operation_stopping"] and runtime.cancel.is_set()
    finally:
        bundle.stop_all()
