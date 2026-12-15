"""Dual PiPER calibration and one native skeleton with live numeric feedback."""

import json
import time
from contextlib import contextmanager
from pathlib import Path
from threading import Event, RLock, local

import numpy as np

from agilex.piper.cards import choice
from agilex.piper.completion import ActionCompletions, run_async
from agilex.piper.monitor import JOINT_NAMES, MAX_FEEDBACK_AGE
from agilex.piper.user_motion import vector
from common.vendor_runtime import action_schema, tool

from . import geometry as geo
from .automatic import BOARD_MM, Sequence, StopUnconfirmed
from .model import model
from .session import Session, observe
from .streams import Streams

FRAMES = [
    ("world", "World"),
    ("left", "Left base"),
    ("right", "Right base"),
    ("front", "Front camera"),
    ("left_link6", "Left link 6"),
    ("right_link6", "Right link 6"),
    ("left_camera", "Left wrist camera"),
    ("right_camera", "Right wrist camera"),
]
LABELS = {"front": "全局", "left": "左", "right": "右"}


def write_result(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps(data, indent=2, allow_nan=False))
    tmp.replace(path)


class WorldCard:
    name = "dual_arm_joints"
    PREFIX = name

    def __init__(self, config, namespace, ros):
        self.ros, self.namespace = ros, namespace
        self.streams = Streams(config["sources"])
        prefix = f"/{namespace}/piper/world"
        self.outputs = [
            {"topic": prefix + "/joints", "format": "sensor/skeleton"},
            {"topic": prefix + "/poses", "format": "data/json"},
        ]
        self.board_output = {"topic": prefix + "/board", "format": "image/jpeg"}
        self.lock = RLock()
        self.resources = self.session = self.collecting = None
        self.path = Path(config["data_dir"]) / "dual_world.json"
        self.route_path = self.path.with_name("accepted_route.json")
        self.cancel = Event()
        self.worker_context = local()
        self.last_actions = {}
        self.completions = ActionCompletions(self)
        self.phase, self.progress = "Idle", ""
        self.profile = None
        self.notice = ""
        if self.path.exists():
            saved = json.loads(self.path.read_text())
            if saved["sources"] == self.streams.topics:
                self.profile = saved
            else:
                self.notice = "话题已变更，请重新标定"
        self.lens_path = self.path.with_name("dual_cameras.json")
        self.lenses = self.profile or {}
        if self.lens_path.exists():
            lenses = json.loads(self.lens_path.read_text())
            if lenses["sources"] == self.streams.topics:
                self.lenses = lenses

    def get_tools(self):
        labels = {
            "auto_calibrate": "Auto Calibrate",
            "calibration_board": "Get Calibration Board",
            "stop_calibration": "Stop Calibration",
            "start": "Start",
            "stop": "Stop",
            "info": "Info",
        }
        schema = action_schema(
            {
                "calibration_board": ([], "Open the data stream to scan the QR code."),
                "auto_calibrate": (
                    [],
                    "Run the accepted arm route with a stationary 200 mm board. Keep clear.",
                ),
                "stop_calibration": ([], "Cancel calibration and request a stop of the active arm."),
                "start": ([], "Start passive monitoring."),
                "stop": ([], "Cancel calibration and stop monitoring."),
                "info": ([], "Read joint angles, poses and calibration status."),
            },
            {},
        )
        schema["properties"]["action"].update(choice("Action", labels.items(), "auto_calibrate"))
        schema.update(
            {
                "x-manual-execution": True,
                "x-resource": ["arm", "camera"],
                "x-is-dangerous": True,
                "x-hooks": {
                    k: {"action": "stop_calibration"} for k in ("on_interrupt_motion", "on_interrupt_all")
                },
                "x-completion": {"actions": ["auto_calibrate"], "timeout": 1500},
            }
        )
        card = tool(
            self.name,
            "actuator",
            "Monitor both PiPER arms in 3D. Place the 200 mm board flat and select Auto Calibrate. "
            "The arms move one at a time. Keep the workspace clear.",
            schema,
            topic_out=self.outputs,
        )
        card["title"] = "Dual-Arm Joints"
        transform = tool(
            "piper_transform_pose",
            "resource",
            "Transform XYZ and roll, pitch, yaw between calibrated frames.",
            {
                "type": "object",
                "properties": {
                    "source": choice("Source frame", FRAMES, "world"),
                    "target": choice("Target frame", FRAMES, "left"),
                    "pose_mm_deg": {
                        "type": "array",
                        "minItems": 6,
                        "maxItems": 6,
                        "items": {"type": "number"},
                        "description": "[x, y, z, roll, pitch, yaw] in mm and degrees",
                    },
                },
                "required": ["source", "target", "pose_mm_deg"],
            },
        )
        resource = tool(
            "model",
            "resource",
            "Combined PiPER skeleton for the dual-arm monitor.",
            {"type": "object", "properties": {"topic": {"type": "string"}}},
        )
        # Register the QR topic at discovery without adding an idle image
        # panel to the canvas card's two live monitor outputs.
        pattern = tool(
            "calibration_pattern",
            "resource",
            "Phone checkerboard URL and QR stream for Calibration board.",
            topic_out=[self.board_output],
        )
        return [card, resource, pattern, transform]

    def start(self):
        with self.lock:
            if self.resources is None:
                self.resources = self.streams.subscribe(
                    self.ros,
                    self.namespace,
                    self.outputs,
                    self.board_output["topic"],
                    self.frame,
                    self.capture,
                )

    def stop(self):
        with self.lock:
            self._cancel()
            resources, self.resources = self.resources, None
        self.completions.wait(timeout=5)
        if resources is not None:
            resources.close()
            with self.lock:
                if self.resources is None:
                    self.streams = Streams(self.streams.topics)

    def _cancel(self):
        self.streams.board_jpeg = None
        if self.collecting == "auto" and self.phase != "Calibration successful":
            self.cancel.set()
            self.phase = "Stopping calibration"
        elif self.collecting == "lens":
            self.collecting, self.session = None, None
            self.phase, self.notice = "Camera setup stopped", "Completed cameras are saved."

    def capture(self):
        with self.lock:
            if self.collecting != "lens":
                return
            session = self.session
            views = [v for v in geo.VIEWS if v not in session.cameras]
            _, images = self.streams.snapshot(time.time())
        detections = observe(images, views)
        with self.lock:
            if self.session is not session or self.collecting != "lens":
                return
            count = len(session.cameras)
            messages = session.capture_lenses(detections)
            if len(session.cameras) != count:
                result = {
                    "sources": self.streams.topics,
                    "width_mm": BOARD_MM,
                    "cameras": session.cameras.copy(),
                }
                try:
                    write_result(self.lens_path, result)
                except OSError as exc:
                    self._cancel()
                    self.phase, self.notice = "Camera setup failed", str(exc)
                    return
                self.lenses = result
            if len(session.cameras) == len(geo.VIEWS):
                self.collecting, self.session = None, None
                self.phase = "Cameras ready"
                self.notice = "Lay the board flat. Run Auto Calibrate when the workspace is clear."
                return
            self.notice = " · ".join(LABELS[v] + " " + msg for v, msg in messages.items())

    @contextmanager
    def operation(self, name, action):
        with self.lock:
            if self.resources is None or self.collecting:
                raise RuntimeError("Start monitoring and finish the current operation first.")
            self.collecting = "auto"
            self.cancel.clear()
            self.phase, self.progress, self.notice = "Checking calibration board", "", ""
        try:
            yield
        finally:
            with self.lock:
                self.collecting = None

    def acp_complete(self, action_id, status, result, name):
        return self.completions.send(action_id, status, result, name)

    def _report(self, phase, progress):
        with self.lock:
            if not self.cancel.is_set():
                self.phase, self.progress = phase, progress

    def dispatch_sync(self, action, args):
        try:
            self._report("Checking station", "")
            if not self.route_path.exists():
                raise RuntimeError("Read-only station. Verify the starting poses and route on site first.")
            station = json.loads(self.route_path.read_text())
            cameras = self.lenses["cameras"]
            mounts = None
            if self.profile and self.profile["cameras"] == cameras and station.get("reuse_mounts") is True:
                mounts = self.profile["link6_from_camera"]
            session = Session(BOARD_MM, cameras, mounts)
            sequence = Sequence(station, session, self.streams, self.cancel, self._report)
            candidate = sequence.run()
            with self.lock:
                sequence.check()
                saved = dict(candidate, sources=self.streams.topics)
                write_result(self.path, saved)
                self.lenses = self.profile = saved
                self.phase, self.progress = "Calibration successful", ""
                self.notice = "Reopen the 3D view to refresh the mounts."
                return {
                    "state": "completed",
                    "message": self.phase,
                    "holdout": saved["holdout"],
                    "base_spacing_mm": saved["base_spacing_mm"],
                }
        except Exception as exc:
            with self.lock:
                self.phase = "Calibration cancelled" if self.cancel.is_set() else "Calibration failed"
                if isinstance(exc, StopUnconfirmed):
                    self.phase = "Stop unconfirmed"
                self.notice, self.progress = str(exc), ""
            raise

    def _status(self):
        now = time.time()
        histories, images = self.streams.snapshot(now)
        frames = {"world": np.eye(4)}
        status = {
            "state": "ready" if self.resources is not None else "idle",
            "topic_out": self.outputs,
            "cameras": list(images),
            "arms": {},
            "message": self.notice,
            "calibration_status": self.phase,
            "progress": self.progress,
            "collecting": self.collecting,
            "calibrated": self.profile is not None,
            "saved_cameras": list(self.lenses.get("cameras", {})),
            "board_width_mm": self.lenses.get("width_mm"),
            "draft": self.session.summary() if self.session else None,
        }
        if self.profile:
            frames["front"] = np.array(self.profile["world_from_front"])
            status["base_spacing_mm"] = self.profile["base_spacing_mm"]
            status["holdout"] = self.profile["holdout"]
        for s in geo.ARMS:
            history = histories[s]
            if self.profile:
                frames[s] = np.array(self.profile["world_from_base"][s])
            if not history or now - history[-1][0] > MAX_FEEDBACK_AGE:
                continue
            stamp, q = history[-1]
            arm = status["arms"][s] = {
                "joints_deg": np.degrees(q).tolist(),
                "timestamp_ms": round(stamp * 1000),
            }
            if self.profile:
                end = frames[s] @ geo.chain(q)[-1]
                frames[s + "_link6"] = end
                frames[s + "_camera"] = end @ np.array(self.profile["link6_from_camera"][s])
                arm["link6_mm_deg"] = geo.pose(end)
        return status, frames

    def frame(self):
        with self.lock:
            status, _ = self._status()
            session, collecting = self.session, self.collecting
            values = {
                "状态": self.phase,
                "标定": "世界坐标" if self.profile else "示意间距，未标定",
                "关节反馈": "、".join(LABELS[s] for s in status["arms"]) or "已过期",
                "彩色相机": "、".join(LABELS[v] for v in geo.VIEWS if v in status["cameras"]) or "无",
                "进度": self.progress or "—",
                "提示": self.notice or "—",
            }
            if collecting == "lens":
                progress = []
                for v in geo.VIEWS:
                    n = len(session.images[v])
                    label = f"{n}/{geo.MIN_INTRINSIC}" if n < geo.MIN_INTRINSIC else f"{n}张，补倾角"
                    progress.append(LABELS[v] + ("✓" if v in session.cameras else label))
                values["进度"] = " ".join(progress)
            elif self.profile and not collecting:
                values["进度"] = f"臂距 {self.profile['base_spacing_mm']:.1f} mm"
        joints = []
        for i, side in enumerate(geo.ARMS):
            arm = status["arms"].get(side, {})
            angles = arm.get("joints_deg", [])
            tip = arm.get("link6_mm_deg")
            name = LABELS[side]
            for j, label in enumerate(("X", "Y", "Z", "Roll", "Pitch", "Yaw")):
                unit = "mm" if j < 3 else "°"
                values[f"{name} {label} ({unit})"] = round(tip[j], 2) if tip else None
            for j in range(6):
                values[f"{name} J{j + 1} (°)"] = round(angles[j], 2) if angles else None
            for j, angle in enumerate(angles):
                joints.append(
                    {"idx": i * 6 + j, "name": side + "_" + JOINT_NAMES[j], "q": float(np.deg2rad(angle))}
                )
        skeleton = None
        if len(joints) == 12:
            skeleton = {
                "timestamp_ms": min(a["timestamp_ms"] for a in status["arms"].values()),
                "format": "sensor/skeleton",
                "position_unit": "rad",
                "joints": joints,
            }
        return skeleton, values

    def dispatch(self, action, args):
        if action == "stop":
            self.stop()
        with self.lock:
            if action == "model":
                return model(self.profile)
            if action == "calibration_pattern":
                return {"url": geo.BOARD_URL, "topic_out": [self.board_output]}
            if action == "piper_transform_pose":
                _, frames = self._status()
                source, target = args.get("source"), args.get("target")
                if not self.profile or source not in frames or target not in frames:
                    raise ValueError("请检查已应用标定、坐标系名称和对应手臂的实时反馈")
                p = geo.from_pose(vector(args.get("pose_mm_deg"), 6, "pose_mm_deg"))
                return {
                    "frame": target,
                    "pose_mm_deg": geo.pose(np.linalg.inv(frames[target]) @ frames[source] @ p),
                }
            if action == "info":
                status = self._status()[0]
                if args.get("instance_id") and self.streams.board_jpeg is not None:
                    status["topic_out"] = [self.board_output, *self.outputs]
                return status
            if action == "start":
                self.start()
            elif action == "stop_calibration":
                self._cancel()
            elif action in ("calibration_board", "auto_calibrate"):
                if self.resources is None:
                    raise ValueError("Start the card first.")
                if self.collecting:
                    raise ValueError("Calibration is already running.")
                if action == "calibration_board":
                    self.streams.show_board()
                    return {
                        "topic_out": [self.board_output],
                        "message": "Open the data stream and scan. Use a 200 mm checkerboard, excluding margins.",
                    }
                self.streams.board_jpeg = None
                if len(self.lenses.get("cameras", {})) != len(geo.VIEWS):
                    self.session = Session(BOARD_MM, self.lenses.get("cameras"))
                    self.collecting, self.phase = "lens", "First-time camera setup"
                    self.notice = "Move and tilt the board for each camera. The arms will stay still."
                    return {"state": "setup", "message": self.notice}
                if self.lenses["width_mm"] != BOARD_MM:
                    raise ValueError("Camera setup requires a 200 mm board.")
            elif action not in ("stop", "config"):
                raise ValueError("Refresh Dual-Arm Joints to see the available actions.")
            if action != "auto_calibrate":
                return self._status()[0]
        result = run_async(self, self.name, action, {})
        if result["state"] == "running":
            result["reminder"] = "Check Monitor → world/poses → Latest for the final result."
        return result
