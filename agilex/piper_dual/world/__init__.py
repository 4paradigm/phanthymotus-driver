"""Dual PiPER calibration and one native skeleton with live numeric feedback."""

import json
import time
from contextlib import contextmanager
from pathlib import Path
from threading import Event, RLock, local

import numpy as np

from agilex.piper_shared.cards import choice
from agilex.piper_shared.completion import ActionCompletions, run_async
from agilex.piper_shared.monitor import JOINT_NAMES, MAX_FEEDBACK_AGE, load_model
from agilex.piper_shared.user_motion import vector
from common.vendor_runtime import action_schema, tool

from . import geometry as geo
from ..hardware import StopUnconfirmed
from .automatic import BOARD_MM, FINDING, Sequence
from .guide import guide_frame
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

    def __init__(self, config, namespace, ros, controllers):
        self.controllers = controllers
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
        self.guiding = False
        self.width_mm = BOARD_MM
        self.notice = ""
        self.lens_path = self.path.with_name("dual_cameras.json")
        self.profile = self._load(self.path)
        self.lenses = self._load(self.lens_path) or self.profile or {}

    def _load(self, path):
        if not path.exists():
            return None
        try:
            saved = json.loads(path.read_text())
            if saved["sources"] != self.streams.topics:
                self.notice = f"{path.name}: camera or joint topics changed. Repeat setup."
                return None
            cameras = saved["cameras"]
            if not isinstance(cameras, dict) or not cameras or not cameras.keys() <= set(geo.VIEWS):
                raise ValueError
            for camera in cameras.values():
                if len(camera["size"]) != 2 or np.shape(camera["K"]) != (3, 3) or not camera["D"]:
                    raise ValueError
            if path == self.path:
                matrices = [saved["world_from_front"]]
                for side in geo.ARMS:
                    matrices.extend((saved["world_from_base"][side], saved["link6_from_camera"][side]))
                if len(cameras) != 3 or np.shape(matrices) != (5, 4, 4) or not np.isfinite(matrices).all():
                    raise ValueError
                if not saved["base_spacing_mm"] > 0 or not saved["holdout"]:
                    raise ValueError
            return saved
        except (OSError, ValueError, KeyError, TypeError):
            self.notice = f"Cannot load {path.name}. Check the file or repeat setup."
            return None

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
                    ["width_mm"],
                    "Place the board flat. Leave the workspace before the five-second countdown.",
                ),
                "stop_calibration": ([], "Cancel calibration and request a stop of the active arm."),
                "start": ([], "Start passive monitoring."),
                "stop": ([], "Cancel calibration and stop monitoring."),
                "info": ([], "Read joint angles, poses and calibration status."),
            },
            {
                "width_mm": {
                    "type": "number",
                    "exclusiveMinimum": 0,
                    "default": BOARD_MM,
                    "title": "Board width (mm)",
                    "description": "Blank = A4 (200 mm). Otherwise enter the width of 10 squares without margins.",
                }
            },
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
            "Monitor both PiPER arms in 3D. Auto Calibrate finds the board from a verified start, "
            "then samples both arms. Keep clear during the five-second countdown and motion.",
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
            "PiPER skeleton for the selected single-arm or dual-arm joint stream.",
            {"type": "object", "properties": {"topic": {"type": "string"}}},
        )
        # Register the QR topic at discovery without adding an idle image
        # panel to the canvas card's two live monitor outputs.
        pattern = tool(
            "calibration_pattern",
            "resource",
            "Checkerboard URL, QR code and live calibration guidance.",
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
                    self.detail_frame,
                )

    def stop(self):
        with self.lock:
            self._cancel()
            self.guiding = False
            resources, self.resources = self.resources, None
        self.completions.wait(timeout=5)
        if resources is not None:
            resources.close()
            with self.lock:
                if self.resources is None:
                    self.streams = Streams(self.streams.topics)

    def _cancel(self):
        self.streams.board_jpeg = None
        if self.phase == "Board QR":
            self.phase, self.notice = "Idle", ""
        if self.collecting == "auto" and self.phase != "Calibration successful":
            self.cancel.set()
            for controller in self.controllers.values():
                controller.interrupt()
            self.phase = "Stopping calibration"
        elif self.collecting == "lens":
            self.guiding = False
            self.collecting, self.session = None, None
            self.phase, self.notice = "Camera setup stopped", "Completed cameras are saved."
        elif self.guiding:
            self.guiding = False
            if self.phase == "Preview only":
                self.phase, self.notice, self.progress = "Idle", "", ""

    def detail_frame(self):
        with self.lock:
            if not self.guiding:
                return self.streams.board_jpeg
            phase, progress, notice = self.phase, self.progress, self.notice
            width = self.width_mm
            _, images = self.streams.snapshot(time.time())
        if phase == "Preview only":
            detections = observe(images, geo.VIEWS)
            offline = [v for v in geo.VIEWS if detections[v] is None]
            missing = [v for v in geo.VIEWS if detections[v] and detections[v][2] is None]
            if offline:
                progress = "Check camera streams: " + ", ".join(offline)
            elif missing:
                progress = "Place the board flat. Show all squares to: " + ", ".join(missing)
            else:
                progress = "Board visible in all three views."
            with self.lock:
                if not self.guiding or self.phase != phase:
                    return None
                self.progress = progress
        view = next((s for s, label in FINDING.items() if label == phase), "front")
        return guide_frame(images.get(view), phase, progress, notice, width)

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
            session.capture_lenses(detections)
            missing = [v for v in views if detections.get(v) is None]
            if len(session.cameras) != count:
                result = {
                    "sources": self.streams.topics,
                    "width_mm": session.width,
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
                self.phase, self.progress = "Cameras ready", ""
                self.notice = "Lay the board flat. Run Auto Calibrate when the workspace is clear."
                return
            self.progress = "  ".join(
                f"{v}: " + ("OK" if v in session.cameras else f"{len(session.images[v])}/{geo.MIN_INTRINSIC}")
                for v in geo.VIEWS
            )
            self.notice = (
                "Check camera streams: " + ", ".join(missing)
                if missing
                else "Tilt the board in different directions. Keep all white margins visible."
            )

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

    def _report(self, phase, progress, notice="Keep clear. Use Stop Calibration to cancel."):
        with self.lock:
            if not self.cancel.is_set():
                self.phase, self.progress, self.notice = phase, progress, notice

    def dispatch_sync(self, action, args):
        try:
            self._report("Checking station", "")
            station = args["station"]
            cameras = self.lenses["cameras"]
            mounts = None
            if self.profile and self.profile["cameras"] == cameras and station.get("reuse_mounts") is True:
                mounts = self.profile["link6_from_camera"]
            session = Session(args["width_mm"], cameras, mounts)
            sequence = Sequence(
                station, session, self.streams, self.cancel, self._report, self.profile, self.controllers
            )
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
            "board_width_mm": self.width_mm if self.guiding else self.lenses.get("width_mm"),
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
                "提示": self.notice or "—",
                "进度": self.progress or "—",
                "棋盘 (mm)": status["board_width_mm"],
                "标定": "世界坐标" if self.profile else "示意间距，未标定",
                "关节反馈": "、".join(LABELS[s] for s in status["arms"]) or "已过期",
                "彩色相机": "、".join(LABELS[v] for v in geo.VIEWS if v in status["cameras"]) or "无",
            }
            if collecting == "lens":
                progress = []
                for v in geo.VIEWS:
                    n = len(session.images[v])
                    label = f"{n}/{geo.MIN_INTRINSIC}" if n < geo.MIN_INTRINSIC else f"{n}张，补倾角"
                    progress.append(LABELS[v] + ("✓" if v in session.cameras else label))
                values["进度"] = " ".join(progress)
            elif self.profile and not collecting and not self.progress:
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
                if args.get("topic") in (
                    self.streams.topics["left_joints"],
                    self.streams.topics["right_joints"],
                ):
                    return {"urdf": load_model()}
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
                if args.get("instance_id") and (
                    self.streams.board_jpeg is not None
                    or (self.guiding and self.phase != "Calibration successful")
                ):
                    status["topic_out"] = [self.board_output, *self.outputs]
                return status
            if action == "start":
                self.start()
            elif action == "stop_calibration":
                self._cancel()
            elif action in ("calibration_board", "auto_calibrate"):
                if self.resources is None:
                    raise ValueError("Start the project to receive the three camera and two Joints streams.")
                if self.collecting:
                    raise ValueError("Calibration is already running.")
                if action == "calibration_board":
                    self.guiding = False
                    self.phase, self.progress, self.notice = (
                        "Board QR",
                        "",
                        "Scan the QR code in the data stream.",
                    )
                    self.streams.show_board()
                    return {
                        "topic_out": [self.board_output],
                        "message": "Scan the QR code. For other sizes, measure ten squares and enter the width in Auto Calibrate.",
                    }
                value = args.get("width_mm")
                width = BOARD_MM if value is None or value == "" else vector([value], 1, "width_mm")[0]
                if width <= 0:
                    raise ValueError("Measure all ten squares in mm, excluding the margins.")
                self.width_mm = width
                self.streams.board_jpeg = None
                self.guiding, self.progress = True, ""
                if len(self.lenses.get("cameras", {})) != len(geo.VIEWS):
                    self.session = Session(width, self.lenses.get("cameras"))
                    self.collecting, self.phase = "lens", "First-time camera setup"
                    self.notice = "Move and tilt the board for each camera. The arms will stay still."
                    return {"state": "setup", "message": self.notice}
                station = json.loads(self.route_path.read_text()) if self.route_path.exists() else {}
                if station.get("accepted") is not True or station.get("sources") != self.streams.topics:
                    self.phase = "Preview only"
                    self.progress = "Place the board flat between both arms."
                    self.notice = "No motion. The station route needs on-site verification."
                    return {
                        "state": "preview",
                        "message": "Open the data stream to check placement. " + self.notice,
                        "width_mm": width,
                    }
            elif action not in ("stop", "config"):
                raise ValueError("Refresh Dual-Arm Joints to see the available actions.")
            if action != "auto_calibrate":
                return self._status()[0]
        result = run_async(self, self.name, action, {"station": station, "width_mm": width})
        if result["state"] == "running":
            result["reminder"] = (
                "Open the data stream or Monitor. Keep clear during the countdown and motion."
            )
        return result
