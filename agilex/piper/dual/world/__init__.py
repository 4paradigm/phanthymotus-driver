"""Dual PiPER calibration and one native skeleton with live numeric feedback."""

import json
import time
from pathlib import Path
from threading import RLock

import numpy as np

from agilex.piper.cards import choice
from agilex.piper.monitor import JOINT_NAMES, MAX_FEEDBACK_AGE
from agilex.piper.user_motion import vector
from common.vendor_runtime import action_schema, tool

from . import geometry as geo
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
    name = "piper_world_calibration"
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
        actions = {
            "calibration_board": ([], "Open the data stream and scan the QR code for the checkerboard."),
            "begin": (
                ["width_mm", "intrinsics"],
                f"Measure the board. Collect at least {geo.MIN_INTRINSIC} views for each missing camera.",
            ),
            "collect_arm": (
                ["wrist_mounts"],
                "Keep the board fixed at the saved width. Refit if a wrist camera moved on its mount.",
            ),
            "solve": ([], "Compute transforms and validate against the last three poses per arm."),
            "apply": ([], "Save the calibration. Reopen the data stream to refresh the model."),
            "read": ([], "Read joint angles, link 6 poses, sample counts and the saved profile."),
            "convert": (
                ["source", "target", "pose_mm_deg"],
                "Transform XYZ and roll, pitch, yaw between frames.",
            ),
            "start": ([], "Start subscriptions and monitoring."),
            "stop": ([], "Stop sampling and monitoring."),
            "info": ([], "Read the current status."),
        }
        schema = action_schema(
            actions,
            {
                "width_mm": {
                    "type": "number",
                    "exclusiveMinimum": 0,
                    "title": "Board width (mm)",
                    "description": "Measure all ten squares along the long edge, excluding the white border.",
                },
                "intrinsics": choice(
                    "Camera intrinsics", [("saved", "Reuse saved"), ("all", "Refit all")], "saved"
                ),
                "wrist_mounts": choice(
                    "Wrist mounts",
                    [("saved", "Reuse if unchanged"), ("refit", "Refit wrist mounts")],
                    "saved",
                ),
                "source": choice("Source frame", FRAMES, "world"),
                "target": choice("Target frame", FRAMES, "left"),
                "pose_mm_deg": {
                    "type": "array",
                    "minItems": 6,
                    "maxItems": 6,
                    "items": {"type": "number"},
                    "title": "Pose in source frame",
                    "description": "[x, y, z, roll, pitch, yaw] in mm and degrees",
                },
            },
        )
        labels = {
            "calibration_board": "Calibration board",
            "begin": "Calibrate cameras",
            "collect_arm": "Calibrate arms",
            "solve": "Solve and validate",
            "apply": "Save and apply",
            "read": "Get status",
            "convert": "Transform pose",
            "start": "Start",
            "stop": "Stop",
            "info": "Info",
        }
        schema["properties"]["action"].update(choice("Action", labels.items(), "calibration_board"))
        params = schema["x-action-params"]
        params["begin"]["required"] = ["width_mm"]
        params["convert"]["required"] = params["convert"]["params"]
        card = tool(
            self.name,
            "actuator",
            "Calibrate a shared world frame for two PiPER arms using the front and wrist cameras. "
            "Run Calibration board and open the data stream to scan the QR code. Monitor both arms in one 3D view "
            "and read live poses and joint angles. No motion commands.",
            schema,
            topic_out=self.outputs,
        )
        card["title"] = "Dual-arm world calibration"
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
        return [card, resource, pattern]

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
            self.collecting = None
            if self.resources is not None:
                self.resources.close()
                self.resources = None
                self.streams = Streams(self.streams.topics)

    def _save_lenses(self, session):
        result = {
            "sources": self.streams.topics,
            "width_mm": session.width,
            "cameras": session.cameras.copy(),
        }
        write_result(self.lens_path, result)
        self.lenses = result

    def capture(self):
        with self.lock:
            stage, session = self.collecting, self.session
            if not stage:
                return
            views = [v for v in geo.VIEWS if stage == "arm" or v not in session.cameras]
            joints, frames = self.streams.snapshot(time.time())
        # Chessboard detection runs outside the lock so live poses keep updating.
        detections = observe(frames, views)
        with self.lock:
            if session is not self.session or stage != self.collecting:
                return
            if stage == "lens":
                count = len(session.cameras)
                messages = session.capture_lenses(detections)
                if len(session.cameras) != count:
                    try:
                        self._save_lenses(session)
                    except OSError as exc:
                        self.collecting = None
                        self.notice = f"相机参数保存失败：{exc}"
                        return
                if len(session.cameras) == len(geo.VIEWS):
                    self.collecting = None
                    self.notice = "三路完成。手机平放后执行 Calibrate arms"
                    return
            else:
                messages = session.capture_arms(detections, joints)
                if all(len(rows) >= session.targets[s] for s, rows in session.samples.items()):
                    self.notice = "可执行 Solve and validate"
                    return
            self.notice = " · ".join(LABELS[v] + " " + msg for v, msg in messages.items())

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
                "标定": "世界坐标" if self.profile else "示意间距，未标定",
                "关节反馈": "、".join(LABELS[s] for s in status["arms"]) or "已过期",
                "彩色相机": "、".join(LABELS[v] for v in geo.VIEWS if v in status["cameras"]) or "无",
                "采样": "暂停",
                "进度": "—",
                "提示": self.notice or "—",
            }
            if collecting == "lens":
                values["采样"] = "三路内参"
                progress = []
                for v in geo.VIEWS:
                    n = len(session.images[v])
                    label = f"{n}/{geo.MIN_INTRINSIC}" if n < geo.MIN_INTRINSIC else f"{n}张，补倾角"
                    progress.append(LABELS[v] + ("✓" if v in session.cameras else label))
                values["进度"] = " ".join(progress)
            elif collecting == "arm":
                values["采样"] = "复用腕部安装" if session.mounts else "双臂外参"
                progress = []
                for s, rows in session.samples.items():
                    remaining = session.targets[s] - len(rows)
                    label = f"{len(rows)}/{session.targets[s]}" if remaining > 0 else "✓"
                    if len(rows) >= geo.MIN_TRAIN and remaining > geo.HOLDOUT:
                        label += " 换转动方向"
                    progress.append(LABELS[s] + label)
                values["进度"] = " ".join(progress)
            elif session and session.candidate:
                values["进度"] = f"草稿臂距 {session.candidate['base_spacing_mm']:.1f} mm"
            elif session and len(session.cameras) == len(geo.VIEWS):
                values["进度"] = "三路内参完成"
            elif self.profile:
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
        with self.lock:
            if action == "model":
                return model(self.profile)
            if action == "calibration_pattern":
                return {"url": geo.BOARD_URL, "topic_out": [self.board_output]}
            if action == "calibration_board":
                if self.resources is None:
                    raise ValueError("Start the card before opening the calibration board.")
                self.streams.show_board()
                return {
                    "topic_out": [self.board_output],
                    "message": "Open the data stream and scan the QR code. Measure the ten squares "
                    "along the long edge in mm, excluding the white border. "
                    "Run Get status or Calibrate cameras and reopen the stream to see the arms.",
                }
            if action == "info":
                status = self._status()[0]
                # Canvas requests a card ID for stream details. Device discovery
                # has no card ID and must retain the two permanent monitor ports.
                if args.get("instance_id") and self.streams.board_jpeg is not None:
                    status["topic_out"] = [self.board_output, *self.outputs]
                return status
            if action not in ("start", "config"):
                self.streams.board_jpeg = None
            if action == "start":
                self.start()
            elif action == "stop":
                self.stop()
            elif action == "read":
                return {**self._status()[0], "profile": self.profile}
            elif action == "convert":
                _, frames = self._status()
                source, target = args.get("source"), args.get("target")
                if not self.profile or source not in frames or target not in frames:
                    raise ValueError("请检查已应用标定、坐标系名称和对应手臂的实时反馈")
                p = geo.from_pose(vector(args.get("pose_mm_deg"), 6, "pose_mm_deg"))
                out = np.linalg.inv(frames[target]) @ frames[source] @ p
                return {"frame": target, "pose_mm_deg": geo.pose(out)}
            elif action == "begin":
                if self.resources is None:
                    raise ValueError("Start the card before sampling.")
                cached = self.lenses.get("cameras") if args.get("intrinsics", "saved") == "saved" else {}
                session = Session(float(args.get("width_mm", 0)), cached)
                self._save_lenses(session)
                self.session = session
                if len(session.cameras) == len(geo.VIEWS):
                    self.collecting, self.notice = None, "已复用三路内参，手机平放后执行 Calibrate arms"
                else:
                    self.collecting, self.notice = "lens", "移动手机，交替左右和上下倾斜，每个角度停稳"
            elif action != "config":
                self._calibrate(action, args)
            return self._status()[0]

    def _calibrate(self, action, args):
        if action == "collect_arm":
            if self.resources is None:
                raise ValueError("Start the card before sampling.")
            cameras = self.lenses.get("cameras", {})
            missing = [LABELS[v] for v in geo.VIEWS if v not in cameras]
            if missing:
                raise ValueError("请先执行 Calibrate cameras，缺少内参：" + "、".join(missing))
            mounts = None
            if (
                self.profile
                and cameras == self.profile["cameras"]
                and args.get("wrist_mounts", "saved") == "saved"
            ):
                mounts = self.profile["link6_from_camera"]
            session = Session(self.lenses["width_mm"], cameras, mounts)
            if self.session:
                session.images = self.session.images
            self.session = session
            self.collecting = "arm"
            self.notice = (
                f"棋盘 {self.session.width:g} mm 保持固定，左右各采至少 {self.session.targets['left']} 个姿态"
            )
        elif not self.session:
            raise ValueError("请先执行 Calibrate arms")
        elif action == "solve":
            self.session.solve()
            self.collecting = None
            self.notice = "请检查每臂三组留出误差"
        elif action == "apply":
            if not self.session.candidate:
                raise ValueError("请先求解并检查留出误差")
            saved = dict(self.session.candidate, sources=self.streams.topics)
            write_result(self.path, saved)
            self.lenses = saved
            self.profile, self.session = saved, None
            self.notice = "重开模型以刷新"
        else:
            raise ValueError("未知标定操作")
