"""Dual PiPER calibration and one native skeleton with live numeric feedback."""

import json
import time
from pathlib import Path
from threading import RLock

import cv2
import numpy as np

from agilex.piper.cards import choice
from agilex.piper.monitor import JOINT_NAMES, MAX_FEEDBACK_AGE
from agilex.piper.user_motion import vector
from common.vendor_runtime import action_schema, tool

from . import geometry as geo
from .model import model
from .session import Session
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

    def get_tools(self):
        actions = {
            "read": ([], "Read both arms' joint angles, link 6 poses and sample counts."),
            "calibration_board": ([], "Open the data stream and scan the QR code for the checkerboard."),
            "begin": (["width_mm"], "Start a new draft with the measured width of ten squares in mm."),
            "collect_lens": (["view"], "Move the board and hold it still at 12 or more angles per camera."),
            "fit": (["view"], "Estimate intrinsics for the selected camera."),
            "collect_arm": (["side"], "Keep the board fixed. Hold each arm still in at least 13 poses."),
            "pause": ([], "Pause automatic sampling and keep the current draft."),
            "clear_poses": ([], "Discard both arms' pose samples and keep camera intrinsics."),
            "solve": ([], "Compute transforms and validate against the last three poses per arm."),
            "apply": ([], "Save the calibration. Reopen the stream to refresh the model."),
            "convert": (
                ["source", "target", "pose_mm_deg"],
                "Transform XYZ and roll, pitch, yaw between frames.",
            ),
            "profile": ([], "Read the active camera parameters, transforms and validation errors."),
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
                "view": choice(
                    "Camera", [("front", "Front"), ("left", "Left wrist"), ("right", "Right wrist")], "front"
                ),
                "side": choice("Arm", [("left", "Left arm"), ("right", "Right arm")], "left"),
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
            "read": "Get status",
            "calibration_board": "Calibration board",
            "begin": "New calibration",
            "collect_lens": "Collect camera samples",
            "fit": "Calibrate camera",
            "collect_arm": "Collect arm poses",
            "pause": "Pause sampling",
            "clear_poses": "Clear arm poses",
            "solve": "Solve and validate",
            "apply": "Save and apply",
            "convert": "Transform pose",
            "profile": "View calibration",
            "start": "Start",
            "stop": "Stop",
            "info": "Info",
        }
        schema["properties"]["action"].update(choice("Action", labels.items(), "read"))
        for action, (fields, _) in actions.items():
            if fields:
                schema["x-action-params"][action]["required"] = fields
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
        return [card, resource]

    def start(self):
        with self.lock:
            if self.resources is None:
                self.resources = self.streams.subscribe(
                    self.ros, self.namespace, self.outputs, self.board_output["topic"], self.frame, self.capture
                )

    def stop(self):
        with self.lock:
            self.collecting = None
            if self.resources is not None:
                self.resources.close()
                self.resources = None
                self.streams = Streams(self.streams.topics)

    def capture(self):
        with self.lock:
            if not self.collecting:
                return
            stage, view = self.collecting
            try:
                result = self.session.capture(stage, view, *self.streams.snapshot(time.time()))
                self.notice = result["message"]
            except (ValueError, cv2.error) as exc:
                self.notice = str(exc)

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
            if collecting:
                stage, view = collecting
                lens = stage == "lens"
                rows = session.images[view] if lens else session.samples[view]
                values["采样"] = LABELS[view] + ("内参" if lens else "臂外参")
                values["进度"] = f"{len(rows)} / {geo.MIN_INTRINSIC if lens else geo.MIN_TRAIN + geo.HOLDOUT}"
            elif session and session.candidate:
                values["进度"] = f"草稿臂距 {session.candidate['base_spacing_mm']:.1f} mm"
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
            if action == "calibration_board":
                if self.resources is None:
                    raise ValueError("Start the card before opening the calibration board.")
                self.streams.show_board()
                return {
                    "topic_out": [self.board_output],
                    "message": "Open the data stream and scan the QR code. Measure the ten squares "
                    "along the long edge in mm, excluding the white border. "
                    "Run Get status or New calibration and reopen the stream to see the arms.",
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
            elif action == "profile":
                return {"profile": self.profile}
            elif action == "convert":
                _, frames = self._status()
                source, target = args.get("source"), args.get("target")
                if not self.profile or source not in frames or target not in frames:
                    raise ValueError("请检查已应用标定、坐标系名称和对应手臂的实时反馈")
                p = geo.from_pose(vector(args.get("pose_mm_deg"), 6, "pose_mm_deg"))
                out = np.linalg.inv(frames[target]) @ frames[source] @ p
                return {"frame": target, "pose_mm_deg": geo.pose(out)}
            elif action == "begin":
                self.session = Session(float(args.get("width_mm", 0)))
                self.collecting, self.notice = None, "先采集三路内参"
            elif action not in ("read", "config"):
                self._calibrate(action, args)
            return self._status()[0]

    def _calibrate(self, action, args):
        if not self.session:
            raise ValueError("请先创建标定草稿")
        if action in ("collect_lens", "collect_arm"):
            if self.resources is None:
                raise ValueError("请先启动订阅")
            if action == "collect_lens":
                view = args.get("view")
                if view not in geo.VIEWS or view in self.session.cameras:
                    raise ValueError("请选择尚未标定的相机")
                self.collecting = ("lens", view)
            else:
                side = args.get("side")
                if side not in geo.ARMS or len(self.session.cameras) != 3:
                    raise ValueError("请先完成三路内参并选择手臂")
                self.collecting = ("arm", side)
            self.session.previous = None
            self.notice = "等待完整棋盘"
            return
        self.collecting = None
        if action == "fit":
            self.session.fit(args.get("view"))
            self.notice = "内参已计算"
        elif action == "clear_poses":
            self.session.clear_poses()
            self.notice = "请固定手机后重采双臂"
        elif action == "solve":
            self.session.solve()
            self.notice = "请检查每臂三组留出误差"
        elif action == "apply":
            if not self.session.candidate:
                raise ValueError("请先求解并检查留出误差")
            saved = dict(self.session.candidate, sources=self.streams.topics)
            self.path.parent.mkdir(parents=True, exist_ok=True)
            tmp = self.path.with_suffix(".tmp")
            tmp.write_text(json.dumps(saved, indent=2, allow_nan=False))
            tmp.replace(self.path)
            self.profile, self.session = saved, None
            self.notice = "重开模型以刷新"
        elif action == "pause":
            self.notice = "采样已暂停"
        else:
            raise ValueError("未知标定操作")
