"""Read-only canvas actions over one fixed, registered RGB-D workcell."""

import base64
import json
import threading
import time
import uuid

import cv2
import numpy as np

from common.vendor_runtime import action_schema, tool

from .kinematics import TCP
from .planner import preview
from .report import _number, overlay, view_data
from .scene import project_depth


def _image(bgr):
    small = cv2.resize(bgr, (480, max(1, round(480 * len(bgr) / bgr.shape[1]))))
    return base64.b64encode(cv2.imencode(".jpg", small)[1]).decode("ascii")


def _targets(frame, floor):
    z = project_depth(frame)[:, :, 2]
    if not np.isfinite(floor) or abs(floor) > 100 or np.mean(abs(z - floor) < 2) < 0.6:
        raise ValueError("TABLE_MISMATCH")
    count, labels, stats, _ = cv2.connectedComponentsWithStats((z > np.median(z) + 2).astype("uint8"))
    targets = []
    image = cv2.cvtColor(frame["rgb"], cv2.COLOR_RGB2BGR)
    for i in range(1, count):
        x, y, w, h, area = map(int, stats[i])
        if area < 40 or x * y == 0 or x + w >= z.shape[1] or y + h >= len(z):
            continue
        targets.append({"target_id": i, "bbox_xywh": [x, y, w, h]})
        cv2.rectangle(image, (x, y), (x + w - 1, y + h - 1), (10, 130, 40), 2)
        cv2.putText(image, str(i), (x, max(16, y - 4)), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (20, 40, 160), 2)
    if not targets or len(targets) > 64:
        raise ValueError("NO_RELIABLE_TARGETS")
    return labels, targets, _image(image)


def _select(args, snap):
    keys = [k for k in ("target_id", "pixel", "bbox_xywh") if args.get(k) is not None]
    if len(keys) != 1:
        raise ValueError("SELECT_ONE_TARGET")
    key = keys[0]
    value = args[key]
    if isinstance(value, str):
        value = json.loads(value)
    h, w = snap["labels"].shape
    if key == "target_id":
        if type(value) is not int:
            raise ValueError("INVALID_TARGET")
        found = [t for t in snap["targets"] if t["target_id"] == value]
    else:
        if (
            not isinstance(value, list)
            or len(value) != (2 if key == "pixel" else 4)
            or any(type(i) != int for i in value)
        ):
            raise ValueError("INVALID_REGION")
        x, y = value[:2]
        a, b = (1, 1) if key == "pixel" else value[2:]
        if min(x, y) < 0 or min(a, b) <= 0 or x + a > w or y + b > h:
            raise ValueError("INVALID_REGION")
        ids = np.unique(snap["labels"][y : y + b, x : x + a])
        found = [t for t in snap["targets"] if t["target_id"] in ids]
    if len(found) != 1:
        raise ValueError("AMBIGUOUS_OR_MISSING_TARGET")
    return snap["labels"] == found[0]["target_id"]


class GraspPreview:
    def __init__(self, runtime, camera, config):
        self.runtime, self.camera, self.cfg = runtime, camera, config
        self.lock = threading.Lock()
        self.snap = None
        self.closed = False

    def start(self):
        with self.lock:
            self.closed = False

    def stop(self):
        with self.lock:
            self.closed = True
            self.snap = None

    def get_tool(self):
        schema = action_schema(
            {
                "observe": ([], "Freeze the current table and list numbered regions."),
                "preview": (
                    ["observation_id", "target_id", "pixel", "bbox_xywh", "image_stamp_ns"],
                    "Preview once. Select one region by ID, pixel or box. No motion.",
                ),
                "clear": ([], "Discard the observation."),
            },
            {
                "observation_id": {"type": "string"},
                "target_id": {"type": "integer", "minimum": 1},
                "pixel": {"type": "string", "description": "JSON [x,y] in observed image pixels."},
                "bbox_xywh": {
                    "type": "string",
                    "description": "JSON [x,y,width,height] in observed pixels.",
                },
                "image_stamp_ns": {
                    "type": "string",
                    "description": "Required for an external detection box. Match the observed RGB stamp.",
                },
            },
        )
        return tool(
            "grasp_anything",
            "actuator",
            "Read-only fixed camera grasp preview. Never commands the arm.",
            schema,
        )

    def _read(self):
        cfg = self.cfg
        missing = [
            key
            for key in (
                "serial",
                "rgb_instance",
                "depth_instance",
                "calibration_id",
                "base_from_camera",
                "tcp_mm",
                "opening_mm",
                "table_z_mm",
            )
            if cfg.get(key) is None or cfg[key] == ""
        ]
        if missing:
            raise ValueError("MISSING_CONFIGURATION " + ", ".join(missing))
        tcp = np.asarray(cfg["tcp_mm"], float)
        if tcp.shape != (3,) or not np.allclose(tcp, TCP, rtol=0, atol=0.1):
            raise ValueError("TOOL_MODEL_MISMATCH")
        pair = self.camera.aligned_snapshot(cfg["serial"], cfg["rgb_instance"], cfg["depth_instance"])
        arm = self.runtime.read_monitor_snapshot()
        grip = arm.get("gripper") or {}
        now = time.time()
        if not 0 <= time.monotonic() - pair["received"] <= 0.6:
            raise ValueError("STALE_CAMERA")
        if (
            not arm["connected"]
            or arm["busy"]
            or not arm["fresh"]
            or not grip
            or not arm.get("joint_limits_deg")
            or not 0 <= now - arm["feedback_time"] <= 0.5
            or not 0 <= now - grip["feedback_time"] <= 0.5
        ):
            raise ValueError("ARM_FEEDBACK_UNAVAILABLE")
        faults = arm.get("faults") or {}
        if faults.get("error_code") or faults.get("motor_faults") or grip.get("error_code"):
            raise ValueError("DEVICE_FAULT")
        bounds = np.asarray(
            [cfg["opening_mm"], self.runtime.config.get("gripper_limits_mm", [0, 70]), [0, 70]], float
        )
        if bounds.shape != (3, 2) or not np.isfinite(bounds).all():
            raise ValueError("INVALID_OPENING")
        opening = [bounds[:, 0].max(), bounds[:, 1].min()]
        if not opening[0] <= grip["width_mm"] <= opening[1] or opening[0] >= opening[1]:
            raise ValueError("INVALID_OPENING")
        params = {
            "home": np.radians(arm["joints_deg"]),
            "initial_width": grip["width_mm"],
            "opening": opening,
            "joint_limits": np.radians(arm["joint_limits_deg"]),
        }
        if (
            params["home"].shape != (6,)
            or params["joint_limits"].shape != (6, 2)
            or not np.isfinite(params["home"]).all()
            or not np.isfinite(params["joint_limits"]).all()
        ):
            raise ValueError("INVALID_JOINT_FEEDBACK")
        depth = pair["depth_mm"]
        h, w = depth.shape
        x, y, a, b = cfg.get("crop_xywh") or [0, 0, w, h]
        if min(x, y) < 0 or min(a, b) <= 0 or x + a > w or y + b > h:
            raise ValueError("INVALID_CROP")
        k = pair["K"].copy()
        k[:2, 2] -= [x, y]
        obstacles = np.asarray(cfg.get("obstacles_mm", []), float)
        frame = {
            "rgb": pair["rgb"][y : y + b, x : x + a].copy(),
            "depth_mm": depth[y : y + b, x : x + a].copy(),
            "K": k,
            "base_from_camera": np.asarray(cfg["base_from_camera"], float),
            "obstacles_mm": obstacles if obstacles.size else np.empty((0, 6)),
        }
        source = (
            json.dumps(cfg, sort_keys=True),
            pair["stream"],
            pair["generation"],
            k.tolist(),
            depth.shape,
            opening,
            params["joint_limits"].tolist(),
        )
        return {
            "frame": frame,
            "source": source,
            "params": params,
            "stamp": str(pair["stamp_ns"]),
            "received": pair["received"],
            "frames": pair["frames"],
            "skew_ms": pair["skew_ms"],
        }

    def _validate(self, snap):
        current = self._read()
        if not 0 <= time.monotonic() - snap["received"] <= 15:
            raise ValueError("OBSERVATION_EXPIRED")
        if current["source"] != snap["source"] or current["received"] < snap["received"]:
            raise ValueError("SOURCE_CHANGED")
        a, b = snap["params"], current["params"]
        if (
            not np.allclose(a["home"], b["home"], atol=0.005, rtol=0)
            or abs(a["initial_width"] - b["initial_width"]) > 0.5
        ):
            raise ValueError("START_CHANGED")
        old, new = snap["frame"]["depth_mm"], current["frame"]["depth_mm"]
        if not new.all() or np.any(abs(old.astype(float) - new) > 4):
            raise ValueError("SCENE_CHANGED")

    def _run(self, action, args):
        if action == "clear":
            self.snap = None
            return {"state": "CLEARED"}
        if action == "observe":
            self.snap = None
            s = self._read()
            labels, targets, image = _targets(s["frame"], self.cfg["table_z_mm"])
            self.snap = dict(s, labels=labels, targets=targets, id=uuid.uuid4().hex)
            return {
                "state": "OBSERVED",
                "observation_id": self.snap["id"],
                "targets": targets,
                "image_stamp_ns": s["stamp"],
                "shape_hw": labels.shape,
                "image_jpeg_base64": image,
                "serial": self.cfg["serial"],
                "calibration_id": self.cfg["calibration_id"],
                "frame_numbers": s["frames"],
                "skew_ms": s["skew_ms"],
            }
        if action != "preview":
            raise ValueError("UNSUPPORTED_ACTION")
        s = self.snap
        if not s or args.get("observation_id") != s["id"]:
            raise ValueError("UNKNOWN_OBSERVATION")
        self.snap = None
        if ("image_stamp_ns" in args or args.get("bbox_xywh") is not None) and args.get(
            "image_stamp_ns"
        ) != s["stamp"]:
            raise ValueError("DETECTION_FRAME_MISMATCH")
        self._validate(s)
        frame = dict(s["frame"], mask=_select(args, s))
        plan = preview(frame, **s["params"])
        plan.update(
            observation_id=s["id"],
            image_stamp_ns=s["stamp"],
            calibration_id=self.cfg["calibration_id"],
            serial=self.cfg["serial"],
            frame_numbers=s["frames"],
            skew_ms=s["skew_ms"],
            view=view_data(frame, overlay(frame, plan)),
        )
        result = json.loads(json.dumps(plan, default=_number, allow_nan=False))
        self._validate(s)
        return result

    def dispatch(self, action, args):
        with self.lock:
            if self.closed:
                raise RuntimeError("Preview stopped")
            try:
                result = self._run(action, args)
            except (ValueError, KeyError, TypeError, OverflowError, cv2.error) as exc:
                return {"state": "REJECTED", "reason": str(exc), "executable": False, "executed": False}
            return dict(result, executable=False, executed=False)
