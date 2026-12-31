"""Read-only canvas actions over a fixed or calibrated wrist RGB-D pair."""

import base64
import json
import threading
import time
import uuid
import zlib

import cv2
import numpy as np

from common.vendor_runtime import action_schema, tool

from . import box, wrist
from .arms import ArmInputs
from .inputs import live_pair, live_samples, ports, resolve_topics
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
    def __init__(self, runtime, camera, config, live=()):
        self.live = live
        self.topics = ()
        self.disconnected = False
        self.arms = ArmInputs(runtime, config)
        self.runtime, self.camera, self.cfg = runtime, camera, self.arms.profile
        self.lock = threading.Lock()
        self.snap = None
        self.closed = False

    def start(self):
        with self.lock:
            self.closed = False

    def stop(self):
        with self.lock:
            self.closed = True
            self.arms.close()
            self.topics = ()
            self.disconnected = True
            self.snap = None

    def get_tool(self):
        schema = action_schema(
            {
                "start": ([], "Bind the connected PiPER RGB and depth streams."),
                "read_arm": ([], "Read joints and gripper from the selected arm. No motion."),
                "info": ([], "Check connected streams and calibration requirements."),
                "wrist_pose": (["pixel"], "Stationary wrist RGB-D pose. Optional native RGB pixel [x,y] returns base XYZ in mm."),
                "wrist_sample": ([], "Read 9x6 inner chessboard corners and stationary joints for hand-eye calibration."),
                "box_preview": ([], "Detect one tabletop box and preview grasp IK and a raised empty-grip path."),
                "empty_preview": (["reference"], "Check the cleared table and replan from a box_preview result."),
                "stop": ([], "Forget inputs without stopping the camera cards."),
                "observe": ([], "Freeze the current table and list numbered regions."),
                "preview": (
                    ["observation_id", "target_id", "pixel", "bbox_xywh", "image_stamp_ns"],
                    "Preview once. Select one region by ID, pixel or box. No motion.",
                ),
                "clear": ([], "Discard the observation."),
            },
            {
                "reference": {"type": "object", "description": "Prior box_preview result."},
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
        definition = tool(
            "grasp_anything",
            "actuator",
            "Read-only grasp preview and wrist localization. Never commands the arm.",
            schema,
            topic_in=ports(self.topics),
        )
        definition["configSchema"] = {
            "type": "object",
            "additionalProperties": False,
            "properties": {
                "arm": {
                    "title": "Preview arm",
                    "scope": "instance",
                    "type": "string",
                    "enum": ["right", "left"],
                    "enumNames": [
                        f"Right arm ({self.arms.interfaces['right']})",
                        f"Left arm ({self.arms.interfaces['left']})",
                    ],
                    "description": "Feedback and planning only. Does not switch Arm control.",
                    "default": self.arms.default,
                }
            },
        }
        return definition

    def _live_bound(self):
        return bool(self.topics and self.topics == tuple(sensor.topic for sensor in self.live))

    def _missing(self):
        keys = ["serial", "calibration_id", "base_from_camera", "tcp_mm", "opening_mm", "table_z_mm"]
        if self._live_bound():
            keys.extend(["live_rgb_K", "live_rgb_size", "live_rgb_device", "color_from_depth"])
        elif not self.topics:
            keys.extend(["rgb_instance", "depth_instance"])
        return [k for k in keys if self.cfg.get(k) is None or self.cfg[k] == ""]

    def _ext_ids(self):
        if not self.topics:
            return self.cfg["rgb_instance"], self.cfg["depth_instance"]
        serial, rgb, depth = self.camera.resolve_preview_topics(self.topics)
        if self.cfg.get("serial") and serial != self.cfg["serial"]:
            raise ValueError("CAMERA_SOURCE_MISMATCH")
        return rgb, depth

    def _wrist_source(self):
        if not self.topics or self._live_bound():
            return None
        key, rgb, depth = self.camera.resolve_preview_topics(self.topics, allow_wrist=True)
        if not key.startswith("dabai://"):
            return None
        return key, rgb, depth

    def _profile(self, source):
        return wrist.load_profile(self.runtime.data_dir, self.arms.side, self.arms.interface,
                                  source[0].removeprefix("dabai://"))

    def _stationary(self, source):
        profile = self._profile(source)
        pair, arm = wrist.stationary_pair(self.arms.snapshot, lambda: self.camera.aligned_snapshot(*source))
        return wrist.align(pair, profile), arm, profile

    def _info(self):
        result = {
            "topic_in": ports(self.topics),
            "missing_configuration": self._missing(),
            "state": "idle",
            "frames_ready": False,
        }
        if (
            self.disconnected
            or not self.topics
            and not all(self.cfg.get(k) for k in ("rgb_instance", "depth_instance", "serial"))
        ):
            return result
        result["state"] = "running"
        try:
            source = self._wrist_source()
            if source:
                result["camera"] = source[0]
                result["missing_configuration"] = [
                    k for k in ("tcp_mm", "opening_mm", "table_z_mm") if self.cfg.get(k) is None
                ]
                profile = self._profile(source)
                pair = wrist.align(self.camera.aligned_snapshot(*source), profile)
                result["calibration_id"] = profile["calibration_id"]
                if not 0 <= time.monotonic() - pair["received"] <= 0.6:
                    raise ValueError("STALE_CAMERA")
                result.update(skew_ms=pair["skew_ms"], valid_pixels=int(np.count_nonzero(pair["depth_mm"])))
            elif self._live_bound():
                c, d, _ = live_samples(self.live)
                result["skew_ms"] = abs(c[0] - d[0]) * 1000
            else:
                ids = self._ext_ids()
                if not self.cfg.get("serial"):
                    raise ValueError("CALIBRATION_SERIAL_REQUIRED")
                pair = self.camera.aligned_snapshot(self.cfg["serial"], *ids)
                if not 0 <= time.monotonic() - pair["received"] <= 0.6:
                    raise ValueError("STALE_CAMERA")
                result["skew_ms"] = pair["skew_ms"]
            result["frames_ready"] = True
        except ValueError as exc:
            result["reason"] = str(exc)
        return result

    def _read(self):
        if self.disconnected:
            raise ValueError("CONNECT_RGB_AND_DEPTH")
        cfg = self.cfg
        wrist_source = self._wrist_source()
        missing = self._missing()
        if wrist_source:
            missing = [k for k in missing if k not in ("serial", "calibration_id", "base_from_camera")]
        if missing:
            raise ValueError("MISSING_CONFIGURATION " + ", ".join(missing))
        tcp = np.asarray(cfg["tcp_mm"], float)
        if tcp.shape != (3,) or not np.allclose(tcp, TCP, rtol=0, atol=0.1):
            raise ValueError("TOOL_MODEL_MISMATCH")
        if wrist_source:
            pair, arm, profile = self._stationary(wrist_source)
            cfg = dict(cfg, serial=profile["serial"], calibration_id=profile["calibration_id"],
                       base_from_camera=wrist.locate(pair, arm, profile)["base_from_camera"])
        else:
            pair = (
                live_pair(self.live, cfg)
                if self._live_bound()
                else self.camera.aligned_snapshot(cfg["serial"], *self._ext_ids())
            )
            arm = self.arms.snapshot()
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
            self.arms.side,
            self.arms.interface,
            json.dumps((self.cfg, profile) if wrist_source else cfg, sort_keys=True),
            pair["stream"],
            pair["generation"],
            k.tolist(),
            depth.shape,
            opening,
            params["joint_limits"].tolist(),
        )
        return {
            "frame": frame,
            "serial": cfg["serial"],
            "calibration_id": cfg["calibration_id"],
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
        if (
            current["source"] != snap["source"]
            or int(current["stamp"]) < int(snap["stamp"])
            or any(a < b for a, b in zip(current["frames"], snap["frames"], strict=True))
        ):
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
        if action in ("config", "start", "read_arm", "observe"):
            if "arm" in args and args["arm"] != self.arms.side:
                self.snap = None
                self.arms.select(args["arm"])
                self.cfg = self.arms.profile
            if action == "config":
                return {"ok": True}
        elif "arm" in args and args["arm"] != self.arms.side and action != "stop":
            raise ValueError("ARM_SELECTION_CHANGED")
        if action in ("box_preview", "empty_preview"):
            source = self._wrist_source()
            if not source:
                raise ValueError("CONNECT_WRIST_RGB_AND_DEPTH")
            def acquire():
                return self._stationary(source)

            if action == "empty_preview":
                result = box.empty_preview(acquire, args["reference"])
            else:
                result = box.preview(acquire)
            return json.loads(json.dumps(result, default=_number, allow_nan=False))
        if action == "wrist_sample":
            source = self._wrist_source()
            if not source:
                raise ValueError("CONNECT_WRIST_RGB_AND_DEPTH")
            pair, arm = wrist.stationary_pair(self.arms.snapshot, lambda: self.camera.aligned_snapshot(*source))
            gray = cv2.cvtColor(pair["bgr"], cv2.COLOR_BGR2GRAY)
            ok, uv = cv2.findChessboardCornersSB(gray, (9, 6), cv2.CALIB_CB_NORMALIZE_IMAGE)
            if not ok:
                raise ValueError("CHESSBOARD_NOT_VISIBLE")
            return dict(state="WRIST_SAMPLE", sample=dict(
                q=list(arm["joints_deg"]), uv=uv.reshape(54, 2).tolist(), stamp=arm["feedback_time"],
                serial=source[0].removeprefix("dabai://"), arm=self.arms.side, can=self.arms.interface))
        if action == "wrist_pose":
            source = self._wrist_source()
            if not source:
                raise ValueError("CONNECT_WRIST_RGB_AND_DEPTH")
            pair, arm, profile = self._stationary(source)
            pixel = json.loads(args["pixel"]) if "pixel" in args else None
            return dict(state="WRIST_POSE", serial=profile["serial"], calibration_id=profile["calibration_id"],
                        **wrist.locate(pair, arm, profile, pixel))
        if action == "read_arm":
            data = self.arms.snapshot()
            grip = data.get("gripper") or {}
            now = time.time()
            if (
                not data.get("connected")
                or not data.get("fresh")
                or not grip
                or not 0 <= now - data["feedback_time"] <= 0.5
                or not 0 <= now - grip["feedback_time"] <= 0.5
            ):
                raise ValueError("ARM_FEEDBACK_UNAVAILABLE")
            return {
                key: data.get(key)
                for key in (
                    "control_mode",
                    "enabled",
                    "joints_deg",
                    "feedback_time",
                    "gripper",
                    "faults",
                    "busy",
                )
            }
        if action in ("start", "stop"):
            if action == "stop":
                self.arms.close()
            self.snap = None
            self.topics = ()
            self.disconnected = True
            if action == "start":
                topics = resolve_topics(args)
                if topics != tuple(sensor.topic for sensor in self.live) and not all(
                    self.camera.is_preview_topic(t, ch)
                    for t, ch in zip(topics, ("rgb", "depth"), strict=True)
                ):
                    raise ValueError("UNSUPPORTED_CAMERA_PAIR")
                self.topics = topics
                self.disconnected = False
            return self._info()
        if action == "info":
            return self._info()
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
                "serial": s["serial"],
                "calibration_id": s["calibration_id"],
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
            calibration_id=s["calibration_id"],
            serial=s["serial"],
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
            except (
                ValueError,
                KeyError,
                TypeError,
                OverflowError,
                RuntimeError,
                cv2.error,
                zlib.error,
            ) as exc:
                result = {"state": "REJECTED", "reason": str(exc)}
            return dict(
                result,
                arm=self.arms.side,
                can_interface=self.arms.interface,
                executable=False,
                executed=False,
            )
