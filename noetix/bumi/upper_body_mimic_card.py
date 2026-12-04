"""`upper_body_mimic` — mirror a person's upper body onto Bumi's arms.

One card, one closed loop: it subscribes to the RGB camera stream (and the
registered depth stream when wired), runs YOLO11-pose on a dedicated worker,
retargets the pose to six Bumi arm angles, and drives the arms from those
angles on a separate 50 Hz control loop. There is no intermediate angles
topic and no second read-only card: perception feeds the actuator in-process.

It is not an "arm card", and that distinction matters more than anything else
in this file. `LowController.set_joint` takes exactly 21 commands — it rejects
anything else — so every tick this card sends all 21 motors: thirteen leg/waist
joints and the two unobservable shoulder-yaw joints hold their measured
position, six arm joints follow the operator. Sending 21 commands means taking
the motors away from whatever was driving them, which is why the plugin is
disabled by default, requires an explicit DDS sign-off, and is documented as a
whole-body takeover rather than an arm feature. The card does not implement a
balance controller: it holds the legs where they already are. Large arm swings
still shift the centre of mass, so the first runs belong on a supported robot.

Two threads, deliberately separate. `YOLO.predict()` is a blocking call that
can take seconds on CPU (especially the first model load); inlining it into the
50 Hz loop would break the workmode/ownership re-check cadence and the rate
limiter's fixed-step integration. The perception worker keeps only the newest
frame, retargets it, and hands the six angles to the control loop through a
small lock-protected state. Every publish/drive is fenced on an immutable
run token so a stopped run cannot act after `stop()` returns.

Safety properties, each of which has a test:

- workmode must be 2 (`walking`) at start and on every tick; leaving it stops
  commanding and latches the run as an operator intervention
- `LowController`/`HighController` coexistence must be verified on the real
  robot and acknowledged with `dds_contention_verified: true` before `start`
- 2 rad/s velocity and 6 rad/s² acceleration bounds (PR #485 preview), applied
  to the commanded pose; mechanical stops come from the shipped URDF
- the first command after `start` is the pose the arm is already in
- lost or low-confidence tracking → return to the safe pose, never hold the
  last human command
- missing controller, unreadable workmode and SDK failure all refuse to command
- pose weights are SHA-256 verified before YOLO opens them; a stalled camera
  or a malformed frame cannot kill the control loop
"""

from __future__ import annotations

import hashlib
import json
import math
import os
import subprocess
import sys
import tempfile
import threading
import time
import urllib.request
import zlib
from contextlib import nullcontext

import cv2
import numpy as np
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage

import upper_body_mimic_spec as spec
import upper_body_track_spec as track_spec

# Only the newest frame of each stream is useful; a queue would only add age.
_LATEST_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
    durability=DurabilityPolicy.VOLATILE,
)

#: `device.py`'s `_WORKMODE_NAMES`: only walking mode is acceptable. Any exit
#: from 2 — including protection (26) and disabled (30) — is treated as a
#: latched operator/robot intervention: the run stops and must be re-armed.
_WALKING_WORKMODE = 2
_PROTECTION_WORKMODE = 26
_DISABLED_WORKMODE = 30

_SDK_PATH = "/work/noetix_sdk_bumi/build"

# ── perception constants (from the former upper_body_track card) ─────────────

# A depth sample older than this is a different scene, not the same one.
_DEPTH_FRESH_S = 0.4
# Max |depth_receive_time - rgb_receive_time| for the two frames to count as the
# same scene. The window is symmetric because the two async topics may land in
# either order.
_DEPTH_PAIR_S = 0.2
# An RGB frame older than this when the worker picks it up is a stalled or
# disconnected camera, not a scene we should keep reprocessing.
_FRAME_FRESH_S = 0.5
# Width of the depth patch averaged per keypoint. 5x5 at 640x480 is ~1.5 deg of
# the field of view — small enough to stay on one limb, wide enough to survive
# single-pixel invalid measurements.
_DEPTH_PATCH = 5
_DEFAULT_FOCAL_PX = 460.0

# Named for the person, not for the robot: the mapping mirrors them.
_PERSON_LEFT = (track_spec.L_SHOULDER, track_spec.L_ELBOW, track_spec.L_WRIST)
_PERSON_RIGHT = (track_spec.R_SHOULDER, track_spec.R_ELBOW, track_spec.R_WRIST)


def _depth_is_paired(depth_received, rgb_received):
    """Whether a depth frame and an RGB frame are the same capture."""
    if depth_received is None or rgb_received is None:
        return False
    return abs(depth_received - rgb_received) <= _DEPTH_PAIR_S


class _DepthCache:
    """Newest decoded-not-yet depth frame, with its receive time."""

    def __init__(self):
        self._lock = threading.Lock()
        self._data = None
        self._received = 0.0
        self._width = 0
        self._height = 0

    def put(self, data, width, height):
        with self._lock:
            self._data = data
            self._width = width
            self._height = height
            self._received = time.monotonic()

    def received_at(self):
        """Receive time of the newest depth frame on the shared monotonic clock."""
        with self._lock:
            return self._received if self._data is not None else None

    def age_s(self):
        with self._lock:
            if self._data is None:
                return None
            return time.monotonic() - self._received

    def decode(self):
        """→ (uint16 array, width, height) or `(None, 0, 0)` when unusable."""
        with self._lock:
            data = self._data
            width, height = self._width, self._height
        if data is None:
            return None, 0, 0
        try:
            raw = zlib.decompress(data)
            frame = np.frombuffer(raw, dtype=np.uint16)
        except Exception:
            return None, 0, 0
        if width <= 0 or height <= 0:
            return None, 0, 0
        if frame.size != width * height:
            return None, 0, 0
        return frame.reshape((height, width)), width, height


# YOLO silently downloads weights on first use and hands the bytes straight to
# torch with no integrity check. Pin the official v8.3.0 asset and verify the
# digest ourselves *before* YOLO sees the path.
_YOLO_WEIGHT_NAME = "yolo11n-pose.pt"
_YOLO_WEIGHT_URL = (
    "https://github.com/ultralytics/assets/releases/download/"
    "v8.3.0/yolo11n-pose.pt"
)
_YOLO_WEIGHT_SHA256 = "869e83fcdffdc7371fa4e34cd8e51c838cc729571d1635e5141e3075e9319dc0"
_YOLO_WEIGHT_MAX_BYTES = 64 * 1024 * 1024


def _sha256_file(path) -> str:
    digest = hashlib.sha256()
    with open(path, "rb") as handle:
        for chunk in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _verified_weight_path(model_path, expected_sha256):
    """Return a local weight path whose bytes match `expected_sha256`."""
    if not expected_sha256:
        return model_path
    expected = str(expected_sha256).strip().lower()
    path = os.fspath(model_path)
    if os.path.dirname(path):
        if not os.path.isfile(path):
            raise FileNotFoundError(f"model_path does not exist: {path}")
        actual = _sha256_file(path).lower()
        if actual != expected:
            raise ValueError(
                f"model_path digest mismatch: {path}: "
                f"expected {expected}, got {actual}")
        return path

    if path != _YOLO_WEIGHT_NAME:
        raise FileNotFoundError(
            f"no local file at {path!r}; pass an absolute path to your own "
            "weight, or set model_sha256: '' to use ultralytics' resolution")
    cache_dir = os.path.join(
        os.path.expanduser("~"), ".cache", "bumi-upper-body-track")
    cached = os.path.join(cache_dir, _YOLO_WEIGHT_NAME)
    if os.path.isfile(cached) and _sha256_file(cached).lower() == expected:
        return cached

    os.makedirs(cache_dir, exist_ok=True)
    handle, temporary = tempfile.mkstemp(prefix=".weights-", dir=cache_dir)
    digest = hashlib.sha256()
    total = 0
    try:
        with os.fdopen(handle, "wb") as out:
            with urllib.request.urlopen(_YOLO_WEIGHT_URL, timeout=60) as response:
                while True:
                    chunk = response.read(1024 * 1024)
                    if not chunk:
                        break
                    total += len(chunk)
                    if total > _YOLO_WEIGHT_MAX_BYTES:
                        raise ValueError(
                            "YOLO weight download exceeded "
                            f"{_YOLO_WEIGHT_MAX_BYTES} bytes")
                    out.write(chunk)
                    digest.update(chunk)
        actual = digest.hexdigest()
        if actual != expected:
            raise ValueError(
                f"downloaded YOLO weight digest mismatch: expected "
                f"{expected}, got {actual}")
        os.replace(temporary, cached)
    except BaseException:
        try:
            os.unlink(temporary)
        except OSError:
            pass
        raise
    return cached


class _PoseEngine:
    """YOLO11-pose wrapper with lazy import and verified weights."""

    def __init__(self, model_path=_YOLO_WEIGHT_NAME, device="cpu", conf=0.5,
                 imgsz=640, model_sha256=_YOLO_WEIGHT_SHA256):
        self.model_path = model_path
        self.model_sha256 = model_sha256
        self.device = device
        self.conf = conf
        self.imgsz = imgsz
        self._model = None
        self._error = None

    @property
    def loaded(self):
        return self._model is not None

    @property
    def error(self):
        return self._error

    def runtime_available(self) -> tuple:
        """Quick import check for the pose runtime, with no model download.

        `start` is an action and must return well inside the agent's ~3 s
        threshold. Importing `ultralytics` is cheap; constructing the model and
        verifying/downloading weights is not (a first download can block for
        the 60 s urlopen timeout). So the action only checks that the runtime
        exists, and the perception worker performs the real load off-action.
        Returns (available, error_message).
        """
        if self._model is not None:
            return True, ""
        try:
            import ultralytics  # noqa: F401 - presence is the whole check
        except Exception as exc:
            return False, f"{type(exc).__name__}: {exc}"
        return True, ""

    def load(self):
        if self._model is not None:
            return
        try:
            from ultralytics import YOLO
            model_path = _verified_weight_path(self.model_path, self.model_sha256)
            self._model = YOLO(model_path)
        except Exception as exc:
            self._error = f"{type(exc).__name__}: {exc}"
            raise
        self._error = None

    def detect(self, bgr):
        if self._model is None:
            self.load()
        results = self._model.predict(
            bgr, imgsz=self.imgsz, conf=self.conf, device=self.device,
            verbose=False, stream=False,
        )
        persons = []
        for result in results:
            boxes = getattr(result, "boxes", None)
            if boxes is None or len(boxes) == 0:
                continue
            xyxy = boxes.xyxy.cpu().tolist()
            scores = boxes.conf.cpu().tolist()
            keypoints = getattr(result, "keypoints", None)
            xy = None
            kp_conf = None
            if keypoints is not None:
                if getattr(keypoints, "xy", None) is not None:
                    xy = keypoints.xy.cpu().tolist()
                if getattr(keypoints, "conf", None) is not None:
                    kp_conf = keypoints.conf.cpu().tolist()
            for index in range(len(xyxy)):
                points = []
                for point_index in range(len(track_spec.COCO17_NAMES)):
                    if xy is not None:
                        px, py = xy[index][point_index][0], xy[index][point_index][1]
                    else:
                        px, py = 0.0, 0.0
                    confidence = 0.0
                    if kp_conf is not None:
                        confidence = kp_conf[index][point_index]
                        if isinstance(confidence, (list, tuple)):
                            confidence = confidence[0]
                    points.append([float(px), float(py), float(confidence)])
                persons.append({
                    "keypoints": points,
                    "bbox": [float(v) for v in xyxy[index]],
                    "confidence": float(scores[index]),
                })
        return persons


def _literal_bool(cfg: dict, key: str, default: bool) -> bool:
    """Read a safety-critical flag, accepting only a real bool.

    `bool("false")` is True, so a YAML value quoted by mistake would silently
    bypass the DDS sign-off or turn DryRun into a live drive. These two flags
    gate real motors: coerce nothing, refuse anything that is not literally
    True/False.
    """
    value = cfg.get(key, default)
    if not isinstance(value, bool):
        raise ValueError(
            f"{key} must be a literal boolean (true/false), got {value!r}")
    return value


def _load_low_level():
    """Import the low-level control bindings (deferred; see original)."""
    if _SDK_PATH not in sys.path:
        sys.path.insert(0, _SDK_PATH)
    from lowcontrol_py import LowController, MotorCmd  # noqa: PLC0415

    return LowController, MotorCmd


# The `start` action has no x-completion contract, so it must stay well under
# the agent's ~3 s action threshold. The SDK probe is the only potentially
# long step on that path (an unreachable controller blocks in DDS). Bound it
# below the threshold rather than promising a completion the card cannot post.
_LOW_LEVEL_PROBE_TIMEOUT_S = 2.0


def _probe_low_level(timeout_s: float = _LOW_LEVEL_PROBE_TIMEOUT_S) -> tuple[bool, str]:
    """Check that `LowController.init()` can complete before calling it."""
    code = (
        "import sys;"
        f"sys.path.insert(0, {_SDK_PATH!r});"
        "from lowcontrol_py import LowController;"
        # init() returns a bool: a False means the controller did not come up
        # even though no exception was raised. Never report OK in that case or
        # `start` would drive an uninitialised controller at 50 Hz.
        "ok = LowController.instance().init();"
        "print('OK' if ok is not False else 'INIT_RETURNED_FALSE')"
    )
    try:
        result = subprocess.run(
            [sys.executable, "-c", code],
            capture_output=True, text=True, timeout=timeout_s,
        )
    except subprocess.TimeoutExpired:
        return False, "LowController.init() timed out (robot unreachable?)"
    except Exception as exc:  # noqa: BLE001
        return False, f"LowController probe failed: {exc}"
    if "OK" in result.stdout:
        return True, ""
    detail = (result.stderr or "").strip().splitlines()
    return False, "LowController probe failed: " + (detail[-1] if detail else "unknown")


class UpperBodyMimicPlugin:
    PREFIX = "upper_body_mimic"

    def __init__(self, plugin_config: dict, namespace: str,
                 executor, high_ctrl=None, loco_plugin=None, loco_servo=None):
        cfg = plugin_config or {}
        self._namespace = namespace
        self._high_ctrl = high_ctrl
        # set_joint takes the whole robot, not just the arms. A running chassis
        # writer (`loco` motion or `loco_servo` stream) must not coexist with
        # this loop. These are the same two references the servo card uses for
        # its own arbitration; the bundle wires them in registration order.
        self._loco = loco_plugin
        self._servo = loco_servo
        # Both cards are constructed before this one. Attach from this side the
        # same way LocoServoPlugin attaches itself to `loco`.
        if self._loco is not None and hasattr(self._loco, "attach_mimic"):
            self._loco.attach_mimic(self)
        if self._servo is not None and hasattr(self._servo, "attach_mimic"):
            self._servo.attach_mimic(self)

        # ── drive config ─────────────────────────────────────────────────────
        self._control_hz = float(cfg.get("control_hz", 50.0))
        # PR #485 preview bounds, in rad/s and rad/s²; the spec converts them.
        self._max_velocity_rad_s = float(cfg.get("max_velocity_rad_s",
                                                  spec.MAX_VELOCITY_RAD_S))
        self._max_acceleration_rad_s2 = float(cfg.get(
            "max_acceleration_rad_s2", spec.MAX_ACCELERATION_RAD_S2))
        self._max_velocity_deg_s = math.degrees(self._max_velocity_rad_s)
        self._max_acceleration_deg_s2 = math.degrees(self._max_acceleration_rad_s2)
        #: The operator must confirm on the real robot that LowController and
        #: HighController do not fight over DDS before any motion is allowed.
        self._dds_verified = _literal_bool(cfg, "dds_contention_verified", False)
        self._lost_timeout_s = float(cfg.get("lost_timeout_s", 0.5))
        self._margin_deg = float(cfg.get("limit_margin_deg", spec.LIMIT_MARGIN_DEG))
        self._keep_kp = float(cfg.get("keep_kp", 10.0))
        self._keep_kd = float(cfg.get("keep_kd", 0.5))
        self._arm_kp = float(cfg.get("arm_kp", 5.0))
        self._arm_kd = float(cfg.get("arm_kd", 0.5))
        #: False is a debugging aid, not a shipping mode: it runs the whole
        #: pipeline including perception, rate limiting and command building,
        #: then skips `set_joint`.
        self._send_commands = _literal_bool(cfg, "send_commands", True)

        # ── perception config (from the former upper_body_track card) ───────
        self._engine = _PoseEngine(
            model_path=str(cfg.get("model_path", "yolo11n-pose.pt")),
            device=str(cfg.get("device", "cpu")),
            conf=float(cfg.get("conf", 0.5)),
            imgsz=int(cfg.get("imgsz", 640)),
            # Empty string disables the check for a privately supplied model.
            model_sha256=str(cfg.get("model_sha256", _YOLO_WEIGHT_SHA256)),
        )
        self._min_kp_conf = float(cfg.get("min_keypoint_conf", 0.4))
        self._depth_cache = _DepthCache()
        self._bank = track_spec.AngleBank(
            min_cutoff=float(cfg.get("filter_min_cutoff", 1.0)),
            beta=float(cfg.get("filter_beta", 0.02)),
        )
        # Tunables the operator may override per `start`, so the sign of an
        # axis and the smoothing can be corrected on a robot without rebuilding
        # the image — config.yaml is baked into the container.
        self._signs = {
            "pitch_sign": float(cfg.get("pitch_sign", 1.0)),
            "roll_sign": float(cfg.get("roll_sign", 1.0)),
            "elbow_sign": float(cfg.get("elbow_sign", 1.0)),
        }
        self._focal_setting = cfg.get("focal_px", _DEFAULT_FOCAL_PX)
        self._rate_hz = max(1.0, float(cfg.get("rate_hz", 10.0)))

        self._node = Node("bumi_upper_body_mimic")
        executor.add_node(self._node)

        # ── shared state between the two threads ────────────────────────────
        self._lock = threading.Lock()
        # Serialises the final token check with the actual set_joint() call so
        # a stop() cannot invalidate the token in between and still let one
        # more 21-motor command escape (review High).
        self._send_lock = threading.Lock()
        self._latest_targets = dict(spec.ZERO_TARGETS_DEG)
        self._latest_tracked = False
        self._latest_at = 0.0
        self._commanded_deg = None
        self._velocity_deg_s = {key: 0.0 for key in spec.ZERO_TARGETS_DEG}
        #: Whether this run has ever seen a tracked operator. Until it has,
        #: "lost" means "not started yet", not "the operator walked away":
        #: a card armed before the camera is wired must hold the measured pose
        #: rather than immediately drive the arms down.
        self._ever_tracked = False
        self._low_ctrl = None
        self._motor_cmd_cls = None

        # ── perception state ─────────────────────────────────────────────────
        self._color_sub = None
        self._depth_sub = None
        self._frame_lock = threading.Lock()
        self._latest_jpeg = None
        self._latest_jpeg_at = 0.0
        self._input_topic = ""
        self._depth_topic = ""
        self._generation = 0
        self._frames = 0
        self._frame_failures = 0
        self._stale_frames = 0
        self._last_payload = None
        self._last_inference_ms = 0.0

        # ── threads ──────────────────────────────────────────────────────────
        # One run token and one stop event fence BOTH workers. Clearing the
        # token on teardown makes an in-flight predict()/set_joint() unable to
        # act after stop() returns.
        self._control_worker = None
        self._perception_worker = None
        self._run_token = None
        self._stop_event = threading.Event()

        self._status = "idle"
        self._ticks = 0
        self._lost = True
        self._last_error = None
        self._last_workmode = None

        self._validate()

    # ── configuration ────────────────────────────────────────────────────────

    def _validate(self) -> None:
        """Range checks belong here, not as silent clamps on the way out.

        A 200 Hz control loop is not "responsive", it is a budget the process
        cannot meet; a rate_hz of 200 is a frame budget the camera cannot meet.
        Both would present as plausible numbers in `info`, which is why they
        raise.
        """
        checks = (
            ("control_hz", self._control_hz, 10.0, 200.0),
            ("max_velocity_rad_s", self._max_velocity_rad_s, 0.1, 5.0),
            ("max_acceleration_rad_s2", self._max_acceleration_rad_s2, 0.1, 30.0),
            ("lost_timeout_s", self._lost_timeout_s, 0.1, 5.0),
            ("limit_margin_deg", self._margin_deg, 0.0, 30.0),
            ("rate_hz", self._rate_hz, 1.0, 30.0),
            ("min_keypoint_conf", self._min_kp_conf, 0.05, 0.99),
            ("conf", self._engine.conf, 0.05, 0.95),
            ("imgsz", self._engine.imgsz, 320, 1280),
        )
        for name, value, low, high in checks:
            if not low <= float(value) <= high:
                raise ValueError(f"{name} must be in [{low}, {high}], got {value}")
        for name, value in (("keep_kp", self._keep_kp), ("keep_kd", self._keep_kd),
                            ("arm_kp", self._arm_kp), ("arm_kd", self._arm_kd)):
            if value < 0:
                raise ValueError(f"{name} must be non-negative, got {value}")
        if self._keep_kp <= 0:
            raise ValueError("keep_kp must be positive: a zero hold gain drops the legs")
        for name, value in self._signs.items():
            if value not in (1.0, -1.0):
                raise ValueError(f"{name} must be 1.0 or -1.0, got {value}")
        if str(self._focal_setting).strip().lower() == "auto":
            return
        try:
            focal = float(self._focal_setting)
        except (TypeError, ValueError):
            raise ValueError("focal_px must be a number or 'auto'")
        if not 200.0 <= focal <= 1200.0:
            raise ValueError(f"focal_px must be in [200, 1200] or 'auto', got {focal}")

    # ── tool description ─────────────────────────────────────────────────────

    def get_tool(self) -> dict:
        return {
            "name": "upper_body_mimic",
            "type": "actuator",
            "multiInstance": False,
            "description": (
                "把人的上半身动作镜像到 Bumi 的手臂上——一张卡完成从看人到驱动的闭环。"
                "订阅相机 RGB（可选配准的深度），用 YOLO11-pose 识别肩肘腕并重映射成 Bumi 的"
                "6 个手臂关节角，卡内直接驱动，不经过中间角度话题。每帧下发 21 条电机指令："
                "13 个腿/腰关节和 2 个单目不可观测的肩关节保持在实测位置，6 个手臂关节跟随人。"
                "注意：LowController 只接受 21 条指令，所以这张卡在运行时接管了全部电机（包括腿），"
                "它不做平衡控制；手臂大幅摆动仍会改变重心，首次运行请确保机器人有支撑。"
                "只在 workmode=2（walking）下运行，离开该模式立即停止；跟踪丢失或置信度不足时"
                "按 2 rad/s、6 rad/s² 回到安全姿态，不保留上一帧人的命令。限位取自机器人 URDF。"
                "默认关闭，且必须先在真机确认 LowController 与 HighController 不抢 DDS 控制权并把"
                "dds_contention_verified 设为 true，才能 start。这是一张危险动作卡：start 会真实"
                "接管全部电机，必须显式传入 confirm=true；缺少或非布尔 true 一律拒绝。"
            ),
            "inputSchema": {
                "type": "object",
                "properties": {
                    "action": {
                        "type": "string",
                        "enum": ["start", "stop", "info"],
                        "description": "卡片生命周期或实时状态查询",
                    },
                    "input_topic": {
                        "type": "string",
                        "description": (
                            "ROS2 话题，发布 sensor_msgs/CompressedImage 的 JPEG 相机画面——"
                            "由画布把相机卡的 RGB 输出接进来"
                        ),
                    },
                    "depth_topic": {
                        "type": "string",
                        "description": (
                            "可选 ROS2 话题，发布与 RGB 配准的 zlib 压缩 Z16 深度；"
                            "不接时按平面假设换算并在 info 里标注降级"
                        ),
                    },
                    "focal_px": {
                        "oneOf": [
                            {"type": "number"},
                            {"type": "string", "const": "auto"},
                        ],
                        "description": "相机焦距（像素）；按本机 URDF 标定，一般不改；也可传 'auto' 由肩宽估算",
                    },
                    "pitch_sign": {
                        "type": "number",
                        "description": "±1，按本机 URDF 翻转肩俯仰",
                    },
                    "roll_sign": {
                        "type": "number",
                        "description": "±1，按本机 URDF 翻转肩滚转",
                    },
                    "elbow_sign": {
                        "type": "number",
                        "description": "±1，按本机 URDF 翻转肘弯曲",
                    },
                    "confirm": {
                        "type": "boolean",
                        "description": (
                            "start 必填且必须为字面 true，确认授权真实驱动机器人；"
                            "stop/info 不需要"
                        ),
                    },
                },
                "required": ["action"],
                "x-is-dangerous": True,
                # An interrupt must stop this card too: a running 21-motor loop
                # is exactly what on_interrupt_motion has to silence.
                "x-hooks": {"on_interrupt_motion": {"action": "stop"},
                            "on_interrupt_all": {"action": "stop"}},
                "x-action-params": {
                    "start": {
                        "params": ["input_topic", "depth_topic", "focal_px",
                                   "pitch_sign", "roll_sign", "elbow_sign", "confirm"],
                        "description": (
                            "订阅相机画面并开始把人的上半身动作镜像到手臂；"
                            "机器人会被真实驱动，需 confirm=true"
                        ),
                    },
                    "stop": {
                        "params": [],
                        "description": "停止感知与下发，手臂停在当前位置",
                    },
                    "info": {
                        "params": [],
                        "description": "感知/驱动状态、目标角度、实测角度与 workmode",
                    },
                },
                # set_joint takes exactly 21 commands, so this card commands the
                # whole robot: the six observable arm joints follow the operator
                # and the other fifteen — both legs and the waist included —
                # hold their measured pose. Use the canonical names from
                # README_dev.md's resource table.
                "x-resource": ["base", "arm_l", "arm_r", "leg", "waist"],
            },
            "topic_in": [
                {"format": "image/jpeg", "message_type": "sensor_msgs/msg/CompressedImage"},
                {"format": "image/depth-zlib", "message_type": "sensor_msgs/msg/CompressedImage"},
            ],
            # One closed-loop actuator: perception feeds the control loop
            # in-process, so there is no pose2d/angles topic to publish.
            "topic_out": [],
        }

    # ── lifecycle ────────────────────────────────────────────────────────────

    def start(self):
        """Bundle lifecycle hook. Deliberately does not command the motors.

        Starting the whole bundle must never move a robot; the operator or the
        canvas calls `dispatch("start")` to arm this card.
        """
        return {"state": "ready"}

    def stop(self):
        stopped = self._teardown()
        return {"state": "idle" if stopped else "stopping"}

    def dispatch(self, action: str, args: dict):
        args = dict(args or {})
        args.pop("_tool_name", None)
        if action == "start":
            return self._start(args)
        if action == "stop":
            return self._stop()
        if action == "info":
            return self._info()
        return None

    # ── arbitration with the call-shaped and stream-shaped chassis cards ────

    def is_driving(self) -> bool:
        """Whether a 21-motor write may still be in flight (for other cards).

        `loco_servo` and the explicit-action path use this to decide whether
        they may take the motors. A `stop()` only sets the event — it does not
        unwind a `LowController.set_joint()` already blocked inside the SDK.
        Report ownership for as long as the worker thread is alive, including
        the whole teardown window, so a second writer cannot publish while a
        low-level write is still in flight. The run token already guarantees
        that fenced worker cannot write again once it returns.
        """
        worker = self._control_worker
        return bool(worker is not None and worker.is_alive())

    def pause_for_explicit_command(self, reason: str = "") -> bool:
        """Give up the motors to an explicit loco/posture action.

        The same protocol `loco_servo` implements. Return True only if a live
        loop was stopped so callers can report the preemption. Unlike a servo
        pause there is no resume — the operator must confirm `start` again.
        """
        if not self.is_driving():
            return False
        self._last_error = f"preempted by explicit command: {reason}" if reason \
            else "preempted by explicit command"
        # _teardown reports whether the worker really exited. Do not claim idle
        # while a mid-tick send may still complete after a join timeout.
        self._teardown()
        return True

    def _chassis_conflict(self) -> str:
        """Why this card must not own the motors right now, or "".

        `x-resource` is scheduling metadata, not a lock: a `loco` motion or a
        `loco_servo` stream can already be publishing through `HighController`
        when this card arms. Both write the same robot; only one may own it.
        """
        if self._loco is not None and getattr(self._loco, "is_moving", None):
            if self._loco.is_moving():
                return ("loco 卡片正在驱动底盘（move 未 stop_move）——"
                        "请先调用 loco 的 stop_move 再启动 upper_body_mimic。")
        if self._servo is not None and getattr(self._servo, "is_running", None):
            if self._servo.is_running():
                return ("loco_servo 正在发布底盘速度流 —— 请先 stop 该卡片"
                        "再启动 upper_body_mimic。")
        return ""

    # ── actions ──────────────────────────────────────────────────────────────

    def _start(self, args: dict) -> dict:
        # This is a dangerous action: starting takes over all 21 motors, so a
        # bare `start` from a user or an agent must never arm the loop. Mirror
        # the driver contract's `confirm is true` rule; `1`, `"true"` and other
        # truthy values are not an explicit boolean.
        if args.get("confirm") is not True:
            return {"state": "error",
                    "error": ("start requires confirm=true: this card takes "
                              "over all 21 motors and really drives the robot")}

        if self._high_ctrl is None:
            return {"state": "error",
                    "error": "no robot controller: the SDK did not initialise"}

        if not spec.URDF_LIMITS_LOADED:
            return {"state": "error",
                    "error": f"URDF limits unavailable: {spec.URDF_LIMITS_ERROR}"}
        if not self._dds_verified:
            return {"state": "error",
                    "error": ("DDS contention not verified: confirm on the real "
                              "robot that LowController and HighController do "
                              "not fight, then set dds_contention_verified: true")}

        # A chassis writer may already be publishing. x-resource only orders
        # Agent Core's own actions; it cannot stop a topic-driven loop.
        conflict = self._chassis_conflict()
        if conflict:
            return {"state": "error", "error": conflict}

        mode = self._read_workmode()
        if mode is None:
            return {"state": "error", "error": "could not read workmode"}
        if mode != _WALKING_WORKMODE:
            name = {_PROTECTION_WORKMODE: "protection",
                    _DISABLED_WORKMODE: "disabled"}.get(mode, "not walking")
            return {"state": "error", "workmode": mode,
                    "error": f"robot is {name}; only workmode=2 may be driven"}

        error = self._ensure_low_level()
        if error:
            return {"state": "error", "error": error}

        # The default Bumi image has no ultralytics/torch: `start` must refuse
        # before any subscription or worker exists, so a card that cannot see
        # never takes the 21 motors. Only check that the runtime is importable
        # — constructing the model and verifying/downloading weights can take
        # far longer than the agent's action timeout, so that happens on the
        # perception worker, not inside this action.
        available, reason = self._engine.runtime_available()
        if not available:
            return {"state": "error",
                    "error": ("pose runtime unavailable: cannot drive the "
                              "robot without YOLO pose inference. Build with "
                              "INSTALL_POSE_DEPS=1 or supply a verified model. "
                              f"{reason}")}

        try:
            measured = self._measured_rad()
        except Exception as exc:  # noqa: BLE001
            return {"state": "error", "error": f"could not read joint state: {exc}"}

        # The camera feed is the perception input — wire it from the canvas.
        input_topic = str(args.get("input_topic") or "").strip()
        if not input_topic:
            return {"state": "error",
                    "error": "input_topic is required — wire the camera card's RGB output"}
        error = self._apply_overrides(args)
        if error is not None:
            return {"state": "error", "error": error}

        # A stop may already be in progress with a blocked `set_joint()`; its
        # teardown holds the send lock. Do not block behind it — refuse this
        # start immediately and let the caller retry once the run has settled.
        send_lock = getattr(self, "_send_lock", None)
        if (self._stop_event.is_set()
                and getattr(self, "_control_worker", None) is not None) \
                or (send_lock is not None and send_lock.locked()):
            return {"state": "error",
                    "error": ("a stop or motor write is still in progress; "
                              "retry start after the current run has released "
                              "the motors")}
        # A previous run may still be unwinding a blocked `set_joint()`. That
        # teardown returns False and deliberately keeps ownership; starting a
        # fresh worker here would let two controllers write the robot at once.
        # Refuse and ask the caller to retry once the in-flight call returns.
        if not self._teardown():
            return {"state": "error",
                    "error": ("previous run has not released the motors yet "
                              "(a set_joint call is still in flight); retry "
                              "start after it returns")}

        # Start from the pose the arm is already in. Without this the first
        # command would be the rate limiter's first step away from zero, which
        # is a jump the operator never asked for.
        self._commanded_deg = spec.measured_arm_deg(measured)
        self._velocity_deg_s = {key: 0.0 for key in spec.ZERO_TARGETS_DEG}
        self._ticks = 0
        self._last_error = None
        self._lost = True
        self._ever_tracked = False
        self._last_workmode = mode

        self._input_topic = input_topic
        self._depth_topic = str(args.get("depth_topic") or "").strip()
        self._frame_failures = 0
        self._stale_frames = 0
        with self._lock:
            self._latest_targets = dict(spec.ZERO_TARGETS_DEG)
            self._latest_tracked = False
            self._latest_at = 0.0

        self._stop_event = threading.Event()
        token = object()
        self._run_token = token
        self._generation += 1

        def _on_color(msg: CompressedImage):
            with self._frame_lock:
                self._latest_jpeg = bytes(msg.data)
                self._latest_jpeg_at = time.monotonic()

        def _on_depth(msg: CompressedImage):
            # Geometry comes from the vendor contract (640x480), not the
            # message: CompressedImage carries no geometry and the payload is
            # a zlib blob of raw Z16.
            self._depth_cache.put(bytes(msg.data), 640, 480)

        self._color_sub = self._node.create_subscription(
            CompressedImage, input_topic, _on_color, _LATEST_QOS)
        if self._depth_topic:
            self._depth_sub = self._node.create_subscription(
                CompressedImage, self._depth_topic, _on_depth, _LATEST_QOS)

        # Two workers share one token/event: perception produces angles,
        # control consumes them and drives. Teardown fences both.
        self._perception_worker = threading.Thread(
            target=self._perception_loop,
            args=(self._generation, token),
            daemon=True, name="upper_body_mimic_perception")
        self._control_worker = threading.Thread(
            target=self._control_loop, args=(token,),
            daemon=True, name="upper_body_mimic_control")
        # Publish the running state before the workers can run. Either worker
        # may immediately detect a workmode/ownership failure and set `error`;
        # setting `running` afterwards would overwrite that safety stop and
        # make `info` claim an actuator that has already stopped is live.
        self._status = "running"
        self._perception_worker.start()
        self._control_worker.start()

        result = {
            "state": "ready",
            "input_topic": input_topic,
            "topic_in": [{
                "topic": input_topic,
                "format": "image/jpeg",
                "message_type": "sensor_msgs/msg/CompressedImage",
            }],
            "workmode": mode,
            "control_hz": self._control_hz,
            "rate_hz": self._rate_hz,
            "max_velocity_rad_s": self._max_velocity_rad_s,
            "max_acceleration_rad_s2": self._max_acceleration_rad_s2,
            "send_commands": self._send_commands,
            "commanded_deg": {k: round(v, 1) for k, v in self._commanded_deg.items()},
        }
        if self._depth_topic:
            result["depth_topic"] = self._depth_topic
            result["topic_in"].append({
                "topic": self._depth_topic,
                "format": "image/depth-zlib",
                "message_type": "sensor_msgs/msg/CompressedImage",
            })
        return result

    def _stop(self) -> dict:
        if self._teardown():
            return {"state": "idle"}
        return {"state": "stopping",
                "error": ("a worker is still unwinding inside a blocking call; "
                          "it is fenced and will not act again")}

    def _info(self) -> dict:
        mode = self._read_workmode()
        commanded = None
        if self._commanded_deg is not None:
            commanded = {k: round(float(v), 1) for k, v in self._commanded_deg.items()}
        measured = None
        try:
            measured = {k: round(v, 1) for k, v in
                        spec.measured_arm_deg(self._measured_rad()).items()}
        except Exception:  # noqa: BLE001 - info must never raise
            measured = None
        with self._lock:
            tracked = self._latest_tracked
            last_at = self._latest_at
            ever_tracked = self._ever_tracked
        age_ms = None if not last_at else round((time.monotonic() - last_at) * 1000.0, 1)
        topic_in = [{
            "format": "image/jpeg",
            "message_type": "sensor_msgs/msg/CompressedImage",
        }]
        if self._input_topic:
            topic_in[0]["topic"] = self._input_topic
        if self._depth_topic:
            topic_in.append({
                "topic": self._depth_topic,
                "format": "image/depth-zlib",
                "message_type": "sensor_msgs/msg/CompressedImage",
            })
        return {
            "state": self._status,
            "topic_in": topic_in,
            "commanded_deg": commanded,
            "measured_deg": measured,
            "tracked": tracked,
            "ever_tracked": ever_tracked,
            "lost": self._lost,
            "angles_age_ms": age_ms,
            "workmode": mode,
            "walking_mode_ok": mode == _WALKING_WORKMODE,
            "dds_contention_verified": self._dds_verified,
            "chassis_conflict": self._chassis_conflict(),
            "driving": self.is_driving(),
            "urdf_limits_loaded": spec.URDF_LIMITS_LOADED,
            "ticks": self._ticks,
            "control_hz": self._control_hz,
            "max_velocity_rad_s": self._max_velocity_rad_s,
            "max_acceleration_rad_s2": self._max_acceleration_rad_s2,
            "gains": {
                "keep_kp": self._keep_kp, "keep_kd": self._keep_kd,
                "arm_kp": self._arm_kp, "arm_kd": self._arm_kd,
            },
            "send_commands": self._send_commands,
            "model": {
                "path": self._engine.model_path,
                "loaded": self._engine.loaded,
                "device": self._engine.device,
                "error": self._engine.error,
            },
            "focal_px": self._focal_setting,
            "signs": dict(self._signs),
            "frames_processed": self._frames,
            "last_inference_ms": round(self._last_inference_ms, 1),
            "last": self._last_payload,
            "last_error": self._last_error,
        }

    def _apply_overrides(self, args: dict):
        """Apply per-`start` overrides, refusing values that cannot be meant.

        Returns an error message instead of raising: a bad canvas parameter is
        a caller mistake to report, not a reason to take the card's executor down.
        """
        for key in ("pitch_sign", "roll_sign", "elbow_sign"):
            if args.get(key) is None:
                continue
            try:
                value = float(args[key])
            except (TypeError, ValueError):
                return f"{key} must be a number, got {args[key]!r}"
            if value not in (1.0, -1.0):
                return f"{key} must be 1.0 or -1.0, got {value}"
            self._signs[key] = value

        focal = args.get("focal_px")
        if focal is None:
            return None
        if str(focal).strip().lower() == "auto":
            self._focal_setting = "auto"
            return None
        try:
            value = float(focal)
        except (TypeError, ValueError):
            return f"focal_px must be a number or 'auto', got {focal!r}"
        if not 200.0 <= value <= 1200.0:
            return f"focal_px must be in [200, 1200] or 'auto', got {value}"
        self._focal_setting = value
        return None

    # ── SDK plumbing ─────────────────────────────────────────────────────────

    def _read_workmode(self):
        if self._high_ctrl is None:
            return None
        try:
            return int(self._high_ctrl.get_mode())
        except Exception:  # noqa: BLE001
            return None

    def _measured_rad(self) -> list:
        if self._high_ctrl is None:
            raise RuntimeError("no robot controller")
        states = self._high_ctrl.get_joint_state()
        values = [float(state.pos) for state in states]
        if len(values) != spec.JOINT_COUNT:
            raise RuntimeError(
                f"controller returned {len(values)} joints, expected {spec.JOINT_COUNT}")
        return values

    def _ensure_low_level(self):
        """Make sure `LowController` is initialised, or say why it cannot be."""
        if self._low_ctrl is not None:
            return None
        try:
            LowController, MotorCmd = _load_low_level()
        except Exception as exc:  # noqa: BLE001
            return f"low-level SDK unavailable: {exc}"
        ok, why = _probe_low_level()
        if not ok:
            return why
        try:
            ctrl = LowController.instance()
        except Exception as exc:  # noqa: BLE001
            return f"LowController.instance() failed: {exc}"
        # Bound the in-process init too: without a completion contract, `start`
        # must return well under ~3 s even if this DDS call stalls. A daemon
        # thread with a join timeout keeps the action bounded; a controller
        # that has not reported ready is never stored (the fenced thread may
        # still unwind, but it cannot command motors through this card).
        outcome = {}
        def _do_init():
            try:
                outcome["value"] = ctrl.init()
            except Exception as exc:  # noqa: BLE001
                outcome["error"] = f"LowController.init() failed: {exc}"
        worker = threading.Thread(target=_do_init, daemon=True,
                                  name="lowcontrol_init")
        worker.start()
        worker.join(timeout=_LOW_LEVEL_PROBE_TIMEOUT_S)
        if worker.is_alive():
            return ("LowController.init() did not return within "
                    f"{_LOW_LEVEL_PROBE_TIMEOUT_S}s; controller not ready")
        if "error" in outcome:
            return outcome["error"]
        initialized = outcome.get("value")
        # init() reports failure by returning False as well as by raising.
        # Storing a controller that said "no" would start the 50 Hz loop
        # against an uninitialised SDK — the same as ignoring a probe failure.
        if initialized is False:
            return "LowController.init() returned False; controller not ready"
        self._low_ctrl = ctrl
        self._motor_cmd_cls = MotorCmd
        return None

    def _send(self, commands: list) -> None:
        if not self._send_commands:
            return
        MotorCmd = self._motor_cmd_cls
        payload = []
        for command in commands:
            cmd = MotorCmd()
            cmd.pos = command["pos"]
            cmd.vel = command["vel"]
            cmd.tau = command["tau"]
            cmd.kp = command["kp"]
            cmd.kd = command["kd"]
            cmd.motor_id = command["motor_id"]
            payload.append(cmd)
        self._low_ctrl.set_joint(payload)

    def _send_if_current(self, token, commands: list) -> bool:
        """Send one tick only while this run still owns the motors.

        The lock serialises ticks so two overlapping writes cannot occur, and
        the token/event are re-checked under it immediately before `set_joint`.
        Teardown revokes those flags without taking this lock (a stuck SDK call
        must not hang stop), then joins with a timeout — so no tick can begin a
        new write once stop is requested, and any in-flight write has finished
        (or is fenced) before stop returns.
        """
        # A few tests build a state-only plugin without the full constructor;
        # those have no motors to fence, so a null context keeps them working.
        lock = getattr(self, "_send_lock", None)
        with lock if lock is not None else nullcontext():
            if self._stop_event.is_set() or token is not self._run_token:
                return False
            self._send(commands)
            return True

    # ── perception loop (produces angles, no topic publish) ──────────────────

    def _on_angles(self, msg) -> None:
        """Optional external angle injection (e.g. a recorded DryRun replay).

        The normal path is `_handoff`, called directly by the perception worker
        with an in-process payload. This entry point decodes a ROS String frame
        into the same payload and hands it over, so a previously recorded
        angles stream can still be replayed into the card for DryRun without a
        camera. It is not wired as a subscription by `start`.
        """
        try:
            payload = json.loads(msg.data)
        except Exception:  # noqa: BLE001 - a malformed frame must not kill the loop
            return
        if not isinstance(payload, dict):
            return
        self._handoff(payload)

    def _handoff(self, payload: dict) -> None:
        """Feed one frame's retargeted angles into the control loop in-process.

        This replaces the old `_on_angles` ROS subscription. Only the six
        angles and `tracked` cross the boundary — the same two things the
        actuator consumed from the old angles payload. Everything else
        (depth/degraded/reach) stays in `info.last` for operators.
        """
        targets = spec.targets_from_payload(payload)
        tracked = bool(payload.get("tracked"))
        # AngleBank holds an occluded side's last angles so the payload never
        # jumps to a sentinel. That hold is for display/smoothing only — the
        # actuator must not keep following a pose nobody can see. When the
        # perception pipeline marks which sides it solved this frame, force
        # every unmeasured side to the safe pose. Payloads injected by legacy
        # callers without the marker keep the previous behaviour.
        measured = payload.get("measured_sides")
        if measured is not None:
            measured_set = set(measured)
            for side in ("left", "right"):
                if side not in measured_set:
                    for axis in spec.OBSERVABLE_AXES:
                        key = spec.arm_key(side, axis)
                        targets[key] = spec.ZERO_TARGETS_DEG[key]
        with self._lock:
            self._latest_targets = targets
            self._latest_tracked = tracked
            self._latest_at = time.monotonic()
            if tracked:
                self._ever_tracked = True

    def _worker_loop(self, generation: int, run_token) -> None:
        """Historical name for the perception worker (kept for callers)."""
        return self._perception_loop(generation, run_token)

    def _perception_loop(self, generation: int, run_token) -> None:
        interval = 1.0 / self._rate_hz
        while (not self._stop_event.is_set()
               and generation == self._generation
               and run_token is self._run_token):
            with self._frame_lock:
                jpeg = self._latest_jpeg
                received_at = self._latest_jpeg_at
            if jpeg is None:
                self._stop_event.wait(0.05)
                continue

            if time.monotonic() - received_at > _FRAME_FRESH_S:
                # Camera stalled/disconnected: this JPEG is an old scene.
                self._stale_frames += 1
                if self._stale_frames == 1 or self._stale_frames % 100 == 0:
                    self._node.get_logger().warning(
                        f"upper_body_mimic skipping stale frame "
                        f"({self._stale_frames})")
                self._stop_event.wait(0.05)
                continue
            if self._stale_frames:
                self._node.get_logger().info(
                    f"upper_body_mimic fresh frames resumed after "
                    f"{self._stale_frames} stale")
                self._stale_frames = 0

            started = time.monotonic()
            try:
                self._process(jpeg, received_at, run_token)
            except Exception as exc:  # keep the worker alive; a bad frame is not fatal
                self._frame_failures += 1
                self._last_error = f"{type(exc).__name__}: {exc}"
                if self._frame_failures == 1 or self._frame_failures % 100 == 0:
                    self._node.get_logger().warning(
                        f"upper_body_mimic frame failed ({self._frame_failures}): "
                        f"{self._last_error}")
                # A bad JPEG is recoverable, but a model that cannot load (bad
                # download, corrupted weights) never will. Stop the whole card
                # instead of holding all 21 motors while inference stays dead:
                # that is the same ownership-without-perception hazard the
                # start-time runtime gate exists to prevent.
                engine = getattr(self, "_engine", None)
                if engine is not None and engine.error and not engine.loaded:
                    self._status = "error"
                    self._last_error = (
                        f"pose model failed to load; stopping: {engine.error}")
                    self._node.get_logger().error(self._last_error)
                    self._stop_event.set()
                    break
            else:
                if self._frame_failures:
                    self._node.get_logger().info(
                        f"upper_body_mimic frame recovered after "
                        f"{self._frame_failures} failures")
                    self._frame_failures = 0
            self._last_inference_ms = (time.monotonic() - started) * 1000.0

            elapsed = time.monotonic() - started
            if elapsed < interval and self._stop_event.wait(interval - elapsed):
                break

    def _process(self, jpeg: bytes, received_at: float, run_token) -> None:
        frame = cv2.imdecode(np.frombuffer(jpeg, dtype=np.uint8), cv2.IMREAD_COLOR)
        if frame is None:
            raise ValueError("JPEG decode returned no frame")
        height, width = frame.shape[:2]

        started = time.monotonic()
        persons = self._engine.detect(frame)
        # predict() can take seconds on CPU. stop() may have returned while it
        # ran; do not hand off angles into a run that has been torn down.
        if run_token is not self._run_token or self._stop_event.is_set():
            return
        self._frames += 1
        payload = self._measure(
            persons, width, height, started, time.monotonic() - received_at,
            rgb_received_at=received_at)
        self._last_payload = payload
        # Re-check after _measure (filter + depth read) before handing off.
        if run_token is not self._run_token or self._stop_event.is_set():
            return
        self._handoff(payload)

    def _held_angles(self):
        """Last filtered angles for every side the bank has ever measured."""
        smoothed = self._bank.update(None, time.monotonic())
        held = {}
        for side in ("left", "right"):
            prefix = side[0]
            if all(f"{prefix}_{axis}" in smoothed
                   for axis in ("pitch", "roll", "elbow")):
                held[side] = {
                    "pitch_deg": smoothed[f"{prefix}_pitch"],
                    "roll_deg": smoothed[f"{prefix}_roll"],
                    "elbow_deg": smoothed[f"{prefix}_elbow"],
                }
        return held

    def _measure(self, persons, width, height, started, frame_age_s,
                 rgb_received_at=None):
        """One frame's worth of retargeting, including every reason it may be junk."""

        def _tag(payload, sides):
            # Which sides were actually solved from *this* frame. AngleBank
            # holds the last filtered angles for an occluded side so the
            # payload never jumps to -999, but holding is a display/smoothing
            # decision — the actuator must not keep following a pose nobody
            # can see. `_handoff` uses this list to drive an unmeasured side
            # back to the safe pose instead.
            payload["measured_sides"] = list(sides)
            return payload

        person = track_spec.pick_person(persons, self._min_kp_conf)
        target_id = next(
            (index for index, candidate in enumerate(persons) if candidate is person),
            None)
        if person is None:
            return _tag(track_spec.build_angles_payload(
                tracked=False, person_count=len(persons), target_id=None,
                angles_by_side=self._held_angles(), clamped_by_side=None,
                depth_used=False,
                depth_coverage=0.0, focal_px=self._numeric_focal(),
                latency_ms=(time.monotonic() - started) * 1000.0,
                frame_age_ms=frame_age_s * 1000.0, reach=None,
                **self._signs, degraded="no_person" if not persons else "low_confidence"), [])

        points = track_spec.keypoints_of(person)
        left_ok = track_spec.upper_body_visible(points, _PERSON_LEFT, self._min_kp_conf)
        right_ok = track_spec.upper_body_visible(points, _PERSON_RIGHT, self._min_kp_conf)
        if not left_ok and not right_ok:
            return _tag(track_spec.build_angles_payload(
                tracked=False, person_count=len(persons),
                target_id=target_id,
                angles_by_side=self._held_angles(), clamped_by_side=None,
                depth_used=False,
                depth_coverage=0.0, focal_px=self._numeric_focal(),
                latency_ms=(time.monotonic() - started) * 1000.0,
                frame_age_ms=frame_age_s * 1000.0, reach=None,
                **self._signs, degraded="upper_body_occluded"), [])

        depth_frame, _, _ = self._depth_cache.decode()
        if rgb_received_at is None:
            # Legacy callers (unit tests without a camera timeline): fall back
            # to "recently received" as the only signal available.
            depth_fresh = self._depth_cache.age_s()
            usable_depth = (
                depth_frame is not None
                and depth_fresh is not None
                and depth_fresh <= _DEPTH_FRESH_S)
        else:
            depth_received = self._depth_cache.received_at()
            usable_depth = (
                depth_frame is not None
                and _depth_is_paired(depth_received, rgb_received_at))

        focal_px = self._resolve_focal(points, depth_frame, usable_depth, width, height)
        scene, coverage = self._scene_points(
            points, depth_frame, usable_depth, focal_px, width, height)

        angles_by_side = {}
        clamped_by_side = {}
        for side, needed, (shoulder, elbow, wrist) in (
            ("left", _PERSON_RIGHT,
             (track_spec.R_SHOULDER, track_spec.R_ELBOW, track_spec.R_WRIST)),
            ("right", _PERSON_LEFT,
             (track_spec.L_SHOULDER, track_spec.L_ELBOW, track_spec.L_WRIST)),
        ):
            # Mirror mapping: the person's right arm drives the robot's left.
            if not track_spec.upper_body_visible(points, needed, self._min_kp_conf):
                continue
            trio = (scene[shoulder], scene[elbow], scene[wrist])
            if any(point is None for point in trio):
                continue
            try:
                raw = track_spec.arm_angles(scene[shoulder], scene[elbow], scene[wrist])
            except ValueError:
                continue
            signed = track_spec.apply_signs(raw, **self._signs)
            limited, clamped = track_spec.limit_angles(signed, side)
            angles_by_side[side] = limited
            clamped_by_side[side] = clamped

        if not angles_by_side:
            return _tag(track_spec.build_angles_payload(
                tracked=False, person_count=len(persons),
                target_id=target_id,
                angles_by_side=self._held_angles(), clamped_by_side=None,
                depth_used=False,
                depth_coverage=coverage, focal_px=focal_px,
                latency_ms=(time.monotonic() - started) * 1000.0,
                frame_age_ms=frame_age_s * 1000.0, reach=None,
                **self._signs, degraded="degenerate_projection"), [])

        smoothed = self._bank.update(angles_by_side, time.monotonic())
        angles_out = {}
        for side in ("left", "right"):
            prefix = side[0]
            if all(f"{prefix}_{axis}" in smoothed
                   for axis in ("pitch", "roll", "elbow")):
                angles_out[side] = {
                    "pitch_deg": smoothed[f"{prefix}_pitch"],
                    "roll_deg": smoothed[f"{prefix}_roll"],
                    "elbow_deg": smoothed[f"{prefix}_elbow"],
                }

        reach = None
        reach_trio = (scene[track_spec.R_SHOULDER], scene[track_spec.R_ELBOW],
                      scene[track_spec.R_WRIST])
        if (track_spec.upper_body_visible(points, _PERSON_RIGHT, self._min_kp_conf)
                and not any(point is None for point in reach_trio)):
            reach = track_spec.reach_indicator(*reach_trio)

        degraded = ""
        if not usable_depth:
            degraded = ("depth_stale" if depth_frame is not None else "no_depth_flat_plane")
        elif coverage < 1.0:
            degraded = "partial_depth"
        elif len(angles_by_side) < 2:
            degraded = "one_arm_only"

        return _tag(track_spec.build_angles_payload(
            tracked=True, person_count=len(persons),
            target_id=target_id,
            angles_by_side=angles_out, clamped_by_side=clamped_by_side,
            depth_used=bool(usable_depth), depth_coverage=coverage,
            focal_px=focal_px,
            latency_ms=(time.monotonic() - started) * 1000.0,
            frame_age_ms=frame_age_s * 1000.0, reach=reach,
            **self._signs, degraded=degraded), angles_by_side.keys())

    # ── Depth helpers ────────────────────────────────────────────────────────

    def _numeric_focal(self):
        try:
            return float(self._focal_setting)
        except (TypeError, ValueError):
            return _DEFAULT_FOCAL_PX

    def _resolve_focal(self, points, depth_frame, usable_depth, width, height):
        if str(self._focal_setting).strip().lower() != "auto":
            return self._numeric_focal()
        if not usable_depth:
            return _DEFAULT_FOCAL_PX
        if not track_spec.upper_body_visible(
                points, (track_spec.L_SHOULDER, track_spec.R_SHOULDER),
                self._min_kp_conf):
            return _DEFAULT_FOCAL_PX
        depth = track_spec.median([
            self._sample_depth(depth_frame, points[track_spec.L_SHOULDER]),
            self._sample_depth(depth_frame, points[track_spec.R_SHOULDER]),
        ])
        if depth is None:
            return _DEFAULT_FOCAL_PX
        left, right = points[track_spec.L_SHOULDER], points[track_spec.R_SHOULDER]
        shoulder_px = ((left[0] - right[0]) ** 2 + (left[1] - right[1]) ** 2) ** 0.5
        focal = track_spec.estimate_focal_px(shoulder_px, depth)
        if focal is None:
            return _DEFAULT_FOCAL_PX
        return track_spec.clamp(focal, 200.0, 1200.0)

    def _sample_depth(self, depth_frame, point):
        """Median depth in metres around a keypoint, or `None` when no echo landed."""
        if depth_frame is None:
            return None
        u = int(round(point[0]))
        v = int(round(point[1]))
        height, width = depth_frame.shape[:2]
        half = _DEPTH_PATCH // 2
        u0, u1 = max(0, u - half), min(width, u + half + 1)
        v0, v1 = max(0, v - half), min(height, v + half + 1)
        if u1 <= u0 or v1 <= v0:
            return None
        patch = depth_frame[v0:v1, u0:u1]
        values = (patch.astype(np.float32) / 1000.0).ravel().tolist()
        return track_spec.median(values)

    def _scene_points(self, points, depth_frame, usable_depth, focal_px, width, height):
        """Keypoints → body-frame points, with the fallbacks made explicit."""
        count = len(points)
        scene = [None] * count

        def flat(x, y):
            return track_spec.backproject(x, y, focal_px, focal_px, width, height)

        if not usable_depth:
            for index in range(count):
                x, y, _ = points[index]
                scene[index] = flat(x, y)
            return scene, 0.0

        sampled = [self._sample_depth(depth_frame, point) for point in points]
        resolved = sum(1 for value in sampled if value)
        fallback = track_spec.median(sampled)
        for index in range(count):
            x, y, _ = points[index]
            depth = sampled[index] or fallback
            scene[index] = (
                track_spec.backproject(x, y, depth, focal_px, width, height)
                if depth else flat(x, y))
        coverage = resolved / float(count) if count else 0.0
        return scene, coverage

    # ── control loop ─────────────────────────────────────────────────────────

    def _control_loop(self, token) -> None:
        period = 1.0 / self._control_hz
        next_at = time.monotonic()
        log = self._node.get_logger()

        while not self._stop_event.is_set() and token is self._run_token:
            # Workmode is re-read every tick, not just at start. Leaving 2 — a
            # fall, a motor fault, an operator pressing estop — is a latched
            # intervention: stop writing rather than override the robot.
            mode = self._read_workmode()
            if mode != _WALKING_WORKMODE:
                self._last_error = (
                    f"workmode left 2 (now {mode}); stopped commanding"
                    if mode is not None else "workmode unreadable; stopped commanding")
                self._status = "error"
                self._stop_event.set()
                log.error(f"upper_body_mimic stopped: {self._last_error}")
                break

            # A chassis card can be started after this one. Re-check ownership
            # every tick, not only at start.
            conflict = self._chassis_conflict()
            if conflict:
                self._last_error = conflict
                self._status = "error"
                self._stop_event.set()
                log.error(f"upper_body_mimic stopped: {conflict}")
                break

            now = time.monotonic()
            with self._lock:
                targets = dict(self._latest_targets)
                tracked = self._latest_tracked
                last_at = self._latest_at
                ever_tracked = self._ever_tracked

            # Low confidence (`tracked=false`) and a stale stream are the same
            # state: return to the safe pose. Never keep the last human command.
            # Before the first tracked frame there is nothing to return from:
            # hold the pose the card started in until mirroring has begun.
            lost = (not tracked) or (last_at == 0.0) or \
                   (now - last_at > self._lost_timeout_s)
            if lost and ever_tracked:
                desired = spec.clamp_targets(spec.safe_pose_deg(), self._margin_deg)
            elif lost:
                desired = dict(self._commanded_deg)
            else:
                desired = spec.clamp_targets(targets, self._margin_deg)

            self._commanded_deg, self._velocity_deg_s = spec.accel_limited_targets(
                self._commanded_deg, self._velocity_deg_s, desired, period,
                self._max_velocity_deg_s, self._max_acceleration_deg_s2)

            try:
                measured = self._measured_rad()
                commands = spec.build_joint_commands(
                    measured, self._commanded_deg,
                    keep_kp=self._keep_kp, keep_kd=self._keep_kd,
                    arm_kp=self._arm_kp, arm_kd=self._arm_kd,
                )
                # Fence immediately before the only call that moves the robot.
                # The check and the send are one atomic section against
                # teardown, so a stop cannot slip in between them.
                if not self._send_if_current(token, commands):
                    break
            except Exception as exc:  # noqa: BLE001 - stop rather than keep writing
                self._last_error = f"{type(exc).__name__}: {exc}"
                self._status = "error"
                self._stop_event.set()
                log.error(f"upper_body_mimic stopped: {self._last_error}")
                break

            self._lost = lost
            self._ticks += 1

            next_at += period
            delay = next_at - time.monotonic()
            if delay > 0:
                self._stop_event.wait(delay)
            else:
                next_at = time.monotonic()

    def _teardown(self) -> bool:
        """Stop both workers; True only once both have really exited.

        Clearing the token before the joins makes an in-flight tick or predict
        unable to act. If a worker is stuck inside an SDK call the join can time
        out, and the caller must not be told "idle" while that call may still
        return and write: that is why the result is reported instead of assumed.
        """
        # Publish cancellation WITHOUT taking the send lock. `_send_if_current`
        # holds that lock across a potentially blocking `set_joint()`; waiting
        # for it here would hang `stop()` (and an interrupt takeover) behind a
        # stuck SDK call. The token/event are atomic flags, so revoking them
        # lock-free is safe; the control loop re-checks them under the send
        # lock before every write, so no tick can start a new command after
        # this point. A tick already sending is fenced by the token on return.
        self._run_token = None
        self._stop_event.set()
        workers = [w for w in (getattr(self, "_control_worker", None),
                               getattr(self, "_perception_worker", None))
                   if w is not None]
        stopped = True
        for worker in workers:
            if worker.is_alive():
                # Perception may be inside a multi-second YOLO predict(); give
                # it longer than the control loop, but both are fenced on the
                # token.
                worker.join(timeout=3.0)
                stopped = stopped and not worker.is_alive()
        # Only drop the references once join confirms the threads are gone.
        # Clearing them before the join made is_driving() false while a
        # set_joint() was still in flight, letting another card take the
        # motors mid-write. Until here `is_driving()` must keep reporting the
        # ownership that loco_servo / explicit actions rely on.
        if stopped:
            self._control_worker = None
            self._perception_worker = None

        for attr in ("_color_sub", "_depth_sub"):
            sub = getattr(self, attr)
            if sub is not None:
                try:
                    self._node.destroy_subscription(sub)
                except Exception:  # noqa: BLE001
                    pass
                setattr(self, attr, None)

        # Drop every frame/angle from the old run. A new start() creates its
        # workers before the first new callback can land, so without this a
        # stop→start would reuse the previous run's scene and targets.
        with self._frame_lock:
            self._latest_jpeg = None
            self._latest_jpeg_at = 0.0
        self._depth_cache = _DepthCache()
        self._bank.reset()
        lock = getattr(self, "_lock", None)
        if lock is not None:
            with lock:
                self._latest_targets = dict(spec.ZERO_TARGETS_DEG)
                self._latest_tracked = False
                self._latest_at = 0.0
        self._status = "idle" if stopped else "stopping"
        return stopped
