#!/usr/bin/env python3
"""AgiBot A3 (AimDK v3.2) adaptation layer.

Unlike X2, the A3's control surface is NOT a ROS 2 service package: AimDK v3.2 exposes
HTTP JSON RPC endpoints split across three compute units (§7 of the dev guide) plus ROS 2
topics for streaming/commands. So this driver is a requests-based RPC client for
control/query, plus rclpy topic mirroring for sensor streams, on top of the same
`common/vendor_runtime.py` bundle/MCP skeleton as `agibot/AimDK_X2`.

Compute-unit layout (fixed internal IPs, dev guide §3.2):
  - HDU 10.42.10.10 — :59301 TTS/AgentControl, :56666 HalAudio mic source/volume,
    :51049 ResourceService
  - ADU 10.42.10.11 — :50807 Mapping/Localization/Topo, :53176 PncService navigation,
    :50583 SLAM relocalization
  - MDU 10.42.10.12 — :56322 MotionControlAction/MotionService, :56444 MotionCommand,
The driver container must run on a third-party compute unit, never on the MDU.

Protobuf-carrier topics use ros2_plugin_proto/msg/RosMsgWrapper (serialization_type
"pb", payload in .data) and need the a3_aimdk wheel's aimdk.protocol_pb2 to encode.
Plain-ROS topics (sensor_msgs JointState/Image/PointCloud2/Imu) are mirrored directly
like on X2.
"""

from __future__ import annotations

import base64
import json
import math
import os
import re
import sqlite3
import struct
import threading
import time
import queue
from concurrent.futures import ThreadPoolExecutor
from contextlib import closing
from dataclasses import dataclass
import zlib
import atexit
import xml.etree.ElementTree as ET
from array import array
from dataclasses import dataclass
from datetime import datetime, timezone
from io import BytesIO
from pathlib import Path
from uuid import uuid4

from common.vendor_runtime import action_schema, jsonable, tool
try:
    from .domain_bridge import BridgePublisher, CoreBridge
    from .skill_state import TOPIC as SKILL_STATE_TOPIC, SkillStateSubscriber
    from . import cameras as a3_cameras
    from . import face_play as a3_face
except ImportError:  # main.py loads this module as a top-level file in the image
    from domain_bridge import BridgePublisher, CoreBridge
    from skill_state import TOPIC as SKILL_STATE_TOPIC, SkillStateSubscriber
    import cameras as a3_cameras
    import face_play as a3_face


def _core_topic(namespace: str, suffix: str) -> str:
    """Build a core-domain topic without duplicating the configured namespace."""
    return f"/{namespace.strip('/')}/{suffix.lstrip('/')}"


def _flatten_json(value, prefix, output):
    """Flatten ROS JSON objects into scalar dashboard fields."""
    if isinstance(value, dict):
        for key, item in value.items():
            _flatten_json(item, f"{prefix}_{key}" if prefix else str(key), output)
    elif isinstance(value, (list, tuple)):
        for index, item in enumerate(value):
            _flatten_json(item, f"{prefix}_{index}", output)
    else:
        output[prefix] = value


def _flatten_joint_group(group, prefix, output):
    if not isinstance(group, dict):
        return
    names = group.get("name") or []
    fields = {field: group.get(field) or [] for field in ("position", "velocity", "effort")}
    for index, name in enumerate(names):
        safe_name = str(name).replace("/", "_")
        for field, values in fields.items():
            if index < len(values):
                output[f"{prefix}_{safe_name}_{field}"] = values[index]
    for field, item in group.items():
        if field not in ("name", "position", "velocity", "effort"):
            _flatten_json(item, f"{prefix}_{field}", output)


def _imu_quaternion(value):
    """Return a valid normalized IMU orientation, or ``None``.

    ``sensor_msgs/Imu`` reserves orientation_covariance[0] == -1 for an
    unavailable orientation.  The A3 HAL still places an identity quaternion
    in that field on some firmware, which makes a lying robot render upright.
    """
    if not isinstance(value, dict):
        return None
    covariance = value.get("orientation_covariance")
    try:
        if isinstance(covariance, (list, tuple)) and covariance and float(covariance[0]) < 0:
            return None
        orientation = value.get("orientation") or {}
        candidate = [float(orientation[key]) for key in ("w", "x", "y", "z")]
        norm = math.sqrt(sum(component * component for component in candidate))
    except (KeyError, TypeError, ValueError):
        return None
    if not all(math.isfinite(component) for component in candidate) or norm <= 1e-6:
        return None
    return [component / norm for component in candidate]


def _acp_notify(action_id: str, status: str, result: dict, tool: str = ""):
    """POST action completion to Agent Core (module-level ACP helper)."""
    import urllib.request as _urllib
    import ssl as _ssl
    import os as _os

    if tool == "loco" and "measured_angle_deg" in result:
        print(f"[loco] {action_id} {status} {json.dumps(result, ensure_ascii=False)}", flush=True)
    agent_core_url = _os.environ.get("AGENT_CORE_URL", "https://localhost:15678")
    ctx = _ssl.create_default_context()
    ctx.check_hostname = False
    ctx.verify_mode = _ssl.CERT_NONE
    payload = json.dumps({
        "action_id": action_id,
        "status": status,
        "result": result,
        "tool": tool,
        "ts": time.time(),
    }).encode()
    if tool == "tts":
        print(f"[TTS] ACP sending action_id={action_id} trace_id={result.get('trace_id')} "
              f"status={status} last_status={result.get('last_status')!r} "
              f"observed_playing={result.get('observed_playing')} "
              f"reason={result.get('completion_source') or result.get('reason') or result.get('error')!r}",
              flush=True)
    try:
        req = _urllib.Request(
            f"{agent_core_url}/api/acp/complete",
            data=payload,
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        with _urllib.urlopen(req, timeout=5, context=ctx) as response:
            if tool == "tts":
                print(f"[TTS] ACP response action_id={action_id} status={status} "
                      f"http_status={response.status}", flush=True)
    except Exception as e:
        import sys
        print(f"[ACP] callback failed for {action_id}: {e}", file=sys.stderr, flush=True)


_hook_queue: queue.Queue = queue.Queue()


def _hook_sender():
    import urllib.request as _urllib
    import ssl as _ssl

    ctx = _ssl.create_default_context()
    ctx.check_hostname = False
    ctx.verify_mode = _ssl.CERT_NONE
    url = os.environ.get("AGENT_CORE_URL", "https://localhost:15678") + "/api/hooks/fire"
    while True:
        body = _hook_queue.get()
        try:
            req = _urllib.Request(url, data=json.dumps(body).encode(),
                                  headers={"Content-Type": "application/json"}, method="POST")
            _urllib.urlopen(req, timeout=2, context=ctx).close()
        except Exception as e:
            print(f"[hooks] {body['hook']} failed: {e}", flush=True)


def _fire_hook(hook: str, params: dict | None = None):
    """Fire an Agent Core hook (POST /api/hooks/fire), as perception's TTS does.

    Non-blocking; one sender thread keeps hooks in the order they were raised, so a
    speak replacing another delivers the old one's on_idle before the new on_speaking.
    """
    _hook_queue.put({"hook": hook, "params": params or {}})


threading.Thread(target=_hook_sender, name="agent-core-hooks", daemon=True).start()


def _tts_notify(action_id: str, status: str, result: dict):
    """Settle a tts action; a finished speak also fires on_idle with ``after_speech``
    (lets face_play tell the end of speech from the end of the agent's turn)."""
    _acp_notify(action_id, status, result, "tts")
    if action_id.startswith("tts_speak_"):
        _fire_hook("on_idle", {"after_speech": True})


# ---------------------------------------------------------------------------
# Vendor constants (AimDK v3.2 dev guide §7 — values taken verbatim from the docs)
# ---------------------------------------------------------------------------

# motion_play duration ceiling: below the 600 s x-completion timeout declared in
# MotionPlayPlugin.get_tool, leaving time for the RPCs and the ACP callback.
MOTION_PLAY_MAX_DURATION_MS = 590_000

# 14 fixed arm joints (docs §7.1.4) — order matters, matches arm_joint_state.name.
ARM_JOINTS = {
    side: [f"{side}_{part}_joint" for part in (
        "shoulder_pitch", "shoulder_roll", "shoulder_yaw",
        "elbow", "wrist_roll", "wrist_pitch", "wrist_yaw",
    )]
    for side in ("left", "right")
}

# Arm joint position limits in rad (docs §7.1.4 table; left/right shoulder_roll mirror).
# Keys are joint-name suffixes: `<side>_<part>_joint` matches by stripping the side prefix.
ARM_JOINT_LIMITS = {
    "shoulder_pitch": (-2.87979, 2.87979),
    "shoulder_roll": (-2.79253, 2.79253),  # placeholder; per-side values below override
    "shoulder_yaw": (-2.79253, 2.79253),
    "elbow": (-0.95993, 1.74533),
    "wrist_roll": (-2.79253, 2.79253),
    "wrist_pitch": (-1.62316, 1.62316),
    "wrist_yaw": (-1.62316, 1.62316),
}
ARM_JOINT_LIMITS["left_shoulder_roll_joint"] = (-0.08727, 2.61799)
ARM_JOINT_LIMITS["right_shoulder_roll_joint"] = (-2.61799, 0.08727)


def _joint_limit(name, limits):
    """Look up a limit by full joint name, falling back to the side-less suffix."""
    if name in limits:
        return limits[name]
    stripped = name.split("_", 1)[1] if name.startswith(("left_", "right_")) else name
    stripped = stripped[:-len("_joint")] if stripped.endswith("_joint") else stripped
    return limits[stripped]


def _check_joint_limits(joints: dict, limits: dict):
    for name, value in joints.items():
        low, high = _joint_limit(name, limits)
        _clamp(value, low, high, name)
ARM_COMMAND_RATE_HZ = 100.0          # docs: 100 Hz, gap <= 30 ms
ARM_MAX_VELOCITY = 4.0               # docs: joint velocity must be <= 4 rad/s

# Waist (docs §7.1.7): pitch/yaw in rad, height in m.
WAIST_LIMITS = {
    "waist_pitch": (-1.6, 1.6),
    "waist_yaw": (-1.6, 1.6),
    "waist_height": (-0.3, 0.0),
}

# Neck (docs §7.1.6): yaw/pitch in rad.
NECK_LIMITS = {
    "head_yaw_joint": (-1.04720, 1.04720),
    "head_pitch_joint": (-0.43633, 0.26180),
}
NECK_JOINTS = ("head_yaw_joint", "head_pitch_joint")

# Hand (docs §7.1.5): command position 0 (open) .. 2000 (closed); state 0..4096.
HAND_COMMAND_MAX = 2000
HAND_O10_MAX = 4096
HAND_TYPES = {"AgiHand": "agi_hand", "O10Hand": "o10_hand"}
# O10Hand raw poses, one value per channel in the order the hand reports on
# /motion/control/hand_joint_state (thumb rotation/wiggles/bent, index
# wiggles/bent, middle bent, ring wiggles/bent, pinky wiggles/bent).  The
# channels do not share a direction, so "open" and "close" are poses, not
# 0 and the maximum.  Right hand: open_positions / close_positions of the
# vendor grasp policy (/opt/agibot/config/humanoid_policy/aruco_pnc_grasp/
# shared.json).  The four wiggles channels run the other way on the left hand:
# mirrored, the right close pose matches the vendor left_hold_positions.
O10_HAND_POSES = {"right": {"open": (4000, 4000, 3000, 0, 3766, 3766, 0, 3706, 4095, 3730),
                            "close": (4000, 4000, 0, 0, 0, 0, 0, 0, 4095, 0)}}
O10_HAND_POSES["left"] = {name: tuple(4095 - v if i in (1, 3, 6, 8) else v for i, v in enumerate(pose))
                          for name, pose in O10_HAND_POSES["right"].items()}

# A3's O10Hand state is ten encoder channels per side. The channel order is
# from the official A3/O10 URDF; position counts are mapped through each
# calibrated joint's limits before entering the radian-valued skeleton.
HAND_SKELETON_JOINTS = {
    "left": (
        "L_thumb_roll_joint", "L_thumb_abad_joint", "L_thumb_mcp_joint",
        "L_index_abad_joint", "L_index_pip_joint", "L_middle_pip_joint",
        "L_ring_abad_joint", "L_ring_pip_joint", "L_pinky_abad_joint",
        "L_pinky_pip_joint",
    ),
    "right": (
        "R_thumb_roll_joint", "R_thumb_abad_joint", "R_thumb_mcp_joint",
        "R_index_abad_joint", "R_index_pip_joint", "R_middle_pip_joint",
        "R_ring_abad_joint", "R_ring_pip_joint", "R_pinky_abad_joint",
        "R_pinky_pip_joint",
    ),
}
HAND_STATE_COUNT_MAX = 4096
HAND_JOINT_LIMITS = {
    "L_thumb_roll_joint": (-1.1213740444063567, 0.029670597283903602),
    "L_thumb_abad_joint": (-0.04537856055185257, 1.642354826126664),
    "L_thumb_mcp_joint": (-0.8415977653116657, 0.0),
    "L_index_abad_joint": (0.0, 0.16406094968746698),
    "L_index_pip_joint": (0.0, 1.4835298641951802),
    "L_middle_pip_joint": (0.0, 1.4835298641951802),
    "L_ring_abad_joint": (-0.16929693744344995, 0.0),
    "L_ring_pip_joint": (0.0, 1.4835298641951802),
    "L_pinky_abad_joint": (-0.1850049007113989, 0.0),
    "L_pinky_pip_joint": (0.0, 1.4835298641951802),
    "R_thumb_roll_joint": (-0.029670597283903602, 1.1213740444063567),
    "R_thumb_abad_joint": (-1.642354826126664, 0.04537856055185257),
    "R_thumb_mcp_joint": (0.0, 0.8415977653116657),
    "R_index_abad_joint": (-0.16406094968746698, 0.0),
    "R_index_pip_joint": (0.0, 1.4835298641951802),
    "R_middle_pip_joint": (0.0, 1.4835298641951802),
    "R_ring_abad_joint": (0.0, 0.16929693744344995),
    "R_ring_pip_joint": (0.0, 1.4835298641951802),
    "R_pinky_abad_joint": (0.0, 0.1850049007113989),
    "R_pinky_pip_joint": (0.0, 1.4835298641951802),
}
HAND_INVERTED_COUNT_JOINTS = {
    "L_thumb_abad_joint", "R_thumb_abad_joint",
    "L_index_pip_joint", "L_middle_pip_joint",
    "L_ring_pip_joint", "L_pinky_pip_joint",
    "R_thumb_mcp_joint", "R_index_pip_joint", "R_middle_pip_joint",
    "R_ring_pip_joint", "R_pinky_pip_joint",
}
HAND_MIMIC_JOINTS = {
    "L_thumb_pip_joint": ("L_thumb_mcp_joint", 1.33),
    "L_thumb_dip_joint": ("L_thumb_mcp_joint", 1.3),
    "L_index_dip_joint": ("L_index_pip_joint", 1.097),
    "L_middle_dip_joint": ("L_middle_pip_joint", 1.097),
    "L_ring_dip_joint": ("L_ring_pip_joint", 1.097),
    "L_pinky_dip_joint": ("L_pinky_pip_joint", 1.097),
    "R_thumb_pip_joint": ("R_thumb_mcp_joint", 1.33),
    "R_thumb_dip_joint": ("R_thumb_mcp_joint", 1.3),
    "R_index_dip_joint": ("R_index_pip_joint", 1.097),
    "R_middle_dip_joint": ("R_middle_pip_joint", 1.097),
    "R_ring_dip_joint": ("R_ring_pip_joint", 1.097),
    "R_pinky_dip_joint": ("R_pinky_pip_joint", 1.097),
}
HAND_JOINT_ALIASES = {
    "left_thumb_roration_0": "L_thumb_roll_joint",
    "left_thumb_rotation_0": "L_thumb_roll_joint",
    "left_thumb_wiggles_1": "L_thumb_abad_joint",
    "left_thumb_bent_2": "L_thumb_mcp_joint",
    "left_index_wiggles_0": "L_index_abad_joint",
    "left_index_bent_1": "L_index_pip_joint",
    "left_middle_bent": "L_middle_pip_joint",
    "left_ring_wiggles_0": "L_ring_abad_joint",
    "left_ring_bent_1": "L_ring_pip_joint",
    "left_pinky_wiggles_0": "L_pinky_abad_joint",
    "left_pinky_bent_1": "L_pinky_pip_joint",
    "right_thumb_roration_0": "R_thumb_roll_joint",
    "right_thumb_rotation_0": "R_thumb_roll_joint",
    "right_thumb_wiggles_1": "R_thumb_abad_joint",
    "right_thumb_bent_2": "R_thumb_mcp_joint",
    "right_index_wiggles_0": "R_index_abad_joint",
    "right_index_bent_1": "R_index_pip_joint",
    "right_middle_bent": "R_middle_pip_joint",
    "right_ring_wiggles_0": "R_ring_abad_joint",
    "right_ring_bent_1": "R_ring_pip_joint",
    "right_pinky_wiggles_0": "R_pinky_abad_joint",
    "right_pinky_bent_1": "R_pinky_pip_joint",
}

MIC_SOURCES = {"mic": 0, "ext_mic": 1}

# TTS priority levels (docs §7.2.1 PlayTTS): INTERACTION_L6 is the documented example.
TTS_PRIORITY_LEVELS = {"background": "BACKGROUND_L1", "service": "SERVICE_L2", "interaction": "INTERACTION_L6"}
TTS_MAX_TEXT_BYTES = 1024  # docs: text <= 1024 bytes (~200 chars)
# Normalized playback states, also used by the flat status response.
TTS_AUDIO_PLAYING, TTS_AUDIO_DONE, TTS_AUDIO_ERROR, TTS_AUDIO_STOPPED = 1, 2, 3, 4
# AimDK 3.2.0 TTSStatusType in GetTTSStatusResponse.tts_status.
TTS_AUDIO_NOT_IN_QUEUE = 7
TTS_AIMDK_STATES = {
    "2": TTS_AUDIO_PLAYING, "ttsstatustype_playing": TTS_AUDIO_PLAYING,
    "3": TTS_AUDIO_DONE, "ttsstatustype_end": TTS_AUDIO_DONE,
    "4": TTS_AUDIO_STOPPED, "ttsstatustype_stop": TTS_AUDIO_STOPPED,
    "5": TTS_AUDIO_ERROR, "ttsstatustype_error": TTS_AUDIO_ERROR,
    "7": TTS_AUDIO_NOT_IN_QUEUE, "ttsstatustype_notinque": TTS_AUDIO_NOT_IN_QUEUE,
}
# TTS 完成契约超时（tianyi2.0 tts speak 同款 180 s）：1024 字节文本播报远短于此，
# 媒体文件播放留出充足裕量；轮询 GetAudioStatus，超时兜底。
TTS_COMPLETION_TIMEOUT_S = 180

# Volume (AimDK §7.2.7): 0-100 scale but >70 risks speaker damage.
VOLUME_HARD_MAX = 70
# Spelling in the shipped AimDK 3.2 VolumeType protobuf enum.
BUILT_IN_SPEAKER = "SPEAKRE_BUILT_IN"

# spatial_map renderer budget (same contract as tianyi2.0/g1 map-view cards):
# canonical binary = struct('<fffBI', x, y, display_yaw, flags=7, n) + xyz points
# + struct('<I', len) + meta JSON, on a core-domain UInt8MultiArray topic.
MAP_MAX_POINTS = 80000        # renderer hard cap
MAP_FLOOR_POINTS = 39000       # traversable (127) cells keep a denser floor layer
MAP_FEATURE_POINTS = 13000    # walls/obstacles stay on a finer grid
MAP_TAG_POINTS = 12000        # leave room for the grid on maps with many waypoints
MAP_TRAJECTORY_POINTS = 400
MAP_LIDAR_POINTS = 8000
MAP_PUBLISH_INTERVAL = 0.35

# Resource types (docs §7.5.1 GetResourceList).
RESOURCE_TYPES = {
    "motion": 1, "emoticon": 2, "audio": 3, "skill": 6, "map": 7, "offring_work": 8,
}
RESOURCE_TYPE_NAMES = {
    "motion": "RESOURCE_TYPE_MOTION", "emoticon": "RESOURCE_TYPE_EMOTICON",
    "audio": "RESOURCE_TYPE_AUDIO", "skill": "RESOURCE_TYPE_SKILL",
    "map": "RESOURCE_TYPE_MAP", "offring_work": "RESOURCE_TYPE_OFFRING_WORK",
}

# Sensor topics (docs §7.6.2 table) — only the practically-useful subset gets cards.
# key -> (robot_topic, format, description)
# Formats must appear in README_dev § "Data Format & Dashboard Rendering": the dashboard
# picks its renderer by exact format match. `image/raw` has no renderer at all (falls
# back to the activity stream — no image shown), so RGB is re-encoded to JPEG and depth
# to zlib-compressed uint16 (both per README_dev's recommended patterns; the raw
# sensor_msgs/Image mirror would also cost 614KB/frame on the depth channel).
# Derived from cameras.STREAMS, the single A3 camera inventory. A3 runtime names
# these <side>_fisheye_camera/rgb. The similarly named head_front_*_camera/image
# paths are documented variants with no publisher on the deployed Ultra unit.
CAMERA_TOPICS = {
    key: (spec["robot_topic"], spec["format"], spec["title"])
    for key, spec in a3_cameras.STREAMS.items()
}
# H265 foxglove CompressedVideo streams exist too, but consumer-side H265 decode support
# is inconsistent — the raw sensor_msgs/Image feeds are mirrored and re-encoded instead
# (JPEG for RGB, zlib uint16 for depth; see _encode_rgb/_encode_depth below).

RESOURCE_DIR = Path(__file__).with_name("resource")


def _a3_urdf_root():
    """Load the A3 model with the calibrated O10 hand kinematics attached."""
    root = ET.parse(RESOURCE_DIR / "a3_ultra.urdf").getroot()
    for element in list(root):
        name = element.get("name", "")
        if element.tag == "link" and (
                "_hand_channel_" in name or name in {
                    "left_thumb_tip", "left_index_tip", "left_middle_tip",
                    "left_ring_tip", "left_pinky_tip", "right_thumb_tip",
                    "right_index_tip", "right_middle_tip", "right_ring_tip",
                    "right_pinky_tip"}):
            root.remove(element)
        elif element.tag == "joint":
            parent = element.find("parent")
            child = element.find("child")
            names = (parent.get("link", "") if parent is not None else "",
                     child.get("link", "") if child is not None else "")
            if (any("_hand_channel_" in link for link in names)
                    or name.endswith("_tip_fixed")):
                root.remove(element)
    hand = ET.parse(RESOURCE_DIR / "a3_o10_hand.urdf").getroot()
    root.extend(list(hand))
    return root


def _skeleton_joint_indices() -> dict[str, int]:
    """Return stable indices for the A3 URDF's kinematic joints.

    The robot also reports sensor mounts and implementation-only fields in
    some JointState groups.  Those must not be assigned arbitrary stream-order
    indices: the canvas uses ``idx`` to look up the URDF joint transform.
    """
    try:
        root = _a3_urdf_root()
    except (OSError, ET.ParseError):
        return {}
    # Keep the original URDF element index.  The canvas model indexes joints
    # using the complete XML order, including fixed joints between actuators.
    return {
        joint.get("name"): index
        for index, joint in enumerate(root.findall("joint"))
        if joint.get("name") and (
            joint.get("type") in {"revolute", "continuous", "prismatic"}
            or "_hand_joint" in (joint.get("name") or "")
        )
    }


# ---------------------------------------------------------------------------
# HTTP JSON RPC layer
# ---------------------------------------------------------------------------

def create_header(control_source: str = "ControlSource_SAFE") -> dict:
    """Request header per the SDK's own S_SetAction.py example (§7.1.2)."""
    now = datetime.now(timezone.utc)
    return {
        "timestamp": {
            "seconds": int(now.timestamp()),
            "nanos": now.microsecond * 1000,
            "ms_since_epoch": int(now.timestamp() * 1000),
        },
        "control_source": control_source,
        "uuid": "",
        "trace_id": "phanthymotus_a3",
        "domin": "",
    }


class RpcError(RuntimeError):
    """The robot RPC failed or returned an unusable response."""

    def __init__(self, message, *, code=None):
        super().__init__(message)
        self.code = str(code) if code is not None else None


class RpcTransportError(RpcError):
    """The HTTP exchange itself failed, so the robot's answer is unknown.

    Separate from a plain `RpcError`, which means the robot answered and
    REJECTED the request. A caller deciding whether a command may already have
    taken effect needs that distinction: a rejection is final, a transport
    failure is not.
    """


class EmptyRpcResponse(RpcTransportError):
    """The HTTP request received a 2xx status with no response body."""


class RpcClient:
    """Thin POST-only JSON RPC client aimed at one compute unit.

    Kept injectable (`transport`) so unit tests can stub the HTTP layer without
    any network, mirroring how X2's tests stub rclpy clients.
    """

    def __init__(self, host: str, timeout: float = 5.0, transport=None):
        self.host = host
        self.timeout = timeout
        self._transport = transport  # callable(url, payload, timeout) -> response dict

    def call(self, service: str, method: str, payload: dict | None = None) -> dict:
        """POST one RPC and return its JSON object, raising `RpcError` otherwise.

        Every unusable-answer shape is classified here, for every service on
        every compute unit -- not per call site. The field report that started
        this (`Expecting value: line 1 column 1`) was `requests`' own JSON
        decoder reacting to an empty 2xx body, and it named neither the URL,
        the status nor the body. The volume write is only where it was noticed
        first: the other thirty RPCs in this driver post to the same vendor
        HTTP layer and fail the same way.
        """
        url = f"http://{self.host}/rpc/aimdk.protocol.{service}/{method}"
        body = payload if payload is not None else {"header": create_header()}
        if self._transport is not None:
            response = self._transport(url, body, self.timeout)
        else:
            import requests
            try:
                reply = requests.post(url, json=body, timeout=self.timeout)
            except requests.RequestException as exc:
                raise RpcTransportError(f"{url}: {exc}") from exc
            context = f"{url}: HTTP {reply.status_code}"
            if not 200 <= reply.status_code < 300:
                raise RpcTransportError(f"{context}, response={reply.text[:160]!r}")
            if not reply.content.strip():
                raise EmptyRpcResponse(f"{context}, empty response")
            try:
                response = reply.json()
            except ValueError as exc:
                raise RpcTransportError(
                    f"{context}, expected JSON, response={reply.text[:160]!r}") from exc
        if not isinstance(response, dict):
            raise RpcTransportError(
                f"{url}: expected a JSON object, got {type(response).__name__}")
        if response.get("header") is not None and not isinstance(response["header"], dict):
            raise RpcTransportError(f"{url}: expected a valid RPC header")
        # Vendor protocol signals failures via header.code — an HTTP 200 with a
        # nonzero code means the robot REJECTED the command. Raising here keeps
        # callers from treating the rejection as success (e.g. motion_play must
        # not arm its completion worker and later report completed for a motion
        # the robot never started).
        if not _header_ok(response):
            header = response.get("header") or {}
            message = header.get("msg") or header.get("message") or ""
            raise RpcError(
                f"{service}/{method} 拒绝请求: header.code={header.get('code')!r}"
                f" msg={message!r}", code=header.get("code"))
        return response


def _header_ok(response: dict) -> bool:
    header = response.get("header") or {}
    return str(header.get("code", "0")) == "0"


def _strip_prefix(value: str, prefix: str) -> str:
    return value[len(prefix):] if isinstance(value, str) and value.startswith(prefix) else value


def _require(condition: bool, message: str):
    if not condition:
        raise ValueError(message)


def _builtin_volume_state(response: dict) -> tuple[int, bool]:
    """Read the built-in speaker state, including protobuf JSON's omitted defaults."""
    state = response.get("data", response)
    if not isinstance(state, dict):
        raise RpcError("GetAudioVolume: expected a speaker state object")
    if error := response.get("error") or state.get("error"):
        raise RpcError(f"GetAudioVolume: {str(error)[:160]}")
    fields = {"audio_volume", "audioVolume", "is_mute", "isMute", "type"}
    # A successful VolumeResponse may contain only its header when all
    # three scalar fields have their protobuf defaults (built-in, 0, false).
    if not fields.intersection(state) and not (
            state.keys() == {"header"} and isinstance(state["header"], dict)):
        raise RpcError("GetAudioVolume: response contains no speaker state")
    speaker = state.get("type", BUILT_IN_SPEAKER)
    if not ((type(speaker) is int and speaker == 0)
            or speaker in (BUILT_IN_SPEAKER, "SPEAKER_BUILT_IN")):
        raise RpcError("GetAudioVolume: response is for a different speaker")
    volume = state.get("audio_volume", state.get("audioVolume", 0))
    muted = state.get("is_mute", state.get("isMute", False))
    if type(volume) is not int or not 0 <= volume <= 100 or type(muted) is not bool:
        raise RpcError("GetAudioVolume: invalid audio_volume or is_mute")
    return volume, muted


def _clamp(value: float, low: float, high: float, label: str) -> float:
    value = float(value)
    if value < low or value > high:
        raise ValueError(f"{label}={value} 超出范围 [{low}, {high}]")
    return value


def _check_joint_limits(joints: dict, limits: dict):
    for name, value in joints.items():
        low, high = _joint_limit(name, limits)
        _clamp(value, low, high, name)


# ---------------------------------------------------------------------------
# Node + topic plumbing
# ---------------------------------------------------------------------------

class _FakeClock:
    """Minimal clock stand-in used when the robot node provides none (tests)."""

    def now(self):
        import datetime as _dt
        return _FakeTime(_dt.datetime.now())


class _FakeTime:
    def __init__(self, when):
        self._when = when

    def to_msg(self):
        stamp = type("Stamp", (), {})()
        stamp.sec = int(self._when.timestamp())
        stamp.nanosec = 0
        return stamp


def _fill_protobuf(message, payload):
    """Recursively fill a protobuf message from a JSON-friendly dict."""
    from google.protobuf.message import Message as _PbMessage

    for key, value in payload.items():
        if value is None:
            continue
        field = getattr(message, key, None)
        if isinstance(value, dict):
            if field is None:
                continue
            _fill_protobuf(field, value)
        elif isinstance(value, list):
            if isinstance(field, _PbMessage):
                for item in value:
                    if isinstance(item, dict):
                        _fill_protobuf(field.add(), item)
                    else:
                        field.append(item)
            elif field is not None:
                try:
                    field.extend(value)
                except TypeError:
                    for item in value:
                        field.append(item)
        else:
            try:
                descriptor = message.DESCRIPTOR.fields_by_name.get(key)
                if descriptor is not None and descriptor.enum_type is not None and isinstance(value, str):
                    enum_value = descriptor.enum_type.values_by_name.get(value)
                    if enum_value is not None:
                        value = enum_value.number
                setattr(message, key, value)
            except (AttributeError, TypeError):
                pass


class A3Nodes:
    """Robot-side ROS 2 node: mirrors sensor topics into the core domain (same pattern
    as X2's AimdkNodes) and owns the command publishers that go straight to the robot."""

    def __init__(self, config, namespace, ros2, rpc: A3Rpc):
        from rclpy.node import Node
        try:
            from rclpy.qos import (QoSProfile, QoSReliabilityPolicy,
                                    QoSDurabilityPolicy, QoSHistoryPolicy,
                                    qos_profile_sensor_data)
        except ImportError:  # lightweight test doubles / older rclpy
            from rclpy.qos import QoSProfile, QoSReliabilityPolicy
            QoSDurabilityPolicy = type("QoSDurabilityPolicy", (), {"VOLATILE": None})
            QoSHistoryPolicy = type("QoSHistoryPolicy", (), {"KEEP_LAST": None})
            qos_profile_sensor_data = QoSProfile(depth=5, reliability=QoSReliabilityPolicy.BEST_EFFORT)
        try:
            from rclpy.callback_groups import ReentrantCallbackGroup, MutuallyExclusiveCallbackGroup
        except ImportError:  # lightweight test doubles / older rclpy
            class ReentrantCallbackGroup:  # noqa: N801
                pass
            class MutuallyExclusiveCallbackGroup:  # noqa: N801
                pass
        from sensor_msgs.msg import Image, Imu, JointState, PointCloud2
        from std_msgs.msg import String, UInt8MultiArray
        try:
            from audio_msgs.msg import AudioCapture, AudioPlayback, AudioChunk
        except ImportError:
            AudioCapture = AudioPlayback = AudioChunk = None

        self.config = config
        self.namespace = namespace
        self.rpc = rpc
        self.robot = Node("agibot_a3_driver_robot", context=ros2.ctx_robot)
        ros2.executor_robot.add_node(self.robot)
        self.media_robot = None
        self._media_ros_executor = None
        self._media_ros_thread = None
        # Requested vs applied generation of the active camera set; see
        # set_active_camera_streams / _apply_camera_subscriptions.
        self._camera_sub_lock = threading.Condition(threading.RLock())
        self._camera_sub_gen = self._camera_sub_done = 0
        try:
            # Keep large Image/PointCloud2 and audio deserialization out of the
            # state/command executor.  A separate node is required: a node
            # cannot be attached to two executors, and a callback group alone
            # does not protect against executor-level starvation or a malformed
            # large sample stopping the shared spin loop.
            import rclpy.executors
            self.media_robot = Node("agibot_a3_media_robot", context=ros2.ctx_robot)
            # One worker per configured media lane (12 camera lanes plus lidar
            # and audio) keeps callbacks independent without creating a dozen
            # DDS participants.  FastDDS performs deserialization before these
            # callbacks, so this complements rather than replaces the larger
            # transport buffers in main.py.
            media_threads = max(16, len(CAMERA_TOPICS) + 4)
            self._media_ros_executor = rclpy.executors.MultiThreadedExecutor(
                context=ros2.ctx_robot, num_threads=media_threads)
            self._media_ros_executor.add_node(self.media_robot)
            self._media_ros_thread = threading.Thread(
                target=self._spin_media, daemon=True,
                name="a3-media-ros-executor")
            self._media_ros_thread.start()
        except Exception as exc:
            # Lightweight test doubles and old rclpy builds do not expose a
            # second executor; production falls back to the main node.
            self.media_robot = None
            self._media_ros_executor = None
            print(f"[media] dedicated executor unavailable: {exc}", flush=True)
        self.core_bridge = None
        if config.get("ros", {}).get("core_bridge", False):
            self.core_bridge = CoreBridge()
            self.core_bridge.start()
            atexit.register(self.core_bridge.stop)
        core_node = None
        if self.core_bridge is None:
            core_node = Node("agibot_a3_driver_core", context=ros2.ctx_core)
            ros2.executor_core.add_node(core_node)

        class _CoreFacade:
            def __init__(self, node, bridge):
                self._node, self._bridge = node, bridge

            def create_publisher(self, msg_type, topic, qos):
                if self._bridge is not None:
                    return BridgePublisher(self._bridge, topic, msg_type)
                return self._node.create_publisher(msg_type, topic, qos)

            def create_subscription(self, msg_type, topic, callback, qos):
                if self._bridge is not None:
                    return self._bridge.subscribe(topic, msg_type, callback, qos)
                return self._node.create_subscription(msg_type, topic, callback, qos)

            def destroy_subscription(self, subscription):
                if self._bridge is not None:
                    return self._bridge.unsubscribe(subscription)
                return self._node.destroy_subscription(subscription)

            def destroy_node(self):
                if self._node is not None:
                    return self._node.destroy_node()

            def __getattr__(self, name):
                if self._node is None:
                    raise AttributeError(name)
                return getattr(self._node, name)

        self.core = _CoreFacade(core_node, self.core_bridge)

        self.lock = threading.RLock()
        self.values = {}
        self._skill_status_received_at = 0.0
        self._skill_state_subscriber = None
        self._json_stream_pubs = {}

        self._String = String
        self._JointState = JointState
        self._Image = Image
        self._AudioCapture = AudioCapture
        self._AudioPlayback = AudioPlayback
        self._AudioChunk = AudioChunk
        self._UInt8MultiArray = UInt8MultiArray
        # Serialize competing canvas starts without blocking HAL recording on RPC.
        self._mic_control = threading.Lock()
        self._mic_users = set()  # canvas instance IDs sharing the selected card
        self._mic_key = None
        self._mic_generation = 0
        self._voice_configured = False
        # Monotonic time of the last capture frame per channel layout. The HDU
        # names no device on /audiohal/audio/capture, so the layout is the only
        # proof that the selected microphone is really there (USB receiver
        # plugged in) — mic_source reads back 1 with nothing connected.
        self._source_seen = {"mic": 0.0, "ext_mic": 0.0}
        self._source_seen_cond = threading.Condition()
        self._source_detect_s = float(config.get("mic_detect_timeout_s", 1.5))
        self._audio_buffers = {"mic": bytearray(), "ext_mic": bytearray()}
        self._audio_lock = threading.Lock()
        self._audio_received = {"mic": 0, "ext_mic": 0}
        self._audio_queues = {"mic": queue.Queue(maxsize=8),
                              "ext_mic": queue.Queue(maxsize=8)}
        self._audio_threads = {}
        self._audio_thread_lock = threading.Lock()
        # In-process taps for consumers that need the same paced PCM without a
        # second DDS subscription (the recorder hit a real-machine discovery
        # gap on /agibot_a3/mic/audio while the camera topic worked).
        self._audio_taps = set()
        self._audio_tap_lock = threading.Lock()

        # A3 HAL media publishers use ROS' sensor-data profile.  Keep this
        # exact profile: a RELIABLE subscriber is incompatible with the
        # robot's BEST_EFFORT writers under CycloneDDS.
        sensor_qos = qos_profile_sensor_data
        self.loco_odometry = None
        if config.get("plugins", {}).get("loco", {}).get("enabled"):
            try:
                from nav_msgs.msg import Odometry
                self.robot.create_subscription(Odometry, "/legged_odometry_node/legged_odometry",
                                               self._on_loco_odometry, sensor_qos)
            except ImportError as exc:
                print(f"[loco] leg odometry unavailable: {exc}", flush=True)
        # The A3 audio publisher is RELIABLE. BEST_EFFORT does not match it in
        # DDS, so the old subscription could be discovered but receive zero
        # samples. Keep camera/lidar on sensor QoS, audio on a reliable profile.
        audio_qos = QoSProfile(depth=10, reliability=getattr(QoSReliabilityPolicy, "RELIABLE",
                                                              QoSReliabilityPolicy.BEST_EFFORT),
                                durability=QoSDurabilityPolicy.VOLATILE)

        self.streams = {}
        self._joint_cache = {}
        self._joint_received = {}
        self._joint_cache_lock = threading.RLock()
        # Joint feedback can be high-rate. Give it a separate mutually
        # exclusive group so it cannot serialize IMU/BMS/estop callbacks on
        # the robot executor's default group.
        self._joint_callback_group = MutuallyExclusiveCallbackGroup()
        self._joint_skeleton_pub = self.core.create_publisher(
            String, _core_topic(namespace, "state/joints"), 5)
        self._joint_state_pub = self.core.create_publisher(
            String, _core_topic(namespace, "state/joint_state"), 5)
        # Publish an explicit unavailable skeleton until real feedback arrives.
        # Filling missing joints with zero would fabricate a standing pose.
        self._publish_joint_streams()
        self._joint_timer = None
        if hasattr(self.robot, "create_timer"):
            self._joint_timer = self.robot.create_timer(0.1, self._publish_joint_streams)
        self._imu_pub = self.core.create_publisher(
            String, _core_topic(namespace, "state/imu"), 5)
        self._media_executor = ThreadPoolExecutor(max_workers=8, thread_name_prefix="a3_media")
        # rclpy's default callback group is mutually exclusive.  A high-rate
        # JointState callback can otherwise occupy the only group while image
        # and PointCloud2 callbacks wait forever, even with a MultiThreadedExecutor.
        # Keep heavyweight media subscriptions in their own re-entrant group.
        self._media_callback_group = ReentrantCallbackGroup()
        # Microphone callbacks must run one at a time, in arrival order: the
        # HAL delivers PCM in bursts, and a re-entrant group lets several
        # executor threads handle one burst concurrently, so the recording
        # tap and the ASR buffer could see chunks out of order.
        self._audio_callback_group = MutuallyExclusiveCallbackGroup()
        self._encode_lock = threading.Lock()
        self._encoding_keys = set()
        self._media_failures = set()
        self._media_received = {}
        self._media_published = {}
        self._media_last_frame = {}
        self._media_errors = {}
        # (width, height) last seen on each published camera topic, keyed like
        # self.streams. Feeds the camera_info declarations.
        self.camera_frame_sizes = {}
        # Native size of each raw frame when this process sees it (local mode).
        self.camera_source_sizes = {}
        # Camera subscriptions exist only while their stream is active. They
        # are created/destroyed on the media spin thread (`_spin_media`).
        self._camera_sub_specs = {}
        self._camera_subs = {}
        defer_cameras = bool(config.get("plugins", {}).get("ext_camera", {}).get("enabled", False))
        # Active camera stream names when gated by ext_camera (None = all active).
        self._active_camera_streams = set() if defer_cameras else None
        self.camera_preview_config = _load_camera_preview_config(config)
        self._stream_errors = {}
        # 快照卡的帧源：两条编码路径（relay 转发 / 容器内重编码）都在发布前
        # 写入，快照卡按「不超过 N 秒」读取。缓存只管被卡片登记过的流，时间戳
        # 与新鲜度都在 latest_frames.py 里，调用方不碰元组形状。
        from latest_frames import LatestFrameCache
        self.latest_frames = LatestFrameCache()
        self.clock = getattr(self.robot, 'get_clock', lambda: _FakeClock())()
        self._wrapper_seq = {}
        self._wrapper_lock = threading.Lock()
        self._jazzy_relay = os.environ.get("A3_JAZZY_RELAY") == "1"
        if self._jazzy_relay:
            _ensure_relay_defaults()

        self.map_cloud_samples = {}
        self._cloud_odometry = None
        self._map_projector = None
        # Projection costs a TF lookup per frame; only spend it while spatial_map runs.
        self.map_cloud_active = False
        if config.get("plugins", {}).get("spatial_map", {}).get("enabled"):
            sensor_node = self.media_robot or self.robot
            if self._jazzy_relay:
                for source in ("depth", "lidar"):
                    sensor_node.create_subscription(
                        UInt8MultiArray, f"/agibot_a3/map_cloud/{source}",
                        lambda msg, key=source: self._accept_map_cloud(key, bytes(msg.data)), sensor_qos)
            else:
                try:
                    from spatial_cloud import MapCloudProjector
                    self._map_projector = MapCloudProjector(sensor_node, self._accept_map_cloud,
                        sensor_qos, os.environ.get("A3_DEPTH_INFO_TOPIC"),
                        lambda: self._cloud_odometry)
                except ImportError as exc:
                    print(f"[spatial_map] map cloud projection unavailable: {exc}", flush=True)

        def mirror(key, msg_type, robot_topic, fmt, qos=None, json_filter=None,
                   re_encode=None):
            core_topic = _core_topic(namespace, key)
            as_json = fmt == "data/json"
            if key == "lidar_cloud":
                core_msg_type = UInt8MultiArray
            elif re_encode is not None or (self._jazzy_relay and key.startswith("camera_")):
                core_msg_type = self._CompressedImage
            elif as_json:
                core_msg_type = String
            else:
                core_msg_type = msg_type
            pub = self.core.create_publisher(core_msg_type, core_topic, 5)
            if as_json:
                self._json_stream_pubs[key] = pub

            def callback(msg):
                if (re_encode is not None or key in ("lidar_cloud", "mic", "ext_mic")
                        or (self._jazzy_relay and key.startswith("camera_"))):
                    count = self._media_received.get(key, 0) + 1
                    self._media_received[key] = count
                    interval = 300 if self._jazzy_relay and key.startswith("camera_") else 1000
                    if count == 1 or count % interval == 0:
                        print(f"[media] received={count} key={key} topic={robot_topic}", flush=True)
                if key in ("arm_state", "hand_state", "neck_state", "waist_state", "leg_state"):
                    with self._joint_cache_lock:
                        self._joint_cache[key] = jsonable(msg)
                        self._joint_received[key] = time.monotonic()
                        self._publish_joint_streams()
                elif key in ("imu_pelvis", "imu_torso"):
                    self._publish_imu_streams(key, jsonable(msg))
                    # The IMU quaternion is the root orientation in the
                    # skeleton contract. Re-emit the aggregate pose whenever
                    # IMU data changes, otherwise the model stays at the
                    # orientation captured when the last joint packet arrived.
                    self._publish_joint_streams()
                elif key in ("battery", "estop"):
                    count = self._media_received.get(key, 0) + 1
                    self._media_received[key] = count
                    if count == 1 or count % 100 == 0:
                        print(f"[state] received={count} key={key} topic={robot_topic}", flush=True)
                if (self._map_projector and self.map_cloud_active
                        and key in ("lidar_cloud", "camera_chest_front_d457_depth")):
                    self._map_projector.observe("lidar" if key == "lidar_cloud" else "depth", msg)
                if key == "lidar_cloud":
                    if self._jazzy_relay:
                        pub.publish(msg)
                    else:
                        packet = self._pointcloud_packet(msg)
                        if packet is not None:
                            output = UInt8MultiArray()
                            output.data = list(packet)
                            pub.publish(output)
                    return
                # Refresh observed dimensions on every frame so mode changes or
                # stream stop/restart update camera_info immediately; the helper
                # only logs when the observed size actually changes.
                if key.startswith("camera_"):
                    self._observe_camera_frame(key, msg)
                    if not self.is_camera_stream_active(key):
                        return
                if self._jazzy_relay and key.startswith("camera_"):
                    try:
                        self.latest_frames.put(key, msg)
                        pub.publish(msg)
                        self._record_media_published(key)
                    except Exception as exc:
                        self._media_errors[key] = f"相机帧转发失败: {exc}"
                        print(f"[media] relay publish failed key={key} topic={robot_topic}: {exc}", flush=True)
                    return
                if re_encode is not None:
                    # JPEG/depth conversion can be slower than the camera
                    # cadence. Never build an unbounded executor backlog: one
                    # frame per camera is in flight, newer frames replace the
                    # next sample naturally at the ROS callback.
                    with self._encode_lock:
                        if key in self._encoding_keys:
                            return
                        future = self._media_executor.submit(
                            self._encode_and_publish, re_encode, msg, pub, robot_topic, key)
                        self._encoding_keys.add(key)
                    # A completed future runs the callback immediately on this thread.
                    future.add_done_callback(
                        lambda _future, stream_key=key: self._clear_encoding(stream_key))
                    return
                if as_json:
                    try:
                        value = json_filter(msg) if json_filter else jsonable(msg)
                    except Exception as exc:
                        count = self._stream_errors.get(key, 0) + 1
                        self._stream_errors[key] = count
                        if count == 1 or count % 100 == 0:
                            print(f"[state] decode failed key={key} topic={robot_topic} "
                                  f"count={count} error={exc}", flush=True)
                        return
                    output = self._String()
                    output.data = json.dumps(value, ensure_ascii=False)
                    pub.publish(output)
                    with self.lock:
                        self.values[key] = value
                else:
                    pub.publish(msg)

            is_relay_camera = self._jazzy_relay and key.startswith("camera_")
            if key in ("arm_state", "hand_state", "neck_state", "waist_state", "leg_state"):
                callback_group = self._joint_callback_group
            else:
                callback_group = self._media_callback_group if (
                    re_encode is not None or key == "lidar_cloud" or is_relay_camera
                ) else None
            kwargs = {"callback_group": callback_group} if callback_group is not None else {}
            subscription_node = self.media_robot if (callback_group is not None and self.media_robot is not None) else self.robot
            if self._jazzy_relay and key == "lidar_cloud":
                msg_type = UInt8MultiArray
                robot_topic = _core_topic(namespace, "lidar_cloud")
            elif self._jazzy_relay and key.startswith("camera_"):
                msg_type = self._CompressedImage
                robot_topic = _core_topic(namespace, key)
            sub_qos = qos or sensor_qos
            if key.startswith("camera_"):
                stream_name = key[len("camera_"):]
                self._camera_sub_specs[stream_name] = (
                    subscription_node, msg_type, robot_topic, callback, sub_qos, kwargs
                )
                if not defer_cameras:
                    try:
                        sub = subscription_node.create_subscription(msg_type, robot_topic, callback, sub_qos, **kwargs)
                    except TypeError:
                        # Test doubles and old rclpy releases may not expose callback_group.
                        sub = subscription_node.create_subscription(msg_type, robot_topic, callback, sub_qos)
                    self._camera_subs[stream_name] = (subscription_node, sub)
            else:
                try:
                    subscription_node.create_subscription(msg_type, robot_topic, callback, sub_qos, **kwargs)
                except TypeError:
                    # Test doubles and old rclpy releases may not expose callback_group.
                    subscription_node.create_subscription(msg_type, robot_topic, callback, sub_qos)
            self.streams[key] = {"robot_topic": robot_topic, "topic": core_topic, "format": fmt}

        self._encode_and_publish = self._encode_and_publish_frame

        self._localization = None
        self._localization_issue = "no_sample"
        self._localization_relay = None
        self._localization_ready = threading.Condition()
        if any(config.get("plugins", {}).get(name, {}).get("enabled")
               for name in ("controlled_spatial", "spatial_map")):
            if self._jazzy_relay and os.environ.get("A3_SLAM_DDS_PROFILE"):
                self._localization_relay = Path("/opt/phanthy-motus/data/a3-relay/localization.json")
            try:
                from nav_msgs.msg import Odometry
            except ImportError:
                print("[state] waypoint recording unavailable: missing nav_msgs", flush=True)
            else:
                self.robot.create_subscription(
                    Odometry, "/slam/localization/odometry", self._on_localization, sensor_qos)

        # -- joint / state streams (plain sensor_msgs types) --
        mirror("arm_state", JointState, "/motion/control/arm_joint_state", "data/json")
        mirror("hand_state", JointState, "/motion/control/hand_joint_state", "data/json")
        mirror("neck_state", JointState, "/motion/control/neck_joint_state", "data/json")
        mirror("waist_state", JointState, "/motion/control/waist_joint_state", "data/json")
        mirror("leg_state", JointState, "/motion/control/leg_joint_state", "data/json")
        mirror("lidar_cloud", PointCloud2, "/hal/neck_middle_livox_lidar/pointcloud", "sensor/pointcloud")
        mirror("imu_pelvis", Imu, "/ros2/body_drive/pelvis_imu/data", "data/json")
        mirror("imu_torso", Imu, "/ros2/body_drive/torso_imu/data", "data/json")

        # -- camera streams, config-selected subset (re-encoded on the fly: RGB → JPEG,
        # depth → zlib uint16, per README_dev § Data Format) --
        camera_cfg = config.get("plugins", {}).get("camera", {})
        selected = camera_cfg.get("streams") or ["head_left_fisheye", "head_right_fisheye", "chest_front_d457_rgb",
                                                 "chest_front_d457_depth"]
        for key in selected:
            topic, fmt, _ = CAMERA_TOPICS[key]
            encoder = self._encode_depth if fmt == "image/depth-zlib" else self._encode_rgb
            mirror(f"camera_{key}", Image, topic, fmt, re_encode=None if self._jazzy_relay else encoder)

        # -- protobuf-carrier streams (RosMsgWrapper) -- decoded with the official
        # AimDK v3.2 generated modules.  There is no ``aimdk.protocol_pb2`` module
        # in the vendor wheel; importing that old aggregate name silently disabled
        # battery/estop on otherwise correctly provisioned robots.
        self._pb = None
        try:
            from aimdk.protocol.hal.bms import hal_bms_channel_pb2
            from aimdk.protocol.hal.state import hal_state_channel_pb2
            self._pb = {
                "bms": hal_bms_channel_pb2.BmsStateChannel,
                "estop": hal_state_channel_pb2.EmergencyStateChannel,
            }
        except (ImportError, AttributeError):
            self._pb = None
        if self._pb is not None:
            try:
                from aimdk.protocol.skill_pilot import skill_pilot_channel_pb2
                self._pb["skill"] = getattr(skill_pilot_channel_pb2, "SkillPilotState", None)
            except (ImportError, AttributeError):
                self._pb["skill"] = None
            try:
                from aimdk.protocol.motion_control.motion import mc_motion_channel_pb2
                self._pb.setdefault("commands", {}).update({
                    "MotionControlLocomotionVelocityChannel":
                        mc_motion_channel_pb2.MotionControlLocomotionVelocityChannel,
                    "MotionControlMoveWaistChannel":
                        mc_motion_channel_pb2.MotionControlMoveWaistChannel,
                })
            except (ImportError, AttributeError):
                pass
        # ProcessedAudioOutput is optional across A3 SDK wheel revisions. It
        # must never disable the independent BMS/emergency decoders.
        if self._pb is not None:
            try:
                from aimdk.protocol.agent import agent_data_pb2
                self._pb["processed_audio"] = agent_data_pb2.ProcessedAudioOutput
            except (ImportError, AttributeError):
                pass
        wrapper_type = self._probe_wrapper_type() if self._pb is not None else None
        if self._pb is not None and wrapper_type is not None:
            bms_topic = "/aima/bms/data/pb_3Aaimdk_2Eprotocol_2EBmsStateChannel"
            estop_topic = "/hal_state/emergency/pb_3Aaimdk_2Eprotocol_2EEmergencyStateChannel"
            # BMS/emergency writers on the robot use the sensor-data
            # (BEST_EFFORT) profile.  Do not force RELIABLE here: DDS treats
            # that as incompatible and the state stream then stays empty.
            mirror("battery", wrapper_type, bms_topic, "data/json",
                   json_filter=self._decode_bms)
            mirror("estop", wrapper_type, estop_topic, "data/json",
                   json_filter=self._decode_emergency)
            print(f"[state] subscribed battery={bms_topic} estop={estop_topic}", flush=True)
        else:
            missing = "a3_aimdk protobuf" if self._pb is None else "ros2_plugin_proto RosMsgWrapper"
            print(f"[state] battery/estop subscriptions unavailable: missing {missing}", flush=True)

        plugins_cfg = config.get("plugins", {})
        if plugins_cfg.get("auto_charging", {}).get("enabled"):
            self._start_skill_state(namespace)

        # BMS and emergency channels are event/state reports, not high-rate
        # sensors.  Republish the latest decoded value once per second so the
        # dashboard stays fresh even when the robot only emits on change.
        if hasattr(self.robot, "create_timer"):
            self._slow_state_timer = self.robot.create_timer(1.0, self._republish_slow_states)

        self.audio_topics = {}
        self._audio_publishers = {}
        self.speaker_subscription = None
        if AudioCapture is not None and AudioPlayback is not None and AudioChunk is not None:
            # HAL switches the physical input on one capture topic.
            topic = "/audiohal/audio/capture"
            for key in ("mic", "ext_mic"):
                core_topic = _core_topic(namespace, f"{key}/audio")
                self._audio_publishers[key] = self.core.create_publisher(AudioChunk, core_topic, 5)
                output = {"topic": core_topic, "format": "audio/pcm-16k"}
                self.audio_topics[key] = {"robot_topic": topic, **output, "topic_out": [output]}
            node = self.media_robot or self.robot
            try:
                node.create_subscription(AudioCapture, topic, self._publish_audio, audio_qos,
                                         callback_group=self._audio_callback_group)
            except TypeError:
                node.create_subscription(AudioCapture, topic, self._publish_audio, audio_qos)

        # -- command publishers (robot domain) --
        self.wrapper_available = self._probe_wrapper_type() is not None
        if self.wrapper_available:
            self.locomotion_pub = self.robot.create_publisher(
                self._wrapper_msg_type, "/motion/control/locomotion_velocity/pb_3Aaimdk_2Eprotocol_2EMotionControlLocomotionVelocityChannel", 10)
            self.waist_pub = self.robot.create_publisher(
                self._wrapper_msg_type, "/motion/control/move_waist/pb_3Aaimdk_2Eprotocol_2EMotionControlMoveWaistChannel", 10)
        else:
            self.locomotion_pub = None
            self.waist_pub = None
            print("[warn] ros2_plugin_proto not importable — loco/waist_control "
                  "command publishers withheld (install the AimDK dev-kit prebuilt)")
        self.arm_command_pub = self.robot.create_publisher(JointState, "/motion/control/arm_joint_command", 10)
        self.neck_command_pub = self.robot.create_publisher(JointState, "/motion/control/neck_joint_command", 10)
        self.hand_command_pub = self.robot.create_publisher(JointState, "/motion/control/hand_joint_command", 10)

    def _accept_map_cloud(self, source, packet):
        import numpy as np

        if len(packet) < 8 or (len(packet) - 8) % 12 or len(packet) > 8 + 12000 * 12:
            return
        stamp, = struct.unpack_from("<d", packet)
        if not math.isfinite(stamp) or abs(stamp - time.time()) > 2:
            return
        points = np.frombuffer(packet, dtype="<f4", offset=8).reshape(-1, 3)
        with self.lock:
            last = self.map_cloud_samples.get(source)
            if last is None or stamp > last[0]:
                self.map_cloud_samples[source] = stamp, points[np.isfinite(points).all(axis=1)]

    def _on_localization(self, msg):
        stamp = msg.header.stamp
        position = msg.pose.pose.position
        q = msg.pose.pose.orientation
        self._cloud_odometry = (time.monotonic(), msg.header.frame_id, stamp.sec, stamp.nanosec,
                                position.x, position.y, q.x, q.y, q.z, q.w, msg.child_frame_id, position.z)
        with self._localization_ready:
            self._accept_localization(time.monotonic(), msg.header.frame_id, stamp.sec,
                                      stamp.nanosec, position.x, position.y, q.x, q.y, q.z, q.w)
            self._localization_ready.notify_all()

    def _accept_localization(self, received_at, frame, sec, nanosec, px, py, qx, qy, qz, qw):
        if self._localization and received_at <= self._localization[0]:
            return
        if frame.lstrip("/") != "map":
            self._localization_issue = "invalid_frame"
            return
        stamp_ns = sec * 10**9 + nanosec
        if abs(time.time() - stamp_ns / 10**9) > 2.0:
            self._localization_issue = "stale_timestamp"
            return
        norm = math.hypot(qx, qy, qz, qw)
        if not all(map(math.isfinite, (px, py, norm))) or norm < 1e-6:
            self._localization_issue = "invalid_pose"
            return
        x, y, z, w = (value / norm for value in (qx, qy, qz, qw))
        yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
        self._localization = received_at, {"position": {"x": px, "y": py}, "angle": yaw}, stamp_ns
        self._localization_issue = "ready"

    def wait_for_localization(self, *, produced_after_ns=None, min_samples=1):
        # Require a sample received after reading the working map.
        started = time.monotonic()
        last_stamp_ns = produced_after_ns if produced_after_ns is not None else -1
        samples = 0
        with self._localization_ready:
            while True:
                if self._localization_relay is not None:
                    try:
                        sample = json.loads(self._localization_relay.read_text(encoding="utf-8"))
                        if started < sample[0] <= time.monotonic():
                            self._accept_localization(*sample[:10])
                    except FileNotFoundError:
                        pass
                    except (OSError, ValueError, TypeError, IndexError, AttributeError):
                        self._localization_issue = "relay_read_error"
                if self._localization and self._localization[0] > started:
                    _, pose, stamp_ns = self._localization
                    if stamp_ns > last_stamp_ns:
                        last_stamp_ns = stamp_ns
                        samples += 1
                        if samples >= min_samples:
                            return pose
                    elif produced_after_ns is not None and stamp_ns <= produced_after_ns:
                        self._localization_issue = "before_relocalization_completion"
                remaining = started + 1.5 - time.monotonic()
                if remaining <= 0:
                    issue = self._localization_issue
                    if issue == "ready":
                        issue = "no_new_sample"
                    raise ValueError(f"未收到实时地图定位数据 ({issue})，请先检查定位与 DDS 配置")
                self._localization_ready.wait(
                    min(0.05, remaining) if self._localization_relay is not None else remaining)

    def _republish_slow_states(self):
        with self.lock:
            values = {key: self.values.get(key) for key in ("battery", "estop")}
        for key, value in values.items():
            pub = self._json_stream_pubs.get(key)
            if pub is None or not value:
                continue
            output = self._String()
            output.data = json.dumps(value, ensure_ascii=False)
            pub.publish(output)

    def _audio_chunk(self, msg):
        out = self._AudioChunk()
        # Match phanthymotus/deploy/ros-base/audio_msgs exactly.  Agent Core
        # resolves audio/pcm-16k to that AudioChunk type, which includes a
        # std_msgs/Header; omitting it gives the bridge a different ROS type
        # hash even though the publisher appears in logs.
        # AudioCapture timestamps describe capture time and can arrive in
        # bursts after a relay backlog.  Reusing them makes the frontend
        # treat freshly published chunks as stale/future audio.  The paced
        # publisher stamps each chunk at publication time instead.
        payload = getattr(msg, "data", None)
        if hasattr(payload, "data"):
            payload = payload.data
        if payload is None:
            payload = getattr(msg, "pcm", None)
        if payload is None:
            payload = getattr(msg, "samples", b"")
        try:
            payload = bytes(payload or b"")
        except (TypeError, ValueError):
            payload = b""
        payload = self._normalize_audio_payload(msg, payload)
        out.format = "audio/pcm-16k"
        out.data = list(payload)
        return out

    @staticmethod
    def _normalize_audio_payload(msg, payload):
        """Convert common HAL PCM formats to the Core mono 16 kHz contract."""
        # AudioCapture.msg defines AudioInfo info and AudioData data; the
        # metadata belongs to info while data contains only the byte sequence.
        info = getattr(msg, "info", None)
        rate = int(getattr(info, "sample_rate", 16000) or 16000)
        info_channels = int(getattr(info, "channels", 0) or 0)
        mic_channels = int(getattr(msg, "mic_channels", 0) or 0)
        ref_channels = int(getattr(msg, "ref_channels", 0) or 0)
        channels = max(1, info_channels, mic_channels + ref_channels)
        # Some SDK builds omit mic_channels but still report the reference
        # channel.  Averaging all channels cancels the true microphone signal.
        selected_channels = max(1, mic_channels or (info_channels - ref_channels) or info_channels or 1)
        sample_format = str(getattr(info, "sample_format", "") or "").upper().replace("-", "_")
        coding_format = str(getattr(info, "coding_format", "") or "").upper().replace("-", "_")
        if sample_format in {"S16_LE", "PCM16", "PCM_16", "SIGNED16"}:
            sample_format = "S16LE"
        if coding_format in {"PCM16", "PCM_16", "PCM_S16_LE"}:
            coding_format = "PCM_S16LE"
        if sample_format not in {"", "S16LE", "PCM_S16LE", "SIGNED_16"}:
            return b""
        if coding_format not in {"", "PCM", "PCM_S16LE", "S16LE"}:
            return b""
        if not payload:
            return b""
        channels = max(1, channels)
        frame_bytes = channels * 2
        payload = payload[:len(payload) - (len(payload) % frame_bytes)]
        if channels > 1:
            import struct
            samples = struct.unpack("<%dh" % (len(payload) // 2), payload)
            mono = [sum(samples[i:i + selected_channels]) // selected_channels
                    for i in range(0, len(samples), channels)]
            payload = struct.pack("<%dh" % len(mono), *mono)
        if rate != 16000 and rate > 0:
            import struct
            samples = struct.unpack("<%dh" % (len(payload) // 2), payload)
            target_count = max(1, round(len(samples) * 16000 / rate))
            resampled = [samples[min(len(samples) - 1,
                                     int(i * rate / 16000))]
                         for i in range(target_count)]
            payload = struct.pack("<%dh" % len(resampled), *resampled)
        return payload

    def _publish_audio(self, msg):
        # HDU hal_audio.yaml: inter_mic has 8 mics + 2 references,
        # outer_mic has 1 mic + 1 reference. Route each frame independently
        # so a microphone switch needs no driver restart.
        mics = getattr(msg, "mic_channels", 0)
        refs = getattr(msg, "ref_channels", 0)
        if not mics and refs:
            mics = getattr(getattr(msg, "info", None), "channels", 0) - refs
        key = "ext_mic" if (mics, refs) == (1, 1) else "mic"
        self._note_source_frame(key)
        publisher = self._audio_publishers[key]
        chunk = self._audio_chunk(msg)
        payload = bytes(getattr(chunk, "data", ()))
        self._queue_audio_payload(publisher, key, payload, self._capture_stamp_ns(msg))

    def _note_source_frame(self, key):
        with self._source_seen_cond:
            self._source_seen[key] = time.monotonic()
            self._source_seen_cond.notify_all()

    def wait_for_source(self, key, since, timeout):
        """True once a capture frame with ``key``'s layout arrives after ``since``."""
        deadline = time.monotonic() + timeout
        with self._source_seen_cond:
            while self._source_seen[key] <= since:
                left = deadline - time.monotonic()
                if left <= 0:
                    return False
                self._source_seen_cond.wait(left)
            return True

    def source_detected(self, key, window=2.0):
        with self._source_seen_cond:
            seen = self._source_seen[key]
        return bool(seen) and time.monotonic() - seen <= window

    @staticmethod
    def _capture_stamp_ns(msg):
        """AudioCapture's capture stamp in nanoseconds, or None when unset.

        The recorder aligns this stream with the camera by capture time, so
        the tap must carry the HAL's stamp -- the local wall clock would put
        audio and video on two different clocks.
        """
        stamps = getattr(msg, "stamps", None)
        if stamps is None:
            return None
        stamp_ns = (int(getattr(stamps, "sec", 0) or 0) * 1_000_000_000
                    + int(getattr(stamps, "nanosec", 0) or 0))
        return stamp_ns or None

    def _publish_processed_audio(self, msg):
        """Decode the documented A3 processed-audio stream by stream_id."""
        message_type = (self._pb or {}).get("processed_audio")
        if message_type is None:
            return
        try:
            decoded = message_type()
            decoded.ParseFromString(self._wrapper_bytes(msg))
            key = {1: "mic", 2: "ext_mic"}.get(int(decoded.stream_id))
            payload = bytes(decoded.audio_data)
        except Exception as exc:
            if "processed_audio" not in self._media_failures:
                self._media_failures.add("processed_audio")
                print(f"[audio] processed audio decode failed: {type(exc).__name__}: {exc}", flush=True)
            return
        publisher = self._audio_publishers.get(key)
        if publisher is not None:
            self._queue_audio_payload(publisher, key, payload)

    def _queue_audio_payload(self, publisher, key, payload, stamp_ns=None):
        """Queue already-normalized mono 16 kHz PCM with bounded latency."""
        if not payload:
            return
        self._audio_received[key] = self._audio_received.get(key, 0) + 1
        if self._audio_received[key] == 1 or self._audio_received[key] % 500 == 0:
            print(f"[audio] received={self._audio_received[key]} key={key} bytes={len(payload)}", flush=True)
        # Recording follows the selected HAL input. Tap before the bounded
        # ASR queue drops samples and keep the camera-aligned capture stamp.
        self._fanout_audio_tap(stamp_ns if stamp_ns is not None else time.time_ns(), payload)
        with self._audio_lock:
            if self._mic_key != key:
                return
            generation = self._mic_generation
            buffer = self._audio_buffers[key]
            buffer.extend(payload)
            # Bound latency to roughly 128 ms; old audio is less useful than
            # dropping it when the consumer is behind.
            if len(buffer) > 4096:
                del buffer[:-4096]
            frames = []
            # The HAL supplies 320 bytes per 10 ms. Agent Core's ASR drops
            # frames below 1024 bytes, so coalesce to 512 mono S16 samples
            # (32 ms) before pacing them downstream.
            frame_bytes = 1024
            while len(buffer) >= frame_bytes:
                frames.append(bytes(buffer[:frame_bytes]))
                del buffer[:frame_bytes]
        q = self._audio_queues[key]
        for frame in frames:
            try:
                q.put_nowait((publisher, frame, generation))
            except queue.Full:
                try:
                    q.get_nowait()
                except queue.Empty:
                    continue
                try:
                    q.put_nowait((publisher, frame, generation))
                except queue.Full:
                    pass
        with self._audio_thread_lock:
            if key not in self._audio_threads:
                self._audio_threads[key] = threading.Thread(
                    target=self._audio_pump, args=(key,), daemon=True,
                    name=f"a3-{key}-pacer")
                self._audio_threads[key].start()

    def _audio_pump(self, key):
        q = self._audio_queues[key]
        next_deadline = time.monotonic()
        while True:
            publisher, data, generation = q.get()
            delay = next_deadline - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            output = self._AudioChunk()
            try:
                # Use the local clock after pacing, not the source capture
                # timestamp, so downstream buffering tracks this stream.
                output.header.stamp = self.clock.now().to_msg()
            except (AttributeError, TypeError):
                pass
            output.format = "audio/pcm-16k"
            output.data = list(data)
            with self._audio_lock:
                if self._mic_key != key or self._mic_generation != generation:
                    continue  # The card stopped while this frame was queued.
                publisher.publish(output)
            # Never catch up by publishing several old frames back-to-back.
            # Once late, restart the real-time clock and discard queued stale
            # frames through the bounded queue instead.
            next_deadline += 0.032
            now = time.monotonic()
            if next_deadline < now - 0.020:
                next_deadline = now

    def register_audio_tap(self):
        """Return a bounded queue of raw captured PCM before card gating and pacing.

        The recorder consumes this in-process stream instead of subscribing to
        the bridge-published topic, which it cannot discover on the real robot.
        """
        tap = queue.Queue(maxsize=256)
        with self._audio_tap_lock:
            self._audio_taps.add(tap)
        return tap

    def unregister_audio_tap(self, tap):
        with self._audio_tap_lock:
            self._audio_taps.discard(tap)

    def _fanout_audio_tap(self, stamp_ns, data):
        with self._audio_tap_lock:
            taps = list(self._audio_taps)
        item = (stamp_ns, bytes(data))
        for tap in taps:
            try:
                tap.put_nowait(item)
            except queue.Full:
                try:
                    tap.get_nowait()
                except queue.Empty:
                    pass
                try:
                    tap.put_nowait(item)
                except queue.Full:
                    pass

    def hand_command_layout(self, hand_type):
        """Use the real channel names and positions reported by the installed hand."""
        with self._joint_cache_lock:
            state = self._joint_cache.get("hand_state") or {}
        live_type = str(state.get("header", {}).get("frame_id", ""))
        selected = live_type if hand_type == "AgiHand" and live_type in HAND_TYPES else hand_type
        names = [str(name) for name in state.get("name", [])]
        values = state.get("position") or []
        current = {n: float(v) for n, v in zip(names, values)} if len(values) == len(names) else {}
        return (selected, [n for n in names if n.startswith("left_")],
                [n for n in names if n.startswith("right_")], current)

    def joint_feedback(self, key):
        """Positions by joint name of one joint-state group and their age in
        seconds (None if that group never arrived)."""
        with self._joint_cache_lock:
            state = self._joint_cache.get(key) or {}
            received = self._joint_received.get(key)
        names, values = state.get("name") or [], state.get("position") or []
        positions = ({str(n): float(v) for n, v in zip(names, values)}
                     if len(names) == len(values) else {})
        return positions, None if received is None else time.monotonic() - received

    @staticmethod
    def _pointcloud_packet(msg):
        """Encode XYZ PointCloud2 as the UInt8MultiArray sensor/pointcloud contract."""
        try:
            import struct
            fields = {field.name: field.offset for field in msg.fields}
            if not all(name in fields for name in ("x", "y", "z")):
                return None
            endian = ">" if msg.is_bigendian else "<"
            points = []
            for row in range(int(msg.height)):
                base = row * int(msg.row_step)
                for col in range(int(msg.width)):
                    offset = base + col * int(msg.point_step)
                    try:
                        points.append((
                            struct.unpack_from(endian + "f", msg.data, offset + fields["x"])[0],
                            struct.unpack_from(endian + "f", msg.data, offset + fields["y"])[0],
                            struct.unpack_from(endian + "f", msg.data, offset + fields["z"])[0]))
                    except struct.error:
                        continue
            # Match phanthymotus' sensor/pointcloud contract.  The consumer
            # caps at 40000 points, while producers should decimate to 20000
            # to keep DDS/Core latency bounded.
            points = points[:20000]
            return struct.pack("<II", 12, len(points)) + b"".join(
                struct.pack("<fff", *point) for point in points)
        except Exception:
            return None

    def _observe_camera_frame(self, key, msg):
        """Record frame sizes for `key`, for the camera_info declaration.

        Relay mode: `msg` is the relay's CompressedImage. The published RGB
        size is read from the JPEG SOF marker. Native sizes come from the
        relay's source-size file instead (see `camera_source_size`).
        Local mode: `msg` is the raw sensor_msgs/Image. Its size is the native
        size, and also the published RGB size, because the local JPEG encoder
        does not resize. Depth is always published at the 640x480 contract and
        needs no observation.
        Never raises. A size that cannot be read keeps the previous value.
        """
        size = None
        try:
            if self._jazzy_relay:
                if not key.endswith("_depth"):
                    size = a3_cameras.jpeg_size(bytes(getattr(msg, "data", b"")[:65536]))
            else:
                width, height = int(msg.width), int(msg.height)
                if width > 0 and height > 0:
                    self.camera_source_sizes[key] = (width, height)
                    if not key.endswith("_depth"):
                        size = (width, height)
        except Exception:
            size = None
        if size is not None:
            if self.camera_frame_sizes.get(key) != size:
                print(f"[media] frame size key={key} size={size[0]}x{size[1]}", flush=True)
            self.camera_frame_sizes[key] = size

    def camera_source_size(self, key):
        """Native (width, height) of the raw HAL frame behind `key`, or None."""
        if self._jazzy_relay:
            size = _relay_source_sizes().get(key[len("camera_"):] if key.startswith("camera_") else key)
            return tuple(size) if size else None
        return self.camera_source_sizes.get(key)

    def set_active_camera_streams(self, stream_names):
        """Subscribe exactly `stream_names` (None = all); stopped streams are released.

        The change is applied on the media spin thread and this call waits for
        it (≤2 s). Destroying a subscription from any other thread races the
        executor: on the A3 it killed the spin thread with InvalidHandle and no
        camera callback ran again. Without a spin thread (tests, fallback node)
        it is applied inline.
        """
        with self._camera_sub_lock:
            self._active_camera_streams = None if stream_names is None else set(stream_names)
            self._camera_sub_gen += 1
            gen, spinner = self._camera_sub_gen, self._media_ros_thread
            if spinner is None or not spinner.is_alive() or spinner is threading.current_thread():
                self._apply_camera_subscriptions()
            elif not self._camera_sub_lock.wait_for(lambda: self._camera_sub_done >= gen, timeout=2.0):
                print("[media] camera subscription change still pending after 2 s", flush=True)

    def _spin_media(self):
        """Media executor loop; the only place camera subscriptions change."""
        executor = self._media_ros_executor
        ok = getattr(getattr(executor, "context", None), "ok", lambda: True)
        while ok():
            try:
                executor.spin_once(timeout_sec=0.05)
            except Exception as exc:
                # A take on a subscription destroyed after dispatch; harmless.
                if type(exc).__name__ != "InvalidHandle":
                    raise
                print(f"[media] dropped callback of a destroyed subscription: {exc}", flush=True)
            self._apply_camera_subscriptions()

    def _apply_camera_subscriptions(self):
        with self._camera_sub_lock:
            if self._camera_sub_done == self._camera_sub_gen:
                return
            names = self._active_camera_streams
            wanted = set(self._camera_sub_specs) if names is None else set(names) & set(self._camera_sub_specs)
            for name in sorted(set(self._camera_subs) - wanted):
                sub_node, sub = self._camera_subs.pop(name)
                self._media_errors.pop(f"camera_{name}", None)
                try:
                    sub_node.destroy_subscription(sub)
                except Exception as exc:
                    print(f"[media] failed to destroy camera subscription key=camera_{name}: {exc}", flush=True)
            for name in sorted(wanted - set(self._camera_subs)):
                sub_node, msg_type, robot_topic, callback, sub_qos, kwargs = self._camera_sub_specs[name]
                try:
                    try:
                        sub = sub_node.create_subscription(msg_type, robot_topic, callback, sub_qos, **kwargs)
                    except TypeError:
                        sub = sub_node.create_subscription(msg_type, robot_topic, callback, sub_qos)
                except Exception as exc:
                    self._media_errors[f"camera_{name}"] = f"相机订阅创建失败: {exc}"
                    print(f"[media] failed to create camera subscription key=camera_{name}: {exc}", flush=True)
                    continue
                self._media_errors.pop(f"camera_{name}", None)
                self._camera_subs[name] = (sub_node, sub)
            self._camera_sub_done = self._camera_sub_gen
            self._camera_sub_lock.notify_all()

    def is_camera_stream_active(self, key):
        """Return whether `key` (e.g. `camera_head_left_fisheye`) should encode/publish."""
        active = self._active_camera_streams
        if active is None:
            return True
        name = key[len("camera_"):] if key.startswith("camera_") else key
        return name in active

    def _clear_encoding(self, key):
        with self._encode_lock:
            self._encoding_keys.discard(key)

    # -- RosMsgWrapper helpers ------------------------------------------------

    @property
    def _CompressedImage(self):
        """sensor_msgs/CompressedImage, imported lazily (test stubs provide it)."""
        if getattr(self, "_compressed_image_type", None) is None:
            from sensor_msgs.msg import CompressedImage
            self._compressed_image_type = CompressedImage
        return self._compressed_image_type

    # -- camera re-encoders (README_dev § Data Format: JPEG for RGB, zlib uint16
    #    for depth; both fall back to passthrough when numpy/cv2 are missing) --

    # rgb8 → BGR before JPEG encoding; bgr8 needs no conversion —
    # cv2.imencode expects BGR natively and "COLOR_BGR2BGR" is not a real
    # OpenCV constant (a getattr on it raises and the frame is silently
    # dropped by the fallback below).
    _CV2_COLOR = {"rgb8": "COLOR_RGB2BGR"}

    def _encode_rgb(self, msg):
        """sensor_msgs/Image (rgb8/bgr8) → CompressedImage jpeg."""
        try:
            import cv2  # noqa: F401 — presence check only
            import numpy as np
        except ImportError:
            return None
        height, width = int(msg.height), int(msg.width)
        encoding = str(getattr(msg, "encoding", "rgb8"))
        if encoding not in ("rgb8", "bgr8") or not height or not width:
            return None
        try:
            import cv2
            raw = np.frombuffer(bytes(msg.data), np.uint8)
            step_value = getattr(msg, "step", 0)
            step = int(step_value) if isinstance(step_value, (int, float)) else width * 3
            if step < width * 3 or raw.size < step * height:
                raise ValueError(f"invalid image layout step={step} width={width} height={height} bytes={raw.size}")
            img = raw[:step * height].reshape(height, step)[:, :width * 3].reshape(height, width, 3)
            conversion = self._CV2_COLOR.get(encoding)
            if conversion is not None:
                img = cv2.cvtColor(img, getattr(cv2, conversion))
            preview = getattr(self, "camera_preview_config", {})
            quality = int(preview.get("local_jpeg_quality", 50))
            ok, jpeg = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, quality])
            if not ok:
                return None
            out = self._CompressedImage()
            out.format = "jpeg"
            out.data = jpeg.tobytes()
            return out
        except Exception:
            return None

    def _encode_depth(self, msg):
        """sensor_msgs/Image (16UC1) → CompressedImage "16UC1; compressedDepth zlib", 640x480."""
        try:
            import numpy as np
        except ImportError:
            return None
        height, width = int(msg.height), int(msg.width)
        if str(getattr(msg, "encoding", "16UC1")) != "16UC1" or not height or not width:
            return None
        try:
            raw = np.frombuffer(bytes(msg.data), np.uint8)
            step_value = getattr(msg, "step", 0)
            step = int(step_value) if isinstance(step_value, (int, float)) else width * 2
            if step < width * 2 or raw.size < step * height:
                raise ValueError(f"invalid depth layout step={step} width={width} height={height} bytes={raw.size}")
            depth = raw[:step * height].reshape(height, step)[:, :width * 2].reshape(height, width, 2)
            depth = depth.view(np.uint16).reshape(height, width)
            # image/depth-zlib carries no shape: the consumer assumes 640x480.
            depth = np.ascontiguousarray(a3_cameras.depth_to_contract(depth))
            out = self._CompressedImage()
            out.format = "16UC1; compressedDepth zlib"
            out.data = zlib.compress(depth.tobytes(), 1)
            return out
        except Exception:
            return None

    def _probe_wrapper_type(self):
        """Try importing ros2_plugin_proto's RosMsgWrapper; None when absent."""
        try:
            from ros2_plugin_proto.msg import RosMsgWrapper
        except ImportError:
            return None
        self._wrapper_msg_type = RosMsgWrapper
        return RosMsgWrapper

    def _wrapper_type(self, ros2):
        """Import ros2_plugin_proto/msg/RosMsgWrapper lazily (test stubs provide it)."""
        if getattr(self, "_wrapper_msg_type", None) is None:
            if self._probe_wrapper_type() is None:
                raise RuntimeError(
                    "ros2_plugin_proto not importable — install the AimDK dev-kit "
                    "prebuilt (ros2_plugin_proto_aarch64) to publish wrapper commands")
        return self._wrapper_msg_type

    def _on_loco_odometry(self, msg):
        self.loco_odometry = LocoOdometry.from_odometry(msg, self.robot.get_clock().now().nanoseconds)

    def _make_wrapper(self, topic: str, proto_dict: dict):
        """Serialize a protobuf payload dict into a RosMsgWrapper message.

        Mirrors what AimRT's ros2 channel backend itself publishes (observed on
        the robot): ``serialization_type="pb"``, ``context`` as flat key/value
        pairs (``aimrt-pub_ts``/``aimrt-pub_seq``/``aimrt-serialization_type``)
        and ``data`` as protobuf bytes.  The Humble binding of ``byte[]`` only
        accepts a sequence of 1-byte ``bytes`` objects.
        """
        payload = self._encode_pb(topic, proto_dict)
        wrapper = self._wrapper_type(None)()
        seq = self._wrapper_seq.get(topic, 0) + 1
        self._wrapper_seq[topic] = seq
        wrapper.serialization_type = "pb"
        wrapper.context = ["aimrt-pub_ts", str(time.time_ns()),
                           "aimrt-pub_seq", str(seq),
                           "aimrt-serialization_type", "pb"]
        wrapper.data = [bytes([b]) for b in payload]
        return wrapper

    _PB_TOPIC_MESSAGES = {
        "/motion/control/locomotion_velocity/pb_3Aaimdk_2Eprotocol_2EMotionControlLocomotionVelocityChannel": "MotionControlLocomotionVelocityChannel",
        "/motion/control/move_waist/pb_3Aaimdk_2Eprotocol_2EMotionControlMoveWaistChannel": "MotionControlMoveWaistChannel",
    }

    def _encode_pb(self, topic, proto_dict):
        """Encode to real protobuf bytes; never fall back to JSON on the wire
        (the robot-side subscriber is told ``pb`` and would mis-parse it)."""
        message_type = self._PB_TOPIC_MESSAGES.get(topic, "")
        cls = (self._pb or {}).get("commands", {}).get(message_type) if message_type else None
        if cls is None:
            raise RuntimeError(f"no protobuf type for {topic!r} (a3_aimdk wheel missing?)")
        message = cls()
        _fill_protobuf(message, proto_dict)
        return message.SerializeToString()

    def publish_wrapper(self, pub_attr, payload):
        """Fill + publish a RosMsgWrapper command onto a robot-domain topic."""
        publisher = getattr(self, pub_attr)
        if publisher is None:  # wrapper type unavailable — degraded dev mode
            raise RuntimeError(
                f"{pub_attr} unavailable: ros2_plugin_proto not importable "
                "(install the AimDK dev-kit prebuilt to publish wrapper commands)")
        topic = getattr(publisher, "topic_name", "") or getattr(publisher, "topic", "")
        with self._wrapper_lock:
            wrapper = self._make_wrapper(topic, payload)
        publisher.publish(wrapper)

    def joint_command_frame(self, positions, frame_id=""):
        """One JointState command frame; velocity/effort zero (dev guide §7.3)."""
        msg = self._JointState()
        try:
            msg.header.stamp = self.clock.now().to_msg()
        except Exception:
            pass
        if frame_id:
            msg.header.frame_id = frame_id
        names = list(positions.keys())
        msg.name = names
        msg.position = [float(positions[name]) for name in names]
        msg.velocity = [0.0] * len(names)
        msg.effort = [0.0] * len(names)
        return msg

    def publish_joint_command(self, pub_attr, positions, duration_ms=None, frame_id=""):
        """Publish a JointState command frame, repeating at 100 Hz for duration_ms.

        Dev guide §7.3: joint commands must stream at 100 Hz (<=30 ms gap);
        velocity/effort must be zero. A single dispatch call therefore repeats
        the same frame for the requested hold window on a background thread.
        """
        publisher = getattr(self, pub_attr)

        def frame():
            return self.joint_command_frame(positions, frame_id)

        publisher.publish(frame())
        if duration_ms:
            total = max(int(duration_ms), 0)

            def hold():
                deadline = time.monotonic() + total / 1000.0
                while time.monotonic() < deadline:
                    time.sleep(0.01)
                    try:
                        publisher.publish(frame())
                    except Exception:
                        break

            threading.Thread(target=hold, daemon=True).start()

    # -- protobuf decoders (best-effort; fall back to raw wrapper fields) ------

    @staticmethod
    def _wrapper_bytes(msg):
        data = getattr(msg, "data", b"")
        if isinstance(data, (list, tuple)):
            # ROS byte[] bindings vary by rclpy version: integer octets,
            # one-byte ``bytes`` values, or larger bytes chunks are all seen in
            # the field.  Normalize each representation without interpreting a
            # byte value as a zero-filled length.
            if all(isinstance(part, int) for part in data):
                return bytes((part & 0xff) for part in data)
            return b"".join(
                bytes((part & 0xff,)) if isinstance(part, int) else bytes(part)
                for part in data
            )
        return bytes(data)

    def _decode_bms(self, msg):
        if self._pb is None:
            return self._wrapper_json(msg)
        channel = self._pb["bms"]()
        try:
            channel.ParseFromString(self._wrapper_bytes(msg))
        except Exception:
            self._log_pb_decode_failure("battery", msg)
            return self._wrapper_json(msg)
        return self._protobuf_flat_json(channel)

    def _decode_emergency(self, msg):
        if self._pb is None:
            return self._wrapper_json(msg)
        channel = self._pb["estop"]()
        try:
            channel.ParseFromString(self._wrapper_bytes(msg))
        except Exception:
            self._log_pb_decode_failure("estop", msg)
            return self._wrapper_json(msg)
        return self._protobuf_flat_json(channel)

    def _log_pb_decode_failure(self, key, msg):
        count = self._stream_errors.get(key, 0) + 1
        self._stream_errors[key] = count
        if count == 1 or count % 100 == 0:
            print(f"[state] protobuf decode failed key={key} count={count} "
                  f"bytes={len(self._wrapper_bytes(msg))}", flush=True)

    @staticmethod
    def _protobuf_json(message):
        """Convert generated protobufs without leaking Descriptor internals."""
        try:
            from google.protobuf.json_format import MessageToDict
            return MessageToDict(message, preserving_proto_field_name=True)
        except Exception:
            return {field.name: jsonable(value) for field, value in message.ListFields()}

    @classmethod
    def _protobuf_flat_json(cls, message):
        """Return scalar JSON fields suitable for the dashboard value grid."""
        nested = cls._protobuf_json(message)
        flat = {}
        _flatten_json(nested, "", flat)
        return flat

    @classmethod
    def _wrapper_json(cls, msg):
        return {
            "serialization_type": str(getattr(msg, "serialization_type", "")),
            "context": [str(item) for item in getattr(msg, "context", [])],
            "data_size": len(cls._wrapper_bytes(msg)),
        }

    def _start_skill_state(self, namespace):
        status_type = (self._pb or {}).get("skill")
        if status_type is None:
            print("[skill_state] unavailable: missing AimDK SkillPilotState", flush=True)
            return
        from google.protobuf.message import DecodeError

        core_topic = _core_topic(namespace, "skill_status")
        pub = self.core.create_publisher(self._String, core_topic, 5)

        def store(payload):
            try:
                status = status_type.FromString(payload)
            except DecodeError as exc:
                raise ValueError("could not decode SkillPilotState") from exc
            value = self._protobuf_json(status)
            with self.lock:
                self.values["skill_status"] = value
                self._skill_status_received_at = time.monotonic()
            output = self._String()
            output.data = json.dumps(value, ensure_ascii=False)
            pub.publish(output)

        try:
            subscription = SkillStateSubscriber(self.rpc.mdu_port, store, self._clear_skill_state)
        except ImportError:
            print("[skill_state] unavailable: missing paho-mqtt", flush=True)
            return
        self._skill_state_subscriber = subscription
        self.streams["skill_status"] = {"robot_topic": SKILL_STATE_TOPIC, "topic": core_topic, "format": "data/json"}
        subscription.start()
        atexit.register(subscription.close)

    def _clear_skill_state(self):
        with self.lock:
            self.values.pop("skill_status", None)
            self._skill_status_received_at = 0.0

    # -- generic mirror callback ------------------------------------------------

    def snapshot(self, key):
        with self.lock:
            return self.values.get(key, {})

    def auto_charging_sample(self):
        with self.lock:
            # SkillPilot normally publishes every second. An old Idle cannot arm START.
            if time.monotonic() - self._skill_status_received_at > 5.0:
                return self._skill_status_received_at, None
            value = self.values.get("skill_status", {}).get("auto_charging")
            return self._skill_status_received_at, value

    def _publish_joint_streams(self):
        with self._joint_cache_lock:
            groups = {key: self._joint_cache.get(key, {})
                      for key in ("arm_state", "hand_state", "neck_state", "waist_state", "leg_state")}
        raw = {}
        for prefix, group in (("arm", groups["arm_state"]), ("hand", groups["hand_state"]),
                              ("neck", groups["neck_state"]), ("waist", groups["waist_state"]),
                              ("leg", groups["leg_state"])):
            _flatten_joint_group(group, prefix, raw)
        output = self._String()
        output.data = json.dumps(raw, ensure_ascii=False)
        self._joint_state_pub.publish(output)
        joints = []
        seen = set()
        model_indices = _skeleton_joint_indices()
        group_aliases = {
            "arm_state": [*ARM_JOINTS["left"], *ARM_JOINTS["right"]],
            "neck_state": list(NECK_JOINTS),
            "waist_state": ["waist_yaw_joint", "waist_roll_joint", "waist_pitch_joint"],
            "leg_state": [
                "left_hip_pitch_joint", "left_hip_roll_joint", "left_hip_yaw_joint",
                "left_knee_joint", "left_ankle_pitch_joint", "left_ankle_roll_joint",
                "right_hip_pitch_joint", "right_hip_roll_joint", "right_hip_yaw_joint",
                "right_knee_joint", "right_ankle_pitch_joint", "right_ankle_roll_joint",
            ],
        }
        for group_key, group in groups.items():
            names = group.get("name", []) if isinstance(group, dict) else []
            positions = group.get("position", []) if isinstance(group, dict) else []
            velocities = group.get("velocity", []) if isinstance(group, dict) else []
            efforts = group.get("effort", []) if isinstance(group, dict) else []
            aliases = group_aliases.get(group_key, [])
            hand_side_counts = {"left": 0, "right": 0}
            hand_values = {}
            hand_names = [str(item).lower() for item in names]
            # Some AimDK builds publish one 20-channel JointState for both
            # O10 hands with generic names (hand_joint_0..19). Infer the side
            # from the documented left-then-right channel layout in that
            # case; named per-side channels still take precedence below.
            combined_hand_channels = (
                group_key == "hand_state" and len(names) >= 20 and
                not any(name.startswith(("left", "right", "l_", "r_"))
                        for name in hand_names))
            for index, name in enumerate(names):
                # AimDK firmware revisions have emitted generic channel names
                # (for example arm_joint_0) while preserving the documented
                # order. Map those names by position so the skeleton is still
                # usable; exact URDF names remain preferred.
                canonical = name if name in model_indices else (
                    aliases[index] if index < len(aliases) else name)
                if group_key == "hand_state":
                    text_name = str(name).lower()
                    if text_name in HAND_JOINT_ALIASES:
                        canonical = HAND_JOINT_ALIASES[text_name]
                    side = ("left" if text_name.startswith("left") else
                            "right" if text_name.startswith("right") else
                            "left" if text_name.startswith("l_") else
                            "right" if text_name.startswith("r_") else None)
                    if side is None and combined_hand_channels:
                        side = "left" if index < 10 else "right"
                    if canonical not in HAND_JOINT_LIMITS and side is not None:
                        channel = (index % 10 if combined_hand_channels
                                   else hand_side_counts[side])
                        if not combined_hand_channels:
                            hand_side_counts[side] += 1
                        if channel < len(HAND_SKELETON_JOINTS[side]):
                            canonical = HAND_SKELETON_JOINTS[side][channel]
                    if canonical not in HAND_JOINT_LIMITS:
                        continue
                # Only actuated joints that exist in the model belong in the
                # skeleton stream. Unknown metadata/fixed sensor joints remain
                # available in joint_state's raw JSON stream.
                if canonical not in model_indices:
                    continue
                position = positions[index] if index < len(positions) else 0.0
                velocity = velocities[index] if index < len(velocities) else 0.0
                if group_key == "hand_state":
                    low, high = HAND_JOINT_LIMITS[canonical]
                    count = min(HAND_STATE_COUNT_MAX, max(0.0, float(position)))
                    direction = 1.0
                    if canonical in HAND_INVERTED_COUNT_JOINTS:
                        # These feedback counts increase opposite to the
                        # matching URDF joint direction.
                        count = HAND_STATE_COUNT_MAX - count
                        direction = -1.0
                    scale = (high - low) / HAND_STATE_COUNT_MAX
                    position = low + count * scale
                    velocity = float(velocity) * scale * direction
                    hand_values[canonical] = (position, velocity)
                joints.append({"idx": model_indices[canonical], "name": canonical,
                               "q": position,
                               "dq": velocity,
                               "tau": efforts[index] if index < len(efforts) else 0.0})
                seen.add(canonical)
            for mimic, (source, multiplier) in HAND_MIMIC_JOINTS.items():
                if group_key != "hand_state" or source not in hand_values:
                    continue
                position, velocity = hand_values[source]
                joints.append({"idx": model_indices[mimic], "name": mimic,
                               "q": position * multiplier,
                               "dq": velocity * multiplier, "tau": 0.0})
                seen.add(mimic)
        output = self._String()
        imu_quat = _imu_quaternion(self.values.get("imu_pelvis") or {})
        output.data = json.dumps({"format": "sensor/skeleton", "available": bool(joints),
                                  "fresh": bool(joints), "complete": len(seen) == len(model_indices),
                                  "coverage": len(seen), "joint_count": len(joints),
                                  "timestamp_ms": int(time.time() * 1000),
                                  **({"imu_quat": imu_quat} if imu_quat is not None else {}),
                                  "joints": joints}, ensure_ascii=False)
        self._joint_skeleton_pub.publish(output)

    def _publish_imu_streams(self, key, value):
        self.values[key] = value
        payload = {"available": False}
        for prefix, key in (("pelvis", "imu_pelvis"), ("torso", "imu_torso")):
            value = self.values.get(key, {})
            if not isinstance(value, dict) or not value:
                continue
            payload["available"] = True
            header = value.get("header") or {}
            stamp = header.get("stamp") or {}
            if stamp:
                payload[f"{prefix}_stamp_sec"] = stamp.get("sec", 0)
                payload[f"{prefix}_stamp_nanosec"] = stamp.get("nanosec", 0)
            if header.get("frame_id"):
                payload[f"{prefix}_frame_id"] = header["frame_id"]
            for field in ("orientation", "angular_velocity", "linear_acceleration"):
                vector = value.get(field) or {}
                for axis in ("x", "y", "z", "w"):
                    if axis in vector:
                        payload[f"{prefix}_{field}_{axis}"] = vector[axis]
        output = self._String()
        output.data = json.dumps(payload, ensure_ascii=False)
        self._imu_pub.publish(output)

    def _record_media_published(self, key):
        self._media_published[key] = self._media_published.get(key, 0) + 1
        self._media_last_frame[key] = time.monotonic()
        self._media_errors.pop(key, None)

    def _encode_and_publish_frame(self, encoder, msg, pub, topic, key=None):
        try:
            out = encoder(msg)
            if out is not None:
                if key is not None:
                    self.latest_frames.put(key, out)
                pub.publish(out)
                if key is not None:
                    self._record_media_published(key)
            else:
                if key is not None:
                    self._media_errors[key] = (
                        f"图像编码未产生有效帧 (encoding={getattr(msg, 'encoding', '')}, "
                        f"size={getattr(msg, 'width', 0)}x{getattr(msg, 'height', 0)})"
                    )
                if topic not in self._media_failures:
                    self._media_failures.add(topic)
                    print(f"[media] encoder produced no frame topic={topic} "
                          f"encoding={getattr(msg, 'encoding', '')} "
                          f"size={getattr(msg, 'width', 0)}x{getattr(msg, 'height', 0)} "
                          f"step={getattr(msg, 'step', 0)}", flush=True)
        except Exception as exc:
            if key is not None:
                self._media_errors[key] = f"图像编码/发布失败: {exc}"
            print(f"[media] encode failed topic={topic}: {exc}", flush=True)

    def speaker_start(self, input_topic: str):
        if self._AudioChunk is None or self._AudioPlayback is None:
            raise RuntimeError("audio_msgs package is unavailable; source the AimDK ROS package")
        self.speaker_stop()
        self.speaker_pub = getattr(self, "speaker_pub", None) or self.robot.create_publisher(
            self._AudioPlayback, "/audiohal/audio/playback", 10)

        received = published = rejected = 0

        def callback(msg):
            nonlocal received, published, rejected
            received += 1
            try:
                if msg.format != "audio/pcm-16k":
                    preview = ascii(msg.format[:200])[:200]
                    raise ValueError(f"unsupported audio format {preview}")
                payload = bytes(msg.data)
                if not payload:
                    return
                if len(payload) % 2:
                    raise ValueError("PCM16 payload must contain complete 16-bit samples")
            except (TypeError, ValueError) as exc:
                rejected += 1
                if rejected == 1 or rejected % 100 == 0:
                    print(f"[speaker] rejected={rejected} topic={input_topic}: {exc}", flush=True)
                return
            out = self._AudioPlayback()
            if hasattr(out, "stamps") and hasattr(msg, "header"):
                out.stamps = msg.header.stamp
            out.info.channels = 1
            out.info.sample_rate = 16000
            out.info.sample_format = "S16LE"
            out.info.coding_format = "pcm"
            out.data.data = array("B", payload)
            out.pkg_name = "phanthymotus"
            out.token_id = "phanthymotus"
            try:
                self.speaker_pub.publish(out)
            except Exception as exc:
                print(f"[speaker] publish failed topic={input_topic}: {exc}", flush=True)
                return
            published += 1
            if published == 1 or published % 1000 == 0:
                print(f"[speaker] topic={input_topic} received={received} "
                      f"published={published} rejected={rejected}", flush=True)

        from rclpy.qos import QoSProfile, QoSReliabilityPolicy
        # Perception TTS publishes BEST_EFFORT. A RELIABLE reader cannot
        # match it; BEST_EFFORT also accepts RELIABLE audio writers.
        qos = QoSProfile(depth=5, reliability=QoSReliabilityPolicy.BEST_EFFORT)
        self.speaker_subscription = self.core.create_subscription(
            self._AudioChunk, input_topic, callback, qos)

    def speaker_stop(self):
        sub = getattr(self, "speaker_subscription", None)
        if sub is not None:
            destroy = getattr(self.core, "destroy_subscription", None)
            if destroy:
                destroy(sub)
            self.speaker_subscription = None

    def urdf_text(self, variant=None):
        # The canvas skeleton contract needs the kinematic tree and limits,
        # not the vendor CAD package. Keep this compact model self-contained
        # so deployments do not carry dozens of megabytes of unused meshes.
        if not (RESOURCE_DIR / "a3_ultra.urdf").exists():
            raise ValueError("no URDF vendored for A3 (placeholder resource)")
        # The compact vendor-neutral URDF intentionally omits CAD geometry,
        # but Three.js still needs link offsets to draw a visible skeleton.
        # Supply the measured A3 kinematic proportions at the driver boundary;
        # no frontend-specific model changes are required.
        origins = {
            "waist_roll_joint": (0, 0, 0.08), "waist_yaw_joint": (0, 0, 0.12),
            "waist_pitch_joint": (0, 0, 0.12), "torso_joint": (0, 0, 0.22),
            "head_yaw_joint": (0, 0, 0.42), "head_pitch_joint": (0, 0, 0.10),
            "left_shoulder_pitch_joint": (0.22, 0, 0.30),
            "left_shoulder_roll_joint": (0.08, 0, 0),
            "left_shoulder_yaw_joint": (0.16, 0, 0),
            "left_elbow_joint": (0.24, 0, 0),
            "left_wrist_roll_joint": (0.20, 0, 0),
            "left_wrist_pitch_joint": (0.08, 0, 0),
            "left_wrist_yaw_joint": (0.08, 0, 0),
            "right_shoulder_pitch_joint": (-0.22, 0, 0.30),
            "right_shoulder_roll_joint": (-0.08, 0, 0),
            "right_shoulder_yaw_joint": (-0.16, 0, 0),
            "right_elbow_joint": (-0.24, 0, 0),
            "right_wrist_roll_joint": (-0.20, 0, 0),
            "right_wrist_pitch_joint": (-0.08, 0, 0),
            "right_wrist_yaw_joint": (-0.08, 0, 0),
            "left_hand_joint": (0.08, 0, 0), "right_hand_joint": (-0.08, 0, 0),
            "left_hip_pitch_joint": (0.12, 0, -0.12),
            "left_hip_roll_joint": (0, 0, -0.12), "left_hip_yaw_joint": (0, 0, -0.18),
            "left_knee_joint": (0, 0, -0.38), "left_ankle_pitch_joint": (0, 0, -0.38),
            "left_ankle_roll_joint": (0, 0, -0.08),
            "right_hip_pitch_joint": (-0.12, 0, -0.12),
            "right_hip_roll_joint": (0, 0, -0.12), "right_hip_yaw_joint": (0, 0, -0.18),
            "right_knee_joint": (0, 0, -0.38), "right_ankle_pitch_joint": (0, 0, -0.38),
            "right_ankle_roll_joint": (0, 0, -0.08),
        }
        root = _a3_urdf_root()
        for joint in root.findall("joint"):
            origin = origins.get(joint.get("name"))
            if origin is not None and joint.find("origin") is None:
                ET.SubElement(joint, "origin", xyz="%g %g %g" % origin, rpy="0 0 0")
        return ET.tostring(root, encoding="unicode")

    def close(self):
        if self._skill_state_subscriber is not None:
            atexit.unregister(self._skill_state_subscriber.close)
            self._skill_state_subscriber.close()
        self.set_active_camera_streams(set())
        self.robot.destroy_node()
        self.core.destroy_node()
        if self.core_bridge is not None:
            self.core_bridge.stop()


class A3Rpc:
    """The three compute-unit RPC clients, shared by every plugin.

    A3 runs the same `aimdk.protocol.*` services on different ports per unit
    (dev guide §7), so each (unit, port) pair gets its own RpcClient handle.
    """

    def __init__(self, config, transport=None):
        rpc_cfg = config.get("rpc", {})
        hdu = rpc_cfg.get("hdu", "10.42.10.10")
        adu = rpc_cfg.get("adu", "10.42.10.11")
        mdu = rpc_cfg.get("mdu", "10.42.10.12")
        timeout = float(rpc_cfg.get("timeout", 5.0))
        mk = lambda host: RpcClient(host, timeout, transport)
        self.hdu = mk(hdu)            # port-less client unused directly
        self.hdu_port = hdu
        self.adu_port = adu
        self.mdu_port = mdu
        self.timeout = timeout
        self.transport = transport

    def _unit(self, host, port, timeout=None):
        return RpcClient(f"{host}:{port}", timeout or self.timeout, self.transport)

    # -- MDU :56322 MotionControlAction/MotionService --------------------------------

    def get_action(self, timeout=None) -> dict:
        return self._unit(self.mdu_port, 56322, timeout).call("MotionControlActionService", "GetAction")

    def get_next_actions(self) -> dict:
        return self._unit(self.mdu_port, 56322).call("MotionControlActionService", "GetNextActions")

    def get_velocity_limit(self) -> dict:
        return self._unit(self.mdu_port, 56322).call("MotionControlMotionService", "GetVelocityLimitValue")

    # -- MDU :52893 SkillPilotService (MDU gateway routes SkillPilotService.* here) ---

    def postural_transition(self, kind: str) -> dict:
        """PosturalTransition, the stand/lie-down entry the remote and App use.

        skillpilot keeps its own posture state (Core Initial = lying, Idle =
        standing) and only updates it in this flow; it then drives MC itself
        (GetUp: [PD_STAND →] GET_UP → MOTION, LieDown: LIE_DOWN → PASSIVE).
        ``kind``: GetUp / LieDown. Request per the descriptor embedded in
        libaimdk_protocol_skill_pilot_service_type_support.so: field 1 ``header``
        is a ResponseHeader (left empty), the request header goes in
        ``req_header``. Returns SkillCommandResponse; rejection = header.code≠0.
        """
        payload = {"type": f"PosturalTransitionType_{kind}", "req_header": create_header()}
        return self._unit(self.mdu_port, 52893).call("SkillPilotService", "PosturalTransition", payload)

    # Dev guide v3.3 §7.10.5/§7.10.6. The v3.2 `/skill/pilot/face/play` ROS 2 topic is
    # not a working path on shipped robots: MDU skillpilot.yaml enables only the mqtt
    # backend for it, so RosMsgWrapper samples have no consumer (A3 Ultra, 2026-12-07).
    def play_emoticon(self, e_path: str, repeat: int, priority: int) -> dict:
        """PlayEmoticon by file path (``e_id`` -1); robot ``repeat`` -1 loops."""
        payload = {"header": create_header(), "e_path": e_path, "e_id": -1,
                   "repeat": int(repeat), "priority": int(priority)}
        return self._unit(self.mdu_port, 52893).call("SkillPilotService", "PlayEmoticon", payload)

    def stop_emoticon(self, priority: int) -> dict:
        """StopEmoticon. Shipped firmware answers code 0 but does not end a loop;
        face_play.SkillPilotFaceScreen works around it."""
        payload = {"header": create_header(), "priority": int(priority)}
        return self._unit(self.mdu_port, 52893).call("SkillPilotService", "StopEmoticon", payload)

    def arm_compliance(self, method: str) -> dict:
        # EnableArmCompliance / DisableArmCompliance / CheckArmCompliance all take {}
        rpc_method = {"enable": "EnableArmCompliance", "disable": "DisableArmCompliance",
                      "check": "CheckArmCompliance"}[method]
        return self._unit(self.mdu_port, 56322).call("MotionControlMotionService", rpc_method, {})

    # -- MDU :56444 MotionCommandService ----------------------------------------------

    def send_motion_command(self, motion_id: str, duration_ms: int = 0, cmd_end=True, cmd_pause=False,
                            cmd_reset=False, cmd_repeat=False) -> dict:
        payload = {"motion_id": str(motion_id), "duration_ms": int(duration_ms or 0),
                   "cmd_end": bool(cmd_end), "cmd_pause": bool(cmd_pause),
                   "cmd_reset": bool(cmd_reset), "cmd_repeat": bool(cmd_repeat)}
        response = self._unit(self.mdu_port, 56444).call("MotionCommandService", "SendMotionCommand", payload)
        data = response.get("data")
        state = response.get("state")
        if state is None and isinstance(data, dict):
            state = data.get("state")
        if state == "CommonState_FAILURE":
            raise RpcError(f"SendMotionCommand 拒绝请求: motion_id={motion_id!r} state={state}")
        return response

    # -- MDU :50587 HDSService ---------------------------------------------------------

    # -- HDU :59301 TTSService / AgentControlService ------------

    def play_tts(self, text: str, priority_level: str = "INTERACTION_L6", is_interrupted: bool = True,
                 trace_id: str = "") -> dict:
        payload = {"text": text, "priority_level": priority_level,
                   "domain": "phanthymotus", "trace_id": str(trace_id or ""),
                   "is_interrupted": bool(is_interrupted)}
        return self._unit(self.hdu_port, 59301).call("TTSService", "PlayTTS", payload)

    def play_media_file(self, file_name: str, is_interrupted: bool = True, trace_id: str = "") -> dict:
        payload = {"file_name": file_name, "priority_level": "INTERACTION_L6",
                   "domain": "phanthymotus", "trace_id": str(trace_id or ""),
                   "is_interrupted": bool(is_interrupted)}
        return self._unit(self.hdu_port, 59301).call("TTSService", "PlayMediaFile", payload)

    def get_audio_status(self, trace_id: str) -> dict:
        return self._unit(self.hdu_port, 59301).call("TTSService", "GetAudioStatus", {"trace_id": trace_id})

    def stop_tts_trace_id(self, trace_id: str) -> dict:
        return self._unit(self.hdu_port, 59301).call("TTSService", "StopTTSTraceId", {"trace_id": trace_id})

    def set_voice_enable(self, enable: bool) -> dict:
        return self._unit(self.hdu_port, 59301).call("AgentControlService", "SetVoiceEnable", {"enable_voice": bool(enable)})

    # -- HDU :56666 HalAudioService mic source and volume ---------------------------

    def set_mic_source(self, source: int) -> dict:
        # HalAudioService listens on the volume service port, 56666.
        payload = {"header": create_header(), "mic_source": int(source)}
        return self._unit(self.hdu_port, 56666).call("HalAudioService", "SetMicSourceRequest", payload)

    def get_mic_source(self) -> dict:
        result = self._unit(self.hdu_port, 56666).call("HalAudioService", "GetMicSourceRequest", {})
        # HAL revisions wrap mic_source in data or result.
        for item in (result, result.get("data"), result.get("result")):
            if isinstance(item, dict) and "mic_source" in item:
                return item
        raise ValueError("HDU 未返回拾音源")

    def get_audio_volume(self) -> dict:
        return self._unit(self.hdu_port, 56666).call(
            "HalAudioService", "GetAudioVolume", {})

    def set_audio_volume(self, volume: int, is_mute: bool = False) -> dict:
        payload = {"audio_volume": volume, "is_mute": is_mute, "type": BUILT_IN_SPEAKER}
        try:
            response = self._unit(self.hdu_port, 56666).call(
                "HalAudioService", "SetAudioVolume", payload)
        except EmptyRpcResponse as exc:
            reason = str(exc)
        else:
            if response.get("error"):
                raise RpcError(f"HalAudioService/SetAudioVolume: {str(response['error'])[:160]}")
            # §7.2.7: header.code acknowledges a volume write. is_success is unused.
            if isinstance(response.get("header"), dict):
                return {**response, "audio_volume": volume, "is_mute": is_mute}
            # Anything else is unacknowledged, whatever fields it carries: the
            # readback below decides, rather than an allowlist of response
            # shapes guessed from one firmware build.
            reason = f"HalAudioService/SetAudioVolume: no acknowledgment header in {str(response)[:160]}"

        # A write may already have taken effect. Verify it, never replay it.
        try:
            readback = self.get_audio_volume()
            actual = _builtin_volume_state(readback)
        except RpcError as exc:
            raise RpcError(f"{reason}; GetAudioVolume could not confirm the write: {exc}") from exc
        if actual != (volume, is_mute):
            raise RpcError(f"{reason}; GetAudioVolume returned volume={actual[0]}, mute={actual[1]}"
                           f" (requested volume={volume}, mute={is_mute})")
        return {**readback, "audio_volume": volume, "is_mute": is_mute, "confirmed_by": "GetAudioVolume"}

    # -- HDU :51049 ResourceService ---------------------------------------------------

    def list_resources(self, resource_type: str) -> list:
        response = self._unit(self.hdu_port, 51049).call(
            "ResourceService", "GetResourceList",
            {"header": create_header(), "resource_type": RESOURCE_TYPE_NAMES[resource_type]})
        listing = response if "resources" in response else response.get("data")
        if listing is None:
            return []
        if not isinstance(listing, dict):
            raise RpcError("GetResourceList: expected a resource list object")
        resources = listing.get("resources", [])
        if not isinstance(resources, list):
            raise RpcError("GetResourceList: expected an array of resources")
        return resources

    # -- ADU :50807 MappingService / LocalizationService -------------------------------

    def get_2d_whole_map(self, map_id: str) -> dict:
        payload = {"command": "MappingCommand_GET_2D_WHOLE_MAP", "map_id": map_id}
        return self._unit(self.adu_port, 50807).call("MappingService", "Get2DWholeMap", payload)

    def get_stored_map_names(self) -> dict:
        payload = {"command": "MappingCommand_GET_STORED_MAP_NAME"}
        return self._unit(self.adu_port, 50807).call("MappingService", "GetStoredMapNames", payload)

    def get_current_working_map(self) -> dict:
        payload = {"command": "MappingCommand_GET_CURRENT_WORKING_MAP"}
        return self._unit(self.adu_port, 50807).call("MappingService", "GetCurrentWorkingMap", payload)

    def current_map_id(self) -> int:
        map_id = int((self.get_current_working_map().get("data") or {}).get("map_id") or 0)
        _require(map_id > 0, "没有当前工作地图，请用 list_maps 查看地图，再用 load_map 按名称或 ID 加载")
        return map_id

    def set_current_working_map(self, map_id: int) -> dict:
        return self._unit(self.adu_port, 50807).call("MappingService", "SetCurrentWorkingMap", {
            "header": create_header(), "command": "MappingCommand_SET_CURRENT_WORKING_MAP",
            "map_id": map_id})

    def start_global_relocalization(self, map_id: int) -> dict:
        return self._unit(self.adu_port, 50807).call("RelocalizationService", "StartGlobalRelocalization", {
            "header": create_header(), "command": "RelocalizationCommand_GLOBAL_START",
            "map_id": map_id})

    def stop_global_relocalization(self) -> dict:
        return self._unit(self.adu_port, 50807).call("RelocalizationService", "StopGlobalRelocalization", {
            "header": create_header(), "command": "RelocalizationCommand_GLOBAL_CANCEL"})

    def relocalization_state(self) -> dict:
        return self._unit(self.adu_port, 50583).call(
            "SLAMRelocalizationService", "SLAMGetCurrentRelocalizationState", {"header": {}})

    def localization_state(self) -> dict:
        return self._unit(self.adu_port, 50583).call(
            "SLAMLocalizationService", "SLAMGetCurrentLocalizationState", {"header": {}})

    def get_realtime_map(self) -> dict:
        return self._unit(self.adu_port, 50807).call("MappingService", "GetRealtimeMapData", {
            "header": create_header(), "command": "MappingCommand_GET_REALTIME_MAP"})

    def get_topo_msgs(self, map_id) -> dict:
        payload = {"command": "TopoCommand_GET_TOPO_MSG", "map_id": map_id}
        return self._unit(self.adu_port, 50807).call("LocalizationService", "GetTopoMsgs", payload)

    def start_mapping(self) -> dict:
        payload = {"header": {}, "command": "MappingCommand_START_MAPPING", "no_realtime_data": False}
        return self._unit(self.adu_port, 50807).call("MappingService", "StartMapping", payload)

    def stop_mapping(self, map_name: str) -> dict:
        payload = {"command": "MappingCommand_SAVING_MAP", "map_name": map_name}
        return self._unit(self.adu_port, 50807).call("MappingService", "StopMapping", payload)

    def rename_map(self, map_id: str, old_name: str, new_name: str) -> dict:
        payload = {"header": {}, "command": "MappingCommand_RENAME_MAP", "map_id": map_id,
                   "old_name": old_name, "new_name": new_name}
        return self._unit(self.adu_port, 50807).call("MappingService", "RenameMap", payload)

    def delete_map(self, map_id: int) -> dict:
        return self._unit(self.adu_port, 50807).call("MappingService", "DeleteMap", {
            "header": create_header(), "command": "MappingCommand_DELETE_MAP", "map_id": map_id})

    # -- ADU :53176 PncService ---------------------------------------------------------

    def navi(self, method: str, payload: dict) -> dict:
        return self._unit(self.adu_port, 53176).call("PncService", method, payload)

    def navi_state(self, task_id: int = 0) -> dict:
        return self._unit(self.adu_port, 53176).call("PncService", "ActionGetState", {"task_id": int(task_id)})

    # -- MDU :52893 SkillPilotService --------------------------------------------------

    def auto_charging(self, command: str, trigger: str) -> dict:
        payload = {"header": create_header(), "command": command, "trigger": trigger}
        return self._unit(self.mdu_port, 52893).call("SkillPilotService", "AutoCharging", payload)


# ---------------------------------------------------------------------------
# Plugins
# ---------------------------------------------------------------------------

def _stream_tool(key, stream, description):
    return tool(key, "sensor", description, topic_out=[{"topic": stream["topic"], "format": stream["format"]}])


_RELAY_CONTROL_LOCK = threading.RLock()


def _update_relay_streams(update):
    """Serialize driver-side read/modify/replace operations on relay controls."""
    path = os.environ.get("A3_RELAY_CONTROL_FILE", "/opt/phanthy-motus/data/a3-relay/active_streams")
    with _RELAY_CONTROL_LOCK:
        os.makedirs(os.path.dirname(path), exist_ok=True)
        current = set()
        try:
            with open(path, encoding="utf-8") as handle:
                current = {line.strip() for line in handle if line.strip()}
        except FileNotFoundError:
            pass
        current = update(current)
        if current is None:
            return
        temporary = f"{path}.tmp.{os.getpid()}"
        with open(temporary, "w", encoding="utf-8") as handle:
            handle.write("".join(f"{item}\n" for item in sorted(current)))
        os.replace(temporary, path)


def _set_relay_stream(stream_name, enabled):
    """Toggle one host-relay control entry, preserving all other entries."""
    try:
        _update_relay_streams(lambda current: (current | {stream_name}) if enabled
                              else (current - {stream_name}))
    except OSError as exc:
        print(f"[relay] stream activation unavailable: {exc}", flush=True)


def _sync_relay_streams(stream_names):
    """Replace camera controls while preserving map_cloud and other consumers.

    Returns None on success or an error string when the control file cannot be updated.
    """
    try:
        active = set(stream_names)
        _update_relay_streams(lambda current: (current - set(a3_cameras.STREAMS)) | active)
        return None
    except OSError as exc:
        print(f"[relay] stream activation unavailable: {exc}", flush=True)
        return f"relay 流同步失败: {exc}"


_SOURCE_SIZES_CACHE = {"path": None, "mtime": None, "sizes": {}}
_RELAY_STATUS_CACHE = {"path": None, "mtime": None, "status": None}
RELAY_HEARTBEAT_TIMEOUT_SECONDS = 5.0


def _load_camera_preview_config(config):
    """Merge preview encoding defaults with config.yaml and environment overrides."""
    preview_cfg = config.get("plugins", {}).get("ext_camera", {}).get("preview") or {}

    def _val(env_name, cfg_key, default, cast, minimum=None, maximum=None):
        raw = os.environ.get(env_name)
        if raw is None or not str(raw).strip():
            raw = preview_cfg.get(cfg_key, default)
        try:
            value = cast(raw)
        except (TypeError, ValueError):
            return default
        if minimum is not None and value < minimum:
            return default if cast is float else minimum
        if maximum is not None and value > maximum:
            return maximum
        return value

    return {
        "max_dimension": _val("A3_RELAY_MAX_DIMENSION", "max_dimension", 384, int, minimum=0),
        "jpeg_quality": _val("A3_RELAY_JPEG_QUALITY", "jpeg_quality", 30, int, minimum=1, maximum=100),
        "max_fps": _val("A3_RELAY_MAX_FPS", "max_fps", 6.0, float, minimum=0.1),
        "local_jpeg_quality": _val("A3_LOCAL_JPEG_QUALITY", "local_jpeg_quality", 50, int, minimum=1, maximum=100),
    }


def _read_cached_json(cache, path, value_key, default, parser):
    try:
        mtime = os.stat(path).st_mtime_ns
    except OSError:
        return default
    if cache["path"] != path or cache["mtime"] != mtime:
        try:
            with open(path, encoding="utf-8") as handle:
                cache[value_key] = parser(json.load(handle))
        except (OSError, ValueError):
            cache[value_key] = default
        cache["path"], cache["mtime"] = path, mtime
    return cache[value_key]


def _relay_status():
    """Latest heartbeat and per-stream counters written by jazzy_relay, or None."""
    control = os.environ.get("A3_RELAY_CONTROL_FILE", "/opt/phanthy-motus/data/a3-relay/active_streams")
    path = os.environ.get("A3_RELAY_STATUS_FILE", os.path.join(os.path.dirname(control), "status.json"))
    return _read_cached_json(_RELAY_STATUS_CACHE, path, "status", None,
                             lambda data: data if isinstance(data, dict) else None)


def _relay_source_sizes():
    """{stream: [width, height]} of the raw frames, as written by the relay."""
    control = os.environ.get("A3_RELAY_CONTROL_FILE", "/opt/phanthy-motus/data/a3-relay/active_streams")
    path = os.environ.get("A3_RELAY_SOURCE_SIZES_FILE", os.path.join(os.path.dirname(control), "source_sizes.json"))

    def _parse(data):
        sizes = data.get("sizes") if isinstance(data, dict) else None
        return {k: v for k, v in (sizes or {}).items()
                if isinstance(v, list) and len(v) == 2 and all(isinstance(x, int) and x > 0 for x in v)}

    return _read_cached_json(_SOURCE_SIZES_CACHE, path, "sizes", {}, _parse)


def _camera_info_for(nodes, stream_name):
    """motus.camera/1 declaration for one camera stream, as published by `nodes`.

    Shared by every camera card (`ext_camera` and the legacy `camera` card).
    """
    key = f"camera_{stream_name}"
    record = nodes.streams[key]
    relay = getattr(nodes, "_jazzy_relay", False)
    observed = getattr(nodes, "camera_frame_sizes", {}).get(key)
    source_size = nodes.camera_source_size(key) if hasattr(nodes, "camera_source_size") else None
    return a3_cameras.declare(stream_name, record["topic"], observed=observed,
                              source_size=source_size,
                              pipeline_extra=["agibot/a3/jazzy_relay"] if relay else [])


def _ensure_relay_defaults():
    """Seed the shared relay state once per deployment.

    Seed the relay with the configured startup set. Camera lifecycle callbacks
    may be absent when the frontend only subscribes to the advertised topic,
    so the relay must have a stable set of inputs before any card is opened.
    """
    configured = os.environ.get("A3_RELAY_ACTIVE_STREAMS")
    defaults = configured if configured is not None else ""
    try:
        _update_relay_streams(lambda current: None if configured is None and current
                              else {item.strip() for item in defaults.split(",") if item.strip()})
    except OSError as exc:
        print(f"[relay] default activation unavailable: {exc}", flush=True)


class JointsPlugin:
    """joints 状态卡：手臂/灵巧手/头部三路关节状态流合一张卡（camera 卡同款
    多路复用模式——group 参数选择，镜像话题各自保持不变）。"""

    GROUPS = {
        "arm": ("arm_state", "14 自由度手臂关节（position/velocity/effort）"),
        "hand": ("hand_state", "手指（0-4096；frame_id 标识 AgiHand/O10Hand；O10Hand 含压力阵列）"),
        "neck": ("neck_state", "头部偏航/俯仰关节"),
        "waist": ("waist_state", "腰部偏航/滚转/俯仰关节"),
    }

    def __init__(self, nodes):
        self.nodes = nodes
        self.streams = {k: nodes.streams[k] for k in
                        ("arm_state", "hand_state", "neck_state", "waist_state")}

    def get_tool(self):
        return tool("joints", "sensor", "关节状态流（按 group 选择 arm/hand/neck/waist；"
                                     "config.yaml plugins.joints 控制启用）", {
            "type": "object",
            "properties": {
                "group": {"type": "string", "enum": list(self.GROUPS),
                          "description": "关节组：arm 双臂 / hand 手指 / neck 头部 / waist 腰部"},
            },
        }, topic_out=[{"topic": _core_topic(self.nodes.namespace, "state/joints"),
                       "format": "sensor/skeleton"}])

    def start(self):
        pass

    def stop(self):
        pass

    def dispatch(self, action, args):
        if action == "start":
            return {"state": "running"}
        if action == "stop":
            return {"state": "idle"}
        if action == "info":
            group = args.get("group", "arm")
            if group not in self.GROUPS:
                raise ValueError(f"joints: unknown group {group!r}; available: {list(self.GROUPS)}")
            # The card renders the aggregated skeleton stream. Keep the selected
            # group's raw stream in metadata, but never replace topic_out with it:
            # Agent Core treats info().topic_out as authoritative after placement.
            return {"state": "running",
                    "topic_out": [{"topic": _core_topic(self.nodes.namespace, "state/joints"),
                                   "format": "sensor/skeleton"}],
                    "group": group,
                    "streams": dict(self.streams),
                    "urdf": self.nodes.urdf_text()}
        group = args.get("group", "arm")
        if group not in self.GROUPS:
            raise ValueError(f"joints: unknown group {group!r}; available: {list(self.GROUPS)}")
        key = self.GROUPS[group][0]
        return {"state": "running", **self.streams[key]}


class JointStatePlugin:
    """Raw grouped JointState JSON for consumers that do not render a URDF."""

    def __init__(self, nodes):
        self.nodes = nodes
        self.topic = _core_topic(nodes.namespace, "state/joint_state")

    def get_tool(self):
        return tool("joint_state", "sensor", "原始手臂/手/头 JointState 数据（JSON）",
                    {"type": "object", "properties": {}},
                    topic_out=[{"topic": self.topic, "format": "data/json"}])

    def start(self):
        pass

    def stop(self):
        pass

    def dispatch(self, action, args):
        if action == "stop":
            return {"state": "idle", "topic_out": [{"topic": self.topic, "format": "data/json"}]}
        return {"state": "running", "topic_out": [{"topic": self.topic, "format": "data/json"}]}


class ImuPlugin:
    """Two body IMUs (pelvis/torso), mirrored individually — `imu` merges their latest
    snapshots on demand instead of fabricating a second chained topic (X2 merges two
    30Hz callbacks into one publisher; here the IMU rates are low enough that the
    on-demand merge is simpler and avoids double-hop latency)."""

    def __init__(self, nodes):
        self.nodes = nodes

    def get_tool(self):
        return tool("imu", "sensor", "骨盆+躯干 IMU 数据（pelvis/torso 最新快照）", {
            "type": "object",
            "properties": {},
        }, topic_out=[{"topic": _core_topic(self.nodes.namespace, "state/imu"),
                       "format": "data/json"}])

    def start(self):
        pass

    def stop(self):
        pass

    def dispatch(self, action, args):
        if action == "start":
            return {"state": "running"}
        if action == "stop":
            return {"state": "idle"}
        if action == "info":
            # Agent Core 用 info 推断可订阅主题：两路 IMU 流都要列出。
            return {"state": "running",
                    "topic_out": [{"topic": _core_topic(self.nodes.namespace, "state/imu"),
                                   "format": "data/json"}],
                    "streams": {k: self.nodes.streams[k]
                                for k in ("imu_pelvis", "imu_torso") if k in self.nodes.streams}}
        return {
            "pelvis": self.nodes.snapshot("imu_pelvis"),
            "torso": self.nodes.snapshot("imu_torso"),
        }


class CameraPlugin:
    """One card per configured camera stream; the tool name is camera_<key> minus the
    `camera_` prefix is NOT used — driver.yaml lists a single `camera` card, so all
    selected streams are multiplexed through this one tool via the `stream` param."""

    # Schema/dispatch speak the *unprefixed* stream name (as in config.yaml
    # plugins.camera.streams); internal self.streams keys keep the camera_ prefix.
    PREFIX = "camera_"

    def __init__(self, nodes):
        self.nodes = nodes
        self.streams = {k: v for k, v in nodes.streams.items() if k.startswith("camera_")}

    def _names(self):
        return [k[len(self.PREFIX):] for k in self.streams]

    def get_tool(self):
        return tool("camera", "sensor", "相机画面流（按 stream 参数选择；config.yaml plugins.camera.streams 决定可用路数）", {
            "type": "object",
            "properties": {
                "stream": {"type": "string", "enum": self._names(),
                           "description": "相机流 key（config.yaml plugins.camera.streams 中的名称）"},
            },
        }, topic_out=self._default_topic_out())

    def _default_topic_out(self):
        stream = self._resolve({})
        return [{"topic": stream["topic"], "format": stream["format"]}]

    def start(self):
        pass

    def stop(self):
        pass

    def _resolve(self, args):
        return self.streams[f"{self.PREFIX}{self._name(args)}"]

    def _name(self, args):
        name = args.get("stream") or next(iter(self.streams))[len(self.PREFIX):]
        if f"{self.PREFIX}{name}" not in self.streams:
            raise ValueError(f"camera: unknown stream {name!r}; available: {self._names()}")
        return name

    def dispatch(self, action, args):
        if action == "start":
            return {"state": "running"}
        if action == "stop":
            return {"state": "idle"}
        if action == "info":
            name = self._name(args)
            stream = self.streams[f"{self.PREFIX}{name}"]
            return {"state": "running",
                    "topic_out": [{"topic": stream["topic"], "format": stream["format"]}],
                    "camera_info": _camera_info_for(self.nodes, name),
                    "streams": {k: s for k, s in self.streams.items()}}
        return {"state": "running", **self._resolve(args)}


EXT_CAMERA_STATE_FILE = "/opt/phanthy-motus/data/a3-ext-camera.json"
EXT_CAMERA_STALE_SECONDS = 3.0
EXT_CAMERA_STARTUP_SECONDS = 10.0
# Assumed HAL uint16 depth unit (1 mm = 0.001 m); confirm on physical robot.
EXT_CAMERA_DEPTH_SCALE_M = 0.001


class ExtCameraPlugin:
    """Multi-instance A3 camera sensor card: one stream per card, demand-driven subscriptions.

    Only running instances reserve their stream; stopped instances release it so
    deleted cards cannot block a stream. Which instances are running is saved
    with their stream choice, so a driver restart resumes them without waiting
    for the canvas to re-send `start` (lifecycle callbacks are not reliably
    delivered). A resumed instance does not block another card that starts the
    same stream: it yields, in case the card was deleted while the driver was
    down. In relay mode, `frames_received` counts frames received from
    `jazzy_relay` rather than raw HAL frames.
    """

    NAME = "ext_camera"
    _PREFIX = "camera_"
    _INSTANCE_ID = re.compile(r"[A-Za-z0-9][A-Za-z0-9_-]{0,127}")
    _PORT_DESC = "所选相机流（RGB 为 image/jpeg，深度为 image/depth-zlib）"

    def __init__(self, nodes, state_file=EXT_CAMERA_STATE_FILE):
        self.nodes = nodes
        self.state_file = Path(state_file)
        self._lock = threading.RLock()
        # Reconciliation runs outside `_lock` (see `_sync_streams`), so it needs
        # its own lock. Never taken while `_lock` is held — the other order
        # would deadlock against a reconciliation waiting for `_lock`.
        self._sync_lock = threading.Lock()
        self._configs = {}   # instance_id -> stream key
        self._active = set()
        # Instances resumed from the state file and not yet confirmed by a
        # `start`; they yield their stream to any other card that claims it.
        self._resumed = set()
        self._started_at = {}
        self._errors = {}
        self._relay_error = None
        self._restore()
        self._sync_streams()

    def _sync_streams(self):
        """Reconcile upstream subscriptions with the running instances.

        Must be called with `_lock` released: it creates and destroys ROS
        subscriptions, and README § Plugin Concurrency forbids holding a
        plugin lock across that — a `stop` arriving mid-`start` has to be able
        to cancel it, not queue behind it. `_sync_lock` serializes the
        reconciliations instead, and each one re-reads the wanted set under
        `_lock`, so whichever runs last applies the state as it then is.
        """
        with self._sync_lock:
            with self._lock:
                active = {self._configs[i] for i in self._active if i in self._configs}
            if hasattr(self.nodes, "set_active_camera_streams"):
                self.nodes.set_active_camera_streams(active)
            error = _sync_relay_streams(active) if getattr(self.nodes, "_jazzy_relay", False) else None
            with self._lock:
                self._relay_error = error

    def _streams(self):
        return {k[len(self._PREFIX):]: rec for k, rec in self.nodes.streams.items()
                if k.startswith(self._PREFIX) and k[len(self._PREFIX):] in a3_cameras.STREAMS}

    def get_tool(self):
        options = [{"const": k, "title": f"{a3_cameras.STREAMS[k]['title']} · {k}"} for k in self._streams()]
        return {
            "name": self.NAME, "type": "sensor", "multiInstance": True,
            "description": ("A3 相机（多实例）：每张卡在设置里选择一路相机流（头部鱼眼、双目、"
                            "腋下、胸前 D457、腰前 D415 的 RGB 或深度），输出该流，并在 info() "
                            "里声明 camera_info。可放多张卡；同一路流同一时间只能被一张运行中的卡使用。"),
            "inputSchema": {
                "type": "object",
                "properties": {"action": {"type": "string", "enum": ["start", "stop", "info"],
                                          "description": "Action to perform"}},
                "required": ["action"],
            },
            "configSchema": {
                "type": "object",
                "required": ["stream"],
                "properties": {
                    "stream": {"type": "string", "title": "相机流", "scope": "instance",
                               "description": "这张卡输出的相机流。深度流输出 image/depth-zlib。",
                               "oneOf": options or [{"const": "", "title": "无可用相机流"}]},
                },
            },
            "topic_in": [],
            "topic_out": [{"format": "image/jpeg", "desc": self._PORT_DESC}],
        }

    def start(self):
        pass

    def stop(self):
        # Driver shutdown: release streams but keep the saved running set so
        # the next driver start resumes the same cards.
        with self._lock:
            self._active.clear()
            self._resumed.clear()
            self._started_at.clear()
        self._sync_streams()

    def _restore(self):
        try:
            data = json.loads(self.state_file.read_text(encoding="utf-8"))
        except FileNotFoundError:
            return
        except (OSError, ValueError) as exc:
            print(f"[ext_camera] cannot restore {self.state_file}: {exc}", flush=True)
            return
        instances = data.get("instances") if isinstance(data, dict) else None
        streams = self._streams()
        now = time.monotonic()
        for iid, saved in (instances or {}).items():
            stream = saved.get("stream") if isinstance(saved, dict) else None
            if self._INSTANCE_ID.fullmatch(str(iid)) and stream in streams:
                iid = str(iid)
                self._configs[iid] = stream
                if saved.get("running") is True and not any(
                        self._configs.get(o) == stream for o in self._active):
                    self._active.add(iid)
                    self._resumed.add(iid)
                    self._started_at[iid] = now
        if self._resumed:
            print(f"[ext_camera] resumed running instances: {sorted(self._resumed)}", flush=True)

    def _save(self):
        payload = {"version": 1, "instances": {k: {"stream": s, "running": k in self._active}
                                               for k, s in self._configs.items()}}
        tmp = self.state_file.with_name(f"{self.state_file.name}.tmp.{os.getpid()}")
        try:
            self.state_file.parent.mkdir(parents=True, exist_ok=True)
            tmp.write_text(json.dumps(payload, indent=2, ensure_ascii=False), encoding="utf-8")
            os.replace(tmp, self.state_file)
        except OSError as exc:
            print(f"[ext_camera] cannot save {self.state_file}: {exc}", flush=True)
            try:
                tmp.unlink()
            except OSError:
                pass

    def _require_instance(self, instance_id):
        if not instance_id:
            raise ValueError("ext_camera 是多实例卡片，调用必须带 instance_id")
        if not self._INSTANCE_ID.fullmatch(instance_id):
            raise ValueError(f"ext_camera: 非法 instance_id {instance_id!r}")

    def _require_stream(self, stream):
        streams = self._streams()
        if stream not in streams:
            raise ValueError(f"相机流 {stream!r} 不可用；可选：{'、'.join(streams) or '无'}")

    def _holder(self, instance_id, stream):
        return next((o for o in sorted(self._active)
                     if o != instance_id and o not in self._resumed
                     and self._configs.get(o) == stream), None)

    def _yield_resumed(self, instance_id, stream):
        """Stop resumed instances holding `stream` for another card; True if any."""
        yielded = [o for o in self._resumed if o != instance_id and self._configs.get(o) == stream]
        for other in yielded:
            self._resumed.discard(other)
            self._active.discard(other)
            self._started_at.pop(other, None)
            print(f"[ext_camera] resumed instance {other} yields {stream} to {instance_id}", flush=True)
        return bool(yielded)

    def _require_free(self, instance_id, stream):
        holder = self._holder(instance_id, stream)
        if holder:
            raise ValueError(f"相机流 {stream} 已被运行中的卡片 {holder} 使用；"
                             "请为这张卡选择其他相机流，或先停止那张卡")

    def _port(self, stream):
        rec = self._streams()[stream]
        return {"topic": rec["topic"], "format": rec["format"], "desc": a3_cameras.STREAMS[stream]["title"]}

    def _available(self):
        return [{"stream": k, "title": a3_cameras.STREAMS[k]["title"],
                 "camera": a3_cameras.STREAMS[k]["camera"],
                 "format": rec["format"], "topic": rec["topic"]}
                for k, rec in self._streams().items()]

    def _relay_health(self):
        if not getattr(self.nodes, "_jazzy_relay", False):
            return None, None, None
        status = _relay_status()
        if not isinstance(status, dict):
            return False, "relay 未运行（未检测到心跳状态文件）", None
        ts = status.get("timestamp")
        if not isinstance(ts, (int, float)) or (time.time() - ts) > RELAY_HEARTBEAT_TIMEOUT_SECONDS:
            return False, "relay 未运行（心跳超时）", status
        return True, None, status

    def _output_params(self, stream, relay_status=None):
        channel = a3_cameras.STREAMS[stream]["channel"]
        is_relay = getattr(self.nodes, "_jazzy_relay", False)
        preview = dict(getattr(self.nodes, "camera_preview_config", None) or {
            "max_dimension": 384, "jpeg_quality": 30, "max_fps": 6.0, "local_jpeg_quality": 50,
        })
        if is_relay and isinstance(relay_status, dict) and isinstance(relay_status.get("preview"), dict):
            preview.update(relay_status["preview"])
        if channel == "depth":
            return {"channel": "depth", "encoding": "16UC1", "unit": "mm",
                    "depth_scale_m": EXT_CAMERA_DEPTH_SCALE_M,
                    "fps": preview["max_fps"] if is_relay else None,
                    "jpeg_quality": None, "max_dimension": None}
        max_dim = preview["max_dimension"] if is_relay else None
        return {"channel": "rgb", "encoding": "jpeg", "unit": "color", "depth_scale_m": None,
                "fps": preview["max_fps"] if is_relay else None,
                "jpeg_quality": preview["jpeg_quality"] if is_relay else preview["local_jpeg_quality"],
                "max_dimension": max_dim if (max_dim and max_dim > 0) else None}

    def _stream_health(self, instance_id, stream):
        key = f"{self._PREFIX}{stream}"
        now = time.monotonic()
        last_frame = getattr(self.nodes, "_media_last_frame", {}).get(key)
        base = {
            "frames_received": getattr(self.nodes, "_media_received", {}).get(key, 0),
            "frames_published": getattr(self.nodes, "_media_published", {}).get(key, 0),
            "last_frame_age_s": None if last_frame is None else max(0.0, now - last_frame),
        }
        relay_alive, relay_err, relay_status = self._relay_health()
        if relay_alive is not None:
            base["relay_alive"] = relay_alive
            rstream = (relay_status.get("streams") or {}).get(stream) if isinstance(relay_status, dict) else None
            if isinstance(rstream, dict):
                base["relay_emitted"] = rstream.get("emitted", 0)
                base["relay_failures"] = rstream.get("failures", 0)

        if instance_id not in self._active:
            return {"state": "idle", "readiness": "idle", "fresh": False, "error": None, **base}, relay_status

        started_at = self._started_at.get(instance_id, now)
        has_frame = last_frame is not None and last_frame >= started_at
        fresh = has_frame and (now - last_frame) < EXT_CAMERA_STALE_SECONDS
        error = self._relay_error or relay_err or getattr(self.nodes, "_media_errors", {}).get(key)
        if not error and has_frame and (now - last_frame) >= EXT_CAMERA_STALE_SECONDS:
            error = f"相机流 {stream} 断流，超过 {EXT_CAMERA_STALE_SECONDS:.0f} 秒未收到新帧"
        elif not error and not has_frame and (now - started_at) >= EXT_CAMERA_STARTUP_SECONDS:
            error = f"相机流 {stream} 启动超时，超过 {EXT_CAMERA_STARTUP_SECONDS:.0f} 秒未收到图像帧"

        if error:
            state, readiness, fresh = "error", "error", False
        else:
            state, readiness = "running", ("running" if fresh else "starting")
        return {"state": state, "readiness": readiness, "fresh": fresh, "error": error, **base}, relay_status

    def _info(self, instance_id):
        if not instance_id:
            ports, declarations = [], []
            for key in sorted(self._active):
                stream = self._configs.get(key)
                if stream in self._streams():
                    ports.append(self._port(stream))
                    declarations.extend(_camera_info_for(self.nodes, stream))
            result = {"state": "running" if ports else "idle", "topic_in": [], "topic_out": ports,
                      "camera_info": declarations, "available_streams": self._available(),
                      "active_instances": sorted(self._active)}
            relay_alive, relay_err, _ = self._relay_health()
            if relay_alive is not None:
                result["relay_alive"] = relay_alive
            if self._relay_error or relay_err:
                result["relay_error"] = self._relay_error or relay_err
            return result

        stream = self._configs.get(instance_id)
        if stream not in self._streams():
            result = {"state": "idle", "readiness": "idle", "fresh": False, "error": None,
                      "instance_id": instance_id, "stream": None, "message": "请先在卡片设置中选择相机流",
                      "frames_received": 0, "frames_published": 0, "last_frame_age_s": None,
                      "topic_in": [], "topic_out": [{"topic": "", "format": "image/jpeg", "desc": self._PORT_DESC}],
                      "camera_info": [], "available_streams": self._available()}
        else:
            rec = self._streams()[stream]
            health, relay_status = self._stream_health(instance_id, stream)
            result = {**health, **self._output_params(stream, relay_status=relay_status),
                      "instance_id": instance_id, "stream": stream,
                      "camera": a3_cameras.STREAMS[stream]["camera"],
                      "title": a3_cameras.STREAMS[stream]["title"],
                      "robot_topic": rec["robot_topic"],
                      "topic_in": [], "topic_out": [self._port(stream)],
                      "camera_info": _camera_info_for(self.nodes, stream),
                      "available_streams": self._available()}
            holder = self._holder(instance_id, stream)
            if holder and instance_id not in self._active:
                result["warning"] = f"相机流 {stream} 正被运行中的卡片 {holder} 使用，本卡启动会失败"
        if instance_id in self._errors:
            result.update(state="error", readiness="error", fresh=False, error=self._errors[instance_id])
        return result

    def dispatch(self, action, args):
        instance_id = str(args.get("instance_id") or "")
        if action == "info":
            with self._lock:
                return self._info(instance_id)
        if action == "stop":
            with self._lock:
                for key in ([instance_id] if instance_id else list(self._active)):
                    self._active.discard(key)
                    self._resumed.discard(key)
                    self._started_at.pop(key, None)
                    self._errors.pop(key, None)
                self._save()
            self._sync_streams()
            with self._lock:
                return self._info(instance_id)
        if action not in ("config", "start"):
            return None
        reconcile = False
        with self._lock:
            try:
                self._require_instance(instance_id)
                if action == "config":
                    stream = args.get("stream")
                    self._require_stream(stream)
                    self._require_free(instance_id, stream)
                    if self._configs.get(instance_id) != stream:
                        self._configs[instance_id] = stream
                        if instance_id in self._active:
                            self._yield_resumed(instance_id, stream)
                            self._started_at[instance_id] = time.monotonic()
                            reconcile = True
                        self._save()
                else:
                    stream = self._configs.get(instance_id)
                    if not stream:
                        raise ValueError("请先在卡片设置中选择相机流")
                    self._require_stream(stream)
                    self._require_free(instance_id, stream)
                    self._yield_resumed(instance_id, stream)
                    if instance_id not in self._active or self._stream_health(instance_id, stream)[0]["state"] == "error":
                        self._started_at[instance_id] = time.monotonic()
                    self._active.add(instance_id)
                    self._resumed.discard(instance_id)
                    self._save()
                    reconcile = True
            except ValueError as exc:
                if instance_id:
                    self._errors[instance_id] = str(exc)
                if action == "config":
                    raise
                return {"state": "error", "error": str(exc), "instance_id": instance_id,
                        "topic_in": [], "topic_out": []}
            self._errors.pop(instance_id, None)
        if reconcile:
            self._sync_streams()
        with self._lock:
            return self._info(instance_id)


class LidarCloudPlugin:
    def __init__(self, nodes):
        self.nodes = nodes

    def get_tool(self):
        return _stream_tool("lidar_cloud", self.nodes.streams["lidar_cloud"], "颈部 Livox 激光雷达点云")

    def start(self):
        pass

    def stop(self):
        pass

    def dispatch(self, action, args):
        if action == "start":
            return {"state": "running"}
        if action == "stop":
            return {"state": "idle"}
        if action == "info":
            stream = self.nodes.streams["lidar_cloud"]
            return {"state": "running",
                    "topic_out": [{"topic": stream["topic"], "format": stream["format"]}]}
        return {"state": "running", **self.nodes.streams["lidar_cloud"]}


class BatteryPlugin:
    """RosMsgWrapper protobuf stream. With the a3_aimdk wheel the payload is decoded
    (bms_datas[1]=in-use pack, [0]=absent); without it the raw wrapper fields pass through."""

    def __init__(self, nodes):
        self.nodes = nodes
        self.has_stream = "battery" in nodes.streams

    def get_tool(self):
        if self.has_stream:
            return _stream_tool("battery", self.nodes.streams["battery"], "电池状态流（电压/电流/电量/充电状态，双电池包）")
        return tool("battery", "sensor", "电池状态（a3_aimdk protobuf 未加载）",
                    topic_out=[{"topic": _core_topic(self.nodes.namespace, "battery"),
                                "format": "data/json"}])

    def start(self):
        pass

    def stop(self):
        pass

    def dispatch(self, action, args):
        if action == "start":
            return {"state": "running"}
        if action == "stop":
            return {"state": "idle"}
        if self.has_stream:
            stream = self.nodes.streams["battery"]
            return {"state": "running",
                    "topic_out": [{"topic": stream["topic"], "format": stream["format"]}]}
        # a3_aimdk wheel 缺失 → 无可解码的数据流：显式声明不可用，而不是
        # 永远返回 running 的占位状态（Agent Core 会把 running 当作可订阅）。
        return {"state": "unavailable",
                "reason": "battery 数据流需要包含 a3_aimdk wheel 和 ros2_plugin_proto 的新 A3 镜像；"
                          "请重新构建并部署镜像后重启驱动"}


class EstopPlugin:
    def __init__(self, nodes):
        self.nodes = nodes
        self.has_stream = "estop" in nodes.streams

    def get_tool(self):
        if self.has_stream:
            return _stream_tool("estop", self.nodes.streams["estop"],
                                "急停状态流（有线/无线/软件急停 + 各类传感器报警）")
        return tool("estop", "sensor", "急停状态（a3_aimdk protobuf 未加载）",
                    topic_out=[{"topic": _core_topic(self.nodes.namespace, "estop"),
                                "format": "data/json"}])

    def start(self):
        pass

    def stop(self):
        pass

    def dispatch(self, action, args):
        if action == "start":
            return {"state": "running"}
        if action == "stop":
            return {"state": "idle"}
        if self.has_stream:
            stream = self.nodes.streams["estop"]
            return {"state": "running",
                    "topic_out": [{"topic": stream["topic"], "format": stream["format"]}]}
        # 同 battery：降级时显式 unavailable，而不是伪装成 running。
        return {"state": "unavailable",
                "reason": "estop 数据流需要包含 a3_aimdk wheel 和 ros2_plugin_proto 的新 A3 镜像；"
                          "请重新构建并部署镜像后重启驱动"}


class ModelPlugin:
    def __init__(self, nodes):
        self.nodes = nodes

    def get_tool(self):
        return tool("model", "resource", "返回 A3 Ultra 的 URDF 模型", {
            "type": "object",
            "properties": {},
        })

    def start(self):
        pass

    def stop(self):
        pass

    def dispatch(self, action, args):
        if action == "start":
            return {"state": "ready"}
        if action == "stop":
            return {"state": "idle"}
        if action == "info":
            return {"state": "ready"}
        return {"urdf": self.nodes.urdf_text()}


# ---------------------------------------------------------------------------
# Motion-control state (MDU :56322 MotionControlActionService)
# ---------------------------------------------------------------------------
_MC_ACTION_PREFIX = "MotionControlAction_"
_MC_STATUS_PREFIX = "MotionControlActionStatus_"
# Postures the firmware holds once entered: status RUNNING is their steady state.
# GET_UP / LIE_DOWN are one-shot sequences reporting stages *_POSCTRL_ING →
# *_FORCECTRL_ING → *_FINISHED (or GET_UP_INITIAL_RESET_FAILED); names taken
# from the MDU motion_control binary, GET_UP_FINISHED also observed live.
_MC_STEADY = {"MOTION", "PD_STAND", "DAMPING", "PASSIVE"}
# Firmware action graph (action_manager/default.yaml, no indirect transitions):
# lying postures only lead to PASSIVE (zero torque), and PASSIVE → PD_STAND → GET_UP.
_MC_LYING = {"LIE_DOWN", "PACKAGE_LIE_DOWN"}


def _mc_down(info: dict) -> bool:
    """On the ground: lie-down finished, or the zero-torque PASSIVE skillpilot ends it in."""
    return _mc_settled(info, "PASSIVE") or any(_mc_settled(info, name) for name in _MC_LYING)


def _mc_name(value) -> str:
    return _strip_prefix(str(value or ""), _MC_ACTION_PREFIX).upper()


def _mc_info(rpc, timeout=None) -> dict:
    """GetAction → {action, status, stage} with enum prefixes stripped."""
    info = (rpc.get_action(timeout) if timeout else rpc.get_action()).get("info") or {}
    stage = info.get("stage")
    return {"action": _mc_name(info.get("current_action")) or "UNKNOWN",
            "status": _strip_prefix(str(info.get("status") or ""), _MC_STATUS_PREFIX).upper() or "UNKNOWN",
            "stage": str(stage.get("description") or "") if isinstance(stage, dict) else ""}


def _mc_settled(info: dict, target: str) -> bool:
    if info["action"] != target or info["status"] == "PREPARE":
        return False
    if target in _MC_STEADY:
        return True
    # Exact stage match: a stale "LIE_DOWN_FINISHED" must not count for GET_UP.
    return info["status"] == "DONE" or info["stage"] == f"ActionStage::{target}_FINISHED"


def _mc_failed(info: dict) -> bool:
    """Current action's own stage reports failure (e.g. GET_UP_INITIAL_RESET_FAILED)."""
    stage = info["stage"]
    return stage.startswith(f"ActionStage::{info['action']}_") and stage.endswith("_FAILED")


def _mc_next(rpc) -> set:
    """Return the action names advertised by the motion controller."""
    out = set()
    commands = rpc.get_next_actions().get("commands", [])  # empty repeated fields may be omitted
    if not isinstance(commands, list):
        raise ValueError("GetNextActions: commands must be a list")
    for item in commands:
        if not isinstance(item, dict) or not isinstance(item.get("action"), str) or not item["action"].strip():
            raise ValueError(f"GetNextActions: invalid command entry {item!r}")
        out.add(_mc_name(item["action"]))
    return out


def _rejected(code: str, reason: str, suggestion: str = "", **extra) -> dict:
    """Uniform actuator rejection: nothing was sent to the robot."""
    out = {"state": "rejected", "code": code, "reason": reason}
    if suggestion:
        out["suggestion"] = suggestion
    out.update(extra)
    return out


def _notify_async(action_id, status, result, tool_name):
    """ACP POST off the caller's thread (it may block up to 5 s)."""
    threading.Thread(target=_acp_notify, args=(action_id, status, result, tool_name),
                     daemon=True, name=f"a3_acp_{action_id}").start()


def _motion_gate(rpc, card: str, timeout=None):
    """Structured rejection for actuators that only act in MOTION, else None."""
    try:
        info = _mc_info(rpc, timeout)
    except Exception as exc:
        return _rejected("NOT_READY", f"无法读取运动控制状态: {exc}",
                         "检查 MDU 连接后重试", current="UNKNOWN")
    if not _mc_settled(info, "MOTION"):
        return _rejected("NOT_READY",
                         f"{card} 需要 MOTION 状态，当前 {info['action']}/{info['status']}",
                         "先调用 mc_mode stand，等待其完成后重试", current=info["action"])
    return None


class _McAbort(Exception):
    def __init__(self, code, reason, info=None):
        super().__init__(reason)
        self.code, self.reason, self.info = code, reason, info


class McModePlugin:
    """mc_mode 卡片：整机姿态切换。

    - stand / lie_down 只走 MDU skillpilot 的 SkillPilotService/PosturalTransition，
      与遥控器、App 同一入口。skillpilot 自己记录姿态（Core Initial=躺、Idle=站），
      只在这条链路里更新；绕过它直接调 MC 会让记录失真，之后遥控器的躺下/接管
      都会被它以“状态异常”拒绝，所以本卡不直接对 MC 发姿态切换。skillpilot 再按
      厂商序列驱动 MC：起立 [PD_STAND →] GET_UP → MOTION，躺下 LIE_DOWN → PASSIVE。
    - 多秒级整机动作，走 ACP，按 GetAction 轮询确认到位后才回报 completed；
      进行中拒绝新的切换（中途打断起身/躺下会摔），不绑定 interrupt hook；
      切换期间 loco 拒绝 move，切换前先让 loco 减速并确认零速帧已发布、推流已停，
      停不稳则不发切换。
    """

    STAND_TIMEOUT_S = 40.0
    LIE_DOWN_TIMEOUT_S = 40.0
    COMPLETION_TIMEOUT_S = 60.0
    POLL_S = 0.25
    STATE_FAILS = 8          # consecutive GetAction failures (~2 s) before giving up
    # skillpilot accepted but MC never left the start posture → its skill did not run.
    START_GRACE_S = 5.0
    # After MOTION, skillpilot's GetUp skill keeps polling until the robot stops
    # stepping (is_walking=false, ~4 s in its log) before switching Core to Idle;
    # other skillpilot requests in that window are rejected, so hold completion.
    STAND_SETTLE_S = 5.0
    RESOURCES = ["base", "leg", "arm_l", "arm_r", "hand_l", "hand_r", "waist", "head"]

    ACTIONS = {
        "get_state": ([], "查询当前姿态、切换状态，以及 stand/lie_down 此刻是否可执行"),
        "stand": ([], "起立到可控站立态 MOTION（经 skillpilot，与遥控器同链路："
                      "[PD_STAND →] GET_UP → MOTION）；完成后 ACP 回报，已在 MOTION 时直接返回 done"),
        "lie_down": ([], "从站立态躺下（经 skillpilot：LIE_DOWN → PASSIVE 零力矩），完成后 ACP 回报；"
                         "已躺下时直接返回 done"),
    }

    def __init__(self, nodes, loco=None):
        self.nodes = nodes
        self.loco = loco
        self._lock = threading.Lock()
        self._active = None      # (action_id, action) of the posture switch in flight
        self._closed = False

    def get_tool(self):
        schema = action_schema(self.ACTIONS, {})
        schema["x-resource"] = list(self.RESOURCES)
        schema["x-completion"] = {"actions": ["stand", "lie_down"],
                                  "timeout": self.COMPLETION_TIMEOUT_S}
        return tool("mc_mode", "actuator",
                    "整机姿态：stand 起立到可控站立态 MOTION（其他运动卡的前提），lie_down 躺下，"
                    "两者与遥控器同走 skillpilot；get_state 查看当前姿态与可执行动作",
                    schema)

    def start(self):
        self._closed = False

    def stop(self):
        self._closed = True

    def dispatch(self, action, args):
        if action == "start":
            return {"state": "ready"}
        if action == "stop":
            return {"state": "idle"}
        if action == "info":
            return {"state": "busy" if self._active else "ready"}
        if action == "get_state":
            return self._get_state()
        if action not in ("stand", "lie_down"):
            return None
        rpc = self.nodes.rpc
        with self._lock:
            if self._active is not None:
                return _rejected("BUSY", f"姿态切换 {self._active[1]} 进行中",
                                 "等待其完成后再试", action_id=self._active[0])
            try:
                info, nxt = _mc_info(rpc), _mc_next(rpc)
            except Exception as exc:
                return _rejected("NOT_READY", f"无法读取运动控制状态: {exc}", "检查 MDU 连接后重试")
            if info["status"] == "PREPARE":
                return _rejected("NOT_READY", f"运动控制正在切换（{info['action']}/PREPARE）",
                                 "稍后重试", current=info["action"])
            plan = self._plan(action, info, nxt)
            if "call" not in plan:     # rejected / already done
                return plan
            action_id = f"mc_{action}_{uuid4().hex[:8]}"
            self._active = (action_id, action)
        # Block new walks first, then require the stream to be fully stopped (zero
        # frames published, publisher exited) before either posture RPC is sent.
        if self.loco is not None and not self.loco.block(f"mc_mode {action}"):
            self._release(action_id)
            return _rejected("LOCO_NOT_STOPPED", "行走推流未能确认停止（零速帧发布失败或停止超时），未发送姿态切换",
                             "用 loco info 确认已停下后重试", current=info["action"])
        if plan["call"]:
            rejection = self._request_skillpilot(action, info)
            if rejection is not None:
                self._release(action_id)
                return rejection
        threading.Thread(target=self._run, args=(action_id, action, info["action"], plan),
                         daemon=True, name=f"a3_{action_id}").start()
        return {"state": "accepted", "action_id": action_id, "from": info["action"]}

    def _release(self, action_id):
        """End the posture switch ``action_id``: clear the BUSY slot and let loco walk again."""
        with self._lock:
            if self._active and self._active[0] == action_id:
                if self.loco is not None:
                    self.loco.unblock()
                self._active = None

    # -- planning ---------------------------------------------------------------

    def _plan(self, action, info, nxt):
        """Return {"call", "targets", "allowed"} or a reply dict (rejected / already done).

        ``call`` False = skillpilot's skill is already running (started by the
        remote/App), only track it. ``allowed`` = MC actions its sequence passes.
        """
        current = info["action"]
        allowed = sorted(nxt)
        if _mc_failed(info):
            return _rejected("ROBOT_FAILED", f"固件报告 {current} 失败（{info['stage']}）",
                             "人工检查机器人姿态与周围环境后再操作", current=current, stage=info["stage"])
        if action == "stand":
            if _mc_settled(info, "MOTION"):
                return {"state": "done", "current": "MOTION", "changed": False}
            if current in _MC_LYING and not _mc_settled(info, current):
                return _rejected("NOT_READY", f"{current} 尚未完成（{info['stage'] or info['status']}）",
                                 "等待躺下完成后再 stand", current=current)
            if current not in ("GET_UP", "PD_STAND", "PASSIVE", "DAMPING") and current not in _MC_LYING:
                return _rejected("NOT_ALLOWED", f"当前 {current} 下不支持起立（可切换: {allowed}）",
                                 "确认机器人处于躺下/零力矩/阻尼姿态；AVATAR 等模式请先由厂商 App 退出",
                                 current=current, next_actions=allowed)
            return {"call": current != "GET_UP", "targets": ("MOTION",),
                    "allowed": {current, "PASSIVE", "PD_STAND", "GET_UP", "MOTION"}}
        # lie_down
        if _mc_down(info):
            return {"state": "done", "current": current, "changed": False}
        if current != "LIE_DOWN" and "LIE_DOWN" not in nxt:
            return _rejected("NOT_ALLOWED", f"当前 {current} 下固件不允许躺下（可切换: {allowed}）",
                             "先 mc_mode stand 到 MOTION 再躺下", current=current, next_actions=allowed)
        return {"call": current != "LIE_DOWN", "targets": ("PASSIVE",),
                "allowed": {current, "LIE_DOWN", "PASSIVE"}}

    def _request_skillpilot(self, action, info):
        """Send PosturalTransition; a rejection dict if skillpilot refused, else None."""
        kind = "GetUp" if action == "stand" else "LieDown"
        try:
            self.nodes.rpc.postural_transition(kind)
        except RpcError as exc:
            return _rejected("SKILLPILOT_REJECTED", str(exc),
                             "skillpilot 拒绝了姿态切换（如正在行走、被其他功能占用）；稍后重试，"
                             "或用遥控器/App 确认同样的操作是否可行", current=info["action"])
        except Exception as exc:
            return _rejected("SKILLPILOT_ERROR", f"调用 skillpilot PosturalTransition 失败: {exc}",
                             "检查 MDU skillpilot（:52893）是否在运行", current=info["action"])
        return None

    # -- worker -----------------------------------------------------------------

    def _run(self, action_id, action, start_action, plan):
        timeout = self.STAND_TIMEOUT_S if action == "stand" else self.LIE_DOWN_TIMEOUT_S
        deadline = time.monotonic() + timeout
        status, result = "error", {}
        try:
            info = self._wait(plan["targets"], plan["allowed"], deadline,
                              start=start_action if plan["call"] else None)
            if action == "stand":
                info = self._hold(info, self.STAND_SETTLE_S)
            status, result = "completed", {"current": info["action"]}
        except _McAbort as exc:
            status = "cancelled" if exc.code == "CANCELLED" else "error"
            result = {"code": exc.code, "reason": exc.reason,
                      "current": (exc.info or {}).get("action", "UNKNOWN")}
        except Exception as exc:
            result = {"code": "STATE_UNAVAILABLE", "reason": str(exc)}
        finally:
            self._release(action_id)
        _acp_notify(action_id, status, result, "mc_mode")

    def _hold(self, info, seconds):
        """Keep watching for ``seconds`` that the posture stays put.

        Only fresh readings count: the hold ends on a successful GetAction, and
        STATE_FAILS consecutive failures abort instead of reporting settled.
        """
        end = time.monotonic() + seconds
        fails = 0
        while time.monotonic() < end or fails:
            if self._closed:
                raise _McAbort("CANCELLED", "驱动停止，不再跟踪本次切换", info)
            time.sleep(self.POLL_S)
            try:
                latest = _mc_info(self.nodes.rpc)
                fails = 0
            except Exception as exc:
                fails += 1
                if fails >= self.STATE_FAILS:
                    raise _McAbort("STATE_UNAVAILABLE", f"确认站稳期间连续读取 GetAction 失败: {exc}", info)
                continue
            if not _mc_settled(latest, info["action"]):
                raise _McAbort("INTERRUPTED", f"到位后状态变为 {latest['action']}/{latest['status']}", latest)
            info = latest
        return info

    def _wait(self, targets, allowed, deadline, start=None):
        """Poll GetAction until a target settles; ``start`` arms the did-it-begin check."""
        last, fails = None, 0
        begun_by = time.monotonic() + self.START_GRACE_S if start else None
        while time.monotonic() < deadline:
            if self._closed:
                raise _McAbort("CANCELLED", "驱动停止，不再跟踪本次切换", last)
            try:
                info = _mc_info(self.nodes.rpc)
                fails = 0
            except Exception as exc:
                fails += 1
                if fails >= self.STATE_FAILS:
                    raise _McAbort("STATE_UNAVAILABLE", f"连续读取 GetAction 失败: {exc}", last)
                time.sleep(self.POLL_S)
                continue
            last = info
            if any(_mc_settled(info, target) for target in targets):
                return info
            if _mc_failed(info):
                raise _McAbort("ROBOT_FAILED", f"固件报告 {info['action']} 失败（{info['stage']}）", info)
            if info["stage"].startswith("ActionStage::FALL_PROTECT"):
                raise _McAbort("INTERRUPTED", f"切换过程中触发跌倒保护（{info['stage']}）", info)
            if info["action"] not in allowed:
                raise _McAbort("INTERRUPTED", f"切换过程中状态变为 {info['action']}", info)
            if begun_by is not None:
                if info["action"] != start:
                    begun_by = None
                elif time.monotonic() > begun_by:
                    raise _McAbort("NOT_STARTED", f"skillpilot 已受理，但 {self.START_GRACE_S:.0f} 秒内"
                                                  f"运动控制仍停在 {start}", info)
            time.sleep(self.POLL_S)
        raise _McAbort("TIMEOUT", f"等待 {'/'.join(targets)} 到位超时", last)

    def _get_state(self):
        try:
            info, nxt = _mc_info(self.nodes.rpc), _mc_next(self.nodes.rpc)
        except Exception as exc:
            return _rejected("NOT_READY", f"无法读取运动控制状态: {exc}", "检查 MDU 连接后重试")
        current = info["action"]
        switching = info["status"] == "PREPARE" or _mc_failed(info)
        down = _mc_down(info)
        stand_ok = (not switching and not _mc_settled(info, "MOTION")
                    and (down or current in ("PD_STAND", "DAMPING", "GET_UP")))
        return {"current": current, "status": info["status"], "stage": info["stage"],
                "ready_for_motion": _mc_settled(info, "MOTION"),
                "lying": down,
                "busy": self._active[1] if self._active else None,
                "can": {"stand": stand_ok,
                        "lie_down": not switching and not down and "LIE_DOWN" in nxt},
                "next_actions": sorted(nxt)}


@dataclass(frozen=True)
class LocoOdometry:
    stamp_ns: int
    observed_at: float
    frames: tuple
    yaw_deg: float
    rate_deg_s: float

    MAX_AGE_S = 0.40

    @classmethod
    def from_odometry(cls, msg, clock_ns):
        stamp = msg.header.stamp
        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        age = (clock_ns - stamp_ns) / 1e9
        frames = (msg.header.frame_id, msg.child_frame_id)
        if stamp_ns <= 0 or not -0.05 <= age <= cls.MAX_AGE_S or not all(frames):
            return None
        q = msg.pose.pose.orientation
        norm_sq = q.w**2 + q.x**2 + q.y**2 + q.z**2
        rate = math.degrees(msg.twist.twist.angular.z)
        if not 0.9 <= norm_sq <= 1.1 or not math.isfinite(rate):
            return None
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), norm_sq - 2 * (q.y**2 + q.z**2))
        return cls(stamp_ns, time.monotonic() - max(0.0, age), frames, math.degrees(yaw), rate)


class RelativeTurn:
    """Drive angular demand from signed, unwrapped leg-odometry displacement."""

    TOLERANCE_DEG = 1.0
    SETTLE_S = 0.30
    STILL_DEG_S = 3.0
    MAX_RATE_DEG_S = math.degrees(0.30)  # Preserve the turn controller's physical rate ceiling.
    MAX_RATIO = 0.30  # Fraction of the firmware yaw limit in each direction.
    STALL_S = 3.0
    FINAL_CORRECTION_S = 6.0
    HEADING_GAIN = 1.5  # deg/s per degree of heading error

    def __init__(self, angle, heading, rate_limits, firmware_limits, now, translation_s=0.0):
        self.angle = angle
        self.heading = heading
        self.travel = 0.0
        self.tolerance = min(self.TOLERANCE_DEG, abs(angle) / 10)
        self.translation_end = now + translation_s
        self.nominal_rate = angle / translation_s if translation_s else 0.0
        self.rate_limits = rate_limits
        self.final_limits = (max(rate_limits[0], -self.MAX_RATE_DEG_S, self.MAX_RATIO * firmware_limits[0]),
                             min(rate_limits[1], self.MAX_RATE_DEG_S, self.MAX_RATIO * firmware_limits[1]))
        self.settled_since = None
        self.best_error = abs(angle)
        self.last_progress = now

    def measurement(self):
        return {"angle_deg": self.angle, "measured_angle_deg": self.travel,
                "error_deg": self.angle - self.travel}

    def update(self, sample, now, command_stopped):
        if sample is None or now - sample.observed_at > LocoOdometry.MAX_AGE_S:
            return 0.0, ("error", {"code": "ODOM_UNAVAILABLE", **self.measurement()})
        previous = self.heading
        elapsed = (sample.stamp_ns - previous.stamp_ns) / 1e9
        delta = math.remainder(sample.yaw_deg - previous.yaw_deg, 360.0)
        if (sample.frames != previous.frames or not 0 <= elapsed <= LocoOdometry.MAX_AGE_S
                or abs(delta) > 2.0 + 180.0 * elapsed or (elapsed == 0 and delta != 0)):
            return 0.0, ("error", {"code": "ODOM_DISCONTINUITY", **self.measurement()})
        self.travel += delta
        self.heading = sample
        error = self.angle - self.travel
        translating = now < self.translation_end
        if not translating and abs(error) <= self.tolerance:
            self.last_progress = now
            self.best_error = abs(error)
            if not command_stopped or abs(sample.rate_deg_s) > self.STILL_DEG_S:
                self.settled_since = None
            elif elapsed > 0:
                if abs(delta) > self.STILL_DEG_S * elapsed or self.settled_since is None:
                    self.settled_since = sample.stamp_ns
                if (sample.stamp_ns - self.settled_since) / 1e9 >= self.SETTLE_S:
                    return 0.0, ("completed", self.measurement())
            return 0.0, None
        self.settled_since = None
        demand = self.HEADING_GAIN * error
        low, high = self.final_limits
        if translating:
            # Track a heading progressing from the measured origin to the target over duration.
            tracking_error = error - self.nominal_rate * (self.translation_end - now)
            demand = self.nominal_rate + self.HEADING_GAIN * tracking_error
            low, high = self.rate_limits
            if abs(tracking_error) <= self.tolerance:
                self.best_error = abs(error)
                self.last_progress = now
        if self.best_error - abs(error) >= min(0.25, self.tolerance / 2):
            self.best_error = abs(error)
            self.last_progress = now
        if now - self.last_progress > self.STALL_S:
            return 0.0, ("error", {"code": "TURN_STALLED", **self.measurement()})
        demand = max(low, min(high, demand))
        if not translating and demand == 0:
            return 0.0, ("error", {"code": "TURN_DIRECTION_UNAVAILABLE", **self.measurement()})
        return demand, None


class LocoPlugin:
    """loco 卡片：双足行走速度控制。

    链路与厂商 T_LocomotionVelocity.py 一致：完整 MotionControlLocomotionVelocityChannel
    （header + data），control_source=SAFE，mode=NAVIGATION(20)，20 Hz 持续下发，
    停止时下发零速；ROS 侧经 AimRT ros2 后端的 RosMsgWrapper 话题送达 MDU。

    - 有平移时 duration 必填（≤60 s），到时平移减速至零。有转角时按腿部里程计跟踪目标朝向。
    - 原地转动从停稳朝向起算。所有带转角的动作都要角度到位并且停稳后才完成。
    - 平移 move 可直接接管，旧任务 cancelled(superseded)。
    - stop_move / stop / interrupt hook：减速到零后结束，旧任务 cancelled。
    - 速度按 ACCEL/DECEL 斜坡变化（厂商要求大幅变化分步过渡）。
    - 行走中 2 Hz 监视 GetAction，离开 MOTION 或超过 MONITOR_STALE_S 未读到状态即减速停下并报 error。
    - 任务在零速帧发出成功后才结算；零速帧发不出去报 PUBLISH_FAILED。
    - 固件速度限制读不到或不合法时拒绝 move（不退回卡片默认限制）。
    - mc_mode 姿态切换期间（block）拒绝 move。
    """

    RATE_HZ = 20.0
    STOP_FRAMES = 5
    MAX_DURATION_S = 60.0
    COMPLETION_TIMEOUT_S = 75.0
    LOCO_MODE = "MotionControl_LocomotionMode_NAVIGATION"   # vendor sample sends 20
    # Card limits; intersected with the firmware's GetVelocityLimitValue.
    CARD_LIMITS = {"forward": (-0.5, 1.0), "lateral": (-0.3, 0.3), "angular": (-45.0, 45.0)}
    YAW_ONLY_MAX_DEG = 180
    TRANSLATING_YAW_MAX_DEG = 45
    ACCEL = {"forward": 0.5, "lateral": 0.5, "angular": 90.0}    # per second, speeding up
    DECEL = {"forward": 1.0, "lateral": 1.0, "angular": 180.0}   # per second, slowing down
    MONITOR_S = 0.5
    MONITOR_RPC_TIMEOUT_S = 0.4   # per GetAction; the client default (5 s) would mask an outage
    MONITOR_STALE_S = 1.5         # wall-clock since the last good reading, checked every frame
    BLOCK_STOP_TIMEOUT_S = 3.0
    CANVAS_AXES = {"forward": "vx", "lateral": "vy", "angular": "vyaw"}
    AXES = tuple(CANVAS_AXES)
    # The former `walk` keys were speed ratios and deg/s; refuse them rather
    # than reinterpret a saved call in the new units.
    LEGACY_KEYS = ("forward", "lateral", "angular", "axis_x", "axis_y", "yaw_z", "axis_z")

    def __init__(self, nodes):
        self.nodes = nodes
        self._lock = threading.Lock()
        self._task = None          # {"id", "target", "deadline", "ending": None | (status, result)}
        self._velocity = dict.fromkeys(self.AXES, 0.0)
        self._stream_limits = dict.fromkeys(self.AXES, (0.0, 0.0))
        self._thread = None
        self._motion_revision = 0  # invalidates admission checks that span a posture change
        self._state_at = 0.0       # monotonic time of the last good GetAction
        self._publish_error = None # why the current/last stream died, None if it stopped cleanly
        self._blocked = None       # reason walks are refused (mc_mode transition)
        self._seq = 0

    def get_tool(self):
        lim = self.CARD_LIMITS
        yaw_only, translating_yaw = self.YAW_ONLY_MAX_DEG, self.TRANSLATING_YAW_MAX_DEG
        schema = action_schema(
            {"move": ([*self.CANVAS_AXES.values(), "duration"],
                      "沿机身 X/Y 轴平移，按腿部里程计转过 vyaw 度并停稳"),
             "stop_move": ([], "减速停下并取消当前行走任务")},
            {
                "vx": {"title": "vx", "type": "number", "default": 0.0, "minimum": lim["forward"][0],
                       "maximum": lim["forward"][1],
                       "description": f"[{lim['forward'][0]:g}, {lim['forward'][1]:g}] m/s，正值前进，负值后退。"},
                "vy": {"title": "vy", "type": "number", "default": 0.0, "minimum": lim["lateral"][0],
                       "maximum": lim["lateral"][1],
                       "description": f"[{lim['lateral'][0]:g}, {lim['lateral'][1]:g}] m/s，正值左移，负值右移。"},
                "vyaw": {"title": "vyaw", "type": "number", "default": 0.0, "minimum": -yaw_only, "maximum": yaw_only,
                         "description": (f"原地相对转角 [{-yaw_only}, {yaw_only}]°。vx 或 vy 非零即为平移。"
                                         f"平移时相对转角 [{-translating_yaw}, {translating_yaw}]°，正值左转，负值右转。"
                                         "平移时平均角速度 vyaw/duration "
                                         f"须在 [{lim['angular'][0]:g}, {lim['angular'][1]:g}]°/s 和固件限速内。")},
                "duration": {"type": "number", "exclusiveMinimum": 0, "maximum": self.MAX_DURATION_S,
                             "description": (f"(0, {self.MAX_DURATION_S:g}] s，平移必填，到时平移减速，"
                                             f"朝向最多再修正 {RelativeTurn.FINAL_CORRECTION_S:g} s。原地转角可省略。")},
            },
        )
        # An omitted translation axis has the same zero default as an explicit zero.
        schema["if"] = {"properties": {"action": {"const": "move"}},
                        "not": {"properties": {"vx": {"const": 0}, "vy": {"const": 0}}}}
        schema["then"] = {"properties": {"vyaw": {"minimum": -translating_yaw, "maximum": translating_yaw}}}
        schema["x-resource"] = ["base", "leg"]
        schema["x-completion"] = {"actions": ["move"], "timeout": self.COMPLETION_TIMEOUT_S}
        schema["x-hooks"] = {"on_interrupt_motion": {"action": "stop_move"},
                             "on_interrupt_all": {"action": "stop_move"}}
        return tool("loco", "actuator",
                    "vx 前后速度、vy 侧向速度（m/s），vyaw 相对转角（°）。平移到时减速，"
                    "转角由腿部里程计确认到位并停稳后完成。等完成后再转下一次。需先进入 MOTION", schema)

    def start(self):
        pass

    def stop(self):
        self.halt("plugin_stopped", wait=True)

    def dispatch(self, action, args):
        if action == "start":
            return {"state": "ready"}
        if action == "info":
            return self._status()
        if action == "stop":
            self.halt("cancelled_by_request", wait=False)
            return {"state": "idle"}
        if action == "stop_move":
            action_id = self.halt("cancelled_by_request", wait=False)
            return {"state": "stopping" if action_id else "idle", "stopping": action_id}
        if action != "move":
            return None
        return self._move(args)

    # -- public helpers for other cards ----------------------------------------

    def halt(self, reason, wait=False):
        """Ramp to zero and end the current walk (cancelled). Returns its action_id."""
        with self._lock:
            task = self._task
            if task is not None and task["ending"] is None:
                task["target"] = dict.fromkeys(self.AXES, 0.0)
                task["ending"] = ("cancelled", {"reason": reason})
            thread = self._thread
        if wait and thread is not None:
            thread.join(timeout=3.0)
        return task["id"] if task else None

    def block(self, reason) -> bool:
        """Refuse new walks (BUSY) until unblock(), and stop the current stream.

        True once the stream that was running has exited after delivering its
        zero frames (or none was running); False if it is still running after
        BLOCK_STOP_TIMEOUT_S or died on a publish error.
        """
        with self._lock:
            self._motion_revision += 1
            self._blocked = reason
            if self._thread is None:
                if self._publish_error is None:
                    return True
                # A previous stream died without confirming a stop. Retry its zero
                # frames while walks are blocked before allowing a posture change.
                self._start_stream()
        self.halt(reason)
        deadline = time.monotonic() + self.BLOCK_STOP_TIMEOUT_S
        while True:
            with self._lock:
                if self._thread is None:
                    return self._publish_error is None
            if time.monotonic() >= deadline:
                return False
            time.sleep(0.02)

    def unblock(self):
        with self._lock:
            self._blocked = None

    # -- move -------------------------------------------------------------------

    def _busy(self):
        return _rejected("BUSY", f"{self._blocked} 进行中，暂不接受行走", "等待姿态切换完成后重试")

    @classmethod
    def _display_axes(cls, values):
        return {cls.CANVAS_AXES.get(axis, axis): value for axis, value in values.items()}

    def _require_velocity_subscriber(self):
        publisher = self.nodes.locomotion_pub
        if publisher is None:
            raise RuntimeError("未创建速度发布者，请检查 ros2_plugin_proto")
        if publisher.get_subscription_count() == 0:
            raise RuntimeError(f"速度话题 {publisher.topic_name} 当前匹配的 DDS 订阅者为 0")

    def _move(self, args):
        legacy = [key for key in self.LEGACY_KEYS if key in args]
        if legacy:
            return _rejected("INVALID_ARG", f"参数 {', '.join(legacy)} 已停用",
                             "改用 vx/vy（m/s）与 vyaw（相对转角，°）")
        target = {}
        try:
            for axis, key in self.CANVAS_AXES.items():
                target[axis] = float(args.get(key) or 0.0)
            duration = float(args["duration"]) if "duration" in args else None
        except (TypeError, ValueError, OverflowError):
            return _rejected("INVALID_ARG", "vx/vy/vyaw/duration 必须是数字")
        if not all(math.isfinite(value) for value in target.values()):
            return _rejected("INVALID_ARG", "速度与角度必须是有限数")
        translating = target["forward"] != 0.0 or target["lateral"] != 0.0
        turning = not translating and target["angular"] != 0.0
        max_yaw = self.TRANSLATING_YAW_MAX_DEG if translating else self.YAW_ONLY_MAX_DEG
        if abs(target["angular"]) > max_yaw:
            mode = "平移" if translating else "原地转动"
            return _rejected("INVALID_ARG", f"{mode}时 vyaw={target['angular']:g}° 超出 [{-max_yaw}, {max_yaw}]°",
                             limits={"vyaw": [-max_yaw, max_yaw]})
        if not turning and duration is None:
            return _rejected("INVALID_ARG", "有平移时 duration 必填")
        if duration is not None and not 0.0 < duration <= self.MAX_DURATION_S:
            return _rejected("INVALID_ARG", f"duration={duration:g} 超出 (0, {self.MAX_DURATION_S:g}]")
        request = self._display_axes(target)
        if not turning:
            # vyaw is always an angle; while translating it is turned over the duration.
            target["angular"] /= duration
            if not math.isfinite(target["angular"]):
                return _rejected("INVALID_ARG", "vyaw/duration 超出可表示的角速度范围", "减小转角或延长 duration")
        with self._lock:
            if self._blocked is not None:
                return self._busy()
            motion_revision = self._motion_revision
        try:
            firmware = self._firmware_limits()
        except Exception as exc:
            return _rejected("NOT_READY", f"无法获取固件速度限制: {exc}",
                             "检查 MDU 连接与 MotionControlMotionService/GetVelocityLimitValue 后重试")
        limits = {axis: (max(firmware[axis][0], low), min(firmware[axis][1], high))
                  for axis, (low, high) in self.CARD_LIMITS.items()}
        for axis in self.AXES:
            low, high = limits[axis]
            if turning and axis == "angular":
                if (target[axis] > 0 and high <= 0) or (target[axis] < 0 and low >= 0):
                    return _rejected("NOT_READY", "固件不允许向目标方向转动")
                continue
            if not low <= target[axis] <= high:
                input_limits = {"vx": list(limits["forward"]), "vy": list(limits["lateral"]),
                                "vyaw": [-max_yaw, max_yaw]}
                if axis == "angular":
                    return _rejected("INVALID_ARG",
                                     f"vyaw={request['vyaw']:g}° 在 {duration:g} s 内需 {target[axis]:g}°/s，"
                                     f"超出 [{low:g}, {high:g}]°/s", "减小 vyaw 或延长 duration",
                                     limits=input_limits, required_rate_deg_s=target[axis], rate_limits_deg_s=[low, high])
                name = self.CANVAS_AXES[axis]
                return _rejected("INVALID_ARG", f"{name}={target[axis]:g} 超出 [{low:g}, {high:g}]",
                                 limits=input_limits)
        if not any(target.values()):
            return _rejected("INVALID_ARG", "三个速度都为 0", "停止请用 stop_move")
        rejected = _motion_gate(self.nodes.rpc, "loco")
        if rejected:
            return rejected
        try:
            self._require_velocity_subscriber()
        except Exception as exc:
            return _rejected("NOT_READY", str(exc))
        action_id = f"loco_move_{uuid4().hex[:8]}"
        with self._lock:
            # Re-checked under the lock block() takes: a walk either lands before
            # the block (and is halted by it) or is refused here.
            if self._blocked is not None:
                return self._busy()
            old = self._task
            if self._motion_revision != motion_revision:
                return _rejected("NOT_READY", "行走校验期间运动控制状态已变化，请重试")
            if old and old["ending"] and old["ending"][0] == "error":
                return _rejected("NOT_READY", "上一行走任务因异常正在减速，请等停稳后重试")
            now = time.monotonic()
            command = dict(target)
            turn = None
            budget = self.MAX_DURATION_S if turning else duration
            if request["vyaw"]:
                if turning and (old is not None or any(self._velocity.values())):
                    return _rejected("BUSY", "等当前动作停稳并完成后再执行相对转角")
                heading = self.nodes.loco_odometry
                if heading is None or now - heading.observed_at > LocoOdometry.MAX_AGE_S:
                    return _rejected("NOT_READY", "相对转角需要新鲜的腿部里程计")
                if turning and abs(heading.rate_deg_s) > RelativeTurn.STILL_DEG_S:
                    return _rejected("BUSY", "机身仍在转动，请等停稳")
                turn = RelativeTurn(request["vyaw"], heading, limits["angular"], firmware["angular"], now,
                                    translation_s=0.0 if turning else duration)
                command["angular"] = 0.0
                if not turning:
                    budget += RelativeTurn.FINAL_CORRECTION_S
            # A takeover may narrow or disable the direction used by the previous move.
            for axis in self.AXES:
                low, high = limits[axis]
                self._velocity[axis] = max(low, min(self._velocity[axis], high))
            self._stream_limits = firmware  # Normalize frames against the robot's full directional limits.
            self._task = {"id": action_id, "target": command, "request": request,
                          "duration": duration, "turn": turn,
                          "deadline": now + budget, "ending": None}
            if self._thread is None:
                self._state_at = time.monotonic()    # the MOTION gate just read it
                self._start_stream()
        if old is not None:
            # If the old walk is still here, its zero frame hasn't been confirmed.
            # An expired walk taken over during braking cannot report completion.
            ending = old["ending"]
            result = (ending[1] if ending and ending[0] == "cancelled"
                      else {"reason": "superseded", "by": action_id})
            _notify_async(old["id"], "cancelled", result, "loco")
        reply = {"state": "accepted", "action_id": action_id, "target": request,
                 "superseded": old["id"] if old else None}
        if turn is not None:
            reply.update(angle_deg=turn.angle, timeout_s=budget)
        if not turning:
            reply["duration"] = duration
        if target["lateral"]:
            reply["target_lateral_ratio"] = self._velocity_ratio(target["lateral"], firmware["lateral"])
        return reply

    def _firmware_limits(self):
        """Read the full, signed speed limits for this move, before applying card caps.

        Convert angular rad/s to deg/s. A missing field is 0 (proto3 JSON omits
        zero values). Unreadable or malformed limits raise and the walk is rejected.
        """
        v = self.nodes.rpc.get_velocity_limit().get("vel_limit_value")
        if not isinstance(v, dict) or not v:
            raise ValueError(f"响应缺少 vel_limit_value: {v!r}")
        limits = {}
        for axis, scale in (("forward", None), ("lateral", None), ("angular", math.degrees)):
            pair = []
            for end in ("min", "max"):
                value = v.get(f"{axis}_velocity_limit_{end}", 0.0)
                if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
                    raise ValueError(f"{axis}_velocity_limit_{end}={value!r} 不是有效数字")
                pair.append(scale(value) if scale else float(value))
            low, high = pair
            if not -math.inf < low <= 0.0 <= high < math.inf:
                raise ValueError(f"{axis} 固件限制 [{low:g}, {high:g}] 不合法（需有限且 min ≤ 0 ≤ max）")
            limits[axis] = (low, high)
        return limits

    # -- streaming --------------------------------------------------------------

    def _start_stream(self):
        """Called with the loco lock held, for a walk or to retry unconfirmed stop frames."""
        self._publish_error = None
        self._thread = threading.Thread(target=self._stream, daemon=True, name="a3_loco_stream")
        self._thread.start()

    @staticmethod
    def _velocity_ratio(speed, limits):
        """Encode a signed rate against full directional firmware limits in the same units (§7.1.4)."""
        low, high = limits
        if speed > 0 and high > 0:
            return min(speed, high) / high
        if speed < 0 and low < 0:
            return max(speed, low) / -low
        return 0.0

    def _frame(self, velocity, firmware_limits):
        now = time.time()
        self._seq += 1
        return {
            "header": {"seq": self._seq,
                       "timestamp": {"seconds": int(now), "nanos": int((now % 1.0) * 1e9),
                                     "ms_since_epoch": int(now * 1000)},
                       "frame_id": "phanthymotus_a3",
                       "control_source": "ControlSource_SAFE",
                       "uuid": ""},
            "data": {"mode": self.LOCO_MODE,
                     "forward_velocity": self._velocity_ratio(velocity["forward"], firmware_limits["forward"]),
                     "lateral_velocity": self._velocity_ratio(velocity["lateral"], firmware_limits["lateral"]),
                     "angular_velocity": self._velocity_ratio(velocity["angular"], firmware_limits["angular"])},
        }

    def _ramp(self, target, dt):
        for axis in self.AXES:
            cur, goal = self._velocity[axis], target[axis]
            speeding_up = abs(goal) > abs(cur) and goal * cur >= 0
            step = (self.ACCEL if speeding_up else self.DECEL)[axis] * dt
            self._velocity[axis] = goal if abs(goal - cur) <= step else cur + math.copysign(step, goal - cur)

    def _publish_velocity(self, velocity, firmware_limits):
        try:
            self._require_velocity_subscriber()
        except Exception:
            # Still attempt a stop frame in case discovery recovers during this tick.
            self.nodes.publish_wrapper("locomotion_pub", self._frame(dict.fromkeys(self.AXES, 0.0), firmware_limits))
            raise
        self.nodes.publish_wrapper("locomotion_pub", self._frame(velocity, firmware_limits))

    def _stream(self):
        """20 Hz publisher: ramps toward the active task's target, settles a task
        only after its zero frame was published, and exits after STOP_FRAMES
        zero frames with no task left."""
        dt = 1.0 / self.RATE_HZ
        monitor_stop = threading.Event()
        threading.Thread(target=self._monitor, args=(monitor_stop, threading.current_thread()), daemon=True,
                         name="a3_loco_monitor").start()
        zero_frames = 0
        next_tick = time.monotonic()
        try:
            while True:
                with self._lock:
                    task = self._task
                    firmware_limits = self._stream_limits
                    if task is not None and task["ending"] is None:
                        now = time.monotonic()
                        stale = now - self._state_at
                        if stale >= self.MONITOR_STALE_S:
                            task["ending"] = ("error", {"code": "STATE_UNAVAILABLE",
                                                        "reason": f"{stale:.1f} 秒未读到 GetAction"})
                        elif task["turn"] is not None:
                            turn = task["turn"]
                            if now >= turn.translation_end:
                                task["target"]["forward"] = task["target"]["lateral"] = 0.0
                            if now >= task["deadline"]:
                                task["ending"] = ("error", {"code": "TURN_TIMEOUT", **turn.measurement()})
                            else:
                                demand, ending = turn.update(self.nodes.loco_odometry, now, not any(self._velocity.values()))
                                task["target"]["angular"] = demand
                                task["ending"] = ending
                                if ending and ending[0] == "completed":
                                    ending[1].update(target=task["request"], duration=task["duration"])
                        elif now >= task["deadline"]:
                            task["ending"] = ("completed", {"duration": task["duration"],
                                                            "target": task["request"]})
                        if task["ending"] is not None:
                            task["target"] = dict.fromkeys(self.AXES, 0.0)
                    target = task["target"] if task is not None else dict.fromkeys(self.AXES, 0.0)
                    self._ramp(target, dt)
                    velocity = dict(self._velocity)
                    stopped = not any(velocity.values())
                    if task is None and stopped and zero_frames >= self.STOP_FRAMES:
                        self._thread = None
                        break
                try:
                    self._publish_velocity(velocity, firmware_limits)
                except Exception as exc:
                    self._abort_publish(exc)
                    return
                settle = None
                with self._lock:
                    # A walk that superseded ``task`` meanwhile has already reported it.
                    if stopped and task is not None and task["ending"] is not None and self._task is task:
                        settle, self._task = task, None
                    zero_frames = zero_frames + 1 if stopped and self._task is None else 0
                if settle is not None:
                    _notify_async(settle["id"], *settle["ending"], "loco")
                next_tick += dt
                time.sleep(max(0.0, next_tick - time.monotonic()))
        finally:
            monitor_stop.set()

    def _abort_publish(self, exc):
        """Publishing broke: nothing more can reach the robot, so end the task as error."""
        with self._lock:
            task, self._task, self._thread = self._task, None, None
            self._velocity = dict.fromkeys(self.AXES, 0.0)
            self._publish_error = str(exc)
        print(f"[loco] publish failed: {exc}", flush=True)
        if task is not None:
            _notify_async(task["id"], "error", {"code": "PUBLISH_FAILED", "reason": str(exc)}, "loco")

    def _monitor(self, stop_event, stream_thread):
        """Refresh feedback in MOTION and brake the current walk on a transition."""
        while not stop_event.wait(self.MONITOR_S):
            try:
                info = _mc_info(self.nodes.rpc, timeout=self.MONITOR_RPC_TIMEOUT_S)
            except Exception:
                continue
            with self._lock:
                if self._thread is not stream_thread:
                    return  # a delayed RPC from a previous stream
                if _mc_settled(info, "MOTION"):
                    self._state_at = time.monotonic()
                    continue
                self._motion_revision += 1
                task = self._task
                if task and (task["ending"] is None or task["ending"][0] == "completed"):
                    task["target"] = dict.fromkeys(self.AXES, 0.0)
                    task["ending"] = ("error", {"code": "LEFT_MOTION",
                                                "reason": f"行走中运动控制状态变为 {info['action']}/{info['status']}"})

    def _status(self):
        with self._lock:
            task = self._task
            if task is None:
                velocity = self._display_axes(self._velocity)
                return {"state": "stopping" if any(velocity.values()) else "idle", "velocity": velocity}
            status = {"state": "stopping" if task["ending"] else "walking", "action_id": task["id"],
                      "target": task["request"], "velocity": self._display_axes(self._velocity),
                      "remaining_s": max(0.0, round(task["deadline"] - time.monotonic(), 2))}
            if task["turn"] is not None:
                status.update(task["turn"].measurement())
            return status


class ArmControlPlugin:
    """arm_control 卡片：左/右臂 14 关节位置控制 + 手臂柔顺开关（命名对齐
    tianyi2.0/q5_bundle 的 arm_control；arm_compliance 卡并入 —— 同属 MDU
    运动控制平面）。

    对应 /motion/control/arm_joint_command 话题（sensor_msgs/JointState）+
    MotionControlMotionService/{Enable,Disable,Check}ArmCompliance RPC。
    开发文档 §7.3 硬性要求：
      - 需以 100 Hz 持续下发，指令间隔 ≤ 30 ms，否则机械臂将回到阻尼状态；
      - 速度、力矩字段必须为 0（底层按位置插值规划）；
      - 关节速度上限 4 rad/s；
      - 仅 MOTION 状态下可用；直接控臂前必须先停止 motion_player。
    duration_ms 内由驱动以 100 Hz 重复同一帧；hold=true 时一直下发，直到 release、卡片
    stop、新指令改该侧手臂，或机器人离开 MOTION（独立线程每秒复查，不阻塞下发）。
    柔顺模式下手臂可被外力拖动（示教/人机交互安全），关闭后恢复刚度控制。
    """

    def __init__(self, nodes):
        self.nodes = nodes
        self.held = HeldJoints(JointCommandStream(
            nodes, "arm_command_pub",
            lambda: _motion_gate(nodes.rpc, "arm_control", HOLD_GATE_RPC_TIMEOUT_S), "a3_arm_hold"))

    def get_tool(self):
        named_fields = {}
        for side, names in ARM_JOINTS.items():
            for name in names:
                suffix = name[len(side) + 1:-len("_joint")]
                low, high = _joint_limit(name, ARM_JOINT_LIMITS)
                named_fields[name] = {
                    "type": "number", "minimum": low, "maximum": high,
                    "description": f"{side} {suffix} 目标角度（rad）",
                }
        schema = action_schema(
            {
                "set_position": (list(named_fields), "按具名关节设置手臂目标位置（rad）"),
                "release": (["side"], "结束手臂保持、停止下发；side 可选 left/right/both，默认双臂"),
            },
            {
                "left": {"type": "array", "items": {"type": "number"},
                         "description": "左臂 7 关节 rad，顺序：shoulder_pitch, shoulder_roll, shoulder_yaw, elbow, wrist_roll, wrist_pitch, wrist_yaw"},
                "right": {"type": "array", "items": {"type": "number"},
                          "description": "右臂 7 关节 rad，顺序同左臂"},
                **named_fields,
                "duration_ms": {"type": "integer", "description": "保持时长（毫秒），期间以 100Hz 重复下发同一帧指令；hold=true 时不用", "default": 100},
                "hold": {"type": "boolean", "default": False,
                         "description": "保持：持续下发直到 release、卡片停止、再次指令该侧手臂或机器人离开 MOTION"},
                "side": {"type": "string", "enum": ["left", "right", "both"], "description": "release 的手臂"},
            },
        )
        # 双臂关节 —— side 按调用变化而 schema 是静态的，只声明一侧会让双臂动作
        # 与单臂动作并发抢同一批关节（tianyi arm 同款结论）。
        schema["x-resource"] = ["arm_l", "arm_r"]
        return tool("arm_control", "actuator", "下发双臂 14 关节位置指令 + 手臂柔顺控制"
                                              "（话题 /motion/control/arm_joint_command 需 100Hz 连续下发、间隔 ≤30ms；"
                                              "velocity/effort 固定 0；hold=true 持续下发保持姿势，release 结束；"
                                              "柔顺 Enable/Disable/CheckArmCompliance RPC；"
                                              "先经 mc_mode stand 站立并停止 motion_player）",
                    schema)

    def start(self):
        pass

    def stop(self):
        with self.held.lock:
            self.held.release(("left", "right"), "card_stopped", owner="arm_control")

    def dispatch(self, action, args):
        if action == "start":
            return {"state": "ready"}
        if action == "stop":
            self.stop()
            return {"state": "idle"}
        if action == "info":
            return {"state": "ready", **self.held.state()}
        if action == "release":
            sides = _release_sides(args)
            with self.held.lock:
                self.held.release(sides, "released")
                return {**self.held.state(), "state": "released"}
        # Backward-compatible aliases for callers that used the former
        # arm-compliance card. They are intentionally omitted from the action
        # schema: compliance is a setup/safety operation, not a joint move.
        if action in ("compliance_enable", "compliance_disable", "compliance_check"):
            return jsonable(self.nodes.rpc.arm_compliance(action.replace("compliance_", "")))
        if action not in ("set_position", "send"):
            raise ValueError(f"arm_control: unknown action {action!r}")
        rejected = _motion_gate(self.nodes.rpc, "arm_control")
        if rejected:
            return rejected
        positions = {}
        if action == "set_position":
            positions.update({name: float(args[name]) for names in ARM_JOINTS.values()
                              for name in names if args.get(name) is not None})
        for side in ("left", "right"):
            values = args.get(side) if action == "send" else None
            if values is None:
                continue
            _require(len(values) == 7, f"{side} 臂需要 7 个关节值，收到 {len(values)} 个")
            for joint, value in zip(ARM_JOINTS[side], values):
                positions[joint] = float(value)
        _require(positions, "至少提供 left 或 right 关节位置")
        _check_joint_limits(positions, ARM_JOINT_LIMITS)
        hold = bool(args.get("hold", False))
        duration_ms = int(args.get("duration_ms", 100))
        _require(hold or duration_ms >= 0, "duration_ms 不能为负")
        with self.held.lock:
            commanded = {_joint_side(name) for name in positions}
            frame = self.held.frame(positions, commanded)
            holding = self.held.send(frame, "", commanded, "arm_control", hold, duration_ms)
        result = {"joints": positions, "holding": holding,
                  "state": "holding" if holding else "published"}
        if not holding:
            result["duration_ms"] = duration_ms
        return result


class JointCommandStream:
    """Stream one joint command frame at 100 Hz from a single thread (dev guide §7.3).

    `send` replaces the frame being streamed. With `duration_ms` the stream ends
    after that window; with `None` it keeps going until `release`, the card stops,
    publishing fails or `gate` (checked once a second) rejects — e.g. the robot
    left MOTION. An unreadable state ends it only after GATE_UNKNOWN_LIMIT checks
    in a row, so one dropped RPC does not drop what the hand holds. The O10Hand
    drops back to its default pose 3-4 s after commands stop (A3, 2026-12-17),
    so holding a grasp means the driver keeps sending it.

    The gate is an RPC and runs on its own watcher thread: the publishing thread
    never waits on it, so a slow or timed-out state query cannot open a gap in
    the 100 Hz stream (dev guide §7.3 allows <=30 ms) and let the hand go.
    """

    PERIOD_S = 0.01
    GATE_PERIOD_S = 1.0
    GATE_UNKNOWN_LIMIT = 3

    def __init__(self, nodes, pub_attr, gate, name):
        self.nodes, self.pub_attr, self.gate, self.name = nodes, pub_attr, gate, name
        self._lock = threading.Lock()
        self._positions = None
        self._frame_id = ""
        self._deadline = None
        self._generation = 0
        self._thread = None
        self._watcher = None
        self.ended = None

    def snapshot(self):
        """(positions, held, frame_id) being streamed; held = no end time."""
        with self._lock:
            if self._positions is None:
                return {}, False, ""
            return dict(self._positions), self._deadline is None, self._frame_id

    def send(self, positions, frame_id, duration_ms=None):
        publisher = getattr(self.nodes, self.pub_attr)
        publisher.publish(self.nodes.joint_command_frame(positions, frame_id))
        with self._lock:
            self._generation += 1
            self._positions, self._frame_id = dict(positions), frame_id
            self._deadline = (None if duration_ms is None
                              else time.monotonic() + max(int(duration_ms), 0) / 1000.0)
            self.ended = None
            if self._thread is None:
                self._thread = threading.Thread(target=self._run, daemon=True, name=self.name)
                self._thread.start()
            if self._deadline is None and self._watcher is None:
                self._watcher = threading.Thread(target=self._watch, daemon=True,
                                                 name=f"{self.name}_gate")
                self._watcher.start()

    def release(self, reason="released"):
        with self._lock:
            self._end(reason)

    def _end(self, reason):
        """Called with the lock held."""
        if self._positions is not None:
            self._positions, self._deadline, self.ended = None, None, reason
            self._generation += 1

    def _end_if_current(self, generation, reason):
        with self._lock:
            current = generation == self._generation
            if current:
                self._end(reason)
        if current:
            print(f"[{self.name}] stream ended: {reason}", flush=True)

    def _run(self):
        """Publishing thread: never blocks on anything but the publish itself."""
        while True:
            time.sleep(self.PERIOD_S)
            now = time.monotonic()
            with self._lock:
                if self._positions is None or (self._deadline is not None and now >= self._deadline):
                    if self._positions is not None:
                        self._positions, self.ended = None, "completed"
                    self._thread = None
                    return
                positions, frame_id, generation = self._positions, self._frame_id, self._generation
            try:
                getattr(self.nodes, self.pub_attr).publish(
                    self.nodes.joint_command_frame(positions, frame_id))
            except Exception as exc:
                self._end_if_current(generation, f"publish_failed: {exc}")

    def _watch(self):
        """Gate thread for held streams; exits once nothing is held."""
        unknown = 0
        while True:
            time.sleep(self.GATE_PERIOD_S)
            with self._lock:
                if self._positions is None or self._deadline is not None:
                    self._watcher = None
                    return
                generation = self._generation
            try:
                rejected = self.gate()
            except Exception as exc:
                rejected = {"current": "UNKNOWN", "reason": str(exc)}
            unknown = unknown + 1 if rejected and rejected.get("current") == "UNKNOWN" else 0
            if rejected and (unknown == 0 or unknown >= self.GATE_UNKNOWN_LIMIT):
                self._end_if_current(generation, f"gate_rejected: {rejected.get('reason', rejected)}")


def _joint_side(name):
    return "left" if name.startswith("left_") else "right" if name.startswith("right_") else None


def _release_sides(args):
    side = args.get("side", "both")
    _require(side in ("left", "right", "both"), "release 的 side 只能是 left/right/both")
    return ("left", "right") if side == "both" else (side,)


# Hold re-check of MOTION; same bound as the mc_mode monitor, not the 5 s RPC
# default, so an outage is noticed within GATE_UNKNOWN_LIMIT seconds.
HOLD_GATE_RPC_TIMEOUT_S = 0.4


class HeldJoints:
    """Per-side holds on one JointCommandStream and the card holding each side.

    Every card that drives the same joints shares one of these (arm_control and
    handover the arms, hand_control and handover the hands), so one thread
    publishes each command topic and a card's stop releases only the sides it
    holds. A held side keeps its streamed channels while the other side is
    commanded. Frames of `whole_frame` types (the O10Hand) execute only
    complete, so a released side stays at its last commanded position while
    the other side is held; otherwise its channels leave the frame.
    Callers hold `lock` around a read-modify-send sequence.
    """

    def __init__(self, stream, whole_frame=()):
        self.stream, self.whole_frame = stream, frozenset(whole_frame)
        self.owners = {}
        self.lock = threading.RLock()

    def _streaming(self):
        positions, held, frame_id = self.stream.snapshot()
        if not held:
            self.owners.clear()
        return positions, frame_id

    def frame(self, positions, commanded, base=None):
        """`positions` on top of the streamed channels of held sides it does not command."""
        streaming, _ = self._streaming()
        kept = {n: v for n, v in streaming.items()
                if _joint_side(n) in self.owners.keys() - set(commanded)}
        return {**(base or {}), **kept, **positions}

    def send(self, positions, frame_id, commanded, owner, hold, duration_ms=None):
        owners = {s: o for s, o in self.owners.items() if s not in commanded}
        if hold:
            owners.update(dict.fromkeys(commanded, owner))
        self.stream.send(positions, frame_id, None if owners else duration_ms)
        self.owners = owners
        return sorted(owners)

    def release(self, sides, reason, owner=None):
        """Release `sides` (only those `owner` holds, when given)."""
        streaming, frame_id = self._streaming()
        released = {s for s in sides if s in self.owners and owner in (None, self.owners[s])}
        if not released:
            return
        for side in released:
            del self.owners[side]
        if not self.owners:
            self.stream.release(reason)
            return
        if frame_id not in self.whole_frame:
            streaming = {n: v for n, v in streaming.items() if _joint_side(n) not in released}
        self.stream.send(streaming, frame_id, None)

    def state(self):
        self._streaming()
        return {"holding": sorted(self.owners), "holders": dict(self.owners),
                "hold_ended": self.stream.ended}


class HandControlPlugin:
    """hand_control 卡片：灵巧手张合控制（命名对齐 tianyi2.0/q5_bundle）。

    对应 /motion/control/hand_joint_command 话题（sensor_msgs/JointState）。
    frame_id 标识手部类型：AgiHand（默认）或 O10Hand，当前安装类型可从
    joints 卡片（group=hand）的 frame_id 读取。AgiHand position 为 0~2000 的张合等级。
    O10Hand 每通道 0~4095、方向各不相同；它只执行带齐左右手 20 个通道的指令帧，
    只带一只手时整手跳到固定姿势（2026-12-17 真机），所以另一只手按当前反馈补齐。

    保持：停发后 O10Hand 约 3~4 s 回到默认姿势（2026-12-17 真机），所以 hold=true 时
    由驱动以 100 Hz 持续下发同一帧，直到 release、卡片 stop、新指令覆盖该手，或机器人
    离开 MOTION（每秒复查一次）。一只手保持期间对另一只手的指令会带上保持中的通道，
    不会让它松开；O10Hand 只认整手帧，所以保持期间另一只手也停在最后一次指令的位置。
    """

    GATE_RPC_TIMEOUT_S = HOLD_GATE_RPC_TIMEOUT_S

    def __init__(self, nodes):
        self.nodes = nodes
        self.stream = JointCommandStream(
            nodes, "hand_command_pub",
            lambda: _motion_gate(nodes.rpc, "hand_control", self.GATE_RPC_TIMEOUT_S), "a3_hand_hold")
        self.held = HeldJoints(self.stream, whole_frame=("O10Hand",))

    def get_tool(self):
        schema = action_schema(
            {
                "open": (["side"], "指定手完全张开；side 可选 left/right/both"),
                "close": (["side"], "指定手完全握紧；side 可选 left/right/both"),
                "set_position": (["left", "right"], "按通道顺序设置手指位置；AgiHand 0 张开、2000 握紧，O10Hand 各通道方向不同"),
                "release": ([], "结束保持、停止下发；side 可选，默认双手。停发后手回到厂商默认姿势，要张开请用 open"),
            },
            {
                "side": {"type": "string", "enum": ["left", "right", "both"],
                         "description": "选择左手、右手或双手"},
                "duration_ms": {"type": "integer", "minimum": 100, "maximum": 5000,
                                 "default": 500, "description": "持续下发时长；设备要求关节指令连续发布。hold=true 时不用"},
                "hold": {"type": "boolean", "default": False,
                         "description": "保持：持续下发直到 release、卡片停止、再次指令该手或机器人离开 MOTION"},
                "left": {"type": "array", "minItems": 1, "items": {"type": "number", "minimum": 0, "maximum": HAND_O10_MAX}, "description": "左手各指张合等级；O10Hand 为 0~4096，AgiHand 为 0~2000"},
                "right": {"type": "array", "minItems": 1, "items": {"type": "number", "minimum": 0, "maximum": HAND_O10_MAX}, "description": "右手各指张合等级；O10Hand 为 0~4096，AgiHand 为 0~2000"},
                "hand_type": {"type": "string", "enum": ["AgiHand", "O10Hand"], "default": "AgiHand"},
            },
        )
        # 手指关节 —— 与手臂是独立自由度，可以同时动（tianyi hand 同款结论）。
        schema["x-resource"] = ["hand_l", "hand_r"]
        return tool("hand_control", "actuator", "下发灵巧手张合指令（话题 /motion/control/hand_joint_command，"
                                                "AgiHand 0~2000，O10Hand 0~4095 且整手 20 通道下发，"
                                                "frame_id 区分 AgiHand/O10Hand；hold=true 持续下发保持姿势，release 结束）",
                    schema)

    def start(self):
        pass

    def stop(self):
        with self.held.lock:
            self.held.release(("left", "right"), "card_stopped", owner="hand_control")

    def dispatch(self, action, args):
        return self.command(action, args, "hand_control")

    def command(self, action, args, owner):
        """dispatch on behalf of `owner`, the card that holds what this sends."""
        with self.held.lock:
            return self._dispatch(action, args, owner)

    def _dispatch(self, action, args, owner):
        if action == "start":
            return {"state": "ready"}
        if action == "stop":
            self.stop()
            return {"state": "idle"}
        if action == "info":
            return {"state": "ready", **self.held.state()}
        if action == "release":
            self.held.release(_release_sides(args), "released")
            return {**self.held.state(), "state": "released"}
        if action not in ("open", "close", "set_position", "send"):
            raise ValueError(f"hand_control: unknown action {action!r}")
        hand_type = args.get("hand_type", "AgiHand")
        _require(hand_type in HAND_TYPES, f"未知手部类型 {hand_type!r}，可选 {sorted(HAND_TYPES)}")
        hand_type, live_left, live_right, current = self.nodes.hand_command_layout(hand_type)
        o10 = hand_type == "O10Hand"
        max_value = HAND_O10_MAX if o10 else HAND_COMMAND_MAX
        if o10:
            _require(len(live_left) == len(live_right) == 10 and len(current) == 20,
                     "O10Hand 指令须带齐左右手 20 个通道：尚未收到完整的 hand_state 反馈，无法补齐")
        if action in ("open", "close"):
            side = args.get("side")
            _require(side in ("left", "right", "both"), "open/close 必须指定 side=left/right/both")
            if o10:
                poses = {s: list(O10_HAND_POSES[s][action]) for s in ("left", "right")}
            else:
                count = max(len(live_left), len(live_right), 6)
                values = [0] * count if action == "open" else [max_value] * count
                poses = {"left": values, "right": values}
            args = {**args, "left": poses["left"] if side in ("left", "both") else None,
                    "right": poses["right"] if side in ("right", "both") else None}
            action = "set_position"
        positions = {}
        commanded = set()
        for side in ("left", "right"):
            values = args.get(side)
            if values is None:
                continue
            commanded.add(side)
            live_names = live_left if side == "left" else live_right
            _require(not o10 or len(values) <= len(live_names),
                     f"O10Hand {side} 手最多 {len(live_names)} 个通道，收到 {len(values)} 个")
            for i, value in enumerate(values):
                # Prefer the names reported by the active O10Hand/AgiHand.
                # Some firmware accepts only these channel labels; indexed
                # names remain the documented fallback when no feedback has
                # arrived yet.
                name = live_names[i] if i < len(live_names) else f"{side}_hand_joint_{i}"
                positions[name] = _clamp(float(value), 0.0, max_value, f"{side} 手指 {i}")
        _require(positions, "至少提供 left 或 right 张合等级")
        hold = bool(args.get("hold", False))
        duration_ms = int(args.get("duration_ms", 500))
        _require(hold or 100 <= duration_ms <= 5000, "duration_ms 必须在 100~5000 毫秒之间")
        # A hand that is being held keeps its streamed channels unless this
        # command addresses it; feedback would loosen a grasp that stopped short.
        positions = self.held.frame(positions, commanded, base=current if o10 else None)
        rejected = _motion_gate(self.nodes.rpc, "hand_control")
        if rejected:
            return rejected
        sides = self.held.send(positions, hand_type, commanded, owner, hold, duration_ms)
        result = {"hand_type": hand_type, "positions": positions,
                  "holding": sorted(sides), "state": "holding" if sides else "published"}
        if not sides:
            result["duration_ms"] = duration_ms
        return result


class HandoverPlugin:
    """handover 卡片：递送时接物和交付，只管一只手和双臂。

    present 双臂移到配置的接物姿势、手张开并保持；grasp 握紧并保持，手指停稳后看
    弯曲通道是否比空手合拢的位置提前停住来判断握住没有（O10Hand 没有力反馈，也没有
    张合计数到毫米的标定，只能看手指停在哪里）；没握住也保持握紧、不自动松开。
    give 张开、等 give_wait_s 让人拿走，手臂回到 present 之前的位置，再结束手和臂的
    保持。卡片 stop 时释放本卡的所有保持。导航与整个递送流程由上层 skill 串。

    下发复用 arm_control / hand_control 的同一条流（每个话题一个 100 Hz 线程），
    所以与那两张卡共用 x-resource。
    """

    POLL_S = 0.05
    ARM_STEP_S = 0.02
    FEEDBACK_MAX_AGE_S = 0.5
    BOTH = ("left", "right")

    def __init__(self, nodes, arm, hand, config):
        self.nodes, self.arm, self.hand = nodes, arm, hand
        self.poses = config.get("present_pose") or {}
        self.give_wait_s = float(config.get("give_wait_s", 3.0))
        self.arm_speed = min(float(config.get("arm_speed_rad_s", 0.5)), ARM_MAX_VELOCITY)
        grasp = config.get("grasp") or {}
        self.min_wait_s = float(grasp.get("min_wait_s", 0.5))
        self.settle_s = float(grasp.get("settle_s", 0.3))
        self.settle_counts = float(grasp.get("settle_counts", 30))
        self.settle_timeout_s = float(grasp.get("timeout_s", 4.0))
        self.margin = float(grasp.get("margin_counts", 400))
        self.min_blocked = int(grasp.get("min_blocked", 2))
        self.empty_close = {str(k): float(v) for k, v in (grasp.get("empty_close") or {}).items()}
        self._lock = threading.Lock()
        self._cancel = threading.Event()
        self.phase, self.side, self._arm_home, self.last_grasp = "idle", None, None, None

    def get_tool(self):
        schema = action_schema(
            {
                "present": (["side"], "双臂到接物姿势、手张开并保持"),
                "grasp": ([], "握紧并保持；手指停稳后返回握住没有和各弯曲通道的指令与停住位置。没握住时手仍握紧保持"),
                "give": ([], "手张开，等 give_wait_s 秒，手臂回到 present 之前的位置，结束手和臂的保持"),
                "info": ([], "当前阶段、手和手臂的保持状态、上次 grasp 结果"),
            },
            {"side": {"type": "string", "enum": ["left", "right"], "default": "right",
                      "description": "接物的手"}},
        )
        schema["x-resource"] = ["arm_l", "arm_r", "hand_l", "hand_r"]
        return tool("handover", "actuator",
                    "接物交付：双臂接物姿势 + O10Hand 张开、握紧（按手指提前停住判断握住）、交付后收回；"
                    "手和臂由驱动 100Hz 持续下发保持，卡片停止时释放", schema)

    def start(self):
        pass

    def stop(self):
        self._cancel.set()
        with self._lock:
            self._release_all("card_stopped")
            self._cancel.clear()

    def dispatch(self, action, args):
        if action == "start":
            return {"state": "ready"}
        if action == "stop":
            self.stop()
            return {"state": "idle"}
        if action == "info":
            # Not behind the lock: present/grasp/give run for seconds.
            return self._info()
        with self._lock:
            if action == "present":
                return self._present(args.get("side", "right"))
            if action == "grasp":
                return self._grasp()
            if action == "give":
                return self._give()
        raise ValueError(f"handover: unknown action {action!r}")

    def _info(self):
        with self.hand.held.lock:
            hands = self.hand.held.state()
        with self.arm.held.lock:
            arm = self.arm.held.state()
        return {"state": "ready", "phase": self.phase, "side": self.side,
                "hands": hands, "arm": arm, "last_grasp": self.last_grasp}

    def _release_all(self, reason):
        with self.hand.held.lock:
            self.hand.held.release(self.BOTH, reason, owner="handover")
        with self.arm.held.lock:
            self.arm.held.release(self.BOTH, reason, owner="handover")
        self.phase, self.side, self._arm_home = "idle", None, None

    def _present(self, side):
        _require(side in self.BOTH, "side 只能是 left/right")
        if self.phase != "idle" and side != self.side:
            return _rejected("HANDOVER_IN_PROGRESS", f"{self.side} 手正在接物/持物（{self.phase}）")
        pose = self.poses.get(side) or []
        if not pose:
            return _rejected("PRESENT_POSE_NOT_CONFIGURED",
                             f"配置 plugins.handover.present_pose.{side} 为空，没有接物姿势的关节值")
        joints = [*ARM_JOINTS["left"], *ARM_JOINTS["right"]]
        _require(len(pose) == len(joints),
                 f"plugins.handover.present_pose.{side} 需要 14 个关节值，配置了 {len(pose)} 个")
        target = {name: float(value) for name, value in zip(joints, pose)}
        _check_joint_limits(target, ARM_JOINT_LIMITS)
        if self.nodes.hand_command_layout("AgiHand")[0] != "O10Hand":
            return _rejected("HAND_UNSUPPORTED", "handover 只支持 O10Hand，hand_state 反馈不是 O10Hand")
        start, age = self.nodes.joint_feedback("arm_state")
        if age is None or age > self.FEEDBACK_MAX_AGE_S or not all(n in start for n in joints):
            return _rejected("ARM_FEEDBACK_UNAVAILABLE", "读不到最新的手臂关节反馈（arm_state）")
        rejected = _motion_gate(self.nodes.rpc, "handover")
        if rejected:
            return rejected
        if self.phase == "idle":
            self._arm_home = {n: start[n] for n in joints}
        self.side, self.phase = side, "presenting"
        moved = self._move_arm({n: start[n] for n in joints}, target)
        if moved is not True:
            self._release_all(moved)
            return _rejected("ARM_MOVE_ABORTED", f"手臂移到接物姿势时中止：{moved}")
        opened = self.hand.command("open", {"side": side, "hold": True, "hand_type": "O10Hand"},
                                   "handover")
        if opened.get("state") == "rejected":
            # The arm stays held at the pose; present again or give/stop release it.
            return {**opened, "phase": self.phase}
        self.phase = "presented"
        return {"state": "presented", "side": side, "arm": target,
                "hand": self._side_channels(opened["positions"], side)}

    def _move_arm(self, start, target):
        """Ramp the held 14-joint arm frame to `target` at arm_speed_rad_s.

        True when it got there; otherwise why it stopped (card stopped, or the
        stream ended, e.g. the robot left MOTION).
        """
        span = max(abs(target[n] - start[n]) for n in target)
        steps = max(1, math.ceil(span / self.arm_speed / self.ARM_STEP_S))
        for i in range(1, steps + 1):
            frame = {n: start[n] + (target[n] - start[n]) * i / steps for n in target}
            with self.arm.held.lock:
                if i > 1 and not self.arm.held.stream.snapshot()[1]:
                    return f"arm stream ended: {self.arm.held.stream.ended}"
                self.arm.held.send(frame, "", self.BOTH, "handover", True)
            if self._cancel.wait(self.ARM_STEP_S):
                return "cancelled"
        return True

    @staticmethod
    def _side_channels(positions, side):
        return {n: v for n, v in positions.items() if _joint_side(n) == side}

    def _bend_feedback(self, names):
        positions, age = self.nodes.joint_feedback("hand_state")
        if age is None or age > self.FEEDBACK_MAX_AGE_S or not all(n in positions for n in names):
            return None
        return {n: positions[n] for n in names}

    def _grasp(self):
        if self.phase not in ("presented", "grasped", "not_grasped"):
            return _rejected("NOT_PRESENTED", "还没有 present：手臂不在接物姿势")
        side = self.side
        names = [n for n in self.nodes.hand_command_layout("O10Hand")[2 if side == "right" else 1]
                 if "bent" in n]
        start = self._bend_feedback(names) if names else None
        if start is None:
            return _rejected("HAND_FEEDBACK_UNAVAILABLE", "读不到最新的手指反馈（hand_state）")
        closed = self.hand.command("close", {"side": side, "hold": True, "hand_type": "O10Hand"},
                                   "handover")
        if closed.get("state") == "rejected":
            return closed
        command = {n: closed["positions"][n] for n in names}
        actual, code = self._wait_settled(names)
        result = {"side": side, "settled": code is None,
                  "reference": "empty_close" if all(n in self.empty_close for n in names) else "command",
                  "channels": {n: {"command": command[n], "actual": actual.get(n)} for n in names}}
        if code is None:
            blocked = []
            for n in names:
                ref = self.empty_close.get(n, command[n])
                closing = 1.0 if command[n] >= start[n] else -1.0
                short = (ref - actual[n]) * closing
                result["channels"][n]["short_by"] = round(short, 1)
                if short > self.margin:
                    blocked.append(n)
            result["blocked"] = blocked
            result["held"] = len(blocked) >= self.min_blocked
            if not result["held"]:
                code = "NOT_HELD"
                result["reason"] = (f"只有 {len(blocked)} 个弯曲通道比参考位置提前停住超过 "
                                    f"{self.margin:g}，少于 {self.min_blocked} 个")
        else:
            result["held"] = False
            result["reason"] = {"HAND_NOT_SETTLED": f"{self.settle_timeout_s:g} 秒内手指没有停稳",
                                "HAND_FEEDBACK_UNAVAILABLE": "等待停稳时手指反馈中断",
                                "CANCELLED": "卡片已停止"}[code]
        if code:
            result["code"] = code
        result["state"] = "grasped" if result["held"] else "not_grasped"
        if code != "CANCELLED":
            self.phase = result["state"]
        self.last_grasp = result
        return result

    def _wait_settled(self, names):
        """Last bend positions once no channel moved more than settle_counts for
        settle_s (and at least min_wait_s after the close command), else (last, code)."""
        began = time.monotonic()
        reference, moved_at, last = None, began, {}
        while not self._cancel.wait(self.POLL_S):
            now = time.monotonic()
            current = self._bend_feedback(names)
            if current is None:
                return last, "HAND_FEEDBACK_UNAVAILABLE"
            last = current
            if reference is None or max(abs(current[n] - reference[n]) for n in names) > self.settle_counts:
                reference, moved_at = current, now
            elif now - moved_at >= self.settle_s and now - began >= self.min_wait_s:
                return current, None
            if now - began >= self.settle_timeout_s:
                return current, "HAND_NOT_SETTLED"
        return last, "CANCELLED"

    def _give(self):
        if self.phase == "idle":
            return _rejected("NOT_PRESENTED", "没有在接物/持物，无需交付")
        side = self.side
        opened = self.hand.command("open", {"side": side, "hold": True, "hand_type": "O10Hand"},
                                   "handover")
        if opened.get("state") == "rejected":
            return opened
        self.phase = "giving"
        if self._cancel.wait(self.give_wait_s):
            return {"state": "cancelled", "side": side}
        with self.hand.held.lock:
            self.hand.held.release((side,), "given", owner="handover")
        with self.arm.held.lock:
            current, held, _ = self.arm.held.stream.snapshot()
        home = self._arm_home
        moved = self._move_arm(current, home) if held and current.keys() >= home.keys() else "arm not held"
        self._release_all("given")
        result = {"state": "given", "side": side, "arm_returned": moved is True}
        if moved is not True:
            result["arm_reason"] = moved
        return result


class HeadControlPlugin:
    """head_control 卡片：头部双关节控制（命名对齐 tianyi2.0/q5_bundle）。

    对应 /motion/control/neck_joint_command 话题（sensor_msgs/JointState）。
    """

    def __init__(self, nodes):
        self.nodes = nodes

    def get_tool(self):
        position_fields = {
            "yaw": {"type": "number", "minimum": NECK_LIMITS["head_yaw_joint"][0],
                    "maximum": NECK_LIMITS["head_yaw_joint"][1], "description": "头部偏航目标角（rad）"},
            "pitch": {"type": "number", "minimum": NECK_LIMITS["head_pitch_joint"][0],
                      "maximum": NECK_LIMITS["head_pitch_joint"][1], "description": "头部俯仰目标角（rad）"},
        }
        schema = action_schema(
            {
                "look_left": ([], "向左转头"),
                "look_right": ([], "向右转头"),
                "look_up": ([], "抬头"),
                "look_down": ([], "低头"),
                "center": ([], "头部回中"),
                "set_position": (["yaw", "pitch"], "设置头部偏航/俯仰目标角度（rad）"),
            },
            {
                **position_fields,
                "duration_ms": {"type": "integer", "description": "保持时长（毫秒）", "default": 100},
            },
        )
        # 头部双关节 —— 相机云台同源，与 face_play 共用 head 通道。
        schema["x-resource"] = "head"
        return tool("head_control", "actuator", "下发头部姿态指令（话题 /motion/control/neck_joint_command，"
                                                "head_yaw ∈ [-1.047,1.047] rad，head_pitch ∈ [-0.436,0.262] rad）",
                    schema)

    def start(self):
        pass

    def stop(self):
        pass

    def dispatch(self, action, args):
        if action == "start":
            return {"state": "ready"}
        if action == "stop":
            return {"state": "idle"}
        if action == "info":
            return {"state": "ready"}
        if action not in ("look_left", "look_right", "look_up", "look_down", "center", "set_position", "send"):
            raise ValueError(f"head_control: unknown action {action!r}")
        presets = {
            "look_left": {"yaw": 0.6, "pitch": 0.0}, "look_right": {"yaw": -0.6, "pitch": 0.0},
            "look_up": {"yaw": 0.0, "pitch": 0.15}, "look_down": {"yaw": 0.0, "pitch": -0.3},
            "center": {"yaw": 0.0, "pitch": 0.0},
        }
        # A canvas may retain set_position fields when switching actions.
        target = presets.get(action, args)
        positions = {}
        if target.get("yaw") is not None:
            positions["head_yaw_joint"] = float(target["yaw"])
        if target.get("pitch") is not None:
            positions["head_pitch_joint"] = float(target["pitch"])
        _require(positions, "至少提供 yaw 或 pitch")
        rejected = _motion_gate(self.nodes.rpc, "head_control")
        if rejected:
            return rejected
        _check_joint_limits(positions, NECK_LIMITS)
        duration_ms = int(args.get("duration_ms", 100))
        _require(duration_ms >= 0, "duration_ms 不能为负")
        self.nodes.publish_joint_command("neck_command_pub", positions, duration_ms)
        return {"joints": positions, "duration_ms": duration_ms, "state": "published"}


class WaistControlPlugin:
    """waist_control 卡片：腰部三自由度控制（命名对齐 tianyi2.0/q5_bundle）。

    对应 /motion/control/move_waist 话题（RosMsgWrapper + MoveWaist 消息）：
    pitch（前倾后仰）、yaw（左右旋转）、height（升降，0 为最低位）。
    """

    def __init__(self, nodes):
        self.nodes = nodes

    def get_tool(self):
        schema = action_schema(
            {"set_position": (["pitch", "yaw", "height"], "设置腰部俯仰/旋转/升降目标"),
             "send": (["pitch", "yaw", "height"], "兼容旧接口：设置腰部目标位置")},
            {
                "pitch": {"type": "number", "description": "腰部俯仰 rad，正为前倾"},
                "yaw": {"type": "number", "description": "腰部偏航 rad，正为左转"},
                "height": {"type": "number", "description": "腰部高度偏移 m（-0.3~0，0 为站立基准）"},
            },
        )
        # 腰部三自由度 —— 没有别的工具碰这三个自由度。
        schema["x-resource"] = "waist"
        return tool("waist_control", "actuator", "下发腰部控制指令（话题 /motion/control/move_waist："
                                                  "pitch/yaw ∈ [-1.6,1.6] rad，height ∈ [-0.3,0] m）",
                    schema)

    def start(self):
        pass

    def stop(self):
        pass

    def dispatch(self, action, args):
        if action == "start":
            return {"state": "ready"}
        if action == "stop":
            return {"state": "idle"}
        if action == "info":
            return {"state": "ready"}
        if action not in ("set_position", "send"):
            raise ValueError(f"waist_control: unknown action {action!r}")
        payload = {}
        for field in ("pitch", "yaw", "height"):
            value = args.get(field)
            if value is None:
                continue
            low, high = WAIST_LIMITS[f"waist_{field}"]
            payload[f"waist_{field}"] = _clamp(float(value), low, high, field)
        _require(payload, "至少提供 pitch/yaw/height 之一")
        rejected = _motion_gate(self.nodes.rpc, "waist_control")
        if rejected:
            return rejected
        self.nodes.publish_wrapper("waist_pub", payload)
        return {**payload, "state": "published"}


class MotionPlayPlugin:
    """motion_play 卡片：从机上动作资源库选一个动作，完整播放一次。

    对应 MDU MotionCommandService/SendMotionCommand + HDU ResourceService/
    GetResourceList（motion 类）。播放由 MDU 上的 motion_player 执行，需机器人处于
    MOTION 状态。A3 没有动作状态反馈，完成时间按资源库记录的时长估算。
    """

    ACTIONS = {
        "list": ([], "列出动作资源库里可播放的动作（资源 ID、名称、时长）"),
        "execute": (["skill"], "完整播放一次所选动作（异步：返回 action_id，播完回报 ACP）"),
        "reset": ([], "立即中止当前动作并恢复初始姿态（cmd_reset）"),
    }

    def __init__(self, nodes):
        self.nodes = nodes
        self._play_action_id = None
        # ThreadingHTTPServer serves MCP calls concurrently — the check-then-set
        # on _play_action_id must be atomic.
        self._play_lock = threading.Lock()
        # Last catalog read, used for the canvas dropdown. get_tool() runs on
        # every dispatch, so it never queries the robot itself.
        self._motions = []

    def get_tool(self):
        skill = {"type": "string", "description": "动作资源 ID（list 返回的 id）"}
        if self._motions:
            skill["oneOf"] = [{"const": m["id"], "title": m["name"]} for m in self._motions]
        schema = action_schema(self.ACTIONS, {"skill": skill})
        schema["x-action-params"]["execute"]["required"] = ["skill"]
        # A3 exposes no motion-status topic/RPC — completion is duration-based:
        # a daemon worker sleeps duration_ms then POSTs /api/acp/complete.
        schema["x-completion"] = {"actions": ["execute"], "timeout": 600}
        # 动作文件驱动全身（底盘+双臂+手+腰+头），声明全通道列表让 ACP 排他仲裁。
        schema["x-resource"] = ["base", "arm_l", "arm_r", "hand_l", "hand_r",
                                "waist", "head"]
        return tool("motion_play", "actuator", "从智元动作资源库选择并完整播放一个动作，可随时复位"
                                              "（SendMotionCommand + GetResourceList RPC；需 MOTION 模式；"
                                              "播放为异步：按资源时长估时回报 ACP 完成事件）",
                    schema)

    def start(self):
        # Fill the dropdown before Agent Core lists tools; the robot may still
        # be booting, so keep trying in the background.
        def load():
            while True:
                try:
                    self._list_motions()
                    return
                except Exception:
                    time.sleep(5)
        threading.Thread(target=load, daemon=True, name="motion-catalog").start()

    def _list_motions(self):
        """Playable motions: a resource needs an absolute path and a duration."""
        resources = self.nodes.rpc.list_resources("motion")
        motions = []
        for r in resources:
            path, duration = r.get("resource_path") or r.get("path"), r.get("duration")
            if (r.get("resource_id") in (None, "") or not str(path or "").startswith("/")
                    or isinstance(duration, bool) or not isinstance(duration, (int, float))
                    or not 0 < duration <= MOTION_PLAY_MAX_DURATION_MS):
                continue
            names = (r.get("motion_extra_info") or {}).get("display_name") or {}
            motions.append({"id": str(r["resource_id"]),
                            "name": names.get("zh_CN") or r.get("resource_name") or names.get("en_US") or str(r["resource_id"]),
                            "path": path, "duration_ms": math.ceil(duration)})
        self._motions = motions
        return motions

    def _settle_active(self, status, detail):
        """结算挂起的 ACP 等待线程（若有）：清 id 后立刻回报终态。

        只清 id 会让 Agent Core 的 barrier 挂到 600 s 超时 —— 取消也必须显式
        POST cancelled（LocoPlugin._settle_active 同款语义）。调用方须持有 _play_lock。
        """
        action_id, self._play_action_id = self._play_action_id, None
        if action_id is not None:
            _acp_notify(action_id, status, detail, "motion_play")

    def _reset(self, reason, only_if_active=False):
        """Settle the ACP action as cancelled, then abort playback on the robot."""
        with self._play_lock:
            if only_if_active and self._play_action_id is None:
                return None
            self._settle_active("cancelled", {"reason": reason})
        return jsonable(self.nodes.rpc.send_motion_command(
            motion_id="", cmd_end=False, cmd_reset=True))

    def stop(self):
        # 插件生命周期卸载：有动作在跑就先物理停掉并结算，
        # 避免卸载后悬挂的 worker 再 POST 幽灵 completed（LocoPlugin.stop 先例）。
        try:
            self._reset("plugin_stopped", only_if_active=True)
        except Exception:
            pass

    _PLAY_WORKER_TICK_S = 0.2

    def _play_worker(self, action_id, result):
        # stop/reset settle the action themselves; the worker just stops looking.
        deadline = time.monotonic() + result["duration_ms"] / 1000.0
        while time.monotonic() < deadline:
            time.sleep(self._PLAY_WORKER_TICK_S)
            if self._play_action_id != action_id:
                return
        with self._play_lock:
            if self._play_action_id != action_id:
                return
            self._play_action_id = None
        _acp_notify(action_id, "completed", result, "motion_play")

    def dispatch(self, action, args):
        if action in ("start", "info"):
            return {"state": "ready"}
        if action == "list":
            return {"motions": [{k: m[k] for k in ("id", "name", "duration_ms")}
                                for m in self._list_motions()]}
        if action == "execute":
            skill = str(args.get("skill") or "").strip()
            _require(skill, "skill 不能为空（list 返回的资源 ID）")
            motion = next((m for m in self._list_motions() if m["id"] == skill), None)
            _require(motion, f"动作库中没有可播放的 {skill!r}，请先执行 list")
            # MOTION-state gate (dev guide §7.1: motion_player is a MOTION-mode
            # application; full-body motion while DAMPING/PASSIVE/LIE_DOWN would
            # command joints that are unpowered). Unknown state fails closed.
            rejected = _motion_gate(self.nodes.rpc, "motion_play")
            if rejected:
                return rejected
            # The lock spans check → robot command → arm, so two concurrent
            # executes can never both send a motion.
            with self._play_lock:
                if self._play_action_id is not None:
                    return {"state": "rejected", "reason": "motion_busy",
                            "message": "当前已有动作，请等待完成或 reset 后再执行"}
                # cmd_end=true：播放完自动回初始姿态。
                response = jsonable(self.nodes.rpc.send_motion_command(
                    motion["path"], motion["duration_ms"], cmd_end=True))
                action_id = f"motion_play_{uuid4().hex[:8]}"
                self._play_action_id = action_id
            result = {"skill": skill, "name": motion["name"], "motion_id": motion["path"],
                      "duration_ms": motion["duration_ms"]}
            threading.Thread(target=self._play_worker, args=(action_id, result),
                             daemon=True).start()
            return {"state": "playing", "action_id": action_id, **result, "response": response}
        if action == "reset":
            return self._reset("reset")
        if action == "stop":
            # Framework stop must physically halt the motion — a bare "idle"
            # acknowledgement would leave the robot moving and the ACP worker
            # free to POST a phantom completed event later. With nothing armed
            # the call stays inert (canvas lifecycle toggles must not spam
            # cancellation RPCs when no motion is running).
            response = self._reset("cancelled_by_framework", only_if_active=True)
            return {"state": "idle"} if response is None else {"state": "stopped", "response": response}
        raise ValueError(f"motion_play: unknown action {action!r}")


class TtsPlugin:
    """tts 卡片：语音播报一体化（原 media_play 卡并入 —— 同为 HDU TTSService）。

      - speak：PlayTTS 文本转语音（text ≤ 1024 字节，priority_level 分
        BACKGROUND_L1 / SERVICE_L2 / INTERACTION_L6，is_interrupted 可打断）；
      - list：GetResourceList 列出 audio 资源（play_media 的文件名来源，
        和 motion_play / face_play 一样「谁播谁列」）；
      - play_media：PlayMediaFile 播放音频/视频文件；
      - status：GetAudioStatus 按 trace_id 查询播报状态
        （AimDK 返回 TTSStatusType）；
      - stop_trace_id：StopTTSByTraceId 按 trace_id 打断。

    speak / play_media 为长时间动作（tianyi2.0 tts 同款）：声明 ACP 完成契约，
    优先使用原厂 TTSStatus 话题，后台线程同时保留 GetAudioStatus 轮询。
    """

    ACTIONS = {
        "speak": (["text", "error"], "播报一段中文/英文文本（异步：播完由 ACP 通知，无需重复查询 status）"),
        "list": ([], "列出可播放的 audio 媒体资源（GetResourceList audio 类）"),
        "play_media": (["file_name"], "播放媒体文件（audio 资源文件名，含扩展名；"
                                       "异步：返回 action_id，完成后回报 ACP）"),
        "status": (["trace_id"], "按 trace_id 查询 AimDK 播报状态"),
        "stop_trace_id": (["trace_id"], "按 trace_id 打断指定播报"),
    }

    # 原厂 TTS 状态话题收不到时只能轮询；1 s 一次时说完要再等 1–2 s 才结算（连续两次
    # NOTInQue），说话表情跟着多挂这么久（A3 实测）。GetAudioStatus 是本地 RPC。
    _POLL_INTERVAL_S = 0.2
    # 播完判定：观察到播放之后连续两次 NOTInQue。播放前的 NOTInQue 由 observed_playing
    # 和预估时长挡住，所以缩短间隔不会把还没开播的句子误判成说完。
    _NOT_IN_QUEUE_POLLS = 2
    _ESTIMATED_CHARS_PER_SECOND = 3.0
    _PLAYBACK_MARGIN_S = 8.0
    _STATUS_TOPIC = "/interaction/tts_status/pb_3Aaimdk_2Eprotocol_2ETTSStatus"

    def __init__(self, nodes):
        self.nodes = nodes
        self._play_action_id = None
        self._play_trace_id = None
        # ThreadingHTTPServer serves MCP calls concurrently — the check-then-set on
        # _play_action_id / _play_trace_id must be atomic (MotionPlayPlugin 同款).
        self._play_lock = threading.Lock()
        self._terminal_event = None
        self._subscribe_playback_events()

    def _subscribe_playback_events(self):
        try:
            from aimdk.protocol.interaction.tts_service_pb2 import TTSStatus
            from google.protobuf.message import DecodeError
            from ros2_plugin_proto.msg import RosMsgWrapper
        except ImportError:
            print("[TTS] playback events unavailable; using GetAudioStatus", flush=True)
            return

        from rclpy.qos import QoSProfile, QoSReliabilityPolicy

        def on_status(msg):
            try:
                event = TTSStatus.FromString(self.nodes._wrapper_bytes(msg))
            except (DecodeError, TypeError, ValueError) as exc:
                print(f"[TTS] invalid playback event: {exc}", flush=True)
                return
            state = TTS_AIMDK_STATES.get(str(event.tts_status))
            if state not in (TTS_AUDIO_DONE, TTS_AUDIO_STOPPED, TTS_AUDIO_ERROR):
                return
            with self._play_lock:
                if (self._play_action_id is not None and event.trace_id == self._play_trace_id
                        and self._terminal_event is None):
                    self._terminal_event = state, event.tts_status, event.error_message

        qos = QoSProfile(depth=10, reliability=QoSReliabilityPolicy.BEST_EFFORT)
        self.nodes.robot.create_subscription(RosMsgWrapper, self._STATUS_TOPIC, on_status, qos)
        print(f"[TTS] subscribed to playback events topic={self._STATUS_TOPIC}", flush=True)

    def get_tool(self):
        schema = action_schema(self.ACTIONS, {
            "text": {"type": "string", "description": "播报文本（UTF-8，≤1024 字节）"},
            "priority_level": {"type": "string",
                               "enum": ["BACKGROUND_L1", "SERVICE_L2", "INTERACTION_L6"],
                               "default": "INTERACTION_L6",
                               "description": "播报优先级，INTERACTION_L6 默认可打断低优先级"},
            "is_interrupted": {"type": "boolean", "default": True, "description": "是否打断当前播报"},
            "trace_id": {"type": "string", "description": "播报 id（可选自定义传入，用于状态查询与打断）"},
            "file_name": {"type": "string", "description": "媒体文件名（audio 卡片 list → audio）"},
            "error": {"type": "boolean", "default": False,
                      "description": "这句话是在告诉用户操作失败、查不到、设备或网络出了故障时填 true："
                                     "face_play 配了状态表情时，开口先显示报错表情再换说话表情。"
                                     "不影响播报本身"},
        })
        # 与 audio 卡共用同一扬声器 —— 同一物理通道，两个工具需互相排队。
        schema["x-resource"] = "mouth"
        # 长播报动不出数秒不归：声明 ACP（tianyi2.0 tts 180 s 同款）。
        schema["x-completion"] = {"actions": ["speak", "play_media"],
                                  "timeout": TTS_COMPLETION_TIMEOUT_S}
        # 画布用本卡说话时（原厂音色），agent-core 的沉默播报和打断也要走它：没有这两个
        # 绑定，播报会发给不存在的 perception tts，用户插话时声音也停不下来（G1/R1 同款）。
        schema["x-hooks"] = {"on_notify": {"action": "speak"},
                             "on_interrupt_speak": {"action": "stop"}}
        return tool("tts", "actuator", "语音播报：文本转语音/媒体文件播放/状态查询/按 id 打断"
                                      "（TTSService PlayTTS/PlayMediaFile/GetAudioStatus/StopTTSByTraceId RPC；"
                                      "speak/play_media 为异步：返回 action_id，播报结束后回报 ACP 完成事件）",
                    schema)

    def start(self):
        pass

    def _settle_active(self, status, detail):
        """结算挂起的 ACP 等待线程（若有）：清 id 后立刻回报终态。

        调用方必须持有 _play_lock。返回被结算的 (action_id, trace_id)
        （None 表示无挂起），供调用方在锁外执行物理打断 —— StopTTSTraceId
        只对旧 trace_id 有效，必须在被新播报覆盖前捕获。

        只清 id 会让 Agent Core 的 barrier 挂到 180 s 超时 —— 取消也必须显式
        POST cancelled（LocoPlugin._settle_active 同款语义）。
        """
        action_id, self._play_action_id = self._play_action_id, None
        if action_id is not None:
            _tts_notify(action_id, status, detail)
        return (action_id, self._play_trace_id) if action_id is not None else None

    def stop(self):
        # 插件生命周期卸载：与框架 stop 同款 —— 有播报在跑就先物理打断并结算，
        # 避免卸载后悬挂的 worker 再 POST 幽灵 completed（LocoPlugin.stop 先例）。
        with self._play_lock:
            prior = self._settle_active("cancelled", {"reason": "plugin_stopped",
                                                      "trace_id": self._play_trace_id or ""})
        if prior is not None:
            try:
                self.nodes.rpc.stop_tts_trace_id(prior[1] or "")
            except Exception:
                pass

    def _audio_state(self, response, trace_id):
        """Return the normalized state, vendor value, and error detail."""
        if not isinstance(response, dict):
            return None, None, None
        _NAMES = {"not_played": 0, "not_started": 0, "idle": 0,
                  "playing": TTS_AUDIO_PLAYING, "broadcasting": TTS_AUDIO_PLAYING,
                  "finished": TTS_AUDIO_DONE, "complete": TTS_AUDIO_DONE,
                  "completed": TTS_AUDIO_DONE, "done": TTS_AUDIO_DONE,
                  "error": TTS_AUDIO_ERROR, "failed": TTS_AUDIO_ERROR,
                  "abnormal": TTS_AUDIO_ERROR}
        for scope in (response.get("data"), response):
            if not isinstance(scope, dict):
                continue
            status = scope.get("tts_status")
            if isinstance(status, dict):
                if status.get("trace_id") and status["trace_id"] != trace_id:
                    return None, None, None
                value = status.get("tts_status")
                state = TTS_AIMDK_STATES.get(str(value).strip().lower())
                return state, value, status.get("error_message")
            for key in ("audio_status", "state", "status"):
                value = scope.get(key)
                if isinstance(value, bool):
                    continue
                if isinstance(value, int) and 0 <= value <= 3:
                    return value, value, None
                if isinstance(value, str):
                    raw_value = value
                    value = value.strip().lower()
                    if value in ("0", "1", "2", "3"):
                        return int(value), raw_value, None
                    if value in _NAMES:
                        return _NAMES[value], raw_value, None
        return None, None, None

    def _play_worker(self, action_id, trace_id, action, detail, estimated_wait_s=None):
        # Superseded guard: a newer speak/play_media or a stop took over — never
        # fire a stale completion (g1 _acp_wait_nav pattern). The terminal posts
        # capture-and-clear the id under the lock so a concurrent cancel and a
        # natural finish never double-report.
        with self._play_lock:
            if self._play_action_id != action_id:
                return
        started_at = time.monotonic()
        deadline = started_at + TTS_COMPLETION_TIMEOUT_S
        result = {"action": action, "trace_id": trace_id, **detail}
        observed_playing = False
        missing_polls = 0
        previous_status = object()
        while time.monotonic() < deadline:
            time.sleep(self._POLL_INTERVAL_S)
            with self._play_lock:
                if self._play_action_id != action_id:
                    return
                terminal = self._terminal_event
            poll_error = None
            if terminal is None:
                try:
                    response = self.nodes.rpc.get_audio_status(trace_id)
                except Exception as exc:
                    poll_error = exc
                with self._play_lock:
                    if self._play_action_id != action_id:
                        return
                    terminal = self._terminal_event
            if terminal is not None:
                state, reported_state, error = terminal
                result["completion_source"] = "tts_status_topic"
            elif poll_error is not None:
                result["error"] = f"GetAudioStatus poll failed: {poll_error}"
                self._finish(action_id, "error", result)
                return
            else:
                state, reported_state, error = self._audio_state(response, trace_id)
            if reported_state is not None:
                result["last_status"] = reported_state
            if state == TTS_AUDIO_PLAYING:
                observed_playing = True
            missing_polls = missing_polls + 1 if state == TTS_AUDIO_NOT_IN_QUEUE else 0
            if reported_state != previous_status:
                print(f"[TTS] GetAudioStatus action_id={action_id} trace_id={trace_id} "
                      f"status={reported_state!r} observed_playing={observed_playing}", flush=True)
                previous_status = reported_state
            # HDU may remove played items before the next poll can observe End.
            # An unobserved start can also be settled after a conservative wait
            # for text playback, provided the trace is absent on consecutive polls.
            if missing_polls >= self._NOT_IN_QUEUE_POLLS:
                if observed_playing:
                    result["completion_source"] = "playing_then_not_in_queue"
                elif estimated_wait_s is not None and time.monotonic() - started_at >= estimated_wait_s:
                    result["completion_source"] = "estimated_duration_then_not_in_queue"
                    result["estimated_wait_s"] = estimated_wait_s
                if "completion_source" in result:
                    result["final_state"] = TTS_AUDIO_DONE
                    self._finish(action_id, "completed", result)
                    return
            if state in (None, 0, TTS_AUDIO_PLAYING, TTS_AUDIO_NOT_IN_QUEUE):
                continue
            result["final_state"] = state
            if state == TTS_AUDIO_DONE:
                self._finish(action_id, "completed", result)
            elif state == TTS_AUDIO_STOPPED:
                self._finish(action_id, "cancelled", result)
            else:
                result["error"] = error or f"playback ended in state {reported_state}"
                self._finish(action_id, "error", result)
            return
        result["observed_playing"] = observed_playing
        result["error"] = f"playback terminal state not observed within {TTS_COMPLETION_TIMEOUT_S}s"
        self._finish(action_id, "error", result)

    def _finish(self, action_id, status, result):
        """原子终态：锁内确认仍持有该 action_id 才清 id，锁外回报。"""
        with self._play_lock:
            if self._play_action_id != action_id:
                return  # 已被取消/顶替，终态由对方回报
            self._play_action_id = None
        _tts_notify(action_id, status, result)

    @staticmethod
    def _playback_trace_id(response, requested_trace):
        data = response.get("data")
        returned_trace = response.get("trace_id")
        if not returned_trace and isinstance(data, dict):
            returned_trace = data.get("trace_id")
        return str(returned_trace or requested_trace)

    def _arm_completion(self, action, trace_id, detail, *, estimated_wait_s=None, error=False):
        # 调用方须持有 _play_lock（speak/play_media 在锁内完成结算→物理打断
        # →武装的整段转移，10th PR review）：并发播报不会重叠打断，也不会
        # 互相顶掉对方的 id。
        action_id = f"tts_{action}_{uuid4().hex[:8]}"
        self._play_action_id = action_id
        if action == "speak":
            if error:
                _fire_hook("on_speaking", {"error": True})
            else:
                _fire_hook("on_speaking")
        self._terminal_event = None
        # 记住当前 trace_id：框架 stop 打断当前播报时要按它调用
        # StopTTSTraceId，而 stop 入参里并不会带 trace_id。
        self._play_trace_id = trace_id
        print(f"[TTS] accepted action={action} action_id={action_id} trace_id={trace_id}", flush=True)
        threading.Thread(target=self._play_worker,
                         args=(action_id, trace_id, action, detail, estimated_wait_s),
                         daemon=True).start()
        return {"state": "playing", "action_id": action_id,
                "trace_id": trace_id, **detail}

    def dispatch(self, action, args):
        if action == "start":
            return {"state": "ready"}
        if action == "stop":
            # Framework stop must physically silence the audio — otherwise the
            # voice keeps playing and the ACP worker reports completion later.
            # With nothing armed the call stays inert (canvas lifecycle toggles
            # must not spam StopTTSTraceId when nothing is playing).
            with self._play_lock:
                if self._play_action_id is None:
                    return {"state": "idle"}
                prior = self._settle_active(
                    "cancelled", {"reason": "cancelled_by_framework",
                                  "trace_id": self._play_trace_id or ""})
                stop_trace = prior[1] or ""
            response = jsonable(self.nodes.rpc.stop_tts_trace_id(stop_trace))
            return {"state": "idle", "response": response}
        if action == "info":
            return {"state": "ready"}
        if action == "list":
            return {"resources": self.nodes.rpc.list_resources("audio")}
        if action == "speak":
            text = args.get("text", "")
            _require(len(text.encode("utf-8")) <= TTS_MAX_TEXT_BYTES,
                     f"播报文本超长（>{TTS_MAX_TEXT_BYTES} 字节）")
            error = args.get("error", False)
            _require(isinstance(error, bool), "error 必须是布尔值")
            priority = args.get("priority_level", "INTERACTION_L6")
            _require(priority in TTS_PRIORITY_LEVELS.values() or priority in TTS_PRIORITY_LEVELS,
                     f"未知优先级 {priority!r}")
            with self._play_lock:
                prior = self._settle_active("cancelled", {"reason": "replaced_by_new_playback",
                                                           "trace_id": self._play_trace_id})
                if prior is not None and prior[1]:
                    try:
                        self.nodes.rpc.stop_tts_trace_id(prior[1])
                    except Exception:
                        pass
                requested_trace = str(args.get("trace_id") or uuid4().hex)
                response = self.nodes.rpc.play_tts(
                    text,
                    priority_level=priority if priority in TTS_PRIORITY_LEVELS.values() else TTS_PRIORITY_LEVELS[priority],
                    is_interrupted=bool(args.get("is_interrupted", True)),
                    trace_id=requested_trace,
                )
                trace_id = self._playback_trace_id(response, requested_trace)
                if response.get("is_sucess") is False:
                    raise RpcError(response.get("error_message") or "PlayTTS rejected playback")
                estimated_wait_s = len(text) / self._ESTIMATED_CHARS_PER_SECOND + self._PLAYBACK_MARGIN_S
                return self._arm_completion("speak", trace_id, {"text": text[:50]},
                                            estimated_wait_s=estimated_wait_s, error=error)
        if action == "play_media":
            file_name = args.get("file_name", "")
            _require(file_name, "file_name 不能为空")
            with self._play_lock:
                prior = self._settle_active("cancelled", {"reason": "replaced_by_new_playback",
                                                           "trace_id": self._play_trace_id})
                if prior is not None and prior[1]:
                    try:
                        self.nodes.rpc.stop_tts_trace_id(prior[1])
                    except Exception:
                        pass
                requested_trace = str(args.get("trace_id") or uuid4().hex)
                response = self.nodes.rpc.play_media_file(file_name, is_interrupted=True, trace_id=requested_trace)
                trace_id = self._playback_trace_id(response, requested_trace)
                return self._arm_completion("play_media", trace_id,
                                            {"file_name": file_name, "response": response})
        if action == "status":
            return jsonable(self.nodes.rpc.get_audio_status(args.get("trace_id", "")))
        if action == "stop_trace_id":
            # 打断播报同时结算挂起的 ACP 等待线程（立刻回报 cancelled，
            # 不让 Agent Core 的 barrier 挂到超时）。
            requested_trace = str(args.get("trace_id") or "")
            with self._play_lock:
                active_trace = self._play_trace_id or ""
                # An empty trace means "current" in the A3 API.  A non-empty
                # unrelated trace must never cancel the active ACP waiter.
                if not requested_trace or requested_trace == active_trace:
                    self._settle_active("cancelled", {"reason": "cancelled_by_request",
                                                      "trace_id": requested_trace or active_trace})
            return jsonable(self.nodes.rpc.stop_tts_trace_id(requested_trace))
        raise ValueError(f"tts: unknown action {action!r}")


class MicPlugin:
    def __init__(self, nodes, key):
        self.nodes = nodes
        self.key = key

    def get_tool(self):
        stream = self.nodes.audio_topics.get(self.key)
        if stream is None:
            # Keep the card discoverable in the canvas even on images that do
            # not include audio_msgs.  The topic is intentionally declared so
            # the UI can show the endpoint, while info/query report the actual
            # unavailable state until a compatible AudioCapture package is
            # installed in the container.
            topic = _core_topic(self.nodes.namespace, f"{self.key}/audio")
            return tool(self.key, "sensor", "A3 音频输入不可用（容器缺少 audio_msgs.msg.AudioCapture）",
                        {"type": "object", "properties": {}},
                        topic_out=[{"topic": topic, "format": "audio/pcm-16k"}])
        source = "外置麦克风（自动检测 USB 接收器）" if self.key == "ext_mic" else "内置麦克风"
        return tool(self.key, "sensor", f"A3 {source}（启动时自动切换拾音源，内外置麦不能同时启用，16 kHz PCM）",
                    {"type": "object", "properties": {}},
                    topic_out=stream["topic_out"])

    def start(self):
        # DriverBundle initializes both plugins, even with an empty canvas.
        # Preserve the former voice takeover once, without selecting a mic.
        n = self.nodes
        with n._mic_control:
            if n._voice_configured:
                return
            n._voice_configured = True
            legacy = n.config.get("plugins", {}).get("interaction", {})
            takeover = legacy.get("enabled", True) and legacy.get("full_takeover", True)
            if n.config.get("disable_builtin_voice", takeover):
                try:
                    n.rpc.set_voice_enable(False)
                except Exception as exc:
                    print(f"[warn] failed to disable built-in voice: {exc}", flush=True)

    def stop(self):
        self._release(None)

    def _release(self, instance):
        n = self.nodes
        with n._mic_control:
            if n._mic_key != self.key:
                return
            if instance is None:
                n._mic_users.clear()
            else:
                n._mic_users.discard(instance)
            if not n._mic_users:
                with n._audio_lock:
                    n._mic_key = None
                    n._audio_buffers[self.key].clear()

    def _acquire(self, instance):
        n = self.nodes
        with n._mic_control:
            if n._mic_key is not None and n._mic_key != self.key:
                return {"state": "error", "message": "不能同时启用内外置麦"}
            if n._mic_key is None:
                source = MIC_SOURCES[self.key]
                previous = None
                since = time.monotonic() - 0.5  # already selected: any recent frame counts
                try:
                    current = int(n.rpc.get_mic_source()["mic_source"])
                    if current != source:
                        previous, since = current, time.monotonic()
                        n.rpc.set_mic_source(source)
                        if int(n.rpc.get_mic_source()["mic_source"]) != source:
                            raise RuntimeError("HDU 未切换到请求的拾音源")
                except Exception as exc:
                    return {"state": "error", "message": f"切换拾音源失败：{exc}"}
                # Like G1's ext_mic: a card only runs on a microphone that is
                # actually there. The HAL accepts mic_source=1 with no USB
                # receiver attached, so wait for that layout on the stream.
                if not n.wait_for_source(self.key, since, n._source_detect_s):
                    if previous is not None:
                        try:
                            n.rpc.set_mic_source(previous)
                        except Exception as exc:
                            print(f"[warn] mic: failed to restore mic_source={previous}: {exc}", flush=True)
                    what = "外置麦克风（USB 接收器未插或未上电）" if self.key == "ext_mic" else "内置麦克风采集流"
                    return {"state": "error", "message": f"未检测到{what}",
                            "detected": False, **n.audio_topics[self.key]}
                with n._audio_lock:
                    n._mic_generation += 1
                    n._mic_key = self.key
            n._mic_users.add(instance)
            return {"state": "running", **n.audio_topics[self.key]}

    def dispatch(self, action, args):
        stream = self.nodes.audio_topics.get(self.key, {})
        instance = str(args.get("instance_id") or "")
        if action == "stop":
            self._release(instance)
            return {"state": "idle", **stream}
        if not stream:
            reason = "audio_msgs.msg.AudioCapture is not installed"
            if action == "start":
                return {"state": "error", "message": reason}
            return {"state": "unavailable", "reason": reason,
                    "topic_out": [{"topic": _core_topic(self.nodes.namespace, f"{self.key}/audio"),
                                   "format": "audio/pcm-16k"}]}
        if action == "start":
            return self._acquire(instance)
        with self.nodes._mic_control:
            running = self.nodes._mic_key == self.key and (
                not instance or instance in self.nodes._mic_users)
        return {"state": "running" if running else "idle",
                "detected": self.nodes.source_detected(self.key), **stream}


class SpeakerPlugin:
    """Play PCM streams and control the built-in speaker via HDU RPCs."""

    ACTIONS = {
        "get_volume": ([], "查询扬声器音量和静音状态"),
        "set_volume": (["volume"], "设置扬声器音量并解除静音"),
        "mute": ([], "记住当前音量，将音量设为 0 并静音"),
        "unmute": ([], "解除静音并恢复静音前的音量；无记录（如驱动重启）时恢复到配置上限"),
    }

    def __init__(self, nodes, max_volume=VOLUME_HARD_MAX):
        self.nodes = nodes
        self.topic = ""
        self._lock = threading.RLock()
        self.max_volume = max(0, min(int(max_volume), VOLUME_HARD_MAX))
        self._volume_lock = threading.Lock()
        self._restore_volume = None

    def get_tool(self):
        schema = action_schema(self.ACTIONS, {
            "input_topic": {"type": "string", "description": "输入音频 topic"},
            "volume": {"type": "integer", "minimum": 0, "maximum": self.max_volume,
                       "description": f"目标音量 0~{self.max_volume}"},
        })
        schema["x-resource"] = "mouth"
        return tool("speaker", "actuator",
                    f"A3 内置扬声器：接收 PCM 音频流，调节音量和静音（音量 0~{self.max_volume}；"
                    f"媒体文件清单与播放在 tts 卡片）",
                    schema, topic_in=[{"format": "audio/pcm-16k"}])

    def start(self):
        pass

    def stop(self):
        with self._lock:
            self.nodes.speaker_stop()
            self.topic = ""

    def _change_mute(self, mute: bool) -> dict:
        rpc = self.nodes.rpc
        with self._volume_lock:
            if mute:
                try:
                    level, was_muted = _builtin_volume_state(rpc.get_audio_volume())
                except RpcError:
                    pass  # Missing readback must not prevent a mute write.
                else:
                    if not was_muted or self._restore_volume is None:
                        # Keep the snapshot even if the write loses its reply.
                        self._restore_volume = level
                return rpc.set_audio_volume(0, True)

            current = rpc.get_audio_volume()
            level, was_muted = _builtin_volume_state(current)
            if was_muted:
                # No snapshot means the driver restarted while muted, or something
                # outside it muted the speaker. A nonzero reported level is such an
                # outside mute keeping its volume, so honour it; zero is either this
                # card's own mute (which writes 0) or genuine silence, and restoring
                # that would "unmute" into silence and report success. Fall back to
                # the configured ceiling there -- audible, never above the limit.
                restore = self._restore_volume
                if restore is None:
                    restore = level or self.max_volume
                current = rpc.set_audio_volume(min(restore, self.max_volume), False)
            self._restore_volume = None
            return current

    def dispatch(self, action, args):
        if action == "get_volume":
            return jsonable(self.nodes.rpc.get_audio_volume())
        if action == "set_volume":
            volume = args.get("volume")
            if isinstance(volume, str) and volume.strip().isdecimal():
                volume = int(volume)
            _require(type(volume) is int and 0 <= volume <= self.max_volume,
                     f"volume 必须是 0~{self.max_volume} 之间的整数")
            with self._volume_lock:
                response = self.nodes.rpc.set_audio_volume(volume)
                self._restore_volume = None
                return jsonable(response)
        if action in ("mute", "unmute"):
            return jsonable(self._change_mute(action == "mute"))
        with self._lock:
            if action in ("start", "play"):
                topic = str(args.get("input_topic") or self.topic or "").strip()
                if not topic:
                    return {"state": "ready", "message": "等待 input_topic"}
                self.stop()
                self.nodes.speaker_start(topic)
                self.topic = topic
                return {"state": "running", "topic": self.topic}
            if action in ("stop", "interrupt"):
                self.stop()
                return {"state": "idle"}
            if action == "info":
                return {"state": "running" if self.topic else "idle", "topic": self.topic,
                        "max_volume": self.max_volume}
            raise ValueError(f"speaker: unknown action {action!r}")


class FacePlayPlugin:
    """face_play 卡片：头部屏幕表情。

    - list：HDU ResourceService/GetResourceList（emoticon 类），也是画布下拉框的缓存。
    - play / cancel：MDU :52893 SkillPilotService/PlayEmoticon、StopEmoticon（开发指南
      v3.3）。v3.2 的 /skill/pilot/face/play ROS 2 话题在量产机上没有接收端，不再使用。
      有限遍数且表情库有时长时按时长回报 ACP（A3 没有播放回执）；循环不占屏障。
    - x-hooks：按 plugins.face_play.effects 给 agent 状态配表情，默认全空、行为不变。
      on_speaking 和带 after_speech 的 on_idle 由本驱动的 tts 卡经 agent-core 发出；
      speak 带 error 时 on_speaking 也带 error，先显示报错表情。
    - idle_hold：启动时直接播空闲脸；订阅 MDU 屏幕心跳，屏幕掉回原厂空闲画面就播回去
      （FaceWatchdog）。心跳订阅失败时只少了这层兜底，其他功能照常。

    仲裁规则和固件绕行在 face_play.py。
    """

    # 说完到交回的间隔：perception tts 一段话分几句连着播，句间不闪回空闲脸。
    # 原厂 TTS 一次 speak 播完整段，用不上；1 s 时说话脸明显多挂（A3 实测），取 0.3 s。
    SPEECH_END_GRACE_SEC = 0.3
    PLAY_TIMEOUT_S = 600
    # 留出 RPC 和 ACP 回调的余量，不超过 x-completion 超时（motion_play 同款）。
    MAX_PLAY_MS = (PLAY_TIMEOUT_S - 10) * 1000
    _STYLES = {"style_anthropomorphic": "拟人风", "style_tech": "科技风"}

    def __init__(self, nodes):
        self.nodes = nodes
        config = nodes.config.get("plugins", {}).get("face_play") or {}
        idle_e_path, idle_hold = config.get("idle_e_path") or None, config.get("idle_hold", False)
        _require(idle_e_path is None or isinstance(idle_e_path, str),
                 "plugins.face_play.idle_e_path 必须是字符串")
        _require(isinstance(idle_hold, bool) and (idle_e_path or not idle_hold),
                 "plugins.face_play.idle_hold 是布尔值，打开时需要 idle_e_path")
        self.arbiter = a3_face.FaceArbiter(
            a3_face.SkillPilotFaceScreen(nodes.rpc, idle_e_path, idle_hold, transitions=self._transitions_of),
            config.get("effects"),
            standing=lambda: _motion_gate(nodes.rpc, "face_play") is None,
            duration_of=self._duration_of)
        self.idle_hold = bool(idle_hold and idle_e_path)
        self._emoticons = []   # 下拉框缓存：get_tool() 每次分派都调，不能自己查机器人
        self._lock = threading.Lock()
        self._play_action_id = None
        self._heartbeat = None
        self.watchdog = None

    _TRANSITION_CLIP = re.compile(r"_to_\w+_\d{2}$|_(in|out_\d{2})$")

    @classmethod
    def _is_transition_clip(cls, path):
        """``<源>_to_<目标>_NN``：切换动画片段，不进下拉框和 list。

        ``_in`` / ``_out_NN`` 是 v5 生成脚本留下的进出场片段 —— 生成脚本已经是 v6，
        但跑过 v5 的机器上这些资源还在表情库里，一样要挡掉（见
        FacePlayWiringTests.TRANSITION_CATALOG）。
        """
        return bool(cls._TRANSITION_CLIP.search(os.path.basename(os.path.dirname(path))))

    def _transitions_of(self, current, target):
        """表情库里 ``<当前>_to_<目标>_NN`` 过渡段（见 SkillPilotFaceScreen），按相位排列。

        两张脸要在同一目录下；片段时长取表情库时长减去末尾静止尾巴。表情库还没读到、
        或没有过渡段时返回 None，屏幕直接硬切。
        """
        by_path = {e["path"]: e for e in self._emoticons}
        me = by_path.get(current)
        parent = os.path.dirname(os.path.dirname(current))
        if not me or not me["duration_ms"] or os.path.dirname(os.path.dirname(target)) != parent:
            return None
        src, dst = os.path.basename(os.path.dirname(current)), os.path.basename(os.path.dirname(target))
        tail = a3_face.SkillPilotFaceScreen.TRANSITION_TAIL_SEC
        bridges = []
        while True:
            e = by_path.get(f"{parent}/{src}_to_{dst}_{len(bridges):02d}/{os.path.basename(current)}")
            if not e or not e["duration_ms"] or e["duration_ms"] / 1000.0 <= tail:
                break
            bridges.append((e["path"], e["duration_ms"] / 1000.0 - tail))
        return {"loop_sec": me["duration_ms"] / 1000.0, "bridges": bridges} if bridges else None

    def _duration_of(self, e_path):
        """表情库里这个文件一遍的秒数；表情库还没读到或没有时长时为 None。"""
        chosen = next((e for e in self._emoticons if e["path"] == e_path), None)
        return chosen["duration_ms"] / 1000.0 if chosen and chosen["duration_ms"] else None

    def get_tool(self):
        expression = {"type": "string", "description": "list 返回的表情 ID，如 default:144、custom:2"}
        choices = [e for e in self._emoticons if not self._is_transition_clip(e["path"])]
        if choices:
            # 画布执行器卡只在有 enum 时画下拉框，显示名取 oneOf。
            expression["enum"] = [e["id"] for e in choices]
            expression["oneOf"] = [{"const": e["id"], "title": e["name"]} for e in choices]
        schema = action_schema(
            {"list": ([], "列出机器人表情库（ID、名称、风格、时长、文件路径）"),
             "play": (["expression", "e_path", "repeat"],
                      "播放表情：expression 为 list 返回的 ID，或直接给文件路径 e_path；repeat 为遍数，"
                      "0 循环。有限遍数播完回报完成。手动播放后约 10 秒内 agent 状态表情让路"),
             "cancel": ([], "停止本卡播放的表情，交回原厂画面")},
            {"expression": expression,
             "e_path": {"type": "string", "description": "表情文件绝对路径（不经表情库）"},
             "repeat": {"type": "integer", "minimum": 0, "default": 1,
                        "description": "播放遍数，0 循环"}},
        )
        # 表情显示在头部屏幕上 —— 与 head_control 同一 head 通道。
        schema["x-resource"] = "head"
        schema["x-completion"] = {"actions": ["play"], "timeout": self.PLAY_TIMEOUT_S}
        # `effect` 故意不进 action 枚举和 x-action-params：状态表情由框架按钩子发，
        # 大模型不该直接点（agent-core 的 hooks.register 不校验枚举，README_dev §System
        # Hooks 的范例也是这个 action 名）。G1 的 led.state 反过来是要给大模型用的，所以它申报。
        schema["x-hooks"] = {hook: {"action": "effect", "params": {"hook_id": hook}}
                             for hook in self.arbiter.HOOKS}
        return tool("face_play", "actuator", "头部屏幕表情：从机器人表情库选表情播放 / 停止，可按 agent "
                                             "状态自动换表情（SkillPilot PlayEmoticon/StopEmoticon RPC，"
                                             "priority 440；状态表情配置 plugins.face_play.effects）",
                    schema)

    def start(self):
        # 赶在 Agent Core 列工具前填好下拉框；机器人可能还在启动，后台重试（motion_play 同款）。
        def load():
            while True:
                try:
                    self._list_emoticons()
                    return
                except Exception:
                    time.sleep(5)
        threading.Thread(target=load, daemon=True, name="face-catalog").start()
        if self.idle_hold:
            self._start_idle_hold()

    def _start_idle_hold(self):
        """空闲脸常驻：启动就播上，再挂看门狗。

        build_plugins 里 mic / ext_mic 排在前面，它们 start() 时的 SetVoiceEnable(false)
        （disable_builtin_voice）会让原厂 agent 清掉 440 优先级的表情；这里在它之后播。原厂 agent 清屏是异步的，
        万一晚于这里，由看门狗补回。
        """
        def show_idle():
            for _ in range(12):   # MDU 可能还没起来：每 5 s 重试，最多 1 分钟
                try:
                    self.arbiter.start_idle()
                    return
                except Exception as exc:
                    print(f"[face_play] idle face at start failed: {exc}", flush=True)
                    time.sleep(5)
        threading.Thread(target=show_idle, daemon=True, name="face-idle").start()
        try:
            watchdog = a3_face.FaceWatchdog(self.arbiter)
            self._heartbeat = a3_face.HeartbeatSubscriber(self.nodes.rpc.mdu_port, watchdog.on_priority)
            self._heartbeat.start()
            self.watchdog = watchdog
        except Exception as exc:   # 缺 paho-mqtt 等：只少了看门狗
            self._heartbeat = None
            print(f"[face_play] screen watchdog unavailable: {exc}", flush=True)

    def stop(self):
        if self._heartbeat is not None:
            try:
                self._heartbeat.close()
            except Exception:
                pass
            self._heartbeat = None
        try:
            self._stop("plugin_stopped")
        except Exception:
            pass

    def _list_emoticons(self):
        """(可播放的表情, 原始 resources)，顺便刷新下拉框缓存。

        选项 ID 是「来源:行 id」：拟人风、科技风同名表情的 resource_id 相同；自建资源的
        行 id 又从 1 重新编号，会和原厂撞号（A3 实测 custom 2/3/4 与 style_tech 2/3/4）。
        """
        resources = self.nodes.rpc.list_resources("emoticon")
        emoticons, seen = [], set()
        for r in resources:
            path = str(r.get("resource_path") or r.get("path") or "") if isinstance(r, dict) else ""
            if not path.startswith("/") or r.get("id") in (None, ""):
                continue
            custom = "/resources/custom/" in path
            option = f"{'custom' if custom else 'default'}:{r['id']}"
            if option in seen:
                continue
            seen.add(option)
            names = (r.get("emoticon_extra_info") or {}).get("display_name") or {}
            name = names.get("zh_CN") or r.get("resource_name") or names.get("en_US") or str(r["id"])
            style = "自建" if custom else self._STYLES.get(path.split("/emoticon/", 1)[-1].split("/")[0], "")
            duration = r.get("duration")
            emoticons.append({
                "id": option, "style": style, "path": path,
                # 原厂显示名已带风格（「已唤醒(拟人风)」），不再重复追加。
                "name": f"{name}（{style}）" if style and style not in name else name,
                "duration_ms": duration if isinstance(duration, (int, float))
                and not isinstance(duration, bool) and duration > 0 else None})
        self._emoticons = emoticons
        return emoticons, resources

    def _settle(self, reason):
        """结算挂起的有限播放（调用方持有 _lock）：取消必须显式回报，否则 barrier 挂到超时。"""
        action_id, self._play_action_id = self._play_action_id, None
        if action_id is not None:
            _acp_notify(action_id, "cancelled", {"reason": reason}, "face_play")

    def _play_worker(self, action_id, duration_ms, result):
        time.sleep(duration_ms / 1000.0)
        with self._lock:
            if self._play_action_id != action_id:
                return   # 已被取消 / 顶替，对方已回报
            self._play_action_id = None
        _acp_notify(action_id, "completed", result, "face_play")

    def _play(self, args):
        repeat = a3_face.repeat_arg(args.get("repeat", 1))
        expression = str(args.get("expression") or "").strip()
        e_path = str(args.get("e_path") or "").strip()
        _require(expression or e_path, "需要 expression（list 返回的 ID）或 e_path")
        try:
            emoticons, _ = self._list_emoticons()
        except Exception:
            if expression:
                raise
            emoticons = []   # 直接给路径时表情库只用来查时长，读不到就不跟踪完成
        if expression:
            chosen = next((e for e in emoticons if e["id"] == expression), None)
            _require(chosen, f"表情库中没有 {expression!r}，请先执行 list")
        else:
            chosen = next((e for e in emoticons if e["path"] == e_path), None)
        e_path = chosen["path"] if chosen else e_path
        # 有限遍数按表情库时长估算完成；没有时长（或循环）就不跟踪，不占 head 屏障。
        duration_ms = math.ceil(chosen["duration_ms"] * repeat) if chosen and chosen["duration_ms"] else 0
        _require(duration_ms <= self.MAX_PLAY_MS,
                 f"总时长 {duration_ms} ms 超过 {self.MAX_PLAY_MS} ms，减少 repeat 或用 0 循环")
        rejected = _motion_gate(self.nodes.rpc, "face_play")
        if rejected:
            return rejected
        with self._lock:
            result = self.arbiter.manual_play(e_path, repeat,
                                              duration_ms / 1000.0 if duration_ms else None)
            self._settle("replaced_by_play")
            if duration_ms:
                action_id = self._play_action_id = f"face_play_{uuid4().hex[:8]}"
                result = {**result, "action_id": action_id, "duration_ms": duration_ms}
                threading.Thread(target=self._play_worker, args=(action_id, duration_ms, result),
                                 daemon=True).start()
        return result

    def _stop(self, reason, only_if_showing=True):
        with self._lock:
            result = (self.arbiter.cancel() if self.arbiter.showing or not only_if_showing
                      else {"state": "idle"})
            self._settle(reason)
        return result

    def _after_speech(self, seq):
        try:
            self.arbiter.release_after_speech(seq)
        except Exception as exc:   # 机器人拒绝或网络失败：记日志即可
            print(f"[face_play] release after speech failed: {exc}", flush=True)

    def dispatch(self, action, args):
        if action == "start":
            return {"state": "ready"}
        if action == "stop":
            # 「停止智能控制」：屏幕上有本卡的表情就收掉。
            self._stop("project_stopped")
            return {"state": "idle"}
        if action == "info":
            watchdog = self.watchdog
            return {"state": "ready", **self.arbiter.info(),
                    "watchdog_restores": None if watchdog is None else watchdog.restores}
        if action == "effect":
            hook = args.get("hook_id")
            # 说完话：本驱动 tts 卡带 after_speech；perception 的 TTS（agent 常用的
            # perception tts 卡）播完只发不带参数的 on_idle（plugins/tts.py）。说话期间
            # （屏上是说话脸或报错脸）收到的 on_idle 一律按「说完」处理：宽限期内没有新的
            # 一句开口才收回；报错脸照样撑满自己的保持窗口。
            if hook == "on_idle" and (args.get("after_speech") or self.arbiter.speaking):
                timer = threading.Timer(self.SPEECH_END_GRACE_SEC, self._after_speech,
                                        (self.arbiter.speech_seq,))
                timer.daemon = True
                timer.start()
                return {"state": "scheduled"}
            return self.arbiter.on_hook(hook, error=args.get("error") is True)
        if action == "list":
            emoticons, resources = self._list_emoticons()
            return {"emoticons": [{k: e[k] for k in ("id", "name", "style", "duration_ms", "path")}
                                  for e in emoticons if not self._is_transition_clip(e["path"])],
                    "resources": resources}
        if action == "play":
            return self._play(args)
        if action == "cancel":
            return self._stop("cancelled_by_request", only_if_showing=False)
        raise ValueError(f"face_play: unknown action {action!r}")


class ControlledSpatialPlugin:
    """ADU mapping, relocalization, waypoint management and ACP navigation."""

    # Same action names and parameters as unitree/G1 and x-humanoid/tianyi2.0.
    NAV_ACTIONS = ("navigate_to_tag", "navigate_to_pose")
    NAV_TIMEOUT_S = 180
    _NAV_POLL_INTERVAL_S = 1.0
    _NAV_POLL_FAILURES = 3
    _RELOCALIZATION_TIMEOUT_S = 45.0
    _RELOCALIZATION_POLL_S = 0.25
    _RELOCALIZATION_POSE_SAMPLES = 3
    _GLOBAL_RELOCALIZATION_HELP = "重定位成功会自动停止，失败时本次调用直接返回原因，无需手动停止。"

    # Official PncServiceState names are normalized alongside legacy responses.
    _NAV_TERMINAL_STATES = {"finished", "finish", "complete", "completed", "done",
                            "succeed", "succeeded", "success", "arrived", "stop",
                            "stopped", "cancelled", "canceled", "error", "failed",
                            "failure"}
    _NAV_ERROR_STATES = {"stop", "stopped", "cancelled", "canceled", "error",
                         "failed", "failure"}

    ACTIONS = {
        "start_mapping": (["map_name"], "命名新地图并开始建图"),
        "stop_mapping": ([], "结束建图，按开始时的名称保存地图及点位"),
        "list_maps": ([], "查询已保存地图列表"),
        "current_map": ([], "查询当前工作地图"),
        "rename_map": (["map_id", "map_name", "old_name", "new_name"], "重命名地图"),
        "load_map": (["map_id", "map_name"],
                     "切换到已保存地图并完成全局重定位。省略地图时重定位当前地图。"),
        "delete_map": (["map_id", "map_name"], "删除已保存地图。如果它是当前工作地图，请先用 load_map 加载另一张地图。"),
        "tag_place": (["name", "description"], "在当前地图或正在建的地图上记录机器人位置，可填写点位描述"),
        "list_tags": (["map_id", "map_name"], "查询地图点位和已记录的位置（未指定地图时用当前工作地图）"),
        "untag_place": (["map_id", "map_name", "name"], "删除已记录点位"),
        "update_tag": (["name"], "用当前地图位姿更新已记录点位"),
        "navigate_to_tag": (["map_id", "map_name", "tag_name"],
                            "按点位名称精确匹配并规划导航（未指定地图时用当前工作地图）。系统通过 ACP 自动等待到达。"),
        "navigate_to_pose": (["map_id", "map_name", "x", "y", "yaw"],
                             "按地图位姿规划导航（需填写 map_id 或 map_name）。系统通过 ACP 自动等待到达。"),
        "stop_nav": (["task_id"], "停止并取消导航"),
        "get_pose": ([], "检查当前地图是否持续输出有效位姿，并返回最新样本"),
    }

    def __init__(self, nodes):
        self.nodes = nodes
        self.last_task_id = None
        self._nav_action_id = None
        self._active_task_id = None
        self._active_nav_map = None
        self._map_requires_relocalization = False
        self._global_relocalization_map = None
        self._relocalization_cancel = None
        self._relocalization_reason = None
        self.waypoint_db = Path("/opt/phanthy-motus/data/a3/waypoints.sqlite3")
        self._waypoint_lock = threading.Lock()
        # ThreadingHTTPServer serves MCP calls concurrently — the check-then-set on
        # _nav_action_id (settle prior / arm new) must be atomic (MotionPlayPlugin 同款).
        self._nav_lock = threading.Lock()
        self._building_new_map = False
        if self.waypoint_db.is_file():
            with closing(sqlite3.connect(self.waypoint_db)) as db:
                if db.execute("SELECT 1 FROM sqlite_master WHERE name='mapping_session'").fetchone():
                    self._building_new_map = bool(db.execute(
                        "SELECT 1 FROM mapping_session WHERE saved = 0").fetchone())
        self.on_mapping_changed = None

    def get_tool(self):
        schema = action_schema(self.ACTIONS, {
            "map_name": {"type": "string", "description": "开始建图时必填新地图名称，选图时与 map_id 二选一，名称区分大小写"},
            "map_id": {"type": "integer", "description": "地图 ID，与 map_name 二选一，导航时需与重定位地图一致"},
            "description": {"type": "string", "description": "点位描述（可选）"},
            "old_name": {"type": "string", "description": "地图旧名称"},
            "new_name": {"type": "string", "description": "地图新名称"},
            "name": {"type": "string", "description": "点位名称"},
            "tag_name": {"type": "string", "description": "导航目标点位名称（由 list_tags 查询）"},
            "x": {"type": "number", "description": "目标位姿 x（m）"},
            "y": {"type": "number", "description": "目标位姿 y（m）"},
            "yaw": {"type": "number", "description": "目标朝向角（rad）"},
            "task_id": {"type": "integer", "description": "导航任务 id（缺省用最近一次任务）"},
        })
        schema["properties"]["action"]["description"] = "用 load_map 加载地图并定位。" + self._GLOBAL_RELOCALIZATION_HELP
        optional = {"map_id", "map_name", "old_name", "task_id", "description"}
        for action, (params, _) in self.ACTIONS.items():
            schema["x-action-params"][action]["required"] = [
                key for key in params if key not in optional or (action, key) == ("start_mapping", "map_name")]
        # 建图/导航/重定位期间底盘由 ADU 独占 —— 与 loco/auto_charging 同通道。
        schema["x-resource"] = "base"
        # Navigation reports arrival over ACP. start_mapping has no completion: the
        # operator decides when mapping ends (stop_mapping), as on G1 and Tianyi.
        schema["x-completion"] = {"actions": list(self.NAV_ACTIONS), "timeout": self.NAV_TIMEOUT_S}
        # Without this, stop_nav queues on the `base` resource behind the very
        # navigation it is meant to cancel (same binding as tianyi2.0).
        schema["x-hooks"] = {"on_interrupt_motion": {"action": "stop_nav"}}
        return tool("controlled_spatial", "actuator",
                    "建图/导航/重定位一体化控制（ADU MappingService/PncService/SLAMRelocalizationService RPC；"
                    "导航前置：MOTION 模式、工作地图一致且 get_pose 返回 ready）",
                    schema)

    def start(self):
        pass

    def stop(self, *, reason="plugin_stopped"):
        with self._nav_lock:
            if self._global_relocalization_map is not None:
                self._stop_global_relocalization()
            if self._active_task_id is not None:
                self._cancel_navigation(self._active_task_id, reason)

    def _task_id(self, args):
        value = args.get("task_id")
        if value in (None, ""):
            if self.last_task_id is None:
                return 0
            return self.last_task_id
        return int(value)

    def _current_map_id(self):
        return self.nodes.rpc.current_map_id()

    def _with_map_name(self, data, map_name=None):
        name = map_name or data.get("map_name")
        map_id = data.get("map_id")
        if not name and map_id not in (None, "", 0, "0"):
            try:
                maps = self._stored_maps()
            except (OSError, RpcError, ValueError):
                # A display-name lookup must not turn a successful operation into a failure.
                maps = []
            name = next((entry.get("map_name") for entry in (maps or []) if isinstance(entry, dict)
                         and str(entry.get("map_id")) == str(map_id) and entry.get("map_name")), None)
        data["map_name"] = name or None
        return data

    def _map_response(self, response, *, map_id=None, map_name=None):
        result = jsonable(response)
        data = result.get("data")
        if not isinstance(data, dict):
            data = result["data"] = {}
        if map_id is not None:
            data.setdefault("map_id", map_id)
        self._with_map_name(data, map_name)
        return result

    @staticmethod
    def _number(args, name):
        value = args.get(name)
        _require(value is not None and not isinstance(value, bool), f"需要 {name}")
        value = float(value)
        _require(math.isfinite(value), f"{name} 必须是有限数值")
        return value

    @staticmethod
    def _id(args, name, minimum=1):
        value = args.get(name)
        _require((type(value) is int or isinstance(value, str) and value.isdecimal())
                 and int(value) >= minimum, f"{name} 必须是不小于 {minimum} 的整数")
        return int(value)

    @staticmethod
    def _name(args, key):
        value = args.get(key)
        _require(isinstance(value, str) and bool(value.strip()), f"需要 {key}")
        return value.strip()

    def _stored_maps(self):
        data = self.nodes.rpc.get_stored_map_names().get("data")
        _require(data is None or isinstance(data, dict), "地图列表响应格式异常")
        maps = (data or {}).get("map_lists")
        _require(maps is None or isinstance(maps, list), "地图列表响应格式异常")
        return maps or []

    @staticmethod
    def _maps_named(maps, name):
        return [entry for entry in maps if isinstance(entry, dict)
                and isinstance(entry.get("map_name"), str) and entry["map_name"].strip() == name]

    def _map_id(self, args, *, default_current=True, maps=None):
        value = args.get("map_id")
        if args.get("map_name") not in (None, ""):
            _require(value in (None, ""), "map_id 与 map_name 只能填写一个")
            name = self._name(args, "map_name")
            matches = self._maps_named(self._stored_maps() if maps is None else maps, name)
            _require(bool(matches), f"找不到地图 {name!r}，请先执行 list_maps")
            _require(len(matches) == 1, f"存在多个名为 {name!r} 的地图，请使用 map_id")
            return self._id(matches[0], "map_id")

        if value in (None, ""):
            _require(default_current, "需要 map_id 或 map_name")
            return self._current_map_id()
        if default_current and (value == "0" or type(value) is int and value == 0):
            return self._current_map_id()
        return self._id(args, "map_id")

    def _localized_pose(self, map_id, *, map_changed_hint=None):
        _require(self._current_map_id() == map_id, map_changed_hint or "当前工作地图与目标地图不一致，请用 load_map 加载目标地图")
        _require(not self._map_requires_relocalization,
                 self._relocalization_reason or map_changed_hint or "地图已更改，请用 load_map 重新加载地图")
        pose = self.nodes.wait_for_localization()
        _require(self._current_map_id() == map_id, map_changed_hint or "读取位姿时地图已更改，请用 load_map 重新加载目标地图")
        return pose

    @staticmethod
    def _slam_running(response):
        # Proto3 may omit the default false value in an otherwise valid response.
        running = response.get("isRunning", response.get("is_running"))
        if running is None and str((response.get("header") or {}).get("code")) == "0":
            running = False
        _require(type(running) is bool, "SLAM 未返回有效运行状态")
        return running

    def _clear_global_relocalization(self):
        if self._relocalization_cancel is not None:
            self._relocalization_cancel.set()
        self._global_relocalization_map = None
        self._relocalization_cancel = None
        self._relocalization_reason = None

    def _stop_global_relocalization(self):
        # Caller holds _nav_lock.
        try:
            response = self.nodes.rpc.stop_global_relocalization()
        except RpcError as exc:
            if exc.code != "6684929":
                raise
            response = {"state": "already_stopped"}
            if self._global_relocalization_map is None:
                # An idempotent stop must preserve an already confirmed pose.
                return response
        self._clear_global_relocalization()
        self._map_requires_relocalization = True
        self._relocalization_reason = "定位已停止，请用 load_map 重新加载地图"
        return jsonable(response)

    def _monitor_global_relocalization(self, map_id, cancel, tracking_was_stopped):
        deadline = time.monotonic() + self._RELOCALIZATION_TIMEOUT_S
        reason = "尚未确认全局重定位成功并恢复定位"
        while not cancel.is_set() and time.monotonic() < deadline:
            try:
                relocalizing = self._slam_running(self.nodes.rpc.relocalization_state())
                tracking = self._slam_running(self.nodes.rpc.localization_state())
                tracking_was_stopped |= not tracking
                if relocalizing:
                    reason = "全局重定位仍在运行"
                elif tracking_was_stopped and tracking:
                    # Wait for distinct fresh map samples after the firmware
                    # has finished and resumed tracking.
                    cutoff = time.time_ns()
                    pose = self.nodes.wait_for_localization(
                        produced_after_ns=cutoff, min_samples=self._RELOCALIZATION_POSE_SAMPLES)
                    with self._nav_lock:
                        if cancel.is_set():
                            break
                        if self._current_map_id() != map_id:
                            self._clear_global_relocalization()
                            self._relocalization_reason = "重定位期间工作地图已更改，请用 load_map 重新加载目标地图"
                            return {"state": "failed", "map_id": map_id,
                                    "reason": self._relocalization_reason}
                        if (not self._slam_running(self.nodes.rpc.relocalization_state())
                                and self._slam_running(self.nodes.rpc.localization_state())
                                and time.monotonic() < deadline):
                            self._clear_global_relocalization()
                            self._map_requires_relocalization = False
                            return {"state": "ready", "map_id": map_id, "pose": pose}
                else:
                    reason = "尚未确认全局重定位成功并恢复定位"
            except (OSError, RpcError, ValueError) as exc:
                reason = str(exc)
            with self._nav_lock:
                if cancel.is_set():
                    break
                self._relocalization_reason = reason
            cancel.wait(self._RELOCALIZATION_POLL_S)

        with self._nav_lock:
            if cancel.is_set():
                return {"state": "cancelled", "map_id": map_id, "reason": "全局重定位已取消"}
            self._relocalization_reason = f"全局重定位确认超时。{reason}。请用 load_map 重新加载地图"
            try:
                if self._current_map_id() == map_id:
                    self._stop_global_relocalization()
                else:
                    self._clear_global_relocalization()
            except (OSError, RpcError, ValueError) as exc:
                self._relocalization_reason += f"。取消失败：{exc}"
            else:
                self._relocalization_reason = f"全局重定位确认超时。{reason}。请用 load_map 重新加载地图"
            return {"state": "failed", "map_id": map_id, "reason": self._relocalization_reason}

    def _native_waypoints(self, map_id):
        response = self.nodes.rpc.get_topo_msgs(map_id)
        return [
            {"name": point.get("name", ""), "point_id": int(point["point_id"]), "pose": point.get("pose"),
             **({"description": point["description"]} if point.get("description") else {})}
            for point in ((response.get("data") or {}).get("points") or [])
        ]

    def _list_waypoints(self, map_id, *, draft=False):
        waypoints = [] if draft else self._native_waypoints(map_id)
        with self._waypoint_lock:
            if self.waypoint_db.is_file():
                with closing(sqlite3.connect(self.waypoint_db)) as db:
                    db.execute("BEGIN IMMEDIATE")
                    self._init_waypoint_db(db)
                    rows = db.execute("SELECT w.name, w.pose, i.waypoint_id, i.description FROM waypoints w "
                                      "JOIN waypoint_ids i USING (map_id, name) "
                                      "WHERE w.map_id = ? ORDER BY w.name", (str(map_id),)).fetchall()
                    db.commit()
                waypoints.extend(
                    {"name": name, "point_id": None, "waypoint_id": waypoint_id,
                     "source": "recorded", "pose": json.loads(pose),
                     **({"description": description} if description else {})}
                    for name, pose, waypoint_id, description in rows
                )
        return {"map_id": map_id, "waypoints": waypoints}

    @staticmethod
    def _init_waypoint_db(db):
        db.execute("CREATE TABLE IF NOT EXISTS waypoints "
                   "(map_id TEXT NOT NULL, name TEXT NOT NULL, pose TEXT NOT NULL, PRIMARY KEY (map_id, name))")
        # Keep the original three-column table writable by older A3 images.
        db.execute("CREATE TABLE IF NOT EXISTS waypoint_ids "
                   "(map_id TEXT NOT NULL, name TEXT NOT NULL, waypoint_id TEXT NOT NULL UNIQUE, "
                   "PRIMARY KEY (map_id, name))")
        if "description" not in {row[1] for row in db.execute("PRAGMA table_info(waypoint_ids)")}:
            db.execute("ALTER TABLE waypoint_ids ADD COLUMN description TEXT")
        db.execute("INSERT OR IGNORE INTO waypoint_ids (map_id, name, waypoint_id) "
                   "SELECT map_id, name, lower(hex(randomblob(16))) FROM waypoints "
                   "WHERE NOT EXISTS (SELECT 1 FROM waypoint_ids WHERE "
                   "waypoint_ids.map_id = waypoints.map_id AND waypoint_ids.name = waypoints.name)")

    def _write_waypoint(self, action, name, map_id, *, description=None, mapping_pose=None):
        if action == "tag_place" and mapping_pose is None:
            _require(not any(point["name"] == name for point in self._native_waypoints(map_id)),
                     f"地图 {map_id} 已有同名点位 {name!r}，请更换 name 后再执行 tag_place")
        pose = None
        if action in ("tag_place", "update_tag"):
            hint = "地图已更改，请重新加载地图" if action == "tag_place" else None
            pose = mapping_pose if mapping_pose is not None else self._localized_pose(map_id, map_changed_hint=hint)
        self.waypoint_db.parent.mkdir(parents=True, exist_ok=True)
        with self._waypoint_lock, closing(sqlite3.connect(self.waypoint_db)) as db, db:
            db.execute("BEGIN IMMEDIATE")
            self._init_waypoint_db(db)
            key = (str(map_id), name)
            if action == "tag_place":
                waypoint_id = uuid4().hex
                insert = db.execute("INSERT INTO waypoints (map_id, name, pose) VALUES (?, ?, ?) "
                                    "ON CONFLICT (map_id, name) DO NOTHING",
                                    (*key, json.dumps(pose)))
                _require(insert.rowcount == 1, f"地图 {map_id} 已有同名点位 {name!r}，请更换 name 后再执行 tag_place")
                db.execute("INSERT INTO waypoint_ids (map_id, name, waypoint_id, description) VALUES (?, ?, ?, ?)",
                           (*key, waypoint_id, description))
            else:
                row = db.execute("SELECT i.waypoint_id FROM waypoints w "
                                 "JOIN waypoint_ids i USING (map_id, name) WHERE w.map_id = ? AND w.name = ?",
                                 key).fetchone()
                _require(row is not None, f"地图 {map_id} 没有已记录点位 {name!r}，请用 list_tags 核对名称；地图自带点位无法更新或删除")
                waypoint_id, = row
                if action == "untag_place":
                    db.execute("DELETE FROM waypoints WHERE map_id = ? AND name = ?", key)
                    db.execute("DELETE FROM waypoint_ids WHERE map_id = ? AND name = ?", key)
                    return {"map_id": map_id, "name": name, "waypoint_id": waypoint_id, "deleted": True}
                db.execute("UPDATE waypoints SET pose = ? WHERE map_id = ? AND name = ?",
                           (json.dumps(pose), *key))
        return {"map_id": map_id, "name": name, "waypoint_id": waypoint_id,
                "source": "recorded", "pose": pose, **({"description": description} if description else {})}

    @staticmethod
    def _nav_state_name(value):
        if type(value) is int:
            return {4: "success", 5: "failed"}.get(value)
        if not isinstance(value, str):
            return None
        return value.strip().lower().removeprefix("pncservicestate_")

    def _nav_state_terminal(self, response):
        data = response.get("data")
        for scope in (response, data if isinstance(data, dict) else {}):
            for key in ("state", "status", "task_state"):
                value = scope.get(key)
                if self._nav_state_name(value) in self._NAV_TERMINAL_STATES:
                    return value
        return None

    def _nav_command(self, method, payload):
        response = self.nodes.rpc.navi(method, payload)
        data = response.get("data")
        states = (response.get("state"), data.get("state") if isinstance(data, dict) else None)
        allowed = {"success"}
        allowed_codes = {1}
        if method != "ActionCancel":
            allowed.update(("pending", "created", "running"))
            allowed_codes.update((200, 300, 400))
        for state in states:
            if isinstance(state, str) and state.lower().startswith("commonstate_"):
                if state.lower().removeprefix("commonstate_") in allowed:
                    continue
                raise RpcError(f"{method} 拒绝请求: {response!r}")
            if type(state) is int and state not in allowed_codes:
                raise RpcError(f"{method} 拒绝请求: {response!r}")
        return response

    def _cancel_navigation(self, task_id, reason):
        # Caller holds _nav_lock. Keep tracking the active task if cancellation fails.
        response = self._nav_command("ActionCancel", {"task_id": task_id})
        if self._active_task_id is not None and task_id in (0, self._active_task_id):
            self._active_task_id = None
            self._active_nav_map = None
            action_id, self._nav_action_id = self._nav_action_id, None
            if action_id is not None:
                _acp_notify(action_id, "cancelled", {"reason": reason, "task_id": task_id},
                            "controlled_spatial")
        return jsonable(response)

    def _nav_worker(self, action_id, task_id, action):
        # Superseded guard: a newer nav action or a cancel took over — never
        # fire a stale completion (g1 _acp_wait_nav pattern). Terminal posts are
        # capture-and-clear under the lock so a concurrent cancel and a natural
        # arrival never double-report.
        with self._nav_lock:
            if self._nav_action_id != action_id:
                return
        deadline = time.monotonic() + self.NAV_TIMEOUT_S
        result = {"action": action, "task_id": task_id}
        failures = 0
        while time.monotonic() < deadline:
            time.sleep(self._NAV_POLL_INTERVAL_S)
            with self._nav_lock:
                if self._nav_action_id != action_id:
                    return
            try:
                response = self.nodes.rpc.navi_state(task_id)
            except Exception as exc:
                failures += 1
                if failures < self._NAV_POLL_FAILURES:
                    continue
                self._abort(action_id, task_id, dict(result, error=f"ActionGetState poll failed: {exc}"))
                return
            failures = 0
            terminal = self._nav_state_terminal(response)
            if terminal is None:
                continue
            state = self._nav_state_name(terminal)
            result["final_state"] = terminal
            if state in self._NAV_ERROR_STATES:
                result["error"] = f"navigation ended in {terminal}"
                self._finish(action_id, "error", result)
            else:
                self._finish(action_id, "completed", result)
            return
        self._abort(action_id, task_id, dict(result, error=f"navigation not finished within {self.NAV_TIMEOUT_S}s"))

    def _abort(self, action_id, task_id, result):
        """Stop the chassis before reporting failure, so an error never leaves it driving."""
        with self._nav_lock:
            if self._nav_action_id != action_id:
                return
            self._nav_action_id = None
            try:
                self._nav_command("ActionCancel", {"task_id": task_id})
            except Exception as exc:
                result["cancel_error"] = str(exc)
            else:
                self._active_task_id = None
                self._active_nav_map = None
        _acp_notify(action_id, "error", result, "controlled_spatial")

    def _finish(self, action_id, status, result):
        """原子终态：锁内确认仍持有该 action_id 才清 id，锁外回报。"""
        with self._nav_lock:
            if self._nav_action_id != action_id:
                return  # 已被取消/顶替，终态由对方回报
            self._nav_action_id = None
            self._active_task_id = None
            self._active_nav_map = None
        _acp_notify(action_id, status, result, "controlled_spatial")

    def _nav_dispatch(self, action, method, payload):
        with self._nav_lock:
            self._localized_pose(payload["map_id"])
            if self._active_task_id is not None:
                self._cancel_navigation(self._active_task_id, "replaced_by_new_navigation")
            response = self._nav_command(method, payload)
            data = response.get("data")
            raw_task_id = response.get("task_id") or (data.get("task_id") if isinstance(data, dict) else None)
            task_id = int(raw_task_id or 0)
            self.last_task_id = self._active_task_id = task_id
            self._active_nav_map = payload["map_id"]
            action_id = f"a3_nav_{uuid4().hex[:8]}"
            self._nav_action_id = action_id
        threading.Thread(target=self._nav_worker,
                         args=(action_id, task_id, action), daemon=True).start()
        return {"state": "navigating", "action_id": action_id,
                "task_id": raw_task_id or 0, "response": response}

    def _dispatch_mapping(self, action, args):
        with self._nav_lock:
            _require(self._active_task_id is None, "导航进行中，请等待到达，或用 stop_nav 停止导航后重试")
            self.waypoint_db.parent.mkdir(parents=True, exist_ok=True)
            with closing(sqlite3.connect(self.waypoint_db)) as db, db:
                db.execute("CREATE TABLE IF NOT EXISTS mapping_session "
                           "(slot INTEGER PRIMARY KEY CHECK(slot=1), name TEXT NOT NULL, saved INTEGER NOT NULL)")
                session = db.execute("SELECT name, saved FROM mapping_session").fetchone()
                if action == "start_mapping":
                    name = self._name(args, "map_name")
                    _require(not session, "请先执行 stop_mapping 完成上次建图")
                    _require(self._global_relocalization_map is None, "地图正在定位，请等待本次定位结束后重试")
                    _require(not self._maps_named(self._stored_maps(), name), f"已存在名为 {name!r} 的地图，请使用其他名称")
                    db.execute("INSERT INTO mapping_session VALUES (1, ?, 0)", (name,))
                    response = self.nodes.rpc.start_mapping()
                    db.commit()
                    self._building_new_map = True
                    self._clear_global_relocalization()
                    self._map_requires_relocalization = True
                else:
                    _require(session, "请先用 start_mapping 命名并开始建图")
                    name, saved = session
                    response = {} if saved else self.nodes.rpc.stop_mapping(name)
                    self._building_new_map = False
                    db.execute("UPDATE mapping_session SET saved=1")
                    db.commit()  # Retrying tag assignment must not stop the robot twice.
                    draft = "draft:" + name
                    self._init_waypoint_db(db)
                    if db.execute("SELECT 1 FROM waypoints WHERE map_id=? LIMIT 1", (draft,)).fetchone():
                        map_id = (response.get("data") or {}).get("map_id")
                        if map_id in (None, "", 0, "0"):
                            matches = self._maps_named(self._stored_maps(), name)
                            _require(len(matches) == 1, "地图已保存，暂未确认新地图 ID，请稍后再次执行 stop_mapping 归档点位")
                            map_id = self._id(matches[0], "map_id")
                        response = self._map_response(response, map_id=map_id, map_name=name)
                        for table in ("waypoints", "waypoint_ids"):
                            db.execute(f"UPDATE {table} SET map_id=? WHERE map_id=?", (str(map_id), draft))
                    db.execute("DELETE FROM mapping_session")
            if self.on_mapping_changed:
                self.on_mapping_changed()
            if action == "stop_mapping":
                return self._map_response(response, map_name=name)
            return jsonable(response)

    def _draft_name(self):
        with closing(sqlite3.connect(self.waypoint_db)) as db:
            return db.execute("SELECT name FROM mapping_session WHERE saved=0").fetchone()[0]

    def _mapping_pose(self):
        live = self.nodes.rpc.get_realtime_map().get("data") or {}
        pose = live.get("cur_pos") or {}
        _require(isinstance(pose.get("position"), dict) and live.get("map_info"),
                 "尚未收到建图位姿，请稍后再执行 tag_place")
        robot = SpatialMapPlugin._decode_live_map({"map_info": live["map_info"], "cur_pos": pose})["robot"]
        _require(robot is not None, "建图位姿无效，请稍后再执行 tag_place")
        x, y, angle = robot
        return {"position": {"x": x, "y": y}, "angle": angle}

    def _load_map(self, args):
        """Switch the working map if needed, then globally relocalize on it."""
        with self._nav_lock:
            _require(self._active_task_id is None, "导航进行中，请等待到达，或用 stop_nav 停止导航后重试")
            _require(self._global_relocalization_map is None, "地图正在定位，请等待本次定位结束后重试")
            map_id = self._map_id(args)
            current = self.nodes.rpc.get_current_working_map().get("data") or {}
            self._clear_global_relocalization()
            self._map_requires_relocalization = True
            try:
                if str(current.get("map_id")) != str(map_id):
                    self.nodes.rpc.set_current_working_map(map_id)
                    _require(self._current_map_id() == map_id, "工作地图切换未生效，请用 current_map 确认当前地图")
                tracking_was_stopped = not self._slam_running(self.nodes.rpc.localization_state())
                self.nodes.rpc.start_global_relocalization(map_id)
            except (OSError, RpcError, ValueError) as exc:
                self._relocalization_reason = str(exc)
                return {"state": "failed", "map_id": map_id, "reason": str(exc)}
            self._global_relocalization_map = map_id
            self._relocalization_reason = "正在确认全局重定位结果"
            cancel = self._relocalization_cancel = threading.Event()
        return self._monitor_global_relocalization(map_id, cancel, tracking_was_stopped)

    def dispatch(self, action, args):
        if action == "start":
            return {"state": "ready"}
        if action == "stop":
            self.stop(reason="cancelled_by_framework")
            return {"state": "idle"}
        if action == "info":
            return {"state": "ready", "last_task_id": self.last_task_id}
        if action == "load_map":
            return self._load_map(args)
        if action == "delete_map":
            with self._nav_lock:
                _require(self._active_task_id is None, "导航进行中，请等待到达，或用 stop_nav 停止导航后重试")
                _require(self._global_relocalization_map is None, "地图正在定位，请等待本次定位结束后重试")
                map_id = self._map_id(args, default_current=False)
                current = self.nodes.rpc.get_current_working_map().get("data") or {}
                _require(str(current.get("map_id")) != str(map_id), "当前工作地图无法删除，请用 load_map 加载另一张地图后再执行 delete_map")
                response = self.nodes.rpc.delete_map(map_id)
                return self._map_response(response, map_id=map_id, map_name=args.get("map_name"))
        if action in ("start_mapping", "stop_mapping"):
            return self._dispatch_mapping(action, args)
        if action == "list_maps":
            maps = [{"map_name": entry.get("map_name"), "map_id": entry.get("map_id")}
                    for entry in self._stored_maps() if isinstance(entry, dict)]
            return {"map_names": [entry["map_name"] for entry in maps if entry["map_name"]],
                    "data": {"map_lists": maps}}
        if action == "current_map":
            return self._map_response(self.nodes.rpc.get_current_working_map())
        if action == "get_pose":
            map_id = None
            with self._nav_lock:
                try:
                    map_id = self._current_map_id()
                    pose = self._localized_pose(map_id)
                except (ValueError, RpcError) as exc:
                    result = {"state": "unavailable", "map_id": map_id, "reason": str(exc)}
                else:
                    result = {"state": "ready", "map_id": map_id, "pose": pose}
            return self._with_map_name(result)
        if action == "list_tags":
            with self._nav_lock:
                name = self._draft_name() if self._building_new_map else None
                if name and args.get("map_id") in (None, "", 0, "0") and args.get("map_name") in (None, "", name):
                    result = self._list_waypoints("draft:" + name, draft=True)
                    result.update(map_id=None, map_name=name)
                else:
                    result = self._with_map_name(self._list_waypoints(self._map_id(args)))
            points = result["waypoints"]
            return {"tag_names": [point["name"] for point in points],
                    "tags": [{"tag": p["name"], **({"description": p["description"]} if p.get("description") else {})}
                             for p in points],
                    "map_id": result["map_id"], "map_name": result["map_name"],
                    "native_points": [{"name": point["name"], "point_id": point["point_id"]}
                                      for point in points if point["point_id"] is not None]}
        if action in ("tag_place", "update_tag", "untag_place"):
            name = self._name(args, "name")
            with self._nav_lock:
                description = args.get("description") if action == "tag_place" else None
                _require(description is None or isinstance(description, str), "description 必须是文本")
                description = description.strip() if description else None
                if self._building_new_map and action == "tag_place":
                    map_name = self._draft_name()
                    result = self._write_waypoint(action, name, "draft:" + map_name,
                                                  description=description, mapping_pose=self._mapping_pose())
                    return dict(result, map_id=None, map_name=map_name)
                map_id = self._current_map_id() if action in ("tag_place", "update_tag") else self._map_id(args)
                result = self._write_waypoint(action, name, map_id, description=description)
            return self._with_map_name(result)
        if action == "rename_map":
            new_name = self._name(args, "new_name")
            with self._nav_lock:
                maps = self._stored_maps()
                map_id = self._map_id(args, default_current=False, maps=maps)
                _require(all(str(entry.get("map_id")) == str(map_id)
                             for entry in self._maps_named(maps, new_name)),
                         f"已存在名为 {new_name!r} 的地图，请使用其他名称")
                selected_name = args.get("map_name")
                if selected_name not in (None, ""):
                    name = self._name(args, "map_name")
                    if args.get("old_name") not in (None, ""):
                        _require(self._name(args, "old_name") == name, "old_name 与 map_name 不一致")
                    old_name = self._maps_named(maps, name)[0]["map_name"]
                elif args.get("old_name") not in (None, ""):
                    old_name = self._name(args, "old_name")
                else:
                    old_name = next((entry.get("map_name") for entry in maps if isinstance(entry, dict)
                                     and str(entry.get("map_id")) == str(map_id)), None)
                    _require(bool(old_name), "查不到旧地图名，请填写 old_name")
                response = self.nodes.rpc.rename_map(map_id, old_name, new_name)
            return self._map_response(response, map_id=map_id, map_name=new_name)
        if action in self.NAV_ACTIONS:
            rejected = _motion_gate(self.nodes.rpc, "controlled_spatial")
            if rejected:
                return rejected
            return self._navigate(action, args)
        if action == "stop_nav":
            with self._nav_lock:
                return self._cancel_navigation(self._task_id(args), "cancelled_by_request")
        raise ValueError(f"controlled_spatial: unknown action {action!r}")

    def _navigate(self, action, args):
        map_id = self._map_id(args, default_current=(action == "navigate_to_tag"))
        payload = {"task_id": 0, "map_id": map_id, "ackerman_mode": False}
        if action == "navigate_to_pose":
            x, y, yaw = (self._number(args, key) for key in ("x", "y", "yaw"))
            payload["pose"] = {"position": {"x": x, "y": y}, "angle": yaw}
            return self._nav_dispatch(action, "PlanningNaviToPose2D", payload)
        name = self._name(args, "tag_name")
        matches = [point for point in self._list_waypoints(map_id)["waypoints"] if point["name"] == name]
        _require(bool(matches), f"地图 {map_id} 中没有名为 {name!r} 的点位，请使用 list_tags 查询")
        _require(len(matches) == 1,
                 f"地图 {map_id} 中有多个名为 {name!r} 的点位，请用 navigate_to_pose 按目标坐标导航")
        waypoint = matches[0]
        if waypoint.get("source") == "recorded":
            payload["pose"] = waypoint["pose"]
            return self._nav_dispatch(action, "PlanningNaviToPose2D", payload)
        payload.update(target_id=waypoint["point_id"], guide_line_id=0)
        return self._nav_dispatch(action, "PlanningNaviToGoal", payload)


@dataclass
class _ChargingAction:
    action_id: str
    action: str
    after: float
    deadline: float
    stopping: bool = False
    stop_in_flight: bool = False
    error: str | None = None


class AutoChargingPlugin:
    """auto_charging 卡片：通过 MDU 原厂 SkillPilot HTTP RPC 控制自主充电。

    对应 SkillPilotService/AutoCharging。command 取
    AutoChargingCommand_START/STOP/RESET；trigger 为触发来源
    （AGENT=1 智能体发起 / AIMMASTER=2 App 手动 / LOW_POWER=3 / IDLE_TIMEOUT=4）。
    失败后先 STOP 再 RESET 复位。

    两把锁，职责分开，都不跨越对方持有：

    - `_lock` 只保护 `_pending` 和 `_starting`，每段都是几条赋值，绝不包住 RPC。
    - `_submit` 保证同一时刻只有一条厂家指令在飞，必须包住 HTTP 调用本身 ——
      两条指令并发就没有顺序可言，STOP 可能先于 START 到达。

    这样 `charge_stop` / `interrupt_charge` 最多等一条 RPC（`rpc.timeout`，默认
    5 秒），不会排在启动前的状态查询后面；启动提交期间到达的停止请求记在
    `_stop_requested` 上，由 `_start_charge` 在 START 发出之后立刻补发 STOP ——
    既不会抢在 START 之前把 STOP 发出去，也绝不把停止请求丢掉。
    """

    ACTIONS = {
        "charge_start": ([], "启动自主充电流程（导航至充电桩并插枪）"),
        "charge_stop": ([], "停止自主充电（导航中停止导航；充电中拔枪结束）"),
        "reset": ([], "失败复位（在 charge_stop 之后调用，恢复 Idle 状态）"),
        "state": ([], "读取原厂 MQTT 回充状态，未收到有效状态时返回 unknown"),
    }

    TRIGGERS = {"charge_start": "AutoChargingCommand_START",
                "charge_stop": "AutoChargingCommand_STOP",
                "reset": "AutoChargingCommand_RESET"}
    START_TIMEOUT_S = 180
    STOP_TIMEOUT_S = 45
    COMPLETION_TIMEOUT_S = START_TIMEOUT_S + STOP_TIMEOUT_S + 15
    _POLL_INTERVAL_S = 0.2
    _IDLE_STATES = {"AutoChargingState_Idle", "AutoChargingState_Finished"}
    _CHARGING_STATE = "AutoChargingState_Charging"
    _FAILED_STATE = "AutoChargingState_Failed"

    def __init__(self, nodes):
        self.nodes = nodes
        self._lock = threading.Lock()
        self._submit = threading.Lock()
        self._pending: _ChargingAction | None = None
        self._starting = False
        self._stop_requested = False

    def get_tool(self):
        schema = action_schema(self.ACTIONS, {})
        # 自主充电会驱动底盘导航到充电桩 —— 与 loco/controlled_spatial 同通道。
        schema["x-resource"] = "base"
        schema["x-completion"] = {"actions": ["charge_start", "charge_stop"],
                                  "timeout": self.COMPLETION_TIMEOUT_S}
        # Keep the hook separate from the public action: Agent Core clears pending
        # actions immediately after an LLM call to an interrupt-bound action.
        schema["x-hooks"] = {"on_interrupt_motion": {"action": "interrupt_charge"}}
        return tool("auto_charging", "actuator", "自主充电控制（MDU SkillPilotService AutoCharging HTTP RPC；"
                                                "启动依赖 SkillPilotState 状态反馈；失败后先 charge_stop 再 reset 复位）。"
                                                "调用 stop 停止本卡片会下发 charge_stop，中断进行中的回充",
                    schema)

    def start(self):
        pass

    def stop(self):
        self._stop_charge(active_only=True)

    def _command(self, action):
        return jsonable(self.nodes.rpc.auto_charging(self.TRIGGERS[action], "AutoChargingTrigger_AGENT"))

    def _submit_command(self, action):
        """One vendor command at a time: ordering matters more than latency."""
        with self._submit:
            return self._command(action)

    def _track(self, action, after, timeout):
        """Create the tracked action and its watcher. Caller holds `_lock`."""
        pending = _ChargingAction(f"auto_charging_{uuid4().hex}", action, after,
                                  time.monotonic() + timeout)
        self._pending = pending
        threading.Thread(target=self._watch, args=(pending,), daemon=True).start()
        return pending.action_id

    def _start_charge(self):
        with self._lock:
            if self._pending is not None or self._starting:
                return {"state": "rejected", "reason": "auto_charging already in progress"}
            self._starting = True
            self._stop_requested = False
        try:
            # Both of these are reads and stay outside every lock: a stop that
            # arrives while they run must not wait behind them.
            rejected = _motion_gate(self.nodes.rpc, "auto_charging")
            if rejected:
                return rejected
            _, state = self.nodes.auto_charging_sample()
            if state not in self._IDLE_STATES:
                return {"state": "rejected", "reason": "SkillPilotState must report idle or finished",
                        "auto_charging": state or "unavailable"}
            after = time.monotonic()
            try:
                response = self._submit_command("charge_start")
            except (OSError, ValueError, RpcTransportError) as exc:
                # A lost HTTP response does not show whether the MDU started moving.
                # `RpcTransportError` is that same case now that `RpcClient.call`
                # classifies it instead of letting `requests` raise a bare
                # ValueError; a vendor REJECTION stays an RpcError and propagates.
                response = {"state": "start_unconfirmed", "reason": str(exc)}
            with self._lock:
                if self._pending is not None:
                    # A stop raced in between; it owns the tracked action now.
                    return {**response, "action_id": None}
                action_id = self._track("charge_start", after, self.START_TIMEOUT_S)
                tracked, stop_requested = self._pending, self._stop_requested
            if not stop_requested:
                return {**response, "action_id": action_id}
            # A stop arrived while START was being submitted. It could not be
            # sent then — a STOP overtaking the START leaves the robot docking
            # after a stop was asked for — so it was deferred to here. The robot
            # is moving by now, so this must happen before returning, not be
            # left to the caller to retry.
            stopped = self._request_stop(tracked)
            return {**response, "action_id": action_id, "state": "stopping",
                    "reason": "stop requested while charge start was in flight",
                    "stop_response": stopped}
        finally:
            with self._lock:
                self._starting = False
                self._stop_requested = False

    def _request_stop(self, pending):
        """Ask the vendor to stop a tracked action; never holds `_lock` for the RPC."""
        with self._lock:
            if self._pending is not pending:
                return {"state": "idle"}
            if pending.stopping or pending.stop_in_flight:
                return {"state": "stopping"}
            # Suppress the watcher until the command has actually gone out: a
            # sample that lands mid-request must not count as a new observation.
            pending.stop_in_flight = True
            pending.deadline = time.monotonic() + self.STOP_TIMEOUT_S
        try:
            return self._submit_command("charge_stop")
        finally:
            with self._lock:
                pending.after = time.monotonic()
                pending.stopping = True
                pending.stop_in_flight = False

    def _stop_charge(self, *, active_only=False):
        with self._lock:
            pending = self._pending
            starting = self._starting
        if pending is not None:
            return self._request_stop(pending)
        if starting:
            # A START is still being submitted. Sending STOP now could reach the
            # MDU first, leaving the robot docking after a stop was requested, so
            # it is recorded and `_start_charge` sends it the moment START is out.
            # Returning plain "busy" here was a real hole: dispatch("stop")
            # discards this value and answers "idle", so a canvas lifecycle stop
            # in this window claimed the card had stopped while the START went on
            # to drive the robot to the dock with nothing left watching it.
            with self._lock:
                if self._starting:
                    self._stop_requested = True
                    return {"state": "stopping",
                            "reason": "charge start is in flight; stop will follow it"}
            # The start finished while this was deciding: fall through and stop
            # whatever it armed.
            return self._stop_charge(active_only=active_only)
        if active_only:
            return {"state": "idle"}
        after = time.monotonic()
        response = self._submit_command("charge_stop")
        with self._lock:
            return {**response, "action_id": self._track("charge_stop", after, self.STOP_TIMEOUT_S)}

    def _watch(self, pending):
        while True:
            time.sleep(self._POLL_INTERVAL_S)
            termination = None
            stop_now = False
            with self._lock:
                if self._pending is not pending:
                    return
                if not pending.stop_in_flight:
                    received_at, state = self.nodes.auto_charging_sample()
                    fresh = received_at > pending.after
                    stopping = pending.stopping or pending.action == "charge_stop"
                    if fresh and state == self._FAILED_STATE:
                        termination = ("error", pending.error or "SkillPilot reported auto charging failure")
                    elif fresh and stopping and state in self._IDLE_STATES:
                        if pending.error:
                            termination = ("error", pending.error)
                        else:
                            termination = ("cancelled" if pending.stopping else "completed", None)
                    elif fresh and not stopping and state == self._CHARGING_STATE:
                        termination = ("completed", None)
                    elif time.monotonic() >= pending.deadline:
                        if stopping:
                            error = "SkillPilot did not confirm that charging stopped"
                            termination = ("error", f"{pending.error}. {error}" if pending.error else error)
                        else:
                            # Docking overran: ask the vendor to stop, then keep
                            # watching. `stop_in_flight` suppresses observation
                            # until the command is actually out, exactly as
                            # `_request_stop` does — an Idle produced before STOP
                            # reached the MDU is not evidence that it stopped, and
                            # acting on it would release `base` while the robot
                            # may still be driving to the dock.
                            pending.error = "charging did not reach Charging before the deadline"
                            pending.stopping = True
                            pending.stop_in_flight = True
                            pending.deadline = time.monotonic() + self.STOP_TIMEOUT_S
                            stop_now = True
                if termination is not None:
                    self._pending = None
            if stop_now:
                try:
                    self._submit_command("charge_stop")
                except Exception as exc:
                    # A transport failure can still leave STOP in flight.
                    with self._lock:
                        pending.error += f". charge_stop failed: {exc}"
                finally:
                    with self._lock:
                        pending.after = time.monotonic()
                        pending.stop_in_flight = False
                continue
            if termination is None:
                continue
            break
        status, error = termination
        result = {"action": pending.action, "auto_charging": state or "unavailable"}
        if error:
            result["error"] = error
        _acp_notify(pending.action_id, status, result, "auto_charging")

    def dispatch(self, action, args):
        if action == "start":
            return {"state": "ready"}
        if action == "stop":
            # Report the real outcome. Hardcoding "idle" here is what let a stop
            # during a start submission look like a clean shutdown.
            return self._stop_charge(active_only=True)
        if action == "interrupt_charge":
            return self._stop_charge(active_only=True)
        if action == "info":
            return {"state": "ready"}
        if action == "state":
            _, state = self.nodes.auto_charging_sample()
            return {"auto_charging": state} if state else {"state": "unknown"}
        if action == "charge_start":
            return self._start_charge()
        if action == "charge_stop":
            return self._stop_charge()
        if action == "reset":
            with self._lock:
                if self._pending is not None or self._starting:
                    return {"state": "rejected", "reason": "wait for charge_stop to finish before reset"}
            # Same ordering lock as every other command, but no tracked action:
            # reset only clears a failed run, it does not move anything.
            return self._submit_command("reset")
        raise ValueError(f"auto_charging: unknown action {action!r}")


class SpatialMapPlugin:
    """Publish the current A3 map in sensor/mapping format."""

    ACTIONS = {
        "refresh": ([], "立即刷新当前工作地图或正在构建的地图"),
        "clear_trajectory": ([], "清空当前地图上显示的行走轨迹"),
        "set_3d_recording": (["enabled"], "开始或停止录制当前工作地图的三维点云"),
        "clear_3d_cloud": ([], "清除当前工作地图已录制的三维点云"),
    }

    def __init__(self, nodes, namespace, controlled_spatial):
        self.nodes = nodes
        self.controlled_spatial = controlled_spatial
        self.namespace = namespace
        self.topic = _core_topic(namespace, "spatial_map")
        cfg = nodes.config.get("plugins", {}).get("spatial_map", {})
        interval = float(cfg.get("publish_interval", MAP_PUBLISH_INTERVAL))
        self.publish_interval = max(interval, MAP_PUBLISH_INTERVAL)
        from std_msgs.msg import UInt8MultiArray
        self.pub = nodes.core.create_publisher(UInt8MultiArray, self.topic, 5)
        self._running = False
        self._thread = None
        self._stop_polling = None
        self._view_lock = threading.Lock()
        self._request_id = 0
        self._last_frame_id = 0
        self._last_error = None
        self._last_frame = {}
        self.cloud_dir = Path("/opt/phanthy-motus/data/a3/clouds")
        self._cloud_map = None
        self._cloud_since = time.time()
        self._recording_map = None
        self._cloud_stamps = {}
        self._saved_cloud = None
        self._trajectory = ()
        # None = never published yet — time.monotonic() starts near 0 on a fresh
        # process, so a numeric sentinel would suppress the very first frame.
        self._last_publish = None
        self._wake_polling = None
        controlled_spatial.on_mapping_changed = self._mapping_changed

    def get_tool(self):
        return tool("spatial_map", "actuator", "显示当前工作地图或实时建图，以及机器人位置、行走轨迹、障碍点和点位。",
                    action_schema(self.ACTIONS, {"enabled": {"type": "boolean", "description": "开启或关闭三维点云录制"}}),
                    topic_out=[{"topic": self.topic, "format": "sensor/mapping"}])

    def start(self):
        """启动后台轮询线程（dispatch 的 start/stop 同样会启停该线程）。"""
        with self._view_lock:
            if self._running:
                return
            self._running = True
            self._set_cloud_active(True)
            self._stop_polling = threading.Event()
            self._last_frame_id = self._request_id
            self._wake_polling = threading.Event()
            self._thread = threading.Thread(target=self._poll_loop, args=(self._stop_polling, self._wake_polling), daemon=True)
            self._thread.start()

    def stop(self):
        with self._view_lock:
            self._running = False
            self._set_cloud_active(False)
            self._recording_map = None
            if self._stop_polling is not None:
                self._stop_polling.set()
                self._wake_polling.set()
            self._last_frame_id = self._request_id
            thread, self._thread = self._thread, None
        if thread is not None:
            thread.join(timeout=2.0)

    def _set_cloud_active(self, active):
        self.nodes.map_cloud_active = active
        if getattr(self.nodes, "_jazzy_relay", False) is True:
            _set_relay_stream("map_cloud", active)

    def _mapping_changed(self):
        with self._view_lock:
            self._reset_cloud(None)
            self._trajectory = ()
            self._last_frame_id = self._request_id
            if not self._running:
                return
            self._request_id += 1
            clear_id = self._request_id
            wake = self._wake_polling
        try:
            self.publish_map({}, tags=(), request_id=clear_id, source="empty")
        finally:
            wake.set()

    def _poll_loop(self, stopped, wake):
        # Sleep first so card start (dispatch "start") returns before any RPC
        # fires — a card being dragged onto the canvas must not issue an
        # immediate mapping RPC.
        while not stopped.is_set():
            wake.wait(self.publish_interval)
            wake.clear()
            if stopped.is_set():
                break
            try:
                self._refresh_map(stopped=stopped)
            except (OSError, ValueError, RpcError, sqlite3.Error):
                continue  # info exposes the last failed refresh

    def _refresh_map(self, *, stopped=None, clear_trajectory=False):
        with self._view_lock:
            if stopped is not None and stopped.is_set():
                return {"published": False}
            if clear_trajectory:
                self._last_frame_id = self._request_id
                self._trajectory = ()
            self._request_id += 1
            request_id = self._request_id
        try:
            response, resolved_map, warning, source = self._map_frame()
            with self._view_lock:
                if request_id <= self._last_frame_id:
                    return {"published": False, "map_id": resolved_map}
            tags = []
            if resolved_map:
                try:
                    tags = self._map_tags(self.controlled_spatial._list_waypoints(resolved_map)["waypoints"])
                except (OSError, ValueError, RpcError, KeyError, TypeError, sqlite3.Error) as exc:
                    warning = "；".join(filter(None, (warning, f"读取地图点位失败：{exc}")))
            if resolved_map and not self.controlled_spatial._building_new_map:
                # A saved grid can still be the robot's current working map.
                try:
                    pose = self.controlled_spatial._localized_pose(resolved_map)
                except (OSError, ValueError, RpcError) as exc:
                    if not (response.get("data") or {}).get("robot"):
                        warning = "；".join(filter(None, (warning, str(exc))))
                else:
                    if not self.controlled_spatial._map_requires_relocalization:
                        position = pose["position"]
                        data = dict(response.get("data") or {})
                        data.update(robot=(position["x"], position["y"], pose["angle"]),
                                    pose_source="localization")
                        response = {"data": data}
            if resolved_map and resolved_map != self._live_working_map():
                return {"published": False, "map_id": resolved_map}
            published = self.publish_map(response, map_id=resolved_map, tags=tags,
                                         request_id=request_id, warning=warning, source=source,
                                         record_pose=not clear_trajectory)
        except (OSError, ValueError, RpcError, sqlite3.Error) as exc:
            with self._view_lock:
                if request_id > self._last_frame_id:
                    self._last_error = str(exc)
            raise
        result = {"published": published, "map_id": resolved_map, "source": source}
        with self._view_lock:
            if published and self._last_frame_id == request_id:
                for key in ("occupied_grid_points", "lidar_hit_points", "cloud_sources",
                            "live_cloud_points", "head_cloud_points", "head_recording_enabled"):
                    result[key] = self._last_frame[key]
        if warning:
            result["warning"] = warning
        return result

    def _live_working_map(self):
        # A fresh mapping session may leave the previous working map selected.
        if self.controlled_spatial._building_new_map:
            return None
        try:
            return self.nodes.rpc.current_map_id()
        except (OSError, ValueError, RpcError):
            return None

    def _map_frame(self):
        building = self.controlled_spatial._building_new_map
        map_id = None if building else self._live_working_map()
        if not building and map_id is None:
            return {}, None, None, "empty"
        saved = None if building else self.nodes.rpc.get_2d_whole_map(map_id)
        try:
            live = self.nodes.rpc.get_realtime_map().get("data") or {}
            _require(isinstance(live, dict), "实时建图响应格式异常")
            info = live.get("map_info") or {}
            live_id = live.get("map_id") or info.get("map_id")
            if info and (live.get("map_data") or (map_id and str(live_id) == str(map_id))):
                data = self._decode_live_map(live)
                if building:
                    return {"data": data}, None, None, "live"
                # A scan tagged with the current map ID can arrive without
                # another copy of the PNG. Always keep the saved grid.
                saved_data = (saved or {}).get("data") or {}
                matches_map = (str(live_id) == str(map_id) if live_id
                               else self._same_grid(saved_data, data))
                if matches_map:
                    merged = dict(saved_data, robot=data["robot"], obstacles=data["obstacles"])
                    return {"data": merged}, map_id, None, "saved"
            warning = "等待当前建图的第一帧" if building else None
        except (OSError, ValueError, RpcError, TypeError) as exc:
            warning = f"读取实时建图失败：{exc}"
        return (saved or {}), map_id, warning, "empty" if building else "saved"

    @classmethod
    def _same_grid(cls, saved, live):
        import numpy as np

        grid, resolution, x, y = cls._grid_geometry(saved, np)
        return (grid is not None and math.isclose(resolution, live["resolution"])
                and np.allclose((x, y), live["origin"], rtol=0, atol=1e-6)
                and np.array_equal(grid, live["grid"]))

    # -- 栅格 → 点云 ----------------------------------------------------------------

    @staticmethod
    def _extract_grid(data):
        """Defensively locate the occupancy grid row-list inside a Get2DWholeMap payload."""
        if not isinstance(data, dict):
            return None
        for key in ("occupancy_grid", "grid", "map_data", "data"):
            value = data.get(key)
            if isinstance(value, list) and value and isinstance(value[0], list):
                return value
        return None

    @staticmethod
    def _decode_sdk_grid(encoded, info, np, *, saved_map=False):
        from PIL import Image

        width, height = int(info.get("width", 0)), int(info.get("height", 0))
        _require(width > 0 and height > 0 and width * height <= 32_000_000, "无效的地图尺寸")
        raw = base64.b64decode(encoded, validate=True)
        with Image.open(BytesIO(raw), formats=["PNG"]) as image:
            _require(image.size == (width, height), "PNG 尺寸与地图元数据不一致")
            gray = image.convert("L")
            if "A" in image.getbands() or "transparency" in image.info:
                alpha = np.asarray(image.convert("RGBA").getchannel("A"))
                # Transparent pixels are outside the map, even when their RGB is nonzero.
                return np.where(alpha == 0, 0, np.asarray(gray))
            if saved_map and image.mode == "RGB":
                # The ADU saved-map palette uses white for unknown space, light gray
                # for free space, and dark gray for obstacles. Keep other palettes intact.
                colors = {value for _, value in gray.getcolors(maxcolors=3) or ()}
                if colors <= {166, 229, 255} and colors & {166, 229}:
                    palette = list(range(256))
                    palette[255], palette[229], palette[166] = 0, 127, 255
                    gray = gray.point(palette)
            return np.asarray(gray)

    @staticmethod
    def _sdk_grid_transform(info, origin_u, origin_v):
        pixels_per_meter = float(info.get("resolution", 0))
        _require(math.isfinite(pixels_per_meter) and pixels_per_meter > 0, "无效的地图分辨率")
        resolution = 1 / pixels_per_meter
        return resolution, -float(origin_u) * resolution, float(origin_v) * resolution

    @classmethod
    def _decode_live_map(cls, live):
        import numpy as np

        info = live["map_info"]
        origin = (info.get("origin") or {}).get("position") or {}
        resolution, origin_x, origin_y = cls._sdk_grid_transform(
            info, origin.get("u", 0), origin.get("v", 0))
        grid = cls._decode_sdk_grid(live["map_data"], info, np) if live.get("map_data") else None
        robot = None
        pose = live.get("cur_pos")
        if isinstance(pose, dict):
            position = pose.get("position") or {}
            yaw = -float(pose.get("angle", 0))  # Pixel angle increases toward the down-facing v axis.
            coords = (origin_x + float(position.get("u", 0)) * resolution,
                      origin_y - float(position.get("v", 0)) * resolution, yaw)
            if all(math.isfinite(value) for value in coords):
                robot = coords

        lidar = live.get("lidar_points") or []
        # Hits on walls and on previously unknown cells are also observations.
        uv = {(int(point.get("u", 0)), int(point.get("v", 0))) for point in lidar
              if isinstance(point, dict)}
        height, width = int(info.get("height", 0)), int(info.get("width", 0))
        hits = sorted((u, v) for u, v in uv if 0 <= u < width and 0 <= v < height)
        stride = max(1, math.ceil(len(hits) / MAP_LIDAR_POINTS))
        obstacles = [(origin_x + u * resolution, origin_y - v * resolution, 0.3)
                     for u, v in hits[::stride]]
        return {"grid": grid, "resolution": resolution, "origin": (origin_x, origin_y),
                "robot": robot, "obstacles": obstacles}

    @staticmethod
    def _extract_origin(data):
        origin = data.get("origin")
        if isinstance(origin, dict):
            return float(origin.get("x", 0) or 0), float(origin.get("y", 0) or 0)
        if isinstance(origin, (list, tuple)) and len(origin) >= 2:
            return float(origin[0]), float(origin[1])
        return 0.0, 0.0

    @classmethod
    def _grid_geometry(cls, data, np):
        grid = data.get("grid")
        if not isinstance(grid, np.ndarray):
            grid = cls._extract_grid(data)
        if grid is None and isinstance(data.get("map_data"), str) and data["map_data"]:
            grid = cls._decode_sdk_grid(data["map_data"], data, np, saved_map=True)
            resolution, origin_x, origin_y = cls._sdk_grid_transform(
                data, data.get("origin_x", 0), data.get("origin_y", 0))
        else:
            resolution = float(data.get("resolution") or 0.05)
            origin_x, origin_y = cls._extract_origin(data)
        return grid, resolution, origin_x, origin_y

    @classmethod
    def _grid_layers(cls, data, np):
        """Return floor and feature point arrays with resolution in meters per pixel.

        Floor cells (127) become the z=-0.03 traversable layer; every other
        nonzero cell becomes the z=0.25 obstacle overlay. Each layer is
        sampled from its own cells to preserve thin structures.
        """
        grid, resolution, origin_x, origin_y = cls._grid_geometry(data, np)
        if grid is None:
            return np.zeros((0, 3), dtype=np.float32), np.zeros((0, 3), dtype=np.float32), resolution
        rows = np.asarray(grid, dtype=np.uint8)
        if rows.ndim != 2 or not rows.size:
            return np.zeros((0, 3), dtype=np.float32), np.zeros((0, 3), dtype=np.float32), resolution

        def layer(mask, z, limit):
            row_idx, col_idx = np.nonzero(mask)
            if not len(row_idx):
                return np.zeros((0, 3), dtype=np.float32)
            # Sample occupied cells directly so thin off-lattice walls survive.
            if len(row_idx) > limit:
                take = np.linspace(0, len(row_idx) - 1, limit, dtype=np.intp)
                row_idx, col_idx = row_idx[take], col_idx[take]
            # Grid rows grow downward (row 0 = highest y): world_x = origin_x +
            # (col + 0.5) * resolution, world_y = origin_y - (row + 0.5) *
            # resolution. get_map's world→pixel branch is the exact inverse.
            xs = origin_x + (col_idx + 0.5) * resolution
            ys = origin_y - (row_idx + 0.5) * resolution
            zs = np.full(len(xs), z, dtype=np.float32)
            return np.column_stack((xs, ys, zs)).astype(np.float32)

        floor = layer(rows == 127, -0.03, MAP_FLOOR_POINTS)
        feature = layer((rows != 0) & (rows != 127), 0.25, MAP_FEATURE_POINTS)
        return floor, feature, resolution

    @staticmethod
    def _map_tags(waypoints):
        tags = []
        for point in waypoints:
            pose = point["pose"] or {}
            try:
                position = pose["position"]
                x, y = float(position["x"]), float(position["y"])
            except (AttributeError, KeyError, TypeError, ValueError, OverflowError):
                continue
            if not math.isfinite(x) or not math.isfinite(y):
                continue
            try:
                yaw = float(pose.get("angle"))
            except (TypeError, ValueError, OverflowError):
                yaw = None
            if yaw is not None and not math.isfinite(yaw):
                yaw = None
            tag = {"name": point["name"], "point_id": point["point_id"], "x": x, "y": y, "yaw": yaw}
            if point.get("waypoint_id") is not None:
                tag["waypoint_id"] = point["waypoint_id"]
            tags.append(tag)
        return tags

    @staticmethod
    def _tag_points(tags, np):
        # The canvas already renders XYZ points. Use a short pillar for each
        # waypoint and draw its heading at ground level if the SDK provides it.
        points = []
        heights = np.linspace(0.06, 0.55, 12)
        rim = [(0.08 * math.cos(angle), 0.08 * math.sin(angle))
               for angle in np.linspace(0, math.tau, 12, endpoint=False)]
        for tag in tags:
            x, y, yaw = tag["x"], tag["y"], tag["yaw"]
            marker = [(x + dx, y + dy, z) for z in heights for dx, dy in rim]
            if yaw is not None:
                dx, dy = math.cos(yaw), math.sin(yaw)
                for distance in np.linspace(0, 0.35, 15):
                    marker.append((x + distance * dx, y + distance * dy, 0.12))
                for side in (-1, 1):
                    for distance in np.linspace(0, 0.12, 6):
                        marker.append((x + (0.35 - distance) * dx - side * distance * dy,
                                       y + (0.35 - distance) * dy + side * distance * dx, 0.12))
            if len(points) + len(marker) > MAP_TAG_POINTS:
                break
            points.extend(marker)
        return np.asarray(points, dtype=np.float32).reshape(-1, 3)

    def _reset_cloud(self, map_id):
        self._cloud_map = map_id
        self._cloud_since = time.time()
        self._recording_map = None
        self._saved_cloud = None
        self._cloud_stamps.clear()

    def _cloud_layers(self, map_id, source):
        """Called under the publication lock. SQLite commits each accepted scan."""
        import numpy as np

        if map_id != self._cloud_map:
            self._reset_cloud(map_id)
        empty = np.empty((0, 3), dtype="<f4")
        if source == "empty":
            return empty, empty, []
        with self.nodes.lock:
            samples = dict(self.nodes.map_cloud_samples)
        now = time.time()
        fresh = {k: (stamp, pts) for k, (stamp, pts) in samples.items()
                 if self._cloud_since < stamp and 0 <= now - stamp < 1.5 and len(pts)}
        scans = [pts for _, pts in fresh.values()]
        live = np.vstack(scans) if scans else empty
        if not map_id:
            return live, empty, sorted(fresh)
        path = self.cloud_dir / f"{int(map_id)}.sqlite3"
        recording = self._recording_map == map_id and not self.controlled_spatial._map_requires_relocalization
        changed = {k: pts for k, (stamp, pts) in fresh.items()
                   if recording and stamp > self._cloud_stamps.get(k, 0) and len(pts)}
        if changed or (self._saved_cloud is None and path.is_file()):
            self.cloud_dir.mkdir(parents=True, exist_ok=True)
            with closing(sqlite3.connect(path)) as db, db:
                db.execute("CREATE TABLE IF NOT EXISTS voxels (x INTEGER, y INTEGER, z INTEGER, UNIQUE(x,y,z))")
                if changed:
                    cells = np.unique(np.rint(np.vstack(list(changed.values())) / 0.05).astype("int64"), axis=0)
                    db.executemany("INSERT OR IGNORE INTO voxels VALUES (?,?,?)", cells.tolist())
                    db.execute("DELETE FROM voxels WHERE rowid IN "
                               "(SELECT rowid FROM voxels ORDER BY rowid DESC LIMIT -1 OFFSET 60000)")
                rows = db.execute("SELECT x,y,z FROM voxels ORDER BY rowid").fetchall()
            self._saved_cloud = np.asarray(rows, dtype="<f4").reshape(-1, 3) * 0.05
            self._cloud_stamps.update((k, fresh[k][0]) for k in changed)
        if self._saved_cloud is None:
            self._saved_cloud = empty
        return live, self._saved_cloud, sorted(fresh)

    def _cloud_action(self, action, args):
        _require("map_id" not in args and "map_name" not in args, "点云操作仅使用当前工作地图")
        if action == "set_3d_recording":
            enabled = args.get("enabled")
            _require(type(enabled) is bool, "enabled 必须为 true 或 false")
            if not enabled:
                with self._view_lock:
                    self._recording_map = None
                return {"recording": False}
        # Serialize map-changing controlled_spatial commands with destructive
        # actions; the selected map comes exclusively from the robot.
        with self.controlled_spatial._nav_lock:
            map_id = self._live_working_map()
            _require(map_id is not None, "请先用 controlled_spatial 的 load_map 加载工作地图")
            with self._view_lock:
                if map_id != self._cloud_map:
                    self._reset_cloud(map_id)
                if action == "clear_3d_cloud":
                    _require(self._recording_map != map_id, "请先用 set_3d_recording 关闭录制")
                    (self.cloud_dir / f"{map_id}.sqlite3").unlink(missing_ok=True)
                    self._saved_cloud = None
                else:
                    _require(not self.controlled_spatial._map_requires_relocalization,
                             "请先用 controlled_spatial 的 load_map 重新加载地图")
                    self._recording_map = map_id
                    self._cloud_since = time.time()
                self._last_frame_id = self._request_id
        if action == "set_3d_recording":
            self.start()
            return {"recording": True, "map_id": map_id}
        return {"cleared_map_id": map_id, **self._refresh_map()}

    def _encode_payload(self, data, map_id, tags, source, layers, trajectory, clouds):
        import numpy as np
        floor, feature, resolution, markers = layers
        obstacles = np.asarray(data.get("obstacles", []), dtype=np.float32).reshape(-1, 3)
        floor = floor[:MAP_FLOOR_POINTS]
        feature = feature[:MAP_FEATURE_POINTS]
        trail = np.asarray(trajectory, dtype=np.float32).reshape(-1, 3)
        markers = markers[:MAP_MAX_POINTS - len(floor) - len(feature) - len(obstacles) - len(trail)]
        live, saved, sensors = clouds
        # Reserve space for real XYZ measurements even on a dense base grid.
        room = MAP_MAX_POINTS - len(feature) - len(markers) - len(trail) - len(obstacles)

        def sample(values, limit):
            if len(values) <= limit:
                return values
            return values[np.linspace(0, len(values) - 1, limit, dtype=np.intp)]

        floor = sample(floor, max(room // 3, room - len(live) - len(saved)))
        room -= len(floor)
        live = sample(live, min(room, 10000))
        saved_view = sample(saved, room - len(live))
        points = np.vstack((floor, feature, markers, trail, obstacles, live, saved_view)).astype("<f4", copy=False)
        robot = data.get("robot")
        x, y, yaw = robot if robot is not None else (0.0, 0.0, 0.0)
        stats = {"source": source, "grid_points": len(floor) + len(feature),
                 "dynamic_obstacle_points": len(obstacles), "trajectory_points": len(trail),
                 "pose_source": data.get("pose_source", "cur_pos" if robot is not None else None)}
        stats.update(head_cloud_points=len(saved), head_recording_enabled=self._recording_map is not None,
                     live_cloud_points=len(live), cloud_sources=sensors,
                     occupied_grid_points=len(feature), lidar_hit_points=len(obstacles))
        stats["robot"] = {"x": x, "y": y, "yaw": yaw, "pose_available": robot is not None}
        meta = {
            "version": 3,
            "active_map": map_id,
            "maps": [],
            "tags": tags,
            "boundary": None,
            "artifacts": {"walls": [], "tracks": [], "areas": {}},
            "laser_points": len(obstacles),
            **stats,
            "floor_points": int(len(floor)),
            "feature_points": int(len(feature)),
            "resolution": resolution,
        }
        raw_meta = json.dumps(meta, ensure_ascii=False).encode()
        # The canvas rotates the cone by the negative of the header angle on
        # its Y axis, so its header uses clockwise angles. Metadata uses map yaw.
        flags = 7 | (0x08 if source == "empty" else 0)  # Explicitly clear the canvas robot on empty frames.
        payload = struct.pack("<fffBI", x, y, -yaw, flags, len(points)) + points.tobytes()
        payload += struct.pack("<I", len(raw_meta)) + raw_meta
        return payload, stats

    def publish_map(self, response, *, map_id=None, tags=(), request_id=None, warning=None, source="saved",
                    record_pose=True):
        """Encode and publish a live or saved sensor/mapping frame."""
        data = (response or {}).get("data") or {}
        if not isinstance(data, dict):
            data = {}
        if map_id is None and request_id is None:
            map_id = data.get("map_id")
        import numpy as np
        from std_msgs.msg import UInt8MultiArray

        layers = (*self._grid_layers(data, np), self._tag_points(tags, np))
        with self._view_lock:
            if request_id is not None and request_id <= self._last_frame_id:
                return False
            now = time.monotonic()
            if (request_id is None and self._last_publish is not None
                    and now - self._last_publish < MAP_PUBLISH_INTERVAL):
                return False
            trajectory = self._trajectory
            if source == "empty" or map_id != self._last_frame.get("map_id"):
                trajectory = ()
            pose = data.get("robot")
            if record_pose and source != "empty" and pose is not None:
                x, y, _ = pose
                if math.isfinite(x) and math.isfinite(y) and (
                        not trajectory or math.dist((x, y), trajectory[-1][:2]) > 0.025):
                    trajectory = (*trajectory, (x, y, 0.16))[-MAP_TRAJECTORY_POINTS:]
            clouds = self._cloud_layers(map_id, source)
            payload, stats = self._encode_payload(data, map_id, tags, source, layers, trajectory, clouds)
            out = UInt8MultiArray()
            out.data = array("B", payload)
            self.pub.publish(out)
            self._trajectory = trajectory
            self._last_publish = now
            self._last_frame = {**stats, "map_id": map_id}
            if request_id is not None:
                self._last_frame_id = request_id
                self._last_error = warning
        return True

    def dispatch(self, action, args):
        # Canvas card start/stop drives the polling thread too (tianyi pattern):
        # dragging the card off stops the periodic Get2DWholeMap pulls, dragging
        # it back on restarts them.
        if action == "start":
            self.start()
            return {"state": "ready"}
        if action == "stop":
            self.stop()
            return {"state": "idle"}
        if action == "info":
            # Agent Core 用 info 推断可订阅主题：与静态 topic_out 声明一致。
            with self._view_lock:
                return {"state": "ready" if self._running else "idle",
                        "topic_out": [{"topic": self.topic, "format": "sensor/mapping"}],
                        "topic": self.topic, "map_id": None, "last_error": self._last_error,
                        **self._last_frame, "head_recording_enabled": self._recording_map is not None}
        if action in ("set_3d_recording", "clear_3d_cloud"):
            return self._cloud_action(action, args)
        if action in ("refresh", "clear_trajectory"):
            result = self._refresh_map(clear_trajectory=action == "clear_trajectory")
            return {"state": "ready" if self._running else "idle", "topic": self.topic, **result}
        raise ValueError(f"spatial_map: unknown action {action!r}")


def build_plugins(config, namespace, ros2):
    """Instantiate every enabled plugin, mirroring X2's build_plugins.

    Card naming aligned with tianyi2.0/q5_bundle/g1: lidar_cloud (g1), battery /
    estop (tianyi2.0/q5_bundle), loco (noetix/bumi 腿式同款; 轮式驱动叫 base_drive/
    chassis_raw，A3 是双足人形故取 loco), arm_control /
    hand_control / head_control / waist_control (tianyi2.0/q5_bundle style).
    Card consolidation: joints merges the three joint-state streams; mc_mode
    absorbs mc_state and enforces the fixed FSM transition map; arm_control
    absorbs arm_compliance; tts absorbs media_play and the audio
    resource list; speaker handles PCM playback and volume/mute; motion_play and
    face_play expose their own resource-list queries; controlled_spatial merges
    mapping + navigation + relocalization + map_get (incl. the map resource
    list); spatial_map is the sensor/mapping visualization card. wakeup dropped
    (AimDK v3.2 exposes no raw mic stream — only wake-word events, useless
    without audio access). loco/waist_control need ros2_plugin_proto
    (dev-kit prebuilt) to publish their RosMsgWrapper commands and are withheld
    entirely when it is not importable; face_play uses SkillPilot RPC and does not.
    """
    rpc = A3Rpc(config)
    nodes = A3Nodes(config, namespace, ros2, rpc)
    plugins_cfg = config.get("plugins", {})

    def enabled(name):
        return bool(plugins_cfg.get(name, {}).get("enabled", False))

    plugins = {}
    if enabled("joints"):
        plugins["joints"] = JointsPlugin(nodes)
    if enabled("joint_state"):
        plugins["joint_state"] = JointStatePlugin(nodes)
    if enabled("imu"):
        plugins["imu"] = ImuPlugin(nodes)
    # Keep the legacy multiplexed card available only when explicitly enabled.
    if enabled("camera"):
        plugins["camera"] = CameraPlugin(nodes)
    # One multi-instance card for every stream.
    if enabled("ext_camera"):
        plugins["ext_camera"] = ExtCameraPlugin(
            nodes, state_file=plugins_cfg["ext_camera"].get("state_file", EXT_CAMERA_STATE_FILE))
    if enabled("lidar_cloud"):
        plugins["lidar_cloud"] = LidarCloudPlugin(nodes)
    if enabled("battery"):
        plugins["battery"] = BatteryPlugin(nodes)
    if enabled("estop"):
        plugins["estop"] = EstopPlugin(nodes)
    if enabled("vision_capture"):
        from vision_capture import FRAME_KEY, VisionCapturePlugin
        stream = FRAME_KEY.replace("camera_", "", 1)
        if f"camera_{stream}" in nodes.streams:
            # 录像在核心域（domain 42）订阅相机与 mic：/agibot_a3/ 下的话题都在
            # 那里，所以把 executor_core 交给卡片。
            plugins["vision_capture"] = VisionCapturePlugin(
                nodes, plugins_cfg.get("vision_capture", {}),
                executor=getattr(ros2, "executor_core", None))
        else:
            # 卡片读的是相机镜像的缓存；相机流没选中就永远拍不到。启动时明说，
            # 不要让每次 capture_photo 在运行期空转 CAMERA_UNAVAILABLE。
            print(f"[vision_capture] disabled: camera stream {stream} not selected",
                  flush=True)
    # loco/waist_control/face_play publish RosMsgWrapper commands and are withheld
    # (not just broken at dispatch) when ros2_plugin_proto is absent — degraded
    # startup must expose no half-working command tools (5th PR review).
    wrapper_cmds = nodes.wrapper_available
    if enabled("loco") and wrapper_cmds:
        plugins["loco"] = LocoPlugin(nodes)
    if enabled("mc_mode"):
        # mc_mode brings loco to a stop before any posture switch.
        plugins["mc_mode"] = McModePlugin(nodes, loco=plugins.get("loco"))
    if enabled("arm_control"):
        plugins["arm_control"] = ArmControlPlugin(nodes)
    if enabled("hand_control"):
        plugins["hand_control"] = HandControlPlugin(nodes)
    if enabled("handover"):
        # Shares the arm and hand command streams with those cards.
        plugins["handover"] = HandoverPlugin(
            nodes, plugins.get("arm_control") or ArmControlPlugin(nodes),
            plugins.get("hand_control") or HandControlPlugin(nodes), plugins_cfg["handover"])
    if enabled("head_control"):
        plugins["head_control"] = HeadControlPlugin(nodes)
    if enabled("waist_control") and wrapper_cmds:
        plugins["waist_control"] = WaistControlPlugin(nodes)
    if enabled("motion_play"):
        plugins["motion_play"] = MotionPlayPlugin(nodes)
    if enabled("tts"):
        plugins["tts"] = TtsPlugin(nodes)
    if enabled("mic"):
        plugins["mic"] = MicPlugin(nodes, "mic")
    if enabled("ext_mic"):
        plugins["ext_mic"] = MicPlugin(nodes, "ext_mic")
    if enabled("speaker"):
        # `plugins.audio.max_volume` is where the limit used to live; a persisted
        # config written before the cards merged still carries it there.
        legacy_max = (plugins_cfg.get("audio") or {}).get("max_volume", VOLUME_HARD_MAX)
        plugins["speaker"] = SpeakerPlugin(
            nodes, max_volume=(plugins_cfg.get("speaker") or {}).get("max_volume", legacy_max))
    if enabled("resources"):
        plugins["model"] = ModelPlugin(nodes)
    if enabled("face_play"):
        plugins["face_play"] = FacePlayPlugin(nodes)
    # --- advanced modules, config-gated (like X2's slam) ---
    if enabled("controlled_spatial"):
        plugins["controlled_spatial"] = ControlledSpatialPlugin(nodes)
    if enabled("spatial_map"):
        controlled_spatial = plugins.get("controlled_spatial") or ControlledSpatialPlugin(nodes)
        plugins["spatial_map"] = SpatialMapPlugin(nodes, namespace, controlled_spatial)
    if enabled("auto_charging"):
        plugins["auto_charging"] = AutoChargingPlugin(nodes)
    return plugins
