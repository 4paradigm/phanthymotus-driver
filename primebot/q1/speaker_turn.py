"""Turn the Q1 base toward a visible speaking face using camera and audio."""
from __future__ import annotations

import json
import math
import time
from threading import Condition, Event, Lock, Thread

from common.vendor_runtime import action_schema, tool
from primebot.q1.loco import RELATIVE_TOOL

FACE_CENTER_TOLERANCE = 0.08
FACE_SIDE_DEADBAND = 0.04
FACE_MAX_AGE_S = 0.75
SOUND_MAX_AGE_S = 1.0
FACE_TURN_DEG = 5.0
SOUND_SEARCH_TURN_DEG = 10.0
DEFAULT_MAX_SEARCH_TURN_DEG = 90.0
DEFAULT_MAX_FACE_TURN_DEG = 90.0
MAX_FACE_COUNT = 12


def choose_face(faces, side):
    """Choose an unambiguous face consistent with a calibrated acoustic side."""
    if not faces or side not in ("left", "right", "center"):
        return None
    centered = [x for x in faces if abs(x - 0.5) <= FACE_CENTER_TOLERANCE]
    if centered:
        return min(centered, key=lambda x: abs(x - 0.5))
    if side == "left":
        candidates = [x for x in faces if x < 0.5 - FACE_SIDE_DEADBAND]
        return min(candidates) if len(candidates) == 1 else None
    if side == "right":
        candidates = [x for x in faces if x > 0.5 + FACE_SIDE_DEADBAND]
        return max(candidates) if len(candidates) == 1 else None
    if side == "center":
        candidates = [x for x in faces if abs(x - 0.5) <= 0.5]
        return min(candidates, key=lambda x: abs(x - 0.5)) if candidates else None
    return None


class SpeakerTurnCard:
    PREFIX = "speaker_turn"

    def __init__(self, namespace, ros, camera, sound_direction, loco, config=None):
        from rclpy.node import Node
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from sensor_msgs.msg import CompressedImage
        from std_msgs.msg import String

        self.namespace = namespace
        self.camera = camera
        self.sound_direction = sound_direction
        self.loco = loco
        self.config = config or {}
        self.max_search_degrees = self.config.get("max_search_deg", DEFAULT_MAX_SEARCH_TURN_DEG)
        self.max_face_degrees = self.config.get("max_face_turn_deg", DEFAULT_MAX_FACE_TURN_DEG)
        for name, value in (("max_search_deg", self.max_search_degrees),
                            ("max_face_turn_deg", self.max_face_degrees)):
            if type(value) not in (int, float) or not math.isfinite(value) or not 10 <= value <= 180:
                raise ValueError(f"speaker_turn.{name} must be between 10 and 180 degrees")
        self.camera_topic = camera.topic
        self.sound_topic = sound_direction.topic
        self.topic_out = []
        self.node = Node("primebot_q1_speaker_turn", context=ros.ctx_core)
        self.executor = ros.executor_core
        self.condition = Condition()
        self.lock = Lock()
        self.stop_event = Event()
        self.worker = None
        self.closed = False
        self.faces = ()
        self.face_at = None
        self.face_seq = 0
        self.sound = None
        self.sound_at = None
        self.state = "idle"
        self.last_error = None
        self.last_target = None
        self.turn_steps = 0
        self.search_degrees = 0.0
        self.face_degrees = 0.0
        self.owns_camera = False
        self.owns_sound = False
        self.detector = None
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.node.create_subscription(CompressedImage, self.camera_topic, self._on_image, qos)
        self.node.create_subscription(String, self.sound_topic, self._on_sound, qos)
        self.executor.add_node(self.node)

    def get_tool(self):
        return tool(
            self.PREFIX, "actuator",
            "结合 Q1 摄像头人脸和已标定麦克风方向，安全地原地转向当前说话者；启动后持续工作，可随时停止。",
            action_schema({
                "start": ([], "启动说话者跟随。需先标定 sound_direction.positive_lag_side。"),
                "stop": ([], "停止说话者跟随并中止当前转向。"),
                "info": ([], "查看摄像头、人脸、声源和转向状态。"),
            }, {}),
        )

    def start(self):
        pass

    def stop(self):
        self._stop_tracking(shutdown=True)

    def dispatch(self, action, _args):
        if action == "start":
            return self._start_tracking()
        if action == "stop":
            return self._stop_tracking()
        if action in ("info", self.PREFIX, "status"):
            return self.info()
        return None

    def _start_tracking(self):
        with self.lock:
            if self.closed:
                return {"state": "error", "error": "speaker_turn 正在关闭"}
            if self.sound_direction.positive_lag_side not in ("left", "right"):
                self.last_error = "请先在实机左右两侧播放测试音，并配置 sound_direction.positive_lag_side 为 left 或 right"
                self.state = "error"
                return self.info()
            if self.worker and self.worker.is_alive():
                return self.info()
            camera_info = self.camera.info()
            if not camera_info["available"]:
                try:
                    self.camera.dispatch("start", {})
                    self.owns_camera = True
                except Exception as exc:
                    self.last_error = f"Q1 摄像头不可用：{exc}"
                    self.state = "error"
                    return self.info()
            sound_info = self.sound_direction.dispatch("info", {})
            if sound_info.get("state") not in ("running", "starting"):
                sound_info = self.sound_direction.dispatch("start", {})
                self.owns_sound = sound_info.get("state") in ("running", "starting")
            if sound_info.get("state") == "error":
                if self.owns_camera:
                    self.camera.dispatch("stop", {})
                    self.owns_camera = False
                self.last_error = sound_info.get("error") or "Q1 麦克风启动失败"
                self.state = "error"
                return self.info()
            self.stop_event.clear()
            self.state = "running"
            self.last_error = None
            self.last_target = None
            self.turn_steps = 0
            self.search_degrees = 0.0
            self.face_degrees = 0.0
            self.worker = Thread(target=self._run, name="q1-speaker-turn", daemon=True)
            self.worker.start()
            return self.info()

    def _stop_tracking(self, shutdown=False):
        with self.lock:
            self.stop_event.set()
            worker = self.worker
        if worker and worker.is_alive():
            # Ask the locomotion controller to brake, then let the worker reap
            # its completion receiver before releasing upstream cards.
            try:
                self.loco.dispatch("stop_move", {"_tool_name": RELATIVE_TOOL})
            except Exception:
                pass
            worker.join(timeout=4.0)
        if worker and worker.is_alive():
            with self.lock:
                self.state = "error"
                self.last_error = "转向任务未能及时停止；摄像头和麦克风保持运行以避免资源竞态"
            return self.info()
        with self.lock:
            self.worker = None
        if self.owns_sound:
            self.sound_direction.dispatch("stop", {})
            self.owns_sound = False
        if self.owns_camera:
            self.camera.dispatch("stop", {})
            self.owns_camera = False
        if shutdown:
            with self.lock:
                self.closed = True
            self.executor.remove_node(self.node)
            self.node.destroy_node()
        with self.lock:
            self.state = "idle" if not self.last_error else "error"
        return self.info()

    def _on_sound(self, message):
        try:
            event = json.loads(message.data)
        except (TypeError, ValueError):
            return
        if event.get("state") != "fresh":
            return
        if event.get("side") not in ("left", "right", "center"):
            return
        confidence = event.get("confidence")
        if type(confidence) not in (int, float) or not math.isfinite(confidence):
            return
        stamp = event.get("reader_window_end_us")
        if type(stamp) is not int:
            return
        with self.condition:
            if self.sound and stamp <= self.sound.get("reader_window_end_us", 0):
                return
            self.sound = event
            self.sound_at = time.monotonic()
            self.condition.notify_all()

    def _on_image(self, message):
        if self.state != "running":
            return
        try:
            import cv2
            import numpy as np
            if self.detector is None:
                cascade = cv2.data.haarcascades + "haarcascade_frontalface_default.xml"
                detector = cv2.CascadeClassifier(cascade)
                if detector.empty():
                    raise RuntimeError("OpenCV 人脸模型不可用")
                self.detector = detector
            encoded = np.frombuffer(message.data, dtype=np.uint8)
            image = cv2.imdecode(encoded, cv2.IMREAD_GRAYSCALE)
            if image is None or image.shape[1] < 32:
                return
            scale = min(1.0, 320.0 / image.shape[1])
            if scale < 1.0:
                image = cv2.resize(image, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
            boxes = self.detector.detectMultiScale(
                image, scaleFactor=1.12, minNeighbors=5, minSize=(24, 24),
            )
            width = image.shape[1]
            faces = tuple(sorted((x + box_width / 2) / width
                                 for x, _y, box_width, _height in boxes))[:MAX_FACE_COUNT]
        except Exception as exc:
            with self.condition:
                self.last_error = f"摄像头人脸检测失败：{exc}"
                self.condition.notify_all()
            return
        with self.condition:
            self.faces = faces
            self.face_at = time.monotonic()
            self.face_seq += 1
            self.condition.notify_all()

    def _run(self):
        last_stamp = 0
        required_face_seq = 0
        while not self.stop_event.is_set():
            with self.condition:
                ready = self.condition.wait_for(
                    lambda: self.stop_event.is_set() or (
                        self.sound is not None
                        and self.sound.get("reader_window_end_us", 0) > last_stamp
                        and self.face_seq > required_face_seq
                    ), timeout=0.25,
                )
                if self.stop_event.is_set():
                    break
                if not ready:
                    continue
                event = dict(self.sound)
                sound_at, faces, face_at, frame_seq = self.sound_at, self.faces, self.face_at, self.face_seq
                last_stamp = event["reader_window_end_us"]
            now = time.monotonic()
            if sound_at is None or now - sound_at > SOUND_MAX_AGE_S:
                continue
            if face_at is None or now - face_at > FACE_MAX_AGE_S:
                continue
            side = event["side"]
            target = choose_face(faces, side)
            angle = 0.0
            limited = False
            if target is None:
                remaining = self.max_search_degrees - self.search_degrees
                if side != "center" and remaining > 0:
                    angle = math.copysign(min(SOUND_SEARCH_TURN_DEG, remaining),
                                          1 if side == "left" else -1)
                    self.search_degrees += abs(angle)
                    self.last_target = f"audio_{side}"
                    limited = self.search_degrees >= self.max_search_degrees
            else:
                offset = target - 0.5
                self.last_target = {"face_x": round(target, 3), "audio_side": side}
                remaining = self.max_face_degrees - self.face_degrees
                if abs(offset) > FACE_CENTER_TOLERANCE and remaining > 0:
                    angle = math.copysign(min(FACE_TURN_DEG, remaining), -offset)
                    self.face_degrees += abs(angle)
                    limited = self.face_degrees >= self.max_face_degrees
            # Require a new acoustic window and post-motion camera frame next time.
            required_face_seq = frame_seq
            if not angle:
                continue
            result = self._rotate(angle)
            if result is False:
                break
            if result:
                self.turn_steps += 1
            if limited:
                with self.lock:
                    self.state = "limited"
                break

        with self.lock:
            if not self.closed and not self.stop_event.is_set() and not self.last_error:
                self.state = "running"

    def _rotate(self, angle):
        try:
            action_id = self.loco.dispatch(
                "rotate", {"_tool_name": RELATIVE_TOOL, "angle_deg": angle},
            )
        except Exception as exc:
            self.last_error = f"原地转向请求失败：{exc}"
            return False
        if not hasattr(action_id, "completion"):
            self.last_error = (action_id or {}).get("error") or "Q1 暂时无法执行转向"
            return False
        receiver = action_id.completion[0]
        try:
            while not self.stop_event.is_set():
                if receiver.poll(0.1):
                    result = receiver.recv()
                    if result.get("state") != "completed":
                        self.last_error = result.get("message") or "Q1 转向未完成"
                        return False
                    return True
            return False
        finally:
            receiver.close()

    def info(self):
        with self.condition:
            face_age = None if self.face_at is None else max(0.0, time.monotonic() - self.face_at)
            sound_age = None if self.sound_at is None else max(0.0, time.monotonic() - self.sound_at)
            return {
                "state": self.state,
                "camera_state": self.camera.info().get("state"),
                "sound_state": self.sound_direction.dispatch("info", {}).get("state"),
                "face_count": len(self.faces) if face_age is not None and face_age <= FACE_MAX_AGE_S else 0,
                "face_age_ms": round(face_age * 1000) if face_age is not None else None,
                "sound_side": self.sound.get("side") if self.sound and sound_age is not None and sound_age <= SOUND_MAX_AGE_S else None,
                "sound_confidence": self.sound.get("confidence") if self.sound else None,
                "sound_age_ms": round(sound_age * 1000) if sound_age is not None else None,
                "last_target": self.last_target,
                "turn_steps": self.turn_steps,
                "search_degrees": round(self.search_degrees, 1),
                "face_degrees": round(self.face_degrees, 1),
                "error": self.last_error,
                "limits": {"search_deg": self.max_search_degrees, "face_deg": self.max_face_degrees,
                           "step_deg": FACE_TURN_DEG},
            }



