"""Estimate coarse Q1 sound direction from calibrated microphone delays."""
import json
import time

import numpy as np

from mic import INPUT_BYTES, INPUT_SAMPLES, PulseCapture


class DelayFrames:
    def __init__(self):
        self.pending = bytearray()

    def feed(self, data):
        self.pending.extend(data)
        while len(self.pending) >= INPUT_BYTES:
            raw = bytes(self.pending[:INPUT_BYTES])
            del self.pending[:INPUT_BYTES]
            # Channels 1 and 2 carry playback reference, not microphone signals.
            microphones = np.frombuffer(raw, dtype="<i2").reshape(-1, 8)[:, 2:].astype(float)
            microphones -= microphones.mean(axis=0)
            spectra = np.fft.rfft(microphones * np.hanning(INPUT_SAMPLES)[:, None],
                                   n=2 * INPUT_SAMPLES, axis=0)
            cross = spectra[:, 1:] * spectra[:, :1].conj()
            corr = np.fft.irfft(cross / np.maximum(abs(cross), 1e-12), axis=0)
            local = np.concatenate((corr[-48:], corr[:49]))
            active = np.min(np.std(microphones, axis=0)) > 25
            reliable = np.min(local.max(axis=0)) > 0.20
            yield local.argmax(axis=0) - 48 if active and reliable else None


def classify(signature, references):
    if signature is None or len(references) != 2:
        return "unknown"
    separation = np.linalg.norm(references["left"] - references["right"])
    if separation < 3:
        return "unknown"
    side = min(references, key=lambda key: np.linalg.norm(signature - references[key]))
    return side if np.linalg.norm(signature - references[side]) < separation * 0.35 else "unknown"


class DirectionCard(PulseCapture):
    def __init__(self, config, namespace, ros):
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from std_msgs.msg import String

        super().__init__(config)
        self.node = Node("primebot_q1_sound_direction", context=ros.ctx_core)
        ros.executor_core.add_node(self.node)
        self.topic = f"/{namespace}/sound_side"
        self.output = [{"topic": self.topic, "format": "state/json"}]
        self.message_type = String
        self.publisher = self.node.create_publisher(String, self.topic, qos_profile_sensor_data)
        self.references = {}
        self.latest = None
        self.last_emit = 0

    def _converter(self):
        return DelayFrames()

    def get_tool(self):
        from common.vendor_runtime import action_schema, tool
        actions = {"info": ([], "查看采集和标定状态"),
                   "mark_left": ([], "保存最近一秒内检测到的左侧声源样本"),
                   "mark_right": ([], "保存最近一秒内检测到的右侧声源样本")}
        return tool("sound_direction", "sensor", "Q1 实验性左右声向，需先标定两侧。",
                    action_schema(actions, {}), topic_out=self.output)

    def dispatch(self, action, args):
        if action in ("mark_left", "mark_right"):
            with self.status_lock:
                if self.state != "running" or not self.latest or time.monotonic() - self.latest[0] > 1:
                    return {"error": "请在指定侧持续发声后立即标定"}
                self.references[action.split("_")[1]] = self.latest[1].copy()
        result = super().dispatch("info" if action.startswith("mark_") or action == "sound_direction" else action, args)
        if result is not None:
            with self.status_lock:
                result["marked"] = sorted(self.references)
        return result

    def _publish(self, signature):
        now = time.monotonic()
        with self.status_lock:
            self.last_frame = now
            self.state = "running"
            if signature is not None:
                self.latest = (now, signature)
            side = classify(signature, self.references)
        if now - self.last_emit >= 0.1 or (side != "unknown" and side != getattr(self, "last_side", None)):
            msg = self.message_type()
            msg.data = json.dumps({"side": side, "timestamp_ms": time.time_ns() // 1_000_000})
            self.publisher.publish(msg)
            self.last_emit = now
            self.last_side = side
