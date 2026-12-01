"""Read-only A3 Ultra O10Hand tactile data and schematic preview."""

from __future__ import annotations

import io
import json
import math
import threading
import time
from pathlib import Path

from common.vendor_runtime import tool

# AimDK A3 Ultra v3.3 sends the complete left hand, then the right hand.
SIDES = ("left", "right")
FINGERTIPS = (("thumb", 16), ("index", 18), ("middle", 18), ("ring", 18), ("pinky", 18))
REGIONS = FINGERTIPS + (("palm", 78), ("back", 102))
TAXEL_COUNT = len(SIDES) * sum(count for _, count in REGIONS)
PUBLISH_INTERVAL_S = 0.2
STALE_AFTER_S = 1.0


def _source_stamp(sample):
    header = sample.get("header") if isinstance(sample, dict) else None
    stamp = header.get("stamp") if isinstance(header, dict) else None
    if not isinstance(stamp, dict):
        return None
    sec, nanosec = stamp.get("sec"), stamp.get("nanosec")
    if (type(sec) is int and sec >= 0 and type(nanosec) is int
            and 0 <= nanosec < 1_000_000_000 and (sec or nanosec)):
        return sec, nanosec
    return None


class TactileReader:
    def read(self, sample, now, received_at=None):
        result = {"state": "waiting", "hand_type": "O10Hand", "source_stamp": None,
                  "sample_age_ms": None, "hands": None}
        if not sample:
            return result
        header = sample.get("header") if isinstance(sample, dict) else None
        if not isinstance(header, dict) or header.get("frame_id") != "O10Hand":
            return {**result, "state": "unsupported_hand"}
        stamp = _source_stamp(sample)
        if stamp is None:
            return {**result, "state": "invalid_stamp"}
        result["source_stamp"] = {"sec": stamp[0], "nanosec": stamp[1]}
        values = sample.get("effort")
        if not isinstance(values, (list, tuple)) or len(values) != TAXEL_COUNT:
            return {**result, "state": "unsupported_layout"}
        if any(type(value) not in (int, float) or not math.isfinite(value) for value in values):
            return {**result, "state": "invalid_readings"}
        if received_at is None:
            return result
        age_s = max(0.0, now - received_at)
        result["sample_age_ms"] = round(age_s * 1000)
        if age_s >= STALE_AFTER_S:
            return {**result, "state": "stale"}

        hands = {}
        offset = 0
        for side in SIDES:
            hands[side] = {}
            for region, count in REGIONS:
                points = list(values[offset:offset + count])
                hands[side][region] = {"raw": points, "peak_raw": max(points, key=abs),
                                       "nonzero_points": sum(value != 0.0 for value in points)}
                offset += count
        return {**result, "state": "fresh", "hands": hands}


class HandTactileSource:
    """A latest-sample subscription isolated from aggregate joint callbacks."""

    def __init__(self, context, message_type):
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.node import Node
        from rclpy.qos import QoSProfile, QoSReliabilityPolicy

        self._lock = threading.Lock()
        self._sample = None
        self._received_at = None
        self._halt = threading.Event()
        self._thread = None
        self._node = Node("agibot_a3_hand_tactile", context=context)
        self._executor = SingleThreadedExecutor(context=context)
        try:
            self._node.create_subscription(
                message_type, "/motion/control/hand_joint_state", self._receive,
                QoSProfile(depth=1, reliability=QoSReliabilityPolicy.BEST_EFFORT))
            self._executor.add_node(self._node)
        except Exception:
            self._executor.shutdown()
            self._node.destroy_node()
            raise

    def _receive(self, message):
        received_at = time.monotonic()
        header = message.header
        sample = {"header": {"frame_id": header.frame_id,
                             "stamp": {"sec": header.stamp.sec, "nanosec": header.stamp.nanosec}},
                  "effort": tuple(message.effort)}
        with self._lock:
            self._sample, self._received_at = sample, received_at

    def snapshot(self):
        with self._lock:
            return self._sample, self._received_at

    def start(self):
        self._thread = threading.Thread(target=self._spin, name="a3-tactile-receiver", daemon=True)
        self._thread.start()

    def _spin(self):
        try:
            while not self._halt.is_set():
                self._executor.spin_once(timeout_sec=0.1)
        except Exception as exc:
            if not self._halt.is_set():
                print(f"[hand-tactile] receiver stopped error={type(exc).__name__}", flush=True)

    def stop(self):
        if self._node is None:
            return
        self._halt.set()
        self._executor.wake()
        if self._thread is not None:
            self._thread.join(timeout=2)
            if self._thread.is_alive():
                raise RuntimeError("hand_tactile receiver did not stop")
        self._executor.shutdown()
        self._node.destroy_node()
        self._node = None


# Match the fixed 0-255 color scale of Core's LinkerHand L20 tactile renderer.
_HEAT_STOPS = (
    (0, (26, 34, 52)),
    (38, (14, 116, 144)),
    (89, (16, 185, 129)),
    (140, (234, 179, 8)),
    (191, (249, 115, 22)),
    (255, (244, 63, 94)),
)

# Schematic rows for compact fingertip pads in the preview.
_PAD_ROWS = {
    16: (3, 3, 4, 3, 3),
    18: (3, 4, 4, 4, 3),
}
_FINGER_LABELS = {
    "thumb": "拇指",
    "index": "食指",
    "middle": "中指",
    "ring": "无名指",
    "pinky": "小指",
}
_STATE_LABELS = {
    "fresh": "实时",
    "waiting": "等待数据",
    "stale": "数据超时",
    "unsupported_hand": "手型不支持",
    "unsupported_layout": "点数不匹配",
    "invalid_stamp": "时间戳无效",
    "invalid_readings": "读数无效",
}


def _color(raw):
    level = min(abs(raw), 255)
    low, low_rgb = _HEAT_STOPS[0]
    for high, high_rgb in _HEAT_STOPS[1:]:
        if level <= high:
            weight = (level - low) / (high - low)
            return tuple(round(a + weight * (b - a)) for a, b in zip(low_rgb, high_rgb))
        low, low_rgb = high, high_rgb
    return low_rgb


class TactilePreview:
    def __init__(self):
        from PIL import Image, ImageDraw, ImageFont

        self._image = Image
        self._draw = ImageDraw
        font = Path(__file__).with_name("resource") / "tactile_preview_zh.ttf"
        self._title = ImageFont.truetype(font, size=29)
        self._label = ImageFont.truetype(font, size=22)
        self._value = ImageFont.truetype(font, size=23)
        self._small = ImageFont.truetype(font, size=18)

    def _draw_pad(self, draw, count, points, center, top, *, left_hand):
        cell, gap, padding = 22, 3, 8
        pitch = cell + gap
        rows = _PAD_ROWS[count]
        width = max(rows) * pitch - gap
        height = len(rows) * pitch - gap
        left = center - width // 2
        draw.rounded_rectangle(
            (left - padding, top - padding, left + width + padding - 1, top + height + padding - 1),
            radius=27, fill="#23354a" if points is not None else "#1b2a3c", outline="#304258",
        )
        if points is None:
            return
        # Keep each source reading once. Lay channels out from the bottom
        # row up and reflect the column order between the two hands.
        offset = 0
        for row_from_bottom, columns in enumerate(reversed(rows)):
            y = top + (len(rows) - 1 - row_from_bottom) * pitch
            row_left = center - (columns * pitch - gap) // 2
            values = points[offset:offset + columns]
            if left_hand:
                values = reversed(values)
            for column, value in enumerate(values):
                x = row_left + column * pitch
                draw.rounded_rectangle((x, y, x + cell - 1, y + cell - 1), radius=2,
                                       fill=_color(value))
            offset += columns

    def _draw_hand(self, draw, *, side, y, regions):
        left_hand = side == "left"
        draw.rounded_rectangle((14, y, 786, y + 229), radius=18,
                               fill="#111f31", outline="#26384e")
        draw.text((34, y + 12), "左手" if left_hand else "右手", anchor="lt",
                  font=self._label, fill="#e5edf7")
        fingers = FINGERTIPS if left_hand else reversed(FINGERTIPS)
        for column, (finger, count) in enumerate(fingers):
            center = 96 + column * 152
            data = regions.get(finger)
            self._draw_pad(draw, count, data["raw"] if data is not None else None,
                           center, y + 47, left_hand=left_hand)
            draw.text((center, y + 184), _FINGER_LABELS[finger], anchor="mt",
                      font=self._small, fill="#b5c4d7")
            peak = f"{data['peak_raw']:.3g}" if data is not None else "--"
            draw.text((center, y + 203), peak, anchor="mt", font=self._value, fill="#edf4fb")

    def render(self, reading):
        canvas = self._image.new("RGB", (800, 600), "#0b1524")
        draw = self._draw.Draw(canvas)
        draw.text((20, 22), "O10Hand 触觉读数", anchor="lt", font=self._title, fill="#f0f5fb")
        state = reading["state"]
        draw.text((780, 26), _STATE_LABELS.get(state, "状态未知"), anchor="rt", font=self._label,
                  fill="#6ee7b7" if state == "fresh" else "#fbbf24")
        hands = reading["hands"] or {}
        for side, y in zip(SIDES, (66, 309)):
            self._draw_hand(draw, side=side, y=y, regions=hands.get(side, {}))

        draw.text((20, 569), "原始读数", anchor="lm", font=self._small, fill="#a9bad0")
        draw.text((112, 569), "0", anchor="rm", font=self._small, fill="#a9bad0")
        for value in range(256):
            draw.line((124 + value, 565, 124 + value, 573), fill=_color(value))
        draw.text((392, 569), "255", anchor="lm", font=self._small, fill="#a9bad0")
        draw.text((780, 569), "点阵示意 · 数字为峰值", anchor="rm", font=self._small, fill="#a9bad0")
        result = io.BytesIO()
        canvas.save(result, format="JPEG", quality=85)
        return result.getvalue()


class HandTactilePlugin:
    def __init__(self, nodes):
        self.nodes = nodes
        prefix = f"/{nodes.namespace.strip('/')}/hand"
        self.topic_out = [{"topic": f"{prefix}/tactile_preview", "format": "image/jpeg"},
                          {"topic": f"{prefix}/tactile", "format": "data/json"}]
        self._lifecycle = threading.Lock()
        self._halt = threading.Event()
        self._thread = None
        self._publishers = None
        self._source = None
        self._data_state = "waiting"

    def get_tool(self):
        return tool("hand_tactile", "sensor", "O10Hand 双手触觉原始读数与五指热力图（只读）",
                    topic_out=self.topic_out)

    def start(self):
        # Bundle startup registers the card. The canvas starts its output.
        pass

    def _start_stream(self):
        with self._lifecycle:
            if self._thread is not None and self._thread.is_alive():
                return
            preview = TactilePreview()
            if self._publishers is None:
                if self.nodes.core_bridge is not None:
                    self.nodes.core_bridge.enable_hand_tactile()
                self._publishers = (
                    self.nodes.core.create_publisher(self.nodes._String, self.topic_out[1]["topic"], 1),
                    self.nodes.core.create_publisher(self.nodes._CompressedImage, self.topic_out[0]["topic"], 1),
                )
            if self._source is not None:
                self._source.stop()
            source = HandTactileSource(self.nodes.robot.context, self.nodes._JointState)
            self._source = source
            self._halt.clear()
            self._data_state = "waiting"
            try:
                source.start()
                self._thread = threading.Thread(target=self._publish, args=(source, preview),
                                                name="a3-hand-tactile", daemon=True)
                self._thread.start()
            except Exception:
                source.stop()
                self._source = None
                raise

    def _publish(self, source, preview):
        reader = TactileReader()
        data_pub, preview_pub = self._publishers
        last_state = None
        try:
            while not self._halt.is_set():
                started_at = time.monotonic()
                feedback, received_at = source.snapshot()
                sample = reader.read(feedback, time.monotonic(), received_at)
                self._data_state = sample["state"]
                if self._data_state != last_state:
                    print(f"[hand-tactile] state={self._data_state} sample_age_ms={sample['sample_age_ms']}", flush=True)
                    last_state = self._data_state
                data_msg = self.nodes._String()
                data_msg.data = json.dumps(sample, allow_nan=False, separators=(",", ":"))
                preview_msg = self.nodes._CompressedImage()
                preview_msg.format = "jpeg"
                preview_msg.data = preview.render(sample)
                if self._halt.is_set():
                    break
                data_pub.publish(data_msg)
                preview_pub.publish(preview_msg)
                self._halt.wait(max(0.0, PUBLISH_INTERVAL_S - (time.monotonic() - started_at)))
        finally:
            source.stop()

    def stop(self):
        with self._lifecycle:
            self._halt.set()
            if self._thread is not None:
                self._thread.join(timeout=2)
                if self._thread.is_alive():
                    raise RuntimeError("hand_tactile preview did not stop")
            if self._source is not None:
                self._source.stop()
                self._source = None

    def dispatch(self, action, args):
        if action == "start":
            self._start_stream()
        elif action == "stop":
            self.stop()
        elif action not in ("info", "hand_tactile"):
            return None
        running = self._thread is not None and self._thread.is_alive()
        return {"state": "running" if running else "idle", "topic_out": self.topic_out,
                "data_state": self._data_state if running else "idle"}
