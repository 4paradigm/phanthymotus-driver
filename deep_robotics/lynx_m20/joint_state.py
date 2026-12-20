"""M20 controller readings from the driver's existing /JOINTS_DATA subscription."""

import io
import json
import math
import threading
from array import array
from functools import lru_cache

from common.deep_robotics_joints import AXES, JOINT_KEYS, LEGS, joint_index, joint_name, one_based_indices
from common.vendor_runtime import action_schema, tool


def _ordered(rows):
    """M20 data_id changes between samples and must never override a name."""
    size = len(JOINT_KEYS)
    if not isinstance(rows, list) or len(rows) != size or not all(isinstance(r, dict) for r in rows):
        return [{}] * size
    names = [joint_name(row) for row in rows]
    if all(name == "" for name in names):
        # Only the SDK's all-space, zero-ID placeholder array has positional order.
        if all(r.get("name") == [32] * 4 and r.get("data_id") == 0 for r in rows):
            return rows
        indices = one_based_indices(rows)
        if indices is None:
            return [{}] * size
    else:
        indices = map(joint_index, names)
    ordered = [None] * size
    for row, index in zip(rows, indices):
        if index is not None:
            ordered[index] = row if ordered[index] is None else {}
    return [row or {} for row in ordered]


def readings(rows):
    """Controller angles are encoder readings, without URDF offsets or sign changes."""
    result = {}
    for name, row in zip(JOINT_KEYS, _ordered(rows)):
        wheel = name.endswith("_wheel")
        value = row.get("velocity" if wheel else "position")
        if not wheel and _finite(value):
            value = math.degrees(value)
        result[name + ("_rad_s" if wheel else "_deg")] = value
        result[name + "_motor_c"] = row.get("motion_temp")
        result[name + "_driver_c"] = row.get("driver_temp")
    return {k: v if _finite(v) else None for k, v in result.items()}


def _finite(value):
    return type(value) in (int, float) and math.isfinite(value)


EMPTY_READINGS = readings(None)


@lru_cache(maxsize=8)
def _font(size):
    from PIL import ImageFont
    return ImageFont.truetype("/usr/share/fonts/truetype/wqy/wqy-microhei.ttc", size)


def render_panel(sample):
    # Age changes on every poll but is not drawn on the panel.
    return _render_panel(**{key: value for key, value in sample.items() if key != "age_s"})


@lru_cache(maxsize=1)
def _render_panel(**sample):
    """One JPEG fits both temperature views and the four-leg parameter table."""
    from PIL import Image, ImageDraw

    image = Image.new("RGB", (880, 704), "#0c1320")
    draw = ImageDraw.Draw(image)
    white, muted, line = "#f4f8ff", "#a9b9ce", "#30415b"

    def label(x, y, value, size=22, color=white):
        draw.text((x, y), value, font=_font(size), fill=color, anchor="mm")

    def number(x, y, key, decimals, suffix=""):
        value = sample[key]
        if value is None:
            label(x, y, "--", 24, muted)
        else:
            text = f"{round(value, decimals) or 0:.{decimals}f}" + suffix
            label(x, y, text if len(text) <= 7 else "--", 27 if len(text) <= 5 else 20)

    draw.rounded_rectangle((12, 12, 868, 303), 17, fill="#162236")
    label(101, 44, "关节参数", 26)
    status = {"fresh": "实时", "partial": "数据不完整", "waiting": "等待数据",
              "stale": "数据过期", "invalid": "数据无效"}[sample["state"]]
    label(786, 44, status, 20, "#50e1bf" if sample["state"] == "fresh" else "#ffbc72")
    draw.rounded_rectangle((24, 73, 856, 114), 9, fill="#243654")
    for i, title in enumerate(("关节", "左前腿", "右前腿", "左后腿", "右后腿")):
        label(107 + 166 * i, 93, title, 21, "#c1d8ff")
    axes = ("侧摆", "髋", "膝", "轮")
    for i, axis in enumerate(AXES):
        y = 139 + i * 45
        if i:
            draw.line((38, y - 23, 842, y - 23), fill=line)
        label(107, y, axes[i] if i < 3 else "轮 (rad/s)", 21, muted)
        for j, leg in enumerate(LEGS):
            key = f"{leg}_{axis}" + ("_deg" if i < 3 else "_rad_s")
            number(273 + 166 * j, y, key, 0 if i < 3 else 2, "°" if i < 3 else "")

    for x, field, title, color in ((222, "motor", "电机温度", "#69caff"),
                                   (658, "driver", "驱动器温度", "#ffbc72")):
        draw.rounded_rectangle((x - 210, 317, x + 210, 692), 17, fill="#162236")
        label(x, 348, title + "  (°C)", 24, color)
        # Top view: forelegs above the chassis, rear legs below.
        draw.rounded_rectangle((x - 43, 393, x + 43, 665), 23, fill="#21324c", outline=line, width=2)
        draw.polygon([(x - 10, 387), (x, 375), (x + 10, 387)], fill=color)
        for side in (-1, 1):
            for end in (-1, 1):
                leg = ("f" if end == -1 else "h") + ("l" if side == -1 else "r")
                y = 531 + end * 77
                draw.line((x + side * 44, y, x + side * 109, y), fill=line, width=3)
                draw.rounded_rectangle((x + side * 142 - 46, y - 62,
                                        x + side * 142 + 46, y + 62), 12, fill="#1e2e46")
                label(x + side * 70, y - 20, ("左" if side < 0 else "右") + ("前" if end < 0 else "后"),
                      19, color)
                for i, axis in enumerate(AXES):
                    row = y + i * 30 - 45
                    if side < 0:
                        label(x, row, axes[i], 18, muted)
                    number(x + side * 142, row, f"{leg}_{axis}_{field}_c", 1)
    output = io.BytesIO()
    image.save(output, "JPEG", quality=90)
    return output.getvalue()


class M20JointStatePlugin:
    def __init__(self, nodes, namespace):
        from sensor_msgs.msg import CompressedImage
        from std_msgs.msg import String

        self.nodes = nodes
        self._data_topic = f"/{namespace}/state/joint_state"
        self._image_topic = self._data_topic + "/preview"
        self._outputs = [{"topic": self._image_topic, "format": "image/jpeg"},
                         {"topic": self._data_topic, "format": "data/json"}]
        self._image = nodes.core.create_publisher(CompressedImage, self._image_topic, 1)
        self._data = nodes.core.create_publisher(String, self._data_topic, 1)
        self._lock = threading.Lock()
        self._stream = None
        self._closed = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True, name="m20-joint-state")
        self._sample_error = None
        self._errors = {}

    def get_tool(self):
        return tool("joint_state", "sensor", "山猫 M20 四腿编码器读数、轮速、电机与驱动器温度",
                    action_schema({"query": ([], "查询四腿关节参数和温度"),
                                   "info": ([], "查询关节数据流状态"),
                                   "start": ([], "开启关节监控"), "stop": ([], "停止关节监控")}, {}),
                    topic_out=self._outputs)

    def start(self):
        self._thread.start()

    def stop(self):
        self._closed.set()
        with self._lock:
            self._stream = None
        if self._thread.is_alive():
            self._thread.join(timeout=1)

    def _sample(self):
        frame, state, age = self.nodes.joints_snapshot()
        if state != "fresh":
            return {"state": state, "age_s": age, **EMPTY_READINGS}
        data = frame.get("data") if isinstance(frame, dict) else None
        rows = data.get("joints_data") if isinstance(data, dict) else None
        values = readings(rows)
        valid = sum(value is not None for value in values.values())
        if valid < len(values):
            state = "partial" if valid else "invalid"
        return {"state": state, "age_s": age, **values}

    def dispatch(self, action, args):
        if action in ("query", "joint_state"):
            return self._sample()
        with self._lock:
            if action == "stop":
                self._stream = None
                return {"state": "idle"}
            if action == "start" and self._stream is None and not self._closed.is_set():
                self._stream = object()
                self._sample_error = None
                self._errors.clear()
            if action in ("info", "start"):
                errors = {topic: error for topic, error in self.nodes.core.errors().items()
                          if topic in (self._image_topic, self._data_topic)}
                errors.update(self._errors)
                return {"state": "running" if self._stream else "ready", "topic_out": self._outputs,
                        "data_state": self._sample()["state"], "publish_errors": errors}
        raise ValueError(f"Unsupported joint_state action: {action}")

    def _run(self):
        # Keep JPEG work off the ROS executor and never queue up old frames.
        while not self._closed.wait(0.25):
            with self._lock:
                stream = self._stream
            if stream is None:
                continue
            error = None
            try:
                self._publish(stream, self._sample())
            except Exception as exc:
                error = type(exc).__name__
            with self._lock:
                if stream is self._stream and error != self._sample_error:
                    self._sample_error = error
                    if error:
                        print(f"[joint_state] sample failed ({error})", flush=True)

    def _publish(self, stream, sample):
        from sensor_msgs.msg import CompressedImage
        from std_msgs.msg import String

        errors = {}
        with self._lock:
            if stream is not self._stream or self._closed.is_set():
                return
            try:
                self._data.publish(String(data=json.dumps(sample, allow_nan=False)))
            except Exception as exc:
                errors[self._data_topic] = type(exc).__name__
        try:
            preview = CompressedImage()
            preview.header.stamp = self.nodes.robot.get_clock().now().to_msg()
            preview.format = "jpeg"
            preview.data = array("B", render_panel(sample))
            with self._lock:
                # Discard any frame rendered across a Canvas stop/start.
                if stream is self._stream and not self._closed.is_set():
                    self._image.publish(preview)
        except Exception as exc:
            errors[self._image_topic] = type(exc).__name__
        with self._lock:
            if stream is self._stream:
                if errors and errors != self._errors:
                    print(f"[joint_state] publish failed {errors}", flush=True)
                self._errors = errors
