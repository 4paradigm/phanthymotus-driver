"""Record and review PiPER garment-fold demonstrations.

Capture is passive: it subscribes to the arm joint-state and wrist-camera ROS
topics and never sends motion or gripper commands. Replay uses the already
running, permission-gated arm_control MCP endpoint; a callback API covers
in-process runtime use. This module never opens its own CAN connection.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import re
import threading
import time
from typing import Callable


SCHEMA = "piper_garment_demo_v1"
EVENTS = {"pregrasp", "gripper_close", "lifted", "fold_start", "fold_end",
          "gripper_open", "complete", "abort"}
CLOTHING = {"short_sleeved_shirt", "long_sleeved_shirt",
            "short_sleeved_outwear", "long_sleeved_outwear", "vest", "sling",
            "shorts", "trousers", "skirt", "short_sleeved_dress",
            "long_sleeved_dress", "vest_dress", "sling_dress"}


def parse_joint_message(payload: str) -> dict:
    """Parse the deployed JSON sensor/skeleton message into SI joint samples."""
    data = json.loads(payload)
    if data.get("format") != "sensor/skeleton" or data.get("position_unit") != "rad":
        raise ValueError("expected sensor/skeleton joint positions in radians")
    joints = data.get("joints")
    if not isinstance(joints, list) or len(joints) != 6:
        raise ValueError("PiPER demo requires exactly six arm joints")
    joints = sorted(joints, key=lambda item: item.get("idx", -1))
    values = [item.get("q") for item in joints]
    if any(isinstance(value, bool) or not isinstance(value, (int, float))
           or not math.isfinite(value) for value in values):
        raise ValueError("joint positions must be finite radians")
    stamp = data.get("timestamp_ms")
    if isinstance(stamp, bool) or not isinstance(stamp, int) or stamp <= 0:
        raise ValueError("joint message has no valid timestamp_ms")
    return {"timestamp_ms": stamp, "joints_rad": [float(value) for value in values]}


def _atomic_json(path: Path, value: dict) -> None:
    temporary = path.with_suffix(path.suffix + ".tmp")
    temporary.write_text(json.dumps(value, ensure_ascii=False, indent=2,
                                    allow_nan=False) + "\n", encoding="utf-8")
    temporary.replace(path)

def _append_jsonl(path: Path, value: dict) -> None:
    with path.open("a", encoding="utf-8") as stream:
        stream.write(json.dumps(value, ensure_ascii=False, allow_nan=False) + "\n")
        stream.flush()


@dataclass
class DemoRecorder:
    root: Path
    arm: str = "A"
    camera_topic: str | None = None
    joint_topic: str | None = None
    started: bool = False
    session_dir: Path | None = None
    samples: list[dict] = field(default_factory=list)
    events: list[dict] = field(default_factory=list)
    frames: list[dict] = field(default_factory=list)
    _last_frame_ms: int = 0
    _lock: threading.RLock = field(default_factory=threading.RLock, repr=False)

    def start(self) -> Path:
        with self._lock:
            if self.started:
                raise RuntimeError("recording is already active")
            if self.arm not in ("A", "B"):
                raise ValueError("arm must be A or B")
            stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
            session = self.root / f"garment-{self.arm.lower()}-{stamp}"
            session.mkdir(parents=True, exist_ok=False)
            (session / "wrist_frames").mkdir()
            _atomic_json(session / "session.json", {
                "schema": SCHEMA, "arm": self.arm,
                "camera_topic": self.camera_topic, "joint_topic": self.joint_topic})
            (session / "samples.jsonl").write_text("", encoding="utf-8")
            (session / "events.jsonl").write_text("", encoding="utf-8")
            self.session_dir = session
            self.samples.clear()
            self.events.clear()
            self.frames.clear()
            self._last_frame_ms = 0
            self.started = True
            return session

    def sample(self, sample: dict, jpeg: bytes | None = None) -> None:
        with self._lock:
            if not self.started:
                return
            stamp = sample.get("timestamp_ms")
            joints = sample.get("joints_rad")
            if (not isinstance(stamp, int) or isinstance(stamp, bool)
                    or not isinstance(joints, list) or len(joints) != 6
                    or any(not isinstance(v, (int, float)) or isinstance(v, bool)
                           or not math.isfinite(v) for v in joints)):
                raise ValueError("invalid joint sample")
            if self.samples and stamp <= self.samples[-1]["timestamp_ms"]:
                return
            record = {"timestamp_ms": stamp,
                      "joints_rad": [float(v) for v in joints]}
            self.samples.append(record)
            if self.session_dir:
                _append_jsonl(self.session_dir / "samples.jsonl", record)
            if (jpeg and self.session_dir and stamp - self._last_frame_ms >= 200):
                name = f"wrist-{stamp}.jpg"
                (self.session_dir / "wrist_frames" / name).write_bytes(jpeg)
                self.frames.append({"timestamp_ms": stamp,
                                    "file": f"wrist_frames/{name}"})
                self._last_frame_ms = stamp

    def mark(self, event: str, gripper_width_mm: float | None = None) -> dict:
        with self._lock:
            if not self.started or not self.samples:
                raise RuntimeError("start recording and wait for fresh joint feedback first")
            if event not in EVENTS:
                raise ValueError(f"event must be one of {sorted(EVENTS)}")
            if gripper_width_mm is not None and (
                    isinstance(gripper_width_mm, bool)
                    or not isinstance(gripper_width_mm, (int, float))
                    or not math.isfinite(gripper_width_mm)
                    or not 0 <= gripper_width_mm <= 150):
                raise ValueError("gripper width must be between 0 and 150 mm")
            item = {"timestamp_ms": self.samples[-1]["timestamp_ms"],
                    "event": event,
                    "joints_rad": self.samples[-1]["joints_rad"]}
            if gripper_width_mm is not None:
                item["gripper_width_mm"] = float(gripper_width_mm)
            if self.frames:
                item["wrist_frame"] = self.frames[-1]["file"]
            self.events.append(item)
            if self.session_dir:
                _append_jsonl(self.session_dir / "events.jsonl", item)
            return item

    def stop(self) -> Path:
        with self._lock:
            if not self.started or self.session_dir is None:
                raise RuntimeError("recording is not active")
            if len(self.samples) < 2:
                raise RuntimeError("at least two fresh joint samples are required")
            manifest = {
                "schema": SCHEMA,
                "arm": self.arm,
                "created_utc": datetime.now(timezone.utc).isoformat(),
                "camera_topic": self.camera_topic,
                "joint_topic": self.joint_topic,
                "position_unit": "rad",
                "joint_order": [f"joint{i}" for i in range(1, 7)],
                "review_only": True,
                "fixed_garment_pose": True,
                "samples": self.samples,
                "events": self.events,
                "wrist_frames": self.frames,
            }
            path = self.session_dir / "demo.json"
            _atomic_json(path, manifest)
            self.started = False
            return path


def recover_session(session: Path) -> Path:
    """Rebuild demo.json after an interrupted capture without inventing data."""
    meta = json.loads((session / "session.json").read_text(encoding="utf-8"))

    def lines(name):
        path = session / name
        if not path.exists():
            return []
        return [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines()
                if line.strip()]

    samples = lines("samples.jsonl")
    events = lines("events.jsonl")
    if len(samples) < 2:
        raise RuntimeError("not enough persisted joint samples to recover")
    frames = []
    for path in sorted((session / "wrist_frames").glob("wrist-*.jpg")):
        try:
            stamp = int(path.stem.split("-", 1)[1])
        except ValueError:
            continue
        frames.append({"timestamp_ms": stamp,
                       "file": f"wrist_frames/{path.name}"})
    manifest = {
        "schema": SCHEMA, "arm": meta["arm"],
        "created_utc": datetime.fromtimestamp(session.stat().st_mtime, timezone.utc).isoformat(),
        "camera_topic": meta.get("camera_topic"), "joint_topic": meta.get("joint_topic"),
        "position_unit": "rad", "joint_order": [f"joint{i}" for i in range(1, 7)],
        "review_only": True, "fixed_garment_pose": True,
        "samples": samples, "events": events, "wrist_frames": frames,
        "recovered": True,
    }
    path = session / "demo.json"
    _atomic_json(path, manifest)
    return path


def pickup_gate(before: list[dict], after: list[dict], *, min_confidence=.25,
                min_frames=3, roi=(.25, .25, .98, 1.0)) -> dict:
    """Conservative wrist-image check: garment remains near the gripper after lift.

    ``before`` and ``after`` contain R2 GarmentDetector ``detect()`` outputs.
    This is a pickup *candidate* gate, not proof of grasp; low-confidence or
    ambiguous results require a human review rather than passing silently.
    """
    if not 0 < min_confidence <= 1 or not 1 <= min_frames <= 10:
        raise ValueError("invalid pickup-gate thresholds")
    x0, y0, x1, y1 = roi
    if not (0 <= x0 < x1 <= 1 and 0 <= y0 < y1 <= 1):
        raise ValueError("ROI coordinates must be normalized and ordered")

    def evidence(result):
        size = result.get("image_size")
        if not isinstance(size, list) or len(size) != 2 or min(size) <= 0:
            return []
        width, height = size
        roi_box = (x0 * width, y0 * height, x1 * width, y1 * height)
        found = []
        for obj in result.get("objects", []):
            box = obj.get("bbox_xyxy")
            confidence = obj.get("confidence")
            if (obj.get("category") not in CLOTHING or not isinstance(box, list)
                    or len(box) != 4 or not isinstance(confidence, (int, float))
                    or confidence < min_confidence):
                continue
            overlap_w = max(0, min(box[2], roi_box[2]) - max(box[0], roi_box[0]))
            overlap_h = max(0, min(box[3], roi_box[3]) - max(box[1], roi_box[1]))
            area = max(1, (box[2] - box[0]) * (box[3] - box[1]))
            if overlap_w * overlap_h / area >= .25:
                found.append({"category": obj["category"],
                              "confidence": float(confidence),
                              "bbox_fraction": area / (width * height)})
        return found

    before_evidence = [item for result in before for item in evidence(result)]
    after_evidence = [item for result in after for item in evidence(result)]
    passing_frames = sum(bool(evidence(result)) for result in after)
    before_score = max((x["confidence"] for x in before_evidence), default=0.)
    after_score = max((x["confidence"] for x in after_evidence), default=0.)
    large_after = any(x["bbox_fraction"] >= .12 for x in after_evidence)
    improved = after_score >= before_score + .08
    passed = passing_frames >= min_frames and large_after and (not before_evidence or improved)
    return {"status": "likely_picked" if passed else "not_confirmed",
            "passed": passed,
            "before_confidence": round(before_score, 4),
            "after_confidence": round(after_score, 4),
            "after_positive_frames": passing_frames,
            "required_positive_frames": min_frames,
            "wrist_camera_roi": list(roi),
            "reason": ("persistent garment detection near gripper after lift"
                       if passed else "insufficient post-lift garment evidence; hold for review")}


def _rdp_indices(points: list[list[float]], epsilon: float) -> list[int]:
    """Ramer-Douglas-Peucker simplification in six-dimensional joint space."""
    if len(points) < 3 or epsilon <= 0:
        return list(range(len(points)))
    keep = {0, len(points) - 1}
    stack = [(0, len(points) - 1)]
    eps2 = epsilon * epsilon
    while stack:
        start, end = stack.pop()
        a, b = points[start], points[end]
        ab = [y - x for x, y in zip(a, b)]
        den = sum(x * x for x in ab)
        worst = -1.0
        index = None
        for i in range(start + 1, end):
            p = points[i]
            if den < 1e-12:
                t = 0.0
            else:
                t = max(0.0, min(1.0, sum((p[k] - a[k]) * ab[k] for k in range(6)) / den))
            dist2 = sum((p[k] - (a[k] + t * ab[k])) ** 2 for k in range(6))
            if dist2 > worst:
                worst, index = dist2, i
        if index is not None and worst > eps2:
            keep.add(index)
            stack.append((start, index))
            stack.append((index, end))
    return sorted(keep)


def _simplified_samples(samples: list[dict], events: list[dict],
                        simplify_deg: float) -> list[dict]:
    """RDP-simplify raw samples within each event segment, preserving endpoints."""
    event_times = sorted({event["timestamp_ms"] for event in events})
    bounds = [samples[0]["timestamp_ms"], *event_times, samples[-1]["timestamp_ms"]]
    chosen = {}
    for start, end in zip(bounds, bounds[1:]):
        if end < start:
            continue
        segment = [item for item in samples if start <= item["timestamp_ms"] <= end]
        if len(segment) < 2:
            continue
        indices = _rdp_indices([item["joints_rad"] for item in segment],
                               math.radians(simplify_deg))
        for index in indices:
            chosen[segment[index]["timestamp_ms"]] = segment[index]
    chosen[samples[0]["timestamp_ms"]] = samples[0]
    if samples[-1]["timestamp_ms"] not in chosen:
        chosen[samples[-1]["timestamp_ms"]] = samples[-1]
    return [chosen[key] for key in sorted(chosen)]


def build_replay_plan(demo: dict, *, sample_period_ms=200, max_step_deg=6.,
                      min_step_deg=.15, simplify_deg=0.) -> list[dict]:
    """Create bounded, reviewable joint keyframes and gripper events."""
    if demo.get("schema") != SCHEMA or demo.get("position_unit") != "rad":
        raise ValueError("unsupported garment demo schema")
    samples = demo.get("samples", [])
    events = demo.get("events", [])
    if len(samples) < 2 or not any(x.get("event") == "gripper_close" for x in events):
        raise ValueError("demo requires joint samples and a gripper_close event")
    marks = {name: next((x["timestamp_ms"] for x in events if x.get("event") == name), None)
             for name in ("pregrasp", "gripper_close", "lifted", "fold_start",
                          "fold_end", "gripper_open")}
    ordered = [marks[name] for name in ("pregrasp", "gripper_close", "lifted",
                                        "fold_start", "fold_end", "gripper_open")]
    if any(value is None for value in ordered) or ordered != sorted(ordered) \
            or len(set(ordered)) != len(ordered):
        raise ValueError("demo marks must be ordered: pregrasp, gripper_close, lifted, fold_start, fold_end, gripper_open")
    if sample_period_ms < 50 or not 0 < max_step_deg <= 12 or not 0 <= min_step_deg <= 5 \
            or not 0 <= simplify_deg <= 6:
        raise ValueError("unsafe replay sampling limits")

    def step_deg(a, b):
        return max(abs(x - y) * 180.0 / math.pi for x, y in zip(a, b))

    if simplify_deg > 0:
        selected = _simplified_samples(samples, events, simplify_deg)
    else:
        selected = [samples[0]]
        last = samples[0]["timestamp_ms"]
        last_pose = samples[0]["joints_rad"]
        for item in samples[1:-1]:
            if (item["timestamp_ms"] - last >= sample_period_ms
                    and step_deg(item["joints_rad"], last_pose) >= min_step_deg):
                selected.append(item)
                last = item["timestamp_ms"]
                last_pose = item["joints_rad"]
        if step_deg(samples[-1]["joints_rad"], last_pose) > 1e-6:
            selected.append(samples[-1])
    timeline = []
    for item in selected:
        radians = item["joints_rad"]
        if len(radians) != 6 or any(not math.isfinite(x) for x in radians):
            raise ValueError("invalid six-axis replay sample")
        target = [math.degrees(x) for x in radians]
        if timeline and timeline[-1]["type"] == "joints":
            start = timeline[-1]["target_deg"]
            delta = max(abs(a - b) for a, b in zip(start, target))
            steps = max(1, math.ceil(delta / max_step_deg))
            previous_t = timeline[-1]["t_ms"]
            for step in range(1, steps):
                blend = step / steps
                timeline.append({"t_ms": round(previous_t +
                                  (item["timestamp_ms"] - previous_t) * blend),
                                 "type": "joints",
                                 "target_deg": [a + (b-a)*blend for a, b in zip(start, target)]})
        timeline.append({"t_ms": item["timestamp_ms"], "type": "joints",
                         "target_deg": target})
    for event in events:
        item = {"t_ms": event["timestamp_ms"], "type": event["event"]}
        if "gripper_width_mm" in event:
            item["width_mm"] = event["gripper_width_mm"]
        timeline.append(item)
    timeline.sort(key=lambda x: (x["t_ms"], 0 if x["type"] == "joints" else 1))
    for a, b in zip(timeline, timeline[1:]):
        if a["t_ms"] == b["t_ms"] and a["type"] == b["type"] == "joints":
            raise ValueError("replay contains duplicate joint timestamps")
    return timeline


def replay_demo(demo: dict, *, move_joints: Callable, set_gripper: Callable,
                pickup_check: Callable, execute=False, workspace_clear=False,
                operator_present=False) -> dict:
    """Run via the already-connected, permission-gated runtime driver only."""
    plan = build_replay_plan(demo)
    if not execute:
        return {"executed": False, "waypoints": sum(x["type"] == "joints" for x in plan),
                "events": [x["type"] for x in plan if x["type"] != "joints"],
                "requires_pickup_gate": True}
    if not (workspace_clear and operator_present):
        raise RuntimeError("replay requires an attended, clear workspace")
    lifted = False
    for item in plan:
        if item["type"] == "joints":
            if lifted and not pickup_check():
                raise RuntimeError("wrist-camera pickup check failed; replay stopped before folding")
            move_joints(item["target_deg"])
        elif item["type"] == "gripper_close":
            set_gripper(item.get("width_mm", 0.0))
        elif item["type"] == "lifted":
            lifted = True
            if not pickup_check():
                raise RuntimeError("wrist-camera pickup check failed; replay stopped before folding")
        elif item["type"] == "gripper_open":
            set_gripper(item.get("width_mm", 70.0))
    return {"executed": True, "waypoints": sum(x["type"] == "joints" for x in plan),
            "pickup_gate_passed": lifted}


def _capture_cli(args) -> None:
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CompressedImage
    from std_msgs.msg import String

    arm = args.arm.upper()
    prefix = f"/piper_{arm.lower()}/piper"
    recorder = DemoRecorder(Path(args.output), arm,
                            f"{prefix}/camera/live", f"{prefix}/state/joints")
    lock = threading.RLock()
    latest = {"sample": None, "jpeg": None}
    rclpy.init()
    node = rclpy.create_node(f"garment_demo_capture_{arm.lower()}")

    def on_joints(message):
        try:
            sample = parse_joint_message(message.data)
        except (ValueError, TypeError, json.JSONDecodeError):
            return
        with lock:
            latest["sample"] = sample

    def on_camera(message):
        if message.format.lower().startswith("jpeg"):
            with lock:
                latest["jpeg"] = bytes(message.data)

    node.create_subscription(String, recorder.joint_topic, on_joints, qos_profile_sensor_data)
    node.create_subscription(CompressedImage, recorder.camera_topic, on_camera,
                             qos_profile_sensor_data)
    spin = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin.start()
    stopping = threading.Event()

    def sampler():
        last = None
        while not stopping.wait(.05):
            with lock:
                sample, jpeg = latest["sample"], latest["jpeg"]
            if sample and recorder.started and sample["timestamp_ms"] != last:
                try:
                    recorder.sample(sample, jpeg)
                    last = sample["timestamp_ms"]
                except (ValueError, OSError):
                    continue

    worker = threading.Thread(target=sampler, daemon=True)
    worker.start()
    print(f"只读采集已连接：{recorder.joint_topic} + {recorder.camera_topic}")
    print("命令：start | mark <pregrasp|gripper_close|lifted|fold_start|fold_end|gripper_open|complete|abort> [夹爪宽度mm] | stop | quit")
    try:
        while rclpy.ok():
            try:
                fields = input("demo> ").strip().split()
            except EOFError:
                break
            if not fields:
                continue
            if fields[0] == "start":
                print("开始：", recorder.start())
            elif fields[0] == "mark" and len(fields) in (2, 3):
                width = float(fields[2]) if len(fields) == 3 else None
                if width is None and fields[1] in {"gripper_close", "gripper_open"}:
                    observed = read_gripper_width(arm)
                    if observed is None:
                        print("gripper feedback unavailable; pass mark <event> <width_mm> explicitly")
                    else:
                        width = observed
                        print(f"gripper measured width: {width:.2f} mm")
                try:
                    print(json.dumps(recorder.mark(fields[1], width), ensure_ascii=False))
                except (ValueError, RuntimeError, OSError) as exc:
                    print(f"mark failed: {exc}")
            elif fields[0] == "stop":
                print("已保存：", recorder.stop())
            elif fields[0] == "quit":
                if recorder.started:
                    print("请先 stop 保存当前采集")
                else:
                    break
            else:
                print("命令无效；请使用 start / mark / stop / quit")
    finally:
        stopping.set()
        worker.join(timeout=1)
        node.destroy_node()
        rclpy.shutdown()
        spin.join(timeout=1)


class ArmControlClient:
    """Minimal MCP client for the already-running, permission-gated PiPER arm."""

    def __init__(self, endpoint: str, timeout: float = 10.0):
        self.endpoint = endpoint
        self.timeout = timeout

    def call(self, name: str, arguments: dict) -> dict:
        import urllib.request
        body = {"jsonrpc": "2.0", "id": 1, "method": "tools/call",
                "params": {"name": name, "arguments": arguments}}
        request = urllib.request.Request(
            self.endpoint, data=json.dumps(body, allow_nan=False).encode("utf-8"),
            headers={"Content-Type": "application/json"}, method="POST")
        with urllib.request.urlopen(request, timeout=self.timeout) as response:
            payload = json.loads(response.read().decode("utf-8"))
        if "error" in payload:
            raise RuntimeError(payload["error"].get("message", "MCP error"))
        content = (payload.get("result") or {}).get("content") or []
        text = next((item.get("text") for item in content
                     if item.get("type") == "text" and item.get("text")), None)
        if text is None:
            raise RuntimeError("arm_control returned no JSON text")
        value = json.loads(text)
        if isinstance(value, dict) and value.get("error"):
            raise RuntimeError(str(value["error"]))
        return value

    def tool_schema(self, name: str) -> dict:
        import urllib.request
        body = {"jsonrpc": "2.0", "id": 1, "method": "tools/list"}
        request = urllib.request.Request(
            self.endpoint, data=json.dumps(body).encode("utf-8"),
            headers={"Content-Type": "application/json"}, method="POST")
        with urllib.request.urlopen(request, timeout=self.timeout) as response:
            payload = json.loads(response.read().decode("utf-8"))
        if "error" in payload:
            raise RuntimeError(payload["error"].get("message", "MCP error"))
        for item in (payload.get("result") or {}).get("tools") or []:
            if item.get("name") == name:
                return item.get("inputSchema") or {}
        raise RuntimeError(f"{name} schema not found")

    def arm(self, **arguments) -> dict:
        return self.call("arm_control", arguments)


def runtime_endpoint(arm: str) -> str:
    return f"http://127.0.0.1:{15741 if arm.upper() == 'A' else 15742}/mcp"


def clamp_joint_target(target: list[float], bounds: list[list[float]],
                       margin: float = .5) -> tuple[list[float], int]:
    """Clamp a six-axis target inside runtime limits with a tracking margin."""
    if len(target) != 6 or len(bounds) != 6 or not math.isfinite(margin) or margin < 0:
        raise ValueError("six joint targets and bounds are required")
    clamped = []
    changed = 0
    for value, (low, high) in zip(target, bounds):
        if isinstance(value, bool) or not math.isfinite(value) or low > high:
            raise ValueError("invalid joint target or bounds")
        if high - low <= 2 * margin:
            inner_low, inner_high = low, high
        else:
            inner_low, inner_high = low + margin, high - margin
        q = max(float(inner_low), min(float(value), float(inner_high)))
        if abs(q - value) > 1e-9:
            changed += 1
        clamped.append(q)
    return clamped, changed


def clamp_gripper_width(width: float, low: float, high: float) -> float:
    """Clamp a measured opening to the runtime schema's supported gripper range."""
    if not math.isfinite(width) or not math.isfinite(low) or not math.isfinite(high) or low > high:
        raise ValueError("invalid gripper width bounds")
    return max(low, min(width, high))


def read_gripper_width(arm: str, client_factory=ArmControlClient):
    """Read the current measured gripper opening through arm_control; no motion."""
    try:
        feedback = client_factory(runtime_endpoint(arm), timeout=3).arm(action="read_feedback")
        width = (feedback.get("gripper") or {}).get("width_mm")
    except Exception:
        return None
    if isinstance(width, bool) or not isinstance(width, (int, float)) or not math.isfinite(width):
        return None
    return float(width)


def wait_arm_action(client: ArmControlClient, response: dict, *, timeout=90.) -> dict:
    """Wait for an async arm_control action; stop on timeout, never retry motion."""
    import time
    state = response.get("state")
    if state == "running":
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            status = client.arm(action="get_status")
            current = status.get("state")
            task = status.get("task") or {}
            if current == "completed":
                return task.get("result") or status
            if current in {"failed", "cancelled", "error"}:
                raise RuntimeError(str(task.get("error") or f"arm action {current}"))
            if current in {"preparing", "moving", "stopping", "running"}:
                time.sleep(.2)
                continue
            time.sleep(.2)
        try:
            client.arm(action="stop_motion")
        finally:
            raise TimeoutError("arm action did not complete; stop_motion requested")
    if state in {"failed", "cancelled", "error"}:
        raise RuntimeError(str(response.get("error") or f"arm action {state}"))
    return response


def _capture_wrist_frames(arm: str, session: Path, *, count=5, timeout=8.,
                          dual_container="embodied-piper-dual-system") -> list[dict]:
    import subprocess
    check = session / "lift_check"
    check.mkdir(parents=True, exist_ok=True)
    for old in check.glob("frame-*.jpg"):
        old.unlink()
    topic = f"/piper_{arm.lower()}/piper/camera/live"
    script = f"""import json,pathlib,rclpy,time
from sensor_msgs.msg import CompressedImage
from rclpy.qos import qos_profile_sensor_data
session=pathlib.Path({str(session)!r})
out=session/'lift_check'
rclpy.init();node=rclpy.create_node('garment_demo_lift_frames');frames=[]
last=[0.]
def cb(msg):
    now=time.monotonic()
    if now-last[0] >= .12 and msg.format.lower().startswith('jpeg'):
        last[0]=now;frames.append((now, bytes(msg.data)))
sub=node.create_subscription(CompressedImage,{topic!r},cb,qos_profile_sensor_data)
start=time.monotonic()
while len(frames)<{int(count)} and time.monotonic()-start<{float(timeout)}:
    rclpy.spin_once(node,timeout_sec=.25)
meta=[]
for i,(stamp,data) in enumerate(frames):
    name=f'frame-{{i}}.jpg';(out/name).write_bytes(data)

meta=[{{'file':f'lift_check/frame-{{i}}.jpg','timestamp_s':round(t,3)}} for i,(t,_) in enumerate(frames)]
(out/'frames.json').write_text(json.dumps(meta),encoding='utf-8')
print('WRIST_FRAMES:'+str(len(frames)))
node.destroy_node();rclpy.shutdown()
"""
    wrapped = ["docker", "exec", "-i", dual_container, "bash", "-lc",
               "source /opt/ros/humble/setup.bash && python3 -"]
    result = subprocess.run(wrapped, input=script, text=True, capture_output=True,
                            timeout=timeout + 8)
    if result.returncode != 0:
        raise RuntimeError("wrist frame capture failed: " + result.stderr[-500:])
    meta_path = check / "frames.json"
    if not meta_path.exists():
        return []
    return json.loads(meta_path.read_text(encoding="utf-8"))


class DetectorWorker:
    """Pre-warmed R2 wrist detector; precomputes before-grasp evidence during approach."""

    def __init__(self, session: Path, weights: Path, r2_image: str):
        self.session = session
        self.weights = weights
        self.r2_image = r2_image
        self.name = "garment-detector-" + __import__("uuid").uuid4().hex[:10]
        self.process = None
        self.log = None
        self.lift_check = session / "lift_check"

    def start(self) -> None:
        import subprocess
        import time
        self.lift_check.mkdir(parents=True, exist_ok=True)
        for name in (".detector_ready", ".detector_stop", "lift_check/request.json", "lift_check/result.json"):
            (self.session / name).unlink(missing_ok=True)
        script = '''import cv2,json,pathlib,numpy as np,time
from agilex.piper.garment_detection import GarmentDetector
session=pathlib.Path('/session');check=session/'lift_check'
def write(path,value):
    tmp=path.with_suffix(path.suffix+'.tmp');tmp.write_text(json.dumps(value),encoding='utf-8');tmp.replace(path)
def detect(det,session,items):
    out=[]
    for item in items:
        raw=np.fromfile(session/item['file'],dtype=np.uint8)
        image=cv2.imdecode(raw,cv2.IMREAD_COLOR)
        if image is not None:out.append(det.detect(image))
    return out
det=GarmentDetector('/models/'+WEIGHTS_NAME)
demo=json.loads((session/'demo.json').read_text(encoding='utf-8'))
events={e['event']:e['timestamp_ms'] for e in demo['events']}
before_end=events.get('gripper_close',events['lifted'])
before=[f for f in demo.get('wrist_frames',[]) if events['pregrasp']<=f['timestamp_ms']<=before_end][-5:]
before_results=detect(det,session,before)
(session/'.detector_ready').write_text('ready',encoding='utf-8')
last=None
while not (session/'.detector_stop').exists():
    req_path=check/'request.json'
    if req_path.exists():
        try:req=json.loads(req_path.read_text(encoding='utf-8'))
        except Exception:time.sleep(.03);continue
        if req.get('id') != last:
            last=req.get('id')
            after=json.loads((check/'frames.json').read_text(encoding='utf-8'))[:5]
            write(check/'result.json',{'id':last,'before':before_results,'after':detect(det,session,after)})
    time.sleep(.03)
'''.replace("WEIGHTS_NAME", repr(self.weights.name))
        worker_path = self.session / ".detector_worker.py"
        worker_path.write_text(script, encoding="utf-8")
        command = ["docker", "run", "--rm", "--network", "none", "--cpus=4",
                   "-e", "OMP_NUM_THREADS=4", "-e", "MKL_NUM_THREADS=4",
                   "--name", self.name, "-v", f"{self.weights.parent}:/models:ro",
                   "-v", f"{self.session}:/session", "--entrypoint", "python3",
                   self.r2_image, "/session/.detector_worker.py"]
        self.log = (self.session / ".detector_worker.log").open("w", encoding="utf-8")
        self.process = subprocess.Popen(command, stdout=self.log, stderr=subprocess.STDOUT)
        deadline = time.monotonic() + 40
        ready = self.session / ".detector_ready"
        while time.monotonic() < deadline:
            if ready.exists():
                return
            if self.process.poll() is not None:
                self.log.flush()
                message = (self.session / ".detector_worker.log").read_text(encoding="utf-8", errors="replace")[-500:]
                raise RuntimeError("detector worker exited during startup: " + message)
            time.sleep(.05)
        raise TimeoutError("detector worker did not become ready within 40 seconds")

    def analyze(self, *, timeout=20.0) -> dict:
        import time
        import uuid
        request_id = uuid.uuid4().hex
        result_path = self.lift_check / "result.json"
        result_path.unlink(missing_ok=True)
        _atomic_json(self.lift_check / "request.json", {"id": request_id})
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if result_path.exists():
                try:
                    value = json.loads(result_path.read_text(encoding="utf-8"))
                except ValueError:
                    time.sleep(.02)
                    continue
                if value.get("id") == request_id:
                    return value
            if self.process is not None and self.process.poll() is not None:
                message = (self.session / ".detector_worker.log").read_text(encoding="utf-8", errors="replace")[-500:]
                raise RuntimeError("detector worker exited during analysis: " + message)
            time.sleep(.02)
        raise TimeoutError("warm detector analysis timed out")

    def stop(self) -> None:
        import subprocess
        if self.process is not None:
            try:
                (self.session / ".detector_stop").write_text("stop", encoding="utf-8")
                self.process.wait(timeout=5)
            except Exception:
                subprocess.run(["docker", "rm", "-f", self.name], stdout=subprocess.DEVNULL,
                               stderr=subprocess.DEVNULL, timeout=10)
                self.process = None
        if self.log is not None:
            self.log.close()
            self.log = None


def _analyze_pickup_live(session: Path, demo: dict, *, weights: Path,
                         r2_image: str, min_confidence: float,
                         min_frames: int, worker=None) -> dict:
    """Use the R2 model in an isolated container to compare pre-grasp and lift frames."""
    import subprocess
    if worker is not None:
        results = worker.analyze(timeout=30.0)
        report = pickup_gate(results["before"], results["after"],
                             min_confidence=min_confidence, min_frames=min_frames)
        report.update({"session": str(session), "before_frames": len(results["before"]),
                       "after_frames": len(results["after"]), "review_only": True})
        _atomic_json(session / "pickup_check.json", report)
        return report
    script = r"""import cv2,json,pathlib,numpy as np
from agilex.piper.garment_detection import GarmentDetector
session=pathlib.Path('/session')
demo=json.loads((session/'demo.json').read_text(encoding='utf-8'))
events={e['event']:e['timestamp_ms'] for e in demo['events']}
before_end=events.get('gripper_close',events['lifted'])
before=[f for f in demo.get('wrist_frames',[]) if events['pregrasp']<=f['timestamp_ms']<=before_end][-5:]
after=json.loads((session/'lift_check/frames.json').read_text(encoding='utf-8'))[:5]
det=GarmentDetector('/models/'+pathlib.Path(WEIGHTS).name)
def detect(items):
    out=[]
    for item in items:
        raw=np.fromfile(session/item['file'],dtype=np.uint8)
        image=cv2.imdecode(raw,cv2.IMREAD_COLOR)
        if image is not None:
            out.append(det.detect(image))
    return out
print('RESULT_JSON:'+json.dumps({'before':detect(before),'after':detect(after)}))
""".replace("WEIGHTS", repr(str(weights)))
    command = ["docker", "run", "--rm", "-i", "--network", "none",
               "--cpus=4", "-e", "OMP_NUM_THREADS=4", "-e", "MKL_NUM_THREADS=4",
               "-v", f"{weights.parent}:/models:ro",
               "-v", f"{session}:/session:ro", "--entrypoint", "python3",
               r2_image, "-"]
    result = subprocess.run(command, input=script, text=True, capture_output=True, timeout=70)
    if result.returncode != 0:
        raise RuntimeError("wrist pickup analysis failed: " + result.stderr[-500:])
    line = next((x for x in result.stdout.splitlines() if x.startswith("RESULT_JSON:")), None)
    if line is None:
        raise RuntimeError("wrist pickup analysis returned no result")
    results = json.loads(line.split(":", 1)[1])
    report = pickup_gate(results["before"], results["after"],
                         min_confidence=min_confidence, min_frames=min_frames)
    report.update({"session": str(session), "before_frames": len(results["before"]),
                   "after_frames": len(results["after"]), "review_only": True})
    _atomic_json(session / "pickup_check.json", report)
    return report


def _replay_cli(args) -> None:
    import time
    session = Path(args.session)
    demo = json.loads((session / "demo.json").read_text(encoding="utf-8"))
    timeline = build_replay_plan(demo, sample_period_ms=args.sample_period_ms,
                                 max_step_deg=args.max_step_deg,
                                 min_step_deg=args.min_step_deg,
                                 simplify_deg=args.simplify_deg)
    if not args.execute:
        report = {"schema": SCHEMA, "review_only": True, "executed": False,
                  "requires_wrist_pickup_gate": True, "timeline": timeline}
        _atomic_json(session / "replay_plan.json", report)
        print(json.dumps({"executed": False, "waypoints": sum(
            x["type"] == "joints" for x in timeline),
            "events": [x["type"] for x in timeline if x["type"] != "joints"],
            "file": str(session / "replay_plan.json")}, ensure_ascii=False, indent=2))
        return
    if not (args.workspace_clear and args.operator_present):
        raise RuntimeError("replay requires --workspace-clear and --operator-present")
    endpoint = args.endpoint or runtime_endpoint(args.arm)
    client = ArmControlClient(endpoint)
    schema = client.tool_schema("arm_control")
    width_prop = ((schema.get("properties") or {}).get("width_mm") or {})
    width_low = float(width_prop.get("minimum", 0.0))
    width_high = float(width_prop.get("maximum", 70.0))
    status = client.arm(action="get_status")
    snapshot = status.get("snapshot") or {}
    if not snapshot.get("motion_enabled"):
        raise RuntimeError("arm runtime motion permission is disabled (PIPER_MOTION_ENABLED)")
    if status.get("busy") or (status.get("task") or {}).get("state") in {"running", "preparing", "moving"}:
        raise RuntimeError("arm runtime is busy; wait for the current action to finish")
    if not snapshot.get("fresh") or snapshot.get("faults", {}).get("error_code", 0):
        raise RuntimeError("arm feedback is stale or reports a fault")
    current = snapshot.get("joints_deg")
    bounds = snapshot.get("joint_limits_deg")
    if bounds is None:
        raise RuntimeError("arm runtime did not report joint_limits_deg")
    first = next((x["target_deg"] for x in timeline if x["type"] == "joints"), None)
    if first is not None and args.clamp_limits:
        first, _ = clamp_joint_target(first, bounds)
    if current and first and max(abs(a-b) for a, b in zip(current, first)) > 12:
        raise RuntimeError("current arm pose is more than 12 degrees/axis from demo start; move to the demo start pose first")
    print("replay started; using authorized arm_control for joints and gripper", flush=True)
    detector_worker = None
    if not args.no_prewarm_detector:
        try:
            detector_worker = DetectorWorker(session, Path(args.weights), args.r2_image)
            detector_worker.start()
            print("wrist detector prewarmed", flush=True)
        except Exception as exc:
            print(f"wrist detector prewarm failed; falling back to cold start: {exc}", flush=True)
            if detector_worker is not None:
                detector_worker.stop()
            detector_worker = None
    last_target = None
    lifted = False
    try:
        for item in timeline:
            kind = item["type"]
            if kind == "joints":
                target = list(item["target_deg"])
                if args.clamp_limits:
                    target, changed = clamp_joint_target(target, bounds)
                    if changed:
                        print(f"clamped {changed} joint(s) to runtime limits at t={item['t_ms']}", flush=True)
                if last_target is not None and max(abs(a-b) for a, b in zip(target, last_target)) < .05:
                    continue
                print(f"move t={item['t_ms']} target={[round(x,2) for x in target]}", flush=True)
                response = client.arm(action="set_joints", joints_deg=target,
                                      joint_mode="absolute", speed_percent=args.speed_percent)
                wait_arm_action(client, response)
                last_target = target
            elif kind == "gripper_close":
                width = item.get("width_mm")
                if width is None:
                    raise RuntimeError("gripper_close event has no recorded width_mm")
                target = clamp_gripper_width(float(width), width_low, width_high)
                print(f"gripper close recorded={width} target={target}", flush=True)
                _close_gripper_with_contact(client, args.arm.upper(), float(width),
                                            (width_low, width_high))
            elif kind == "lifted":
                print("lift complete; waiting for wrist pickup gate", flush=True)
                time.sleep(args.settle_seconds)
                _capture_wrist_frames(args.arm, session, count=args.wrist_frames,
                                      timeout=args.wrist_timeout, dual_container=args.dual_container)
                report = _analyze_pickup_live(session, demo, weights=Path(args.weights),
                                              r2_image=args.r2_image,
                                              min_confidence=args.min_confidence,
                                              min_frames=args.min_frames,
                                              worker=detector_worker)
                print(json.dumps(report, ensure_ascii=False, indent=2), flush=True)
                if not report["passed"]:
                    raise RuntimeError("wrist camera did not confirm pickup; folding not started")
                lifted = True
            elif kind == "gripper_open":
                width = item.get("width_mm")
                if width is None:
                    raise RuntimeError("gripper_open event has no recorded width_mm")
                target = clamp_gripper_width(float(width), width_low, width_high)
                print(f"gripper open recorded={width} target={target}", flush=True)
                _open_gripper_with_tolerance(client, args.arm.upper(), float(width),
                                             (width_low, width_high))
            elif kind == "abort":
                raise RuntimeError("demo contains an abort marker")
            elif kind in {"pregrasp", "fold_start", "fold_end", "complete"}:
                print(f"event {kind}", flush=True)
        print(json.dumps({"executed": True, "pickup_gate_passed": lifted,
                          "session": str(session)}, ensure_ascii=False, indent=2))
    except BaseException:
        try:
            client.arm(action="stop_motion")
        except Exception:
            pass
        raise
    finally:
        if detector_worker is not None:
            detector_worker.stop()


def _segment_timeline(timeline: list[dict]) -> dict:
    """Split a bounded plan at gripper_close, lifted, and gripper_open events."""
    positions = {}
    for index, item in enumerate(timeline):
        if item["type"] in {"gripper_close", "lifted", "gripper_open"}:
            positions[item["type"]] = index
    for name in ("gripper_close", "lifted", "gripper_open"):
        if name not in positions:
            raise ValueError(f"replay plan is missing {name}")
    close, lifted, opened = (positions[k] for k in ("gripper_close", "lifted", "gripper_open"))
    if not close < lifted < opened:
        raise ValueError("replay event order is invalid")
    return {"approach": timeline[:close], "after_close": timeline[close + 1:lifted],
            "fold": timeline[lifted + 1:opened], "finish": timeline[opened + 1:]}


def _close_gripper_with_contact(client: ArmControlClient, arm: str,
                                  recorded_width: float, width_bounds) -> dict:
    """Close to recorded width; accept contact-limited closure near the target."""
    target = clamp_gripper_width(float(recorded_width), *width_bounds)
    response = client.arm(action="set_gripper_opening", width_mm=target)
    try:
        wait_arm_action(client, response)
    except RuntimeError as exc:
        if "Gripper target was not reached" not in str(exc):
            raise
        status = client.arm(action="get_status")
        snapshot = status.get("snapshot") or {}
        gripper = snapshot.get("gripper") or {}
        width = gripper.get("width_mm")
        if (not gripper.get("enabled") or gripper.get("error_code", 0)
                or isinstance(width, bool) or not isinstance(width, (int, float))
                or not math.isfinite(width) or width > target + 3.0):
            raise
        print(f"{arm}: gripper contact-limited at {width:.2f} mm (target {target}); holding", flush=True)
        return {"target_width_mm": target, "measured_width_mm": float(width),
                "contact_limited": True}
    return {"target_width_mm": target, "contact_limited": False}


def _open_gripper_with_tolerance(client: ArmControlClient, arm: str,
                                   recorded_width: float, width_bounds) -> dict:
    """Open to runtime limit; accept near-target opening when servo reports contact/range."""
    target = clamp_gripper_width(float(recorded_width), *width_bounds)
    response = client.arm(action="set_gripper_opening", width_mm=target)
    try:
        wait_arm_action(client, response)
    except RuntimeError as exc:
        if "Gripper target was not reached" not in str(exc):
            raise
        status = client.arm(action="get_status")
        snapshot = status.get("snapshot") or {}
        gripper = snapshot.get("gripper") or {}
        width = gripper.get("width_mm")
        if (not gripper.get("enabled") or gripper.get("error_code", 0)
                or isinstance(width, bool) or not isinstance(width, (int, float))
                or not math.isfinite(width) or width < target - 3.0):
            raise
        print(f"{arm}: gripper opened to {width:.2f} mm (target {target})", flush=True)
        return {"target_width_mm": target, "measured_width_mm": float(width),
                "near_limit": True}
    return {"target_width_mm": target, "near_limit": False}


def _run_joint_segment(client: ArmControlClient, arm: str, items: list[dict],
                       *, bounds, width_bounds, speed_percent: int,
                       clamp_limits: bool) -> None:
    width_low, width_high = width_bounds
    last_target = None
    for item in items:
        kind = item["type"]
        if kind == "joints":
            target = list(item["target_deg"])
            if clamp_limits:
                target, changed = clamp_joint_target(target, bounds)
                if changed:
                    print(f"{arm}: clamped {changed} joint(s) at t={item['t_ms']}", flush=True)
            if last_target is not None and max(abs(a - b) for a, b in zip(target, last_target)) < .05:
                continue
            print(f"{arm}: move t={item['t_ms']} target={[round(x, 2) for x in target]}", flush=True)
            response = client.arm(action="set_joints", joints_deg=target,
                                  joint_mode="absolute", speed_percent=speed_percent)
            wait_arm_action(client, response)
            last_target = target
        elif kind == "gripper_close":
            if item.get("width_mm") is None:
                raise RuntimeError(f"{arm}: gripper_close missing width_mm")
            target = clamp_gripper_width(float(item["width_mm"]), width_low, width_high)
            response = client.arm(action="set_gripper_opening", width_mm=target)
            wait_arm_action(client, response)
        elif kind == "gripper_open":
            if item.get("width_mm") is None:
                raise RuntimeError(f"{arm}: gripper_open missing width_mm")
            target = clamp_gripper_width(float(item["width_mm"]), width_low, width_high)
            response = client.arm(action="set_gripper_opening", width_mm=target)
            wait_arm_action(client, response)
        elif kind == "abort":
            raise RuntimeError(f"{arm}: demo contains an abort marker")
        elif kind in {"pregrasp", "lifted", "fold_start", "fold_end", "complete"}:
            print(f"{arm}: event {kind}", flush=True)
        else:
            raise RuntimeError(f"{arm}: unexpected timeline item {kind}")


def _run_pair(fn_a, fn_b, clients) -> None:
    """Run both arms concurrently; stop both on any first failure."""
    from concurrent.futures import ThreadPoolExecutor, wait, FIRST_EXCEPTION
    pool = ThreadPoolExecutor(max_workers=2)
    future_a = pool.submit(fn_a)
    future_b = pool.submit(fn_b)
    try:
        done, pending = wait([future_a, future_b], return_when=FIRST_EXCEPTION)
        error = next((f.exception() for f in done if f.exception() is not None), None)
        if error is not None:
            for client in clients.values():
                try:
                    client.arm(action="stop_motion")
                except Exception:
                    pass
        wait([future_a, future_b])
        if error is None:
            error = next((f.exception() for f in (future_a, future_b)
                          if f.exception() is not None), None)
        if error is not None:
            raise error
    except BaseException:
        for client in clients.values():
            try:
                client.arm(action="stop_motion")
            except Exception:
                pass
        raise
    finally:
        pool.shutdown(wait=True)


def _prepare_arm_client(arm: str, session: Path, args):
    demo = json.loads((session / "demo.json").read_text(encoding="utf-8"))
    timeline = build_replay_plan(demo, sample_period_ms=args.sample_period_ms,
                                 max_step_deg=args.max_step_deg,
                                 min_step_deg=args.min_step_deg,
                                 simplify_deg=args.simplify_deg)
    client = ArmControlClient(runtime_endpoint(arm), timeout=10)
    schema = client.tool_schema("arm_control")
    width_prop = ((schema.get("properties") or {}).get("width_mm") or {})
    width_bounds = (float(width_prop.get("minimum", 0.0)),
                    float(width_prop.get("maximum", 70.0)))
    status = client.arm(action="get_status")
    snapshot = status.get("snapshot") or {}
    if not snapshot.get("motion_enabled"):
        raise RuntimeError(f"{arm}: motion permission disabled")
    if status.get("busy") or (status.get("task") or {}).get("state") in {"running", "preparing", "moving"}:
        raise RuntimeError(f"{arm}: arm runtime is busy")
    if not snapshot.get("fresh") or snapshot.get("faults", {}).get("error_code", 0):
        raise RuntimeError(f"{arm}: feedback stale or faulted")
    bounds = snapshot.get("joint_limits_deg")
    if bounds is None:
        raise RuntimeError(f"{arm}: joint limits unavailable")
    first = next((x["target_deg"] for x in timeline if x["type"] == "joints"), None)
    if first is not None and args.clamp_limits:
        first, _ = clamp_joint_target(first, bounds)
    current = snapshot.get("joints_deg")
    if current and first and max(abs(a - b) for a, b in zip(current, first)) > 12:
        raise RuntimeError(f"{arm}: current pose is more than 12 degrees/axis from demo start")
    return client, bounds, width_bounds, timeline, demo


def _replay_dual_cli(args) -> None:
    import time
    from concurrent.futures import ThreadPoolExecutor
    if not (0 <= args.start_delay <= 10):
        raise ValueError("start-delay must be between 0 and 10 seconds")
    sessions = {"A": Path(args.session_a), "B": Path(args.session_b)}
    prepared = {arm: _prepare_arm_client(arm, sessions[arm], args) for arm in ("A", "B")}
    if not args.execute:
        for arm in ("A", "B"):
            _, _, _, timeline, _ = prepared[arm]
            report = {"schema": SCHEMA, "review_only": True, "executed": False,
                      "requires_wrist_pickup_gate": True, "timeline": timeline}
            _atomic_json(sessions[arm] / "replay_plan.json", report)
            print(f"{arm}: {sum(x['type'] == 'joints' for x in timeline)} waypoints, "
                  f"events={[x['type'] for x in timeline if x['type'] != 'joints']}", flush=True)
        return
    if not (args.workspace_clear and args.operator_present):
        raise RuntimeError("dual replay requires --workspace-clear and --operator-present")
    clients = {arm: prepared[arm][0] for arm in ("A", "B")}
    bounds = {arm: prepared[arm][1] for arm in ("A", "B")}
    width_bounds = {arm: prepared[arm][2] for arm in ("A", "B")}
    timelines = {arm: prepared[arm][3] for arm in ("A", "B")}
    demos = {arm: prepared[arm][4] for arm in ("A", "B")}
    segments = {arm: _segment_timeline(timelines[arm]) for arm in ("A", "B")}
    weights = Path(args.weights)
    workers = {}

    def start_worker(arm):
        worker = DetectorWorker(sessions[arm], weights, args.r2_image)
        worker.start()
        return arm, worker

    if not args.no_prewarm_detector:
        with ThreadPoolExecutor(max_workers=2) as pool:
            futures = [pool.submit(start_worker, arm) for arm in ("A", "B")]
            for future, arm in zip(futures, ("A", "B")):
                try:
                    _, worker = future.result()
                    workers[arm] = worker
                    print(f"{arm}: wrist detector prewarmed", flush=True)
                except Exception as exc:
                    print(f"{arm}: detector prewarm failed, will cold-start: {exc}", flush=True)
    print("Dual replay started", flush=True)
    if args.start_delay > 0:
        time.sleep(args.start_delay)
    try:
        for phase, items_key in (("approach", "approach"), ("lift", "after_close")):
            _run_pair(
                lambda arm="A", key=items_key: _run_joint_segment(
                    clients[arm], arm, segments[arm][key], bounds=bounds[arm],
                    width_bounds=width_bounds[arm], speed_percent=args.speed_percent,
                    clamp_limits=args.clamp_limits),
                lambda arm="B", key=items_key: _run_joint_segment(
                    clients[arm], arm, segments[arm][key], bounds=bounds[arm],
                    width_bounds=width_bounds[arm], speed_percent=args.speed_percent,
                    clamp_limits=args.clamp_limits),
                clients)
            if phase == "approach":
                def close_gripper(arm):
                    for item in timelines[arm]:
                        if item["type"] == "gripper_close":
                            width = item.get("width_mm")
                            if width is None:
                                raise RuntimeError(f"{arm}: gripper_close missing width_mm")
                            target = clamp_gripper_width(float(width), *width_bounds[arm])
                            print(f"{arm}: gripper close target={target}", flush=True)
                            _close_gripper_with_contact(clients[arm], arm, float(width), width_bounds[arm])
                            return
                    raise RuntimeError(f"{arm}: gripper_close event not found")
                _run_pair(lambda: close_gripper("A"), lambda: close_gripper("B"), clients)
                # after_close segment runs in the next loop iteration (phase == lift)
        # Both arms are at the lifted pose; wait for both wrist gates.
        print("Both arms lifted; checking wrist pickup gates", flush=True)
        time.sleep(args.settle_seconds)
        with ThreadPoolExecutor(max_workers=2) as pool:
            capture = [pool.submit(_capture_wrist_frames, arm, sessions[arm],
                                   count=args.wrist_frames, timeout=args.wrist_timeout,
                                   dual_container=args.dual_container) for arm in ("A", "B")]
            for future in capture:
                future.result()
            reports = [pool.submit(_analyze_pickup_live, sessions[arm], demos[arm],
                                   weights=weights, r2_image=args.r2_image,
                                   min_confidence=args.min_confidence,
                                   min_frames=args.min_frames, worker=workers.get(arm))
                       for arm in ("A", "B")]
            gate_reports = {arm: future.result() for arm, future in zip(("A", "B"), reports)}
        for arm, report in gate_reports.items():
            print(f"{arm}: pickup_gate passed={report['passed']} frames={report['after_positive_frames']} confidence={report['after_confidence']}", flush=True)
        failed = [arm for arm, report in gate_reports.items() if not report["passed"]]
        if failed:
            raise RuntimeError(f"wrist pickup gate failed for {', '.join(failed)}; folding not started")
        _run_pair(
            lambda: _run_joint_segment(clients["A"], "A", segments["A"]["fold"],
                                       bounds=bounds["A"], width_bounds=width_bounds["A"],
                                       speed_percent=args.speed_percent, clamp_limits=args.clamp_limits),
            lambda: _run_joint_segment(clients["B"], "B", segments["B"]["fold"],
                                       bounds=bounds["B"], width_bounds=width_bounds["B"],
                                       speed_percent=args.speed_percent, clamp_limits=args.clamp_limits),
            clients)
        def open_gripper(arm):
            for item in timelines[arm]:
                if item["type"] == "gripper_open":
                    width = item.get("width_mm")
                    if width is None:
                        raise RuntimeError(f"{arm}: gripper_open missing width_mm")
                    target = clamp_gripper_width(float(width), *width_bounds[arm])
                    print(f"{arm}: gripper open target={target}", flush=True)
                    _open_gripper_with_tolerance(clients[arm], arm, float(width), width_bounds[arm])
                    return
            raise RuntimeError(f"{arm}: gripper_open event not found")
        _run_pair(lambda: open_gripper("A"), lambda: open_gripper("B"), clients)
        _run_pair(
            lambda: _run_joint_segment(clients["A"], "A", segments["A"]["finish"],
                                       bounds=bounds["A"], width_bounds=width_bounds["A"],
                                       speed_percent=args.speed_percent, clamp_limits=args.clamp_limits),
            lambda: _run_joint_segment(clients["B"], "B", segments["B"]["finish"],
                                       bounds=bounds["B"], width_bounds=width_bounds["B"],
                                       speed_percent=args.speed_percent, clamp_limits=args.clamp_limits),
            clients)
        print(json.dumps({"executed": True, "pickup_gates": gate_reports}, ensure_ascii=False), flush=True)
    except BaseException:
        for client in clients.values():
            try:
                client.arm(action="stop_motion")
            except Exception:
                pass
        raise
    finally:
        for worker in workers.values():
            try:
                worker.stop()
            except Exception:
                pass


def compact_session(session: Path, simplify_deg: float = 2.0) -> dict:
    """Rewrite a session manifest to retain only simplified trajectory key samples.

    The original manifest and incremental samples are preserved as gzip backups.
    """
    import gzip
    manifest_path = session / "demo.json"
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    samples = manifest.get("samples") or []
    events = manifest.get("events") or []
    if len(samples) < 2 or manifest.get("schema") != SCHEMA:
        raise ValueError("invalid demo manifest")
    if manifest.get("compacted") and (session / "demo.full.json.gz").exists():
        raise RuntimeError("session is already compacted; restore its backup before compacting again")
    if not 0 < simplify_deg <= 6:
        raise ValueError("simplify_deg must be in (0, 6]")
    original_size = manifest_path.stat().st_size
    selected = _simplified_samples(samples, events, simplify_deg)
    backup = session / "demo.full.json.gz"
    if not backup.exists():
        with gzip.open(backup, "wb") as stream:
            stream.write(manifest_path.read_bytes())
    incremental = session / "samples.jsonl"
    if incremental.exists():
        inc_backup = session / "samples.full.jsonl.gz"
        if not inc_backup.exists():
            with gzip.open(inc_backup, "wb") as stream:
                stream.write(incremental.read_bytes())
        with incremental.open("w", encoding="utf-8") as stream:
            for item in selected:
                stream.write(json.dumps(item, ensure_ascii=False) + "\n")
    compacted = dict(manifest)
    compacted["samples"] = selected
    compacted["compacted"] = {
        "method": "6-axis RDP per event segment",
        "simplify_deg": simplify_deg,
        "original_samples": len(samples),
        "retained_samples": len(selected),
        "original_backup": backup.name,
    }
    _atomic_json(manifest_path, compacted)
    return {"session": str(session), "original_samples": len(samples),
            "retained_samples": len(selected),
            "demo_bytes_before": original_size,
            "demo_bytes_after": manifest_path.stat().st_size,
            "backup_gzip_bytes": backup.stat().st_size}


def _analyze_cli(args) -> None:
    from agilex.piper.garment_detection import GarmentDetector
    import cv2
    import numpy as np

    session = Path(args.session)
    manifest = json.loads((session / "demo.json").read_text(encoding="utf-8"))
    events = {item["event"]: item["timestamp_ms"] for item in manifest["events"]}
    if "pregrasp" not in events or "lifted" not in events:
        raise ValueError("demo needs pregrasp and lifted marks for camera analysis")
    before_end = events.get("gripper_close", events["lifted"])
    after_end = events["lifted"] + 2000
    frames = manifest.get("wrist_frames", [])
    before = [item for item in frames if events["pregrasp"] <= item["timestamp_ms"] <= before_end]
    after = [item for item in frames if events["lifted"] <= item["timestamp_ms"] <= after_end]
    before = before[-5:]
    after = after[:5]
    detector = GarmentDetector(args.weights)

    def detect(items):
        results = []
        for item in items:
            raw = np.fromfile(session / item["file"], dtype=np.uint8)
            image = cv2.imdecode(raw, cv2.IMREAD_COLOR)
            if image is None:
                continue
            results.append(detector.detect(image))
        return results

    report = pickup_gate(detect(before), detect(after), min_confidence=args.min_confidence,
                         min_frames=args.min_frames)
    report.update({"session": str(session), "before_frames": len(before),
                   "after_frames": len(after), "review_only": True})
    _atomic_json(session / "pickup_check.json", report)
    print(json.dumps(report, ensure_ascii=False, indent=2))


def main() -> None:
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)
    capture = sub.add_parser("capture", help="passively record ROS joint states and wrist JPEGs")
    capture.add_argument("--arm", choices=("A", "B", "a", "b"), default="A")
    capture.add_argument("--output", default="/opt/phanthy-motus/data/piper_dual/garment_demos")
    analyze = sub.add_parser("analyze", help="evaluate wrist-camera pickup evidence from a recorded lift")
    analyze.add_argument("session")
    analyze.add_argument("--weights", default="/models/deepfashion2_yolov8s-seg.pt")
    analyze.add_argument("--min-confidence", type=float, default=.2)
    analyze.add_argument("--min-frames", type=int, default=3)
    plan = sub.add_parser("plan", help="write a preview-only bounded replay plan")
    plan.add_argument("session")
    plan.add_argument("--simplify-deg", type=float, default=2.)
    replay = sub.add_parser("replay", help="preview or execute a recorded demo through the active arm runtime")
    replay.add_argument("session")
    replay.add_argument("--arm", choices=("A", "B", "a", "b"), default="A")
    replay.add_argument("--endpoint")
    replay.add_argument("--execute", action="store_true")
    replay.add_argument("--workspace-clear", action="store_true")
    replay.add_argument("--operator-present", action="store_true")
    replay.add_argument("--speed-percent", type=int, choices=range(1, 11), default=5)
    replay.add_argument("--sample-period-ms", type=int, default=250)
    replay.add_argument("--max-step-deg", type=float, default=12.)
    replay.add_argument("--min-step-deg", type=float, default=.3)
    replay.add_argument("--simplify-deg", type=float, default=2.)
    replay.add_argument("--no-prewarm-detector", action="store_true",
                        help="disable the pre-warmed wrist detector service")
    replay.add_argument("--clamp-limits", action="store_true",
                        help="clamp recorded joint targets to runtime joint limits")
    replay.add_argument("--weights", default="/opt/phanthy-motus/models/garment/deepfashion2_yolov8s-seg.pt")
    replay.add_argument("--r2-image", default="agilex-piper:garment-20261215-r2")
    replay.add_argument("--dual-container", default="embodied-piper-dual-system")
    replay.add_argument("--wrist-frames", type=int, default=3)
    replay.add_argument("--wrist-timeout", type=float, default=8.)
    replay.add_argument("--settle-seconds", type=float, default=.25)
    replay.add_argument("--min-confidence", type=float, default=.2)
    replay.add_argument("--min-frames", type=int, default=3)
    dual = sub.add_parser("replay-dual", help="preview or execute A and B sessions together")
    dual.add_argument("--session-a", required=True)
    dual.add_argument("--session-b", required=True)
    dual.add_argument("--execute", action="store_true")
    dual.add_argument("--workspace-clear", action="store_true")
    dual.add_argument("--operator-present", action="store_true")
    dual.add_argument("--speed-percent", type=int, choices=range(1, 11), default=5)
    dual.add_argument("--sample-period-ms", type=int, default=250)
    dual.add_argument("--max-step-deg", type=float, default=12.)
    dual.add_argument("--min-step-deg", type=float, default=.3)
    dual.add_argument("--simplify-deg", type=float, default=2.)
    dual.add_argument("--clamp-limits", action="store_true")
    dual.add_argument("--weights", default="/opt/phanthy-motus/models/garment/deepfashion2_yolov8s-seg.pt")
    dual.add_argument("--r2-image", default="agilex-piper:garment-20261215-r2")
    dual.add_argument("--dual-container", default="embodied-piper-dual-system")
    dual.add_argument("--wrist-frames", type=int, default=3)
    dual.add_argument("--wrist-timeout", type=float, default=8.)
    dual.add_argument("--settle-seconds", type=float, default=.25)
    dual.add_argument("--min-confidence", type=float, default=.2)
    dual.add_argument("--min-frames", type=int, default=3)
    dual.add_argument("--no-prewarm-detector", action="store_true")
    dual.add_argument("--start-delay", type=float, default=0.)
    recover = sub.add_parser("recover", help="rebuild demo.json from incrementally saved capture logs")
    recover.add_argument("session")
    compact = sub.add_parser("compact", help="retain only simplified trajectory key samples")
    compact.add_argument("session")
    compact.add_argument("--simplify-deg", type=float, default=2.0)
    args = parser.parse_args()
    if args.command == "capture":
        _capture_cli(args)
    elif args.command == "analyze":
        _analyze_cli(args)
    elif args.command == "plan":
        session = Path(args.session)
        demo = json.loads((session / "demo.json").read_text(encoding="utf-8"))
        timeline = build_replay_plan(demo, simplify_deg=args.simplify_deg)
        report = {"schema": SCHEMA, "review_only": True, "executed": False,
                  "requires_wrist_pickup_gate": True, "timeline": timeline}
        _atomic_json(session / "replay_plan.json", report)
        print(json.dumps({"executed": False, "waypoints": sum(
            item["type"] == "joints" for item in timeline),
            "events": [item["type"] for item in timeline if item["type"] != "joints"],
            "file": str(session / "replay_plan.json")}, ensure_ascii=False, indent=2))
    elif args.command == "replay":
        _replay_cli(args)
    elif args.command == "replay-dual":
        _replay_dual_cli(args)
    elif args.command == "recover":
        print("recovered:", recover_session(Path(args.session)))
    elif args.command == "compact":
        print(json.dumps(compact_session(Path(args.session), args.simplify_deg),
                         ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
