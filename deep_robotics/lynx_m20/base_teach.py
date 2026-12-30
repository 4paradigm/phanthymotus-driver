"""M20 Pro planar teach and repeat. Distances in metres, angles in radians."""

import bisect
import json
import math
import re
import threading
import time
from pathlib import Path

from common.vendor_runtime import action_schema, tool


def wrap(a):
    return math.remainder(a, math.tau)


def rotate(x, y, a):
    c, s = math.cos(a), math.sin(a)
    return c * x - s * y, s * x + c * y


def follow(track, elapsed, origin, actual):
    i = min(len(track) - 1, bisect.bisect_right(track, elapsed, key=lambda f: f["t"]))
    a, b = track[i - 1], track[i]
    u = min(1.0, (elapsed - a["t"]) / (b["t"] - a["t"]))
    x, y, yaw = a["pose"]
    bx, by, byaw = b["pose"]
    fx, fy, fa = track[0]["pose"]
    offset = origin[2] - fa
    dx, dy = rotate(x + u * (bx - x) - fx, y + u * (by - y) - fy, offset)
    target = [origin[0] + dx, origin[1] + dy, wrap(yaw + u * wrap(byaw - yaw) + offset)]
    ex, ey = rotate(target[0] - actual[0], target[1] - actual[1], -actual[2])
    ea = wrap(target[2] - actual[2])
    distance = math.hypot(ex, ey)
    if distance > 0.5 or abs(ea) > 0.7:
        raise ValueError("tracking_error")
    end = elapsed >= track[-1]["t"]
    vx, vy, w = (
        (0.0, 0.0, 0.0)
        if end
        else [p + u * (q - p) for p, q in zip(a["velocity"], b["velocity"])]
    )
    vx, vy = rotate(vx, vy, ea)
    vx, vy = vx + ex, vy + ey
    scale = max(1.0, math.hypot(vx, vy) / 0.2)
    return dict(
        target=target,
        actual=actual,
        error=[ex, ey, ea],
        command=[vx / scale, vy / scale, max(-0.35, min(0.35, w + 1.5 * ea))],
        progress=min(1.0, elapsed / track[-1]["t"]),
        done=end and distance < 0.03 and abs(ea) < 0.05,
    )


class BaseTeach:
    def __init__(self, nodes, namespace):
        self.nodes = nodes
        self.cfg = nodes.config.get("base_teach", {})
        self.root = Path(self.cfg.get("directory", "/tmp/m20-base-teach"))
        self.topic = f"/{namespace}/lynx_m20/base_teach/state"
        self.lock = threading.RLock()
        self.quit = threading.Event()
        self.state = {"state": "idle"}
        self.live = False
        self.thread = None

    def prepare(self):
        from std_msgs.msg import String

        self.message = String
        self.pub = self.nodes.core.create_publisher(String, self.topic, 5)

    def get_tool(self):
        actions = {
            "record": (["name"], "开始录制"),
            "save": ([], "结束并保存"),
            "play": (["name", "dry_run", "confirm"], "相对回放，默认空跑"),
            "pause": ([], "暂停"),
            "resume": ([], "继续"),
            "stop": ([], "停止并丢弃未保存录制"),
            "list": ([], "轨迹列表"),
            "delete": (["name"], "删除轨迹"),
            "status": ([], "查询状态"),
        }
        return tool(
            "base_teach",
            "actuator",
            "M20 Pro 底盘轨迹示教和闭环回放",
            action_schema(
                actions,
                {
                    "name": {"type": "string"},
                    "dry_run": {"type": "boolean", "default": True},
                    "confirm": {"type": "boolean"},
                },
            ),
            topic_out=[{"topic": self.topic, "format": "data/json"}],
        )

    def start(self):
        with self.lock:
            if not self.thread or not self.thread.is_alive():
                self.quit.clear()
                self.thread = threading.Thread(
                    target=self.run, daemon=True, name="base-teach"
                )
                self.thread.start()

    def stop(self):
        self.quit.set()
        with self.lock:
            self.finish("shutdown")
        if self.thread:
            self.thread.join(timeout=1)

    def feedback(self, now):
        n = self.nodes
        with n.lock:
            od, motion = [n.values[k] for k in ("odometry", "motion_info")]
            received, mt = [n._received_at[k] for k in ("odometry", "motion_info")]
            hes = n.values.get("hard_estop", {}).get("value", 0)
        with n.native._state_lock:
            items = n.native.latest["1002:6"]["PatrolDevice"]["Items"]
            basic = items.get("BasicStatus", items)
            age = now - n.native._received_at.get("1002:6", float("-inf"))
        if now - min(received, mt) > 0.25 or age > 1.5:
            raise ValueError("stale_feedback")
        data = motion["data"]
        if isinstance(hes, dict):
            hes = hes["value"]
        if (
            hes != 0
            or basic["HES"] != 0
            or data["motion_state"]["state"] not in (1, 17)
        ):
            raise ValueError("motion_inhibited")
        p = od["pose"]["pose"]
        q = p["orientation"]
        x, y, z, w = [q[k] for k in "xyzw"]
        if not 0.98 < math.hypot(x, y, z, w) < 1.02:
            raise ValueError("invalid_orientation")
        pose = [
            p["position"]["x"],
            p["position"]["y"],
            math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)),
        ]
        velocity = [data[k] for k in ("vel_x", "vel_y", "vel_yaw")]
        if not all(math.isfinite(v) for v in pose + velocity):
            raise ValueError("invalid_sample")
        stamp = od["header"]["stamp"]
        source = stamp["sec"] * 10**9 + stamp["nanosec"]
        if source <= 0:
            raise ValueError("missing_odometry_stamp")
        return dict(
            pose=pose,
            velocity=velocity,
            stamp_ns=source,
            frame=od["header"]["frame_id"],
            mode=basic["ControlUsageMode"],
            direction=basic.get(self.cfg.get("direction_field", "ControlDirection")),
            gait=data["gait_state"]["gait"],
        )

    @staticmethod
    def context(f):
        keys = (f["mode"], f["gait"], f["direction"])
        if (
            not all(type(v) is int for v in keys[:2])
            or keys[0] not in (0, 1, 2)
            or keys[1] <= 0
            or (
                keys[2] is not None
                and (type(keys[2]) is not int or keys[2] not in (0, 1))
            )
        ):
            raise ValueError("unknown_context")
        return keys

    def finish(self, reason):
        self.state.update(state="idle", reason=reason, command=[0.0, 0.0, 0.0])
        if self.live:
            self.live = False
            try:
                self.nodes.teach_command(None)
            except Exception as exc:
                self.state.update(reason=f"{reason}: zero_publish_failed: {exc}")

    def dispatch(self, action, args):
        with self.lock:
            now = time.monotonic()
            phase = self.state["state"]
            if action in ("info", "start"):
                return dict(
                    state="ready" if action == "info" else "running",
                    phase=phase,
                    topic_out=self.get_tool()["topic_out"],
                )
            if action == "status":
                return dict(self.state, topic=self.topic)
            if action == "list":
                return {"tracks": sorted(p.stem for p in self.root.glob("*.json"))}
            if action == "stop":
                self.finish("stopped")
            elif action == "pause" and phase == "playing":
                if self.live:
                    self.nodes.teach_command([0.0, 0.0, 0.0])
                self.paused = now
                self.state.update(state="paused", command=[0.0, 0.0, 0.0])
            elif action == "resume" and phase == "paused":
                self.begin += now - self.paused
                self.state["state"] = "playing"
            elif action == "save" and phase == "recording":
                if len(self.track) < 2:
                    raise ValueError("too_short")
                self.root.mkdir(parents=True, exist_ok=True, mode=0o700)
                with self.path.open("x", encoding="utf8") as file:
                    json.dump(self.track, file, allow_nan=False)
                self.finish("saved")
            elif phase == "idle" and action in ("record", "play", "delete"):
                name = args["name"]
                if not re.fullmatch(r"[a-zA-Z0-9_-]{1,64}", name):
                    raise ValueError("invalid_name")
                self.path = self.root / (name + ".json")
                if action == "delete":
                    self.path.unlink()
                    return {"deleted": name}
                recording = action == "record"
                if recording and self.path.exists():
                    raise ValueError("already_exists")
                if not recording:
                    if self.path.is_symlink() or self.path.stat().st_size > 4000000:
                        raise ValueError("invalid_file")
                    self.track = json.loads(self.path.read_text(encoding="utf8"))
                    self.validate()
                now = time.monotonic()
                f = self.feedback(now)
                context = self.context(f)
                live = not recording and args.get("dry_run", True) is False
                if recording:
                    self.track = [dict(f, t=0.0)]
                elif context != self.context(self.track[0]):
                    raise ValueError("context_mismatch")
                if live:
                    if (
                        self.cfg.get("allow_live") is not True
                        or args.get("confirm") is not True
                        or context[0] != 1
                        or context[2] is None
                    ):
                        raise ValueError("live_disabled_or_not_navigation_mode")
                    self.nodes.teach_command([0.0, 0.0, 0.0], acquire=True)
                self.live = live
                self.begin = self.started = self.last_tick = self.advanced = now
                self.origin, self.frame, self.stamp = (
                    f["pose"],
                    f["frame"],
                    f["stamp_ns"],
                )
                self.state = dict(
                    state="recording" if recording else "playing",
                    name=name,
                    dry_run=not live,
                    samples=len(self.track),
                )
            else:
                raise ValueError("invalid_transition")
            return dict(self.state)

    def validate(self):
        t = None
        if not 2 <= len(self.track) <= 6100:
            raise ValueError("invalid_length")
        for f in self.track:
            if self.context(f) != self.context(self.track[0]):
                raise ValueError("mixed_context")
            if (
                len(f["pose"]) != 3
                or len(f["velocity"]) != 3
                or not all(
                    type(v) in (int, float) and math.isfinite(v)
                    for v in f["pose"] + f["velocity"] + [f["t"]]
                )
            ):
                raise ValueError("invalid_sample")
            if (t is None and f["t"] != 0) or (
                t is not None and not 0 < f["t"] - t <= 0.25
            ):
                raise ValueError("invalid_time")
            t = f["t"]

    def tick(self, now):
        phase = self.state["state"]
        if phase == "idle":
            return
        if now - self.last_tick > 0.25 or now - self.started > 360:
            raise ValueError("timeout")
        self.last_tick = now
        f = self.feedback(now)
        if f["frame"] != self.frame or f["stamp_ns"] < self.stamp:
            raise ValueError("odometry_reset")
        fresh = f["stamp_ns"] > self.stamp
        if now - self.advanced > 0.25:
            raise ValueError("frozen_odometry")
        if fresh:
            self.stamp, self.advanced = f["stamp_ns"], now
        elapsed = now - self.begin
        if phase == "recording":
            self.context(f)
            if elapsed > 300:
                self.finish("record_timeout")
            elif fresh:
                self.track.append(dict(f, t=elapsed))
                self.state.update(samples=len(self.track), elapsed=elapsed)
            return
        if self.context(f) != self.context(self.track[0]):
            raise ValueError("context_mismatch")
        if phase == "paused":
            if self.live:
                self.nodes.teach_command([0.0, 0.0, 0.0])
            return
        result = follow(self.track, elapsed, self.origin, f["pose"])
        self.state.update(result)
        if result["done"]:
            self.finish("completed")
        elif elapsed > self.track[-1]["t"] + 3:
            self.finish("settle_timeout")
        elif self.live:
            self.nodes.teach_command(result["command"])

    def step(self):
        with self.lock:
            if self.state["state"] == "idle":
                return
            try:
                self.tick(time.monotonic())
            except Exception as exc:
                self.finish(str(exc))
            return dict(self.state)

    def run(self):
        while not self.quit.wait(0.05):
            state = self.step()
            if state is None:
                continue
            try:
                self.pub.publish(self.message(data=json.dumps(state, allow_nan=False)))
            except Exception:
                with self.lock:
                    self.finish("state_publish_failed")
