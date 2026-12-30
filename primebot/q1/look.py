"""Tell the agent once when somebody walks up to the Q1 and stops.

VOP reports every person in every frame, and Agent Core puts each message of a
topic wired to it in front of the model. This card reads that stream and sends
one event per visit. It stays silent while the Q1 itself moves: a new event makes
Core reconsider the turn and drop motion steps that are still queued.
"""
import json
import math
import time
from threading import Lock

from common.vendor_runtime import action_schema, tool

# The Q1 walks in other modes too, which `is_moving` covers. These two play a
# gesture on the spot.
GESTURE_MODES = {"BIPED_WHOLE_BODY_CTRL", "BIPED_CUSTOM_UPPER"}
# The Q1 stays in the mode after the gesture until something switches it back, so
# the mode alone stops counting as movement after longer than any gesture takes.
GESTURE_S = 60.0
# Estimates for VOP at 5 frames per second, not calibrated on the robot.
LOST_S = 1.0  # A person missing for longer is a new one.
MIN_FRAMES = 3
MATCH_SHIFT = 0.2  # Share of the image width one person can cross between two frames.
STILL_SHIFT = 0.1
STILL_SCALE = 0.15
# Someone at the edge of the range must back off clearly before they count as gone.
LEAVE_RATIO = 0.8

SETTINGS = {
    "near_height": (0.7, 0.2, 1.0, "多近算靠近：人框高占画面高度的比例，越大要走得越近"),
    "settle_s": (1.0, 0.3, 10.0, "走近后停下多少秒才触发"),
    "leave_s": (3.0, 1.0, 60.0, "人离开多少秒后，再有人来才重新触发"),
    "quiet_s": (10.0, 0.0, 60.0, "Q1 走路或做动作后多少秒内不触发"),
    "min_confidence": (0.5, 0.1, 1.0, "vop 识别为人的最低置信度"),
}


def _numbers(value, count):
    return (isinstance(value, list) and len(value) == count
            and all(type(item) in (int, float) and math.isfinite(item) for item in value))


def settings(values, base=None):
    """Merge the known *values* over *base* and reject anything out of range."""
    merged = dict(base or {key: spec[0] for key, spec in SETTINGS.items()})
    for key, (_, low, high, label) in SETTINGS.items():
        if key not in values:
            continue
        value = values[key]
        if type(value) not in (int, float) or not low <= value <= high:
            raise ValueError(f"{key}（{label}）应在 {low} 到 {high} 之间")
        merged[key] = float(value)
    return merged


def people(frame, min_confidence):
    """(x, height) of each person as shares of the image, or None if VOP sent no boxes."""
    found, boxless = [], False
    size = frame.get("image_size")
    for item in frame["objects"]:
        if not isinstance(item, dict) or item.get("name") != "person":
            continue
        confidence = item.get("confidence")
        if type(confidence) not in (int, float) or confidence < min_confidence:
            continue
        box, center = item.get("bbox"), item.get("position")
        if not _numbers(box, 4) or not _numbers(center, 2):
            boxless = True
            continue
        # VOP sends the box in pixels and its center from -1 to 1. Older versions
        # leave out image_size, but the two together give the image height.
        if _numbers(size, 2) and size[1] > 0:
            image_height = size[1]
        elif center[1] > -0.99:
            image_height = (box[1] + box[3]) / (1 + center[1])
        else:
            continue
        height = box[3] - box[1]
        if image_height > 0 and height > 0:
            found.append(((center[0] + 1) / 2, min(1.0, height / image_height)))
    return None if boxless and not found else found


class Watcher:
    """Decide from successive frames when somebody has walked up and stopped."""

    def __init__(self, config):
        self.config = config
        self.nearest = None
        self.reset()

    def reset(self):
        """Forget everybody, so that whoever is standing there now counts as new."""
        self.tracks = []
        self.told = False
        self.away_s = 0.0
        self.last = None
        self.quiet_until = 0.0

    def _follow(self, seen, now):
        """Match each person to the closest one in recent frames and note when they stopped."""
        old = [track for track in self.tracks if now - track["at"] <= LOST_S]
        pairs = sorted((abs(x - track["x"]), i, j) for i, (x, _) in enumerate(seen)
                       for j, track in enumerate(old) if abs(x - track["x"]) <= MATCH_SHIFT)
        match = {}
        for _, i, j in pairs:
            if i not in match and j not in match.values():
                match[i] = j
        current = []
        for i, (x, height) in enumerate(seen):
            track = old[match[i]] if i in match else None
            if (track is None or abs(x - track["still_x"]) > STILL_SHIFT
                    or abs(height / track["still_height"] - 1) > STILL_SCALE):
                track = {"still_x": x, "still_height": height, "since": now, "frames": 0}
            track.update(x=x, height=height, at=now, frames=track["frames"] + 1)
            current.append(track)
        self.tracks = current + [track for j, track in enumerate(old) if j not in match.values()]
        return current

    def update(self, seen, now, moving):
        """Feed one frame. Returns the event details when somebody new has arrived."""
        cfg = self.config
        # A gap in the stream is not evidence that anybody left.
        step = min(now - self.last, LOST_S) if self.last is not None else 0.0
        self.last = now
        self.nearest = max((height for _, height in seen), default=None)
        if self.nearest is not None and self.nearest >= cfg["near_height"] * LEAVE_RATIO:
            self.away_s = 0.0
        else:
            self.away_s += step
            if self.away_s >= cfg["leave_s"]:
                self.told = False
        if moving:
            # The camera moves along, so nothing seen now says whether a person stopped.
            self.quiet_until = now + cfg["quiet_s"]
            self.tracks = []
            return None
        current = self._follow(seen, now)
        if self.told or now < self.quiet_until:
            return None
        arrived = [track for track in current
                   if track["height"] >= cfg["near_height"] and track["frames"] >= MIN_FRAMES
                   and now - track["since"] >= cfg["settle_s"]]
        if not arrived:
            return None
        self.told = True
        return {"people": sum(track["height"] >= cfg["near_height"] for track in current),
                "height": round(max(track["height"] for track in arrived), 2)}


class LookCard:
    PREFIX = "look"
    INPUT = {"format": "data/json", "desc": "vop 的检测结果"}

    def __init__(self, namespace, ros, config=None, read_motion=dict):
        self.ros = ros
        self.read_motion = read_motion
        try:
            values = settings(config or {})
        except ValueError as exc:
            print(f"[q1] look: ignoring config.yaml settings: {exc}", flush=True)
            values = settings({})
        self.watcher = Watcher(values)
        self.output = [{"topic": f"/{namespace}/look/events", "format": "data/json"}]
        self.lock = Lock()
        self.node = self.publisher = self.topic = None
        self.watching = True
        self.moving = False
        self.moved_at = self.gesture_since = -math.inf
        self.gesture_mode = None
        self.received_at = None
        self.problem = None
        self.events = 0
        self.last_event = None

    def get_tool(self):
        schema = action_schema({
            "start": (["input_topic"], "接上 vop，开始看有没有人靠近"),
            "stop": ([], "停止"),
            "info": ([], "查看状态、眼前最近的人有多近、最近一次触发"),
            "config": ([], "修改触发条件"),
            "watch": ([], "恢复提醒：有人走近停下时通知一次。眼前已经有人站着也会通知"),
            "pause": ([], "暂停提醒：直到调用 watch 之前，有人靠近也不通知"),
        }, {"input_topic": {"type": "string", "description": "vop 输出的话题，由画布连线填入"}})
        # Waiting for the body would delay a pause that has to come before the next step.
        schema["x-resource"] = "look"
        return {
            **tool(self.PREFIX, "processor",
                   "看有没有人走到 Q1 面前停下，每来一次只通知一次。Q1 走路或做动作时不通知",
                   schema, topic_in=[self.INPUT], topic_out=self.output),
            "configSchema": {"type": "object", "properties": {
                key: {"type": "number", "minimum": low, "maximum": high,
                      "default": self.watcher.config[key], "description": label}
                for key, (_, low, high, label) in SETTINGS.items()}},
        }

    def start(self):
        pass

    def stop(self):
        with self.lock:
            self._detach()

    def _attach(self, topic):
        from rclpy.node import Node
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from std_msgs.msg import String

        self._detach()
        self.node = Node("primebot_q1_look", context=self.ros.ctx_core, start_parameter_services=False)
        try:
            self.message_type = String
            self.publisher = self.node.create_publisher(String, self.output[0]["topic"], 5)
            self.node.create_subscription(
                String, topic, self._on_objects,
                QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
            self.ros.executor_core.add_node(self.node)
        except Exception:
            self._detach()
            raise
        self.topic = topic
        self.watching = True
        self.received_at = self.problem = None
        self.watcher.reset()

    def _detach(self):
        if self.node is not None:
            self.ros.executor_core.remove_node(self.node)
            self.node.destroy_node()
        self.node = self.publisher = self.topic = None

    def _on_objects(self, msg):
        # An exception here would end the executor that every core topic shares.
        try:
            frame = json.loads(msg.data)
            with self.lock:
                if self.publisher is None:
                    return
                self._observe(frame, time.monotonic())
        except Exception as exc:
            problem = f"无法处理 vop 的消息：{exc!r}"
            if problem != self.problem:
                print(f"[q1] look: {problem}", flush=True)
            self.problem = problem

    def _is_moving(self, now):
        motion = self.read_motion()
        mode = motion.get("mode")
        if mode not in GESTURE_MODES:
            self.gesture_mode = None
        elif mode != self.gesture_mode:
            self.gesture_mode, self.gesture_since = mode, now
        if motion.get("is_moving"):
            self.moved_at = now
            return True
        return self.gesture_mode is not None and now - self.gesture_since < GESTURE_S

    def _observe(self, frame, now):
        seen = people(frame, self.watcher.config["min_confidence"])
        self.received_at = now
        self.problem = "vop 没有输出人框，请打开它的 publish_bbox" if seen is None else None
        self.moving = self._is_moving(now)
        arrival = self.watcher.update(seen or [], now, self.moving)
        if arrival is None:
            return
        if not self.watching:
            self.watcher.told = False  # Whoever is still there when watching resumes counts.
            return
        self.events += 1
        # Core only wakes the main agent for a topic event that carries a priority.
        self.last_event = {"event": "person_approached", "priority": 1,
                           "message": "有人走到 Q1 面前停下了", **arrival, "timestamp": time.time()}
        self.publisher.publish(self.message_type(data=json.dumps(self.last_event, ensure_ascii=False)))
        print(f"[q1] look: person approached, height {arrival['height']}", flush=True)

    def _info(self):
        now = time.monotonic()
        age = None if self.received_at is None else now - self.received_at
        running = self.node is not None
        return {
            "state": "running" if running else "idle",
            "watching": running and self.watching,
            "input": "waiting" if age is None else "live" if age <= 3 else "stale",
            "nearest_height": self.watcher.nearest if age is not None and age <= 3 else None,
            "notified": self.watcher.told,
            "robot_moving": self.moving,
            "quiet_left_s": round(max(0.0, self.watcher.quiet_until - now), 1),
            "events": self.events,
            "last_event": self.last_event,
            "problem": self.problem,
            "config": self.watcher.config,
            "topic_in": [{**self.INPUT, "topic": self.topic}] if self.topic else [],
            "topic_out": self.output,
        }

    def dispatch(self, action, args):
        with self.lock:
            if action == "start":
                topic = args.get("input_topic") or next(iter(args.get("input_topics") or []), None)
                if not isinstance(topic, str) or not topic.startswith("/"):
                    return {"state": "error", "error": "请先在画布上把 vop 的输出连到 look"}
                if topic != self.topic:
                    self._attach(topic)
            elif action == "stop":
                self._detach()
            elif action == "config":
                try:
                    self.watcher.config = settings(args, self.watcher.config)
                except ValueError as exc:
                    return {"state": "error", "error": str(exc)}
            elif action in ("watch", "pause"):
                if self.node is None:
                    return {"state": "error", "error": "look 还没启动，请先在画布上启动"}
                if action == "watch":
                    self.watcher.told = False
                    # Whoever asks for visitors is done with gestures: a mode that is still
                    # set was left over. Only real movement keeps its quiet time.
                    self.gesture_since = -math.inf
                    self.watcher.quiet_until = min(self.watcher.quiet_until,
                                                   self.moved_at + self.watcher.config["quiet_s"])
                self.watching = action == "watch"
                return {"state": "running", "watching": self.watching}
            elif action not in ("info", self.PREFIX):
                return None
            return self._info()
