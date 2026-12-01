"""G1 automatic pose-position follower using official LocoClient.
Connect poses/skeleton (sensor/pose2d). No preselected or locked person ID.
Exactly one visible person must remain stable for 3 frames and .4 s before
turning. No person, multiple people, position jumps or stale input pauses it.
Direct SDK commands are not supervised by SmartMotion's ongoing monitor.
"""
import math
import time
import json
import threading


def _finite_number(value):
    return (isinstance(value, (int, float)) and
            not isinstance(value, bool) and
            math.isfinite(value))


def _convert_person(person, size):
    """Convert one person; raise ValueError only for this person."""
    if not isinstance(person, dict):
        raise ValueError("invalid_person")
    # Position following does not require a tracker ID.
    person_id = person.get("id")
    points = person.get("keypoints")
    leg_center = None
    if isinstance(points, list) and len(points) >= 17:
        def side_x(indices):
            xs = []
            for index in indices:
                point = points[index]
                if (isinstance(point, list) and len(point) >= 3 and
                        _finite_number(point[0]) and
                        _finite_number(point[2]) and
                        point[2] >= .3):
                    xs.append(point[0])
            return sum(xs) / len(xs) if xs else None
        left, right = side_x((13, 15)), side_x((14, 16))
        if left is not None and right is not None:
            leg_center = (left + right) / 2
    box = person.get("bbox")
    if leg_center is not None:
        center = leg_center
    elif isinstance(box, list) and len(box) == 4 and all(_finite_number(v) for v in box):
        center = (box[0] + box[2]) / 2
    else:
        if not isinstance(points, list):
            raise ValueError("missing_person_position")
        xs = [p[0] for p in points if isinstance(p, list) and len(p) >= 2
              and _finite_number(p[0])
              and (len(p) < 3 or (_finite_number(p[2]) and p[2] > 0))]
        if not xs:
            raise ValueError("missing_person_position")
        center = (min(xs) + max(xs)) / 2
    x = 2 * center / size[0] - 1
    if not -1.0 <= x <= 1.0:
        raise ValueError("position_out_of_range")
    return {"id": person_id, "position": [x, 0]}


def pose2d_to_follow_frame(payload, received_at):
    """Convert the documented sensor/pose2d pixel coordinates to [-1, 1]."""
    if not isinstance(payload, dict) or not _finite_number(payload.get("timestamp")):
        raise ValueError("invalid_pose_frame")
    latency = payload.get("latency_ms", 0)
    if not _finite_number(latency) or not 0 <= latency <= 1000:
        raise ValueError("invalid_pose_latency")
    age = time.time() - (payload["timestamp"] - latency / 1000)
    if not 0 <= age <= 1.0 or payload.get("available") is False or payload.get("error"):
        raise ValueError("stale_or_unavailable_pose")
    size = payload.get("image_size")
    persons = payload.get("persons")
    if (not isinstance(size, list) or len(size) != 2 or
            not _finite_number(size[0]) or size[0] <= 0 or
            not _finite_number(size[1]) or size[1] <= 0 or
            not isinstance(persons, list) or len(persons) > 1000):
        raise ValueError("invalid_pose2d")
    # 不能跳过坏的 person，否则多人画面可能被误判为单人。
    converted = [_convert_person(person, size) for person in persons]
    return {"timestamp": received_at, "persons": converted}




class FollowCard:
    def __init__(self, clock=time.monotonic):
        self.clock = clock
        self.enabled = False
        self._previous_x = None
        self.last_frame = None
        self.last_motion = False
        self.reason = "idle"
        self._stable_since = None
        self._stable_last = None
        self._frames = 0

    def start(self):
        self.enabled = True
        self.last_frame = None
        return self.pause("waiting_for_person")

    def stop(self, reason="manual_stop"):
        self.enabled = False
        return self.pause(reason)

    def pause(self, reason):
        self.reason = reason
        self.last_motion = False
        self._stable_since = None
        self._stable_last = None
        self._frames = 0
        self._previous_x = None
        return {"command": "stop_move", "reason": reason}

    def ingest(self, payload):
        if not self.enabled:
            return {"command": "none", "reason": self.reason}
        stamp, persons = payload.get("timestamp"), payload.get("persons")
        if not _finite_number(stamp) or not isinstance(persons, list):
            return self.pause("invalid_pose")
        if self.last_frame is not None and stamp <= self.last_frame:
            return self.pause("stale_pose")
        self.last_frame = stamp
        if len(persons) != 1:
            return self.pause("no_person" if not persons else "multiple_persons")
        if not isinstance(persons[0], dict):
            return self.pause("invalid_pose")
        position = persons[0].get("position")
        if (not isinstance(position, list) or not position
                or not _finite_number(position[0]) or abs(position[0]) > 1):
            return self.pause("invalid_position")
        now = self.clock()
        if self._previous_x is not None and abs(position[0]-self._previous_x) > .35:
            self.pause("position_jump")
            self._previous_x = position[0]
            return {"command": "stop_move", "reason": self.reason}
        self._previous_x = position[0]
        if self._stable_last is None or now-self._stable_last > .3:
            self._stable_since, self._frames = now, 0
        self._stable_last = now
        self._frames += 1
        if self._frames < 3 or now-self._stable_since < .4:
            self.reason = "waiting_for_stable_person"
            return {"command": "stop_move", "reason": self.reason}
        x = position[0]
        if abs(x) > .18:
            self.last_motion = True
        elif abs(x) < .08:
            self.last_motion = False
        self.reason = "following" if self.last_motion else "centered"
        if not self.last_motion:
            return {"command": "stop_move", "reason": self.reason}
        return {"command": "move", "vx": 0., "vy": 0.,
                "vyaw": -max(-.2, min(.2, x*.4)), "duration": .25,
                "reason": self.reason}

    def tick(self, age_s):
        if self.enabled and age_s > .3:
            return self.pause("pose_timeout")
        return {"command": "none", "reason": self.reason}


class StationaryFollowPlugin:
    """Canvas card with bounded turns, a pose watchdog and visible decisions."""

    PREFIX = "g1_stationary_follow"

    def __init__(self, config, namespace, executor, motion=None,
                 admission=None, base_lock=None, clock=time.monotonic):
        self._executor = executor
        self._clock = clock
        self._lock = threading.RLock()
        self._controller = FollowCard(clock=clock)
        self._sdk = None
        self._motion = motion
        self._admission = admission
        self._base_lock = base_lock or threading.RLock()
        self._node = None
        self._topic = ""
        self._output = f"/{namespace}/stationary_follow/decision"
        self._publisher = None
        self._message_type = None
        self._worker = None
        self._cleanup_in_progress = False
        self._shutdown = threading.Event()
        self._owned = False
        self._last_motion_at = 0.0
        self._last_received = None
        self._last_source_stamp = None
        self._last_decision = {"command": "none", "reason": "idle"}

    def get_tool(self):
        return {
            "name": self.PREFIX, "type": "actuator", "multiInstance": False,
            "description": "G1 人体位置原地跟随：连接 pose 的 poses/skeleton，单人时根据人体水平位置通过官方 LocoClient 转向，无需预设人物 ID；无人、多人或断流时暂停。",
            "inputSchema": {
                "type": "object", "required": ["action"],
                "properties": {
                    "action": {"type": "string", "enum": ["start", "stop", "info"]},
                    "input_topic": {"type": "string", "description": "pose /poses/skeleton 骨架话题（sensor/pose2d）"},
                },
                "x-action-params": {"start": {"params": ["input_topic"]},
                                    "stop": {"params": []}, "info": {"params": []}},
                "x-resource": "base",
            },
            "topic_in": [{"format": "sensor/pose2d", "desc": "pose 人体骨架流（/poses/skeleton）"}],
            "topic_out": [{"topic": self._output, "format": "data/json"}],
        }

    def start(self):
        # Bundle start does not arm a Canvas-controlled card.
        pass

    @property
    def active(self):
        with self._lock:
            return self._node is not None

    @property
    def blocks_base(self):
        with self._lock:
            return self._node is not None or self._cleanup_in_progress

    def stop(self):
        self._stop()

    def dispatch(self, action, args):
        if action == "start":
            raw_topic = args.get("input_topic")
            topic = raw_topic.strip() if isinstance(raw_topic, str) else ""
            if not topic:
                topics = args.get("input_topics") or []
                if topics and isinstance(topics[0], str):
                    topic = topics[0].strip()
            if not topic:
                return {"state": "error", "error": "请在画布连接 pose 的 /poses/skeleton 输出"}
            with self._lock:
                if (self._node is not None or self._cleanup_in_progress or
                        self._worker is not None and self._worker.is_alive()):
                    return {"state": "error", "error": "卡片已经启动或正在收尾"}
                try:
                    from unitree_sdk2py.g1.loco.g1_loco_client import LocoClient
                    # The bundle already initializes the robot DDS interface.
                    sdk = LocoClient()
                    sdk.SetTimeout(3.0)
                    sdk.Init()
                    from rclpy.node import Node
                    from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
                    from std_msgs.msg import String
                    node = Node("g1_stationary_follow")
                    qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                                     history=HistoryPolicy.KEEP_LAST, depth=1)
                    node.create_subscription(String, topic, self._on_message, qos)
                    publisher = node.create_publisher(String, self._output, qos)
                    self._executor.add_node(node)
                except Exception as exc:
                    if "node" in locals():
                        node.destroy_node()
                    return {"state": "error", "error": f"无法订阅人物姿态流: {exc}"}
                self._sdk = sdk
                self._last_motion_at = 0.0
                self._node = node
                self._publisher = publisher
                self._message_type = String
                self._topic = topic
                self._last_received = None
                self._last_source_stamp = None
                self._last_decision = self._controller.start()
                self._shutdown.clear()
                self._worker = threading.Thread(target=self._control_loop, daemon=True,
                                                name="g1_stationary_follow")
                self._worker.start()
            return {"state": "running", "input": topic,
                    "topic_out": [{"topic": self._output, "format": "data/json"}]}
        if action == "stop":
            return self._stop()
        if action == "info":
            with self._lock:
                return {"state": "running" if self._node is not None else "idle",
                        "input": self._topic,
                        "topic_out": [{"topic": self._output, "format": "data/json"}],
                        "last_decision": dict(self._last_decision)}
        return None

    def _on_message(self, message):
        with self._lock:
            if self._node is None:
                return
            received_at = self._clock()
            try:
                payload = json.loads(message.data)
                frame = pose2d_to_follow_frame(payload, received_at)
                source_stamp = payload["timestamp"]
                if (self._last_source_stamp is not None and
                        source_stamp <= self._last_source_stamp):
                    # Duplicate/out-of-order results must not refresh the watchdog.
                    return
                self._last_source_stamp = source_stamp
                self._last_decision = self._controller.ingest(frame)
            except (ValueError, TypeError, KeyError, json.JSONDecodeError,
                    UnicodeDecodeError):
                # 坏帧不永久停用，只暂停，等待下一帧。
                self._last_decision = self._controller.pause("invalid_pose")
            self._last_received = received_at

    def _publish(self, decision, result=None):
        if self._publisher is None:
            return
        payload = {"timestamp": time.time(), "decision": decision,
                   "motion_result": result, "motion_enabled": self._motion is not None}
        self._publisher.publish(self._message_type(data=json.dumps(payload, ensure_ascii=False)))

    def _control_loop(self):
        while not self._shutdown.wait(.1):
            with self._lock:
                if self._node is None:
                    return
                if self._last_received is None:
                    decision = {"command": "none", "reason": "waiting_for_pose"}
                else:
                    watchdog = self._controller.tick(self._clock() - self._last_received)
                    if watchdog["command"] != "none":
                        self._last_decision = watchdog
                    decision = dict(self._last_decision)
            result = None
            if decision.get("command") == "move":
                if self._motion is None:
                    decision = {"command": "stop_move", "reason": "motion_unavailable"}
                    result = {"error": "motion_unavailable"}
                elif self._owned and time.monotonic() - self._last_motion_at < .30:
                    # 等上一条有限时长命令及底盘状态自然恢复为空闲。
                    result = {"status": "lease_active", "max_remaining_s": .30}
                else:
                    self._owned = False
                    with self._base_lock:
                        if self._shutdown.is_set():
                            break
                        try:
                            ready = self._admission() if self._admission else {"admitted": False}
                            state = self._motion.get_state()
                            if self._shutdown.is_set():
                                break
                            if (ready.get("admitted") is not True or
                                    state.get("base_available") is not True):
                                # 模式未就绪或底盘正忙是暂态，不永久停用卡片。
                                decision = {"command": "stop_move", "reason": "base_not_ready"}
                                result = {"status": "waiting_for_base",
                                          "admitted": ready.get("admitted"),
                                          "admission_reason": ready.get("reason"),
                                          "base_available": state.get("base_available")}
                            else:
                                # State queries may block while newer pose frames arrive.
                                # Re-read both freshness and direction before sending.
                                with self._lock:
                                    watchdog = self._controller.tick(
                                        self._clock() - self._last_received)
                                    if watchdog["command"] != "none":
                                        self._last_decision = watchdog
                                    decision = dict(self._last_decision)
                                if self._shutdown.is_set():
                                    break
                                if decision.get("command") == "move":
                                    self._last_motion_at = time.monotonic()
                                    ret = self._sdk.SetVelocity(0.0, 0.0, decision["vyaw"], .25)
                                    result = {"ret": ret, "interface": "LocoClient.SetVelocity"}
                                    if result.get("ret") == 0:
                                        self._owned = True
                                        self._last_motion_at = time.monotonic()
                                    else:
                                        with self._lock:
                                            self._last_decision = self._controller.stop("motion_error")
                                        decision = dict(self._last_decision)
                        except Exception as exc:
                            result = {"error": str(exc)}
                            with self._lock:
                                self._last_decision = self._controller.stop("motion_error")
                            decision = dict(self._last_decision)
            else:
                with self._lock:
                    owned = self._owned
                    if owned:
                        self._owned = False
                if owned:
                    # 下层定时器在 .25 s 到期时请求停止；这不是实物停稳确认。
                    result = {"status": "bounded_motion_expiry", "max_remaining_s": .25}
            self._publish(decision, result)

    def _stop(self):
        with self._lock:
            if self._cleanup_in_progress:
                return {"state": "stopping"}
            self._cleanup_in_progress = True
            node, self._node = self._node, None
            self._shutdown.set()
            self._topic = ""
            self._last_decision = self._controller.stop()
            publisher = self._publisher
            message_type = self._message_type
            worker = self._worker
        # 发布最终停止决策，便于外部诊断。
        if publisher is not None and message_type is not None:
            try:
                payload = {"timestamp": time.time(),
                           "decision": dict(self._last_decision),
                           "motion_result": None,
                           "motion_enabled": self._motion is not None}
                publisher.publish(message_type(data=json.dumps(payload, ensure_ascii=False)))
            except Exception:
                pass
        if worker is not None and worker is not threading.current_thread():
            worker.join(timeout=1)

        def cleanup():
            # Keep ownership until the old worker has actually exited.
            try:
                if worker is not None and worker.is_alive():
                    worker.join()
                if self._sdk is not None and self._last_motion_at > 0:
                    try:
                        self._sdk.StopMove()
                    except Exception:
                        pass  # bounded SetVelocity expires independently
                remaining = self._last_motion_at + .30 - time.monotonic()
                if remaining > 0:
                    time.sleep(remaining)
                if node is not None:
                    try:
                        self._executor.remove_node(node)
                    except Exception:
                        pass
                    try:
                        node.destroy_node()
                    except Exception:
                        pass
            finally:
                with self._lock:
                    self._owned = False
                    self._publisher = None
                    self._message_type = None
                    if self._worker is worker:
                        self._worker = None
                    self._cleanup_in_progress = False

        if worker is not None and worker.is_alive():
            threading.Thread(target=cleanup, daemon=True,
                             name="g1_stationary_follow_cleanup").start()
            return {"state": "stopping"}
        else:
            cleanup()
        return {"state": "idle"}
