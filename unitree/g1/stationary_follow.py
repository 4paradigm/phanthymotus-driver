"""G1 automatic pose-position follower using official LocoClient.
Connect poses/skeleton (sensor/pose2d). No preselected or locked person ID.
Exactly one visible person must be confirmed for 3 frames and .4 s before
turning. Empty detections may coast for .3 s from the last confirmed person,
with linearly reduced yaw speed. Multi-person, invalid or stale input stops it.
Position and velocity low-pass filters, bounded phase lead and direction guard.
Voice control subscribes to Phanthy ASR ROS2 std_msgs/String JSON output.
Canvas wiring: microphone -> ASR main /asr output -> this card ASR input;
Pose /poses/skeleton -> this card Pose input. Use trigger_mode=vad for testing.
Start the card once in Canvas, then say STOP/START in Chinese.
Voice stop pauses motion without destroying subscriptions. Voice start waits
for new Pose frames and the original 3-frame/.4-second confirmation.
This consumes ASR results; start microphone and ASR separately in Canvas.
Canvas stop fully closes the card and cannot be undone by speech.
Direct SDK commands are not supervised by SmartMotion's ongoing monitor.
"""
import math
import time
import json
import threading
import unicodedata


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
        x1, y1, x2, y2 = box
        if (x1 >= x2 or y1 >= y2 or x2 <= 0 or x1 >= size[0]
                or y2 <= 0 or y1 >= size[1]
                or x1 < -.25*size[0] or x2 > 1.25*size[0]):
            raise ValueError("invalid_person_bbox")
        center = (max(0, x1) + min(size[0], x2)) / 2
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
    # Source timestamp is Unix epoch publication time; latency is processing ms.
    # Allow 50 ms of clock skew, never arbitrary steady-clock timestamps.
    if not -.05 <= age <= 1.0 or payload.get("available") is False or payload.get("error"):
        raise ValueError("stale_or_unavailable_pose")
    size = payload.get("image_size")
    persons = payload.get("persons")
    if (not isinstance(size, list) or len(size) != 2 or
            not _finite_number(size[0]) or size[0] <= 0 or
            not _finite_number(size[1]) or size[1] <= 0 or
            not isinstance(persons, list) or len(persons) > 1000):
        raise ValueError("invalid_pose2d")
    if "count" in payload and (type(payload["count"]) is not int or payload["count"] != len(persons)):
        raise ValueError("invalid_person_count")
    # Determine number before parsing positions: malformed people cannot vanish.
    if len(persons) > 1:
        return {"timestamp": received_at, "persons": [{} for _ in persons]}
    try:
        converted = [_convert_person(person, size) for person in persons]
    except ValueError as exc:
        raise ValueError("invalid_person_position:" + str(exc)) from exc
    return {"timestamp": received_at, "persons": converted}




class FollowCard:
    HOLD_S = .3
    X_FILTER_TAU = .10        # position filter time constant (seconds)
    D_FILTER_TAU = .15        # velocity filter time constant (seconds)
    X_PREDICT_S = .10         # bounded phase lead (seconds)
    MAX_DX = 3.0              # normalized image widths per second
    LEAD_LIMIT_RATIO = .70    # correction cannot reverse position sign
    MAX_VYAW = .80           # rad/s; retains original speed limit
    YAW_GAIN = .95

    def __init__(self, clock=time.monotonic):
        self.clock = clock
        self.enabled = False
        self._previous_x = None
        self.last_frame = None
        self.last_motion = False
        self.reason = "idle"
        self._single_since = None
        self._single_last = None
        self._frames = 0
        self._last_person_at = None
        self._last_person_vyaw = 0.0
        self._reset_filter()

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
        self._single_since = None
        self._single_last = None
        self._frames = 0
        self._previous_x = None
        self._last_person_at = None
        self._last_person_vyaw = 0.0
        self._reset_filter()
        return {"command": "stop_move", "reason": reason}

    def _reset_filter(self):
        self._filtered_x = None
        self._filtered_dx = 0.0
        self._last_x_at = None

    def _filter_position(self, x, now):
        dt = None if self._last_x_at is None else now-self._last_x_at
        if self._filtered_x is None or dt is None or not .01 < dt < .25:
            self._filtered_x = x
            self._filtered_dx = 0.0
        else:
            previous = self._filtered_x
            alpha_x = 1.0-math.exp(-dt/self.X_FILTER_TAU)
            self._filtered_x += alpha_x*(x-self._filtered_x)
            dx = max(-self.MAX_DX, min(self.MAX_DX,
                                      (self._filtered_x-previous)/dt))
            alpha_d = 1.0-math.exp(-dt/self.D_FILTER_TAU)
            self._filtered_dx += alpha_d*(dx-self._filtered_dx)
        self._last_x_at = now
        return self._filtered_x

    def _hold_detection(self):
        # Never differentiate across a detection gap. Preserve only the bounded
        # decaying yaw command, with its original expiry time.
        self._reset_filter()
        # Only an actually confirmed single-person frame establishes this clock.
        # Empty frames never extend the window or create a movement direction.
        if self._last_person_at is None:
            return self.pause("no_person")
        age = self.clock()-self._last_person_at
        if not 0 <= age < self.HOLD_S:
            return self.pause("no_person_timeout")
        self.reason = "holding_last_detection"
        remaining = self.HOLD_S-age
        speed = self._last_person_vyaw * (remaining/self.HOLD_S)
        if abs(speed) < .001:
            return {"command": "stop_move", "reason": self.reason}
        return {"command": "move", "vx": 0., "vy": 0., "vyaw": speed,
                "duration": min(.25, remaining), "reason": self.reason,
                "last_person_age_s": age, "hold_remaining_s": remaining}

    def ingest(self, payload):
        if not self.enabled:
            return {"command": "none", "reason": self.reason}
        stamp, persons = payload.get("timestamp"), payload.get("persons")
        if not _finite_number(stamp) or not isinstance(persons, list):
            return self.pause("invalid_pose")
        if self.last_frame is not None and stamp <= self.last_frame:
            return self.pause("stale_pose")
        self.last_frame = stamp
        if not persons:
            return self._hold_detection()
        if len(persons) != 1:
            return self.pause("multiple_persons")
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
        if self._single_last is None or now-self._single_last > .3:
            self._single_since, self._frames = now, 0
        self._single_last = now
        self._frames += 1
        if self._frames < 3 or now-self._single_since < .4:
            self.reason = "waiting_for_single_person_confirmation"
            return {"command": "stop_move", "reason": self.reason}
        x = position[0]
        filtered_x = self._filter_position(x, now)
        # Use current observed side for hysteresis and the direction guard;
        # filter lag or phase lead must not command the opposite side.
        if abs(x) > .18:
            self.last_motion = True
        elif abs(x) < .08:
            self.last_motion = False
        self._last_person_at = now
        self._last_person_vyaw = 0.0
        if not self.last_motion:
            self.reason = "centered"
            self._filtered_x = x
            self._filtered_dx = 0.0
            return {"command": "stop_move", "reason": self.reason}
        if filtered_x*x <= 0:
            self.reason = "direction_transition"
            self._filtered_x = x
            self._filtered_dx = 0.0
            return {"command": "stop_move", "reason": self.reason}
        correction = self.X_PREDICT_S*self._filtered_dx
        limit = self.LEAD_LIMIT_RATIO*abs(filtered_x)
        correction = max(-limit, min(limit, correction))
        x_eff = max(-1.0, min(1.0, filtered_x+correction))
        vyaw = -max(-self.MAX_VYAW, min(self.MAX_VYAW, x_eff*self.YAW_GAIN))
        self.reason = "following"
        self._last_person_vyaw = vyaw
        return {"command": "move", "vx": 0., "vy": 0.,
                "vyaw": vyaw, "duration": .25, "reason": self.reason,
                "raw_x": x, "filtered_x": filtered_x,
                "filtered_dx": self._filtered_dx, "effective_x": x_eff}

    def tick(self, age_s):
        if self.enabled and age_s > .3:
            return self.pause("pose_timeout")
        if self.enabled and self.reason == "holding_last_detection":
            return self._hold_detection()
        return {"command": "none", "reason": self.reason}


def resolve_follow_topics(args):
    """Handle canvas input_topics in either connection order.

    ASR main output names end in /asr. Explicit asr_topic supports a custom
    name; a background ASR stream is never accepted as a control input.
    """
    raw_topics = args.get("input_topics") or []
    if not isinstance(raw_topics, list):
        raise ValueError("input_topics must be a list")
    topics = [t.strip() for t in raw_topics if isinstance(t, str) and t.strip()]
    direct = args.get("input_topic")
    if isinstance(direct, str) and direct.strip() and direct.strip() not in topics:
        topics.append(direct.strip())
    explicit = args.get("asr_topic")
    asr_topic = explicit.strip() if isinstance(explicit, str) else ""
    if asr_topic.endswith('/asr_background') or any(t.endswith('/asr_background') for t in topics):
        raise ValueError("请连接 ASR 的主识别输出 /asr，不要连接 /asr_background")
    candidates = [t for t in topics if t.rstrip('/').endswith('/asr')]
    if not asr_topic:
        if len(set(candidates)) != 1:
            raise ValueError("请连接一个范式 ASR 主输出，或填写 asr_topic")
        asr_topic = candidates[0]
    poses = list(dict.fromkeys(t for t in topics if t != asr_topic and t not in candidates))
    if len(poses) != 1:
        raise ValueError("请连接一个 Pose 骨架输出和一个 ASR 主输出")
    pose_topic = poses[0]
    if not pose_topic.startswith('/') or not asr_topic.startswith('/') or pose_topic == asr_topic:
        raise ValueError("Pose/ASR 必须为不同的绝对 ROS 话题")
    return pose_topic, asr_topic


def parse_voice_command(raw, wall_now=None):
    """Accept exact Chinese commands only; never trigger on a substring.

    Supported ASR payloads: plain text, JSON string, or JSON objects containing
    text/transcript/recognized_text/result/data (nested objects supported).
    Unknown schemas are ignored. Explicit partial/failed/stale results ignored.
    The official example does not specify a fixed JSON result schema.
    """
    if not isinstance(raw, str) or not raw.strip() or len(raw) > 8192:
        return None
    value = raw.strip()
    try:
        value = json.loads(value)
    except (ValueError, TypeError):
        if value[:1] in ('{', '[', '"'):
            return None
    now = time.time() if wall_now is None else wall_now
    for _ in range(5):
        if isinstance(value, str):
            text = ''.join(ch for ch in unicodedata.normalize('NFKC', value)
                           if not ch.isspace() and
                           not unicodedata.category(ch).startswith('P'))
            return {'停止': 'stop', '停止跟随': 'stop',
                    '启动': 'start', '启动跟随': 'start',
                    '继续跟随': 'start'}.get(text)
        if not isinstance(value, dict):
            return None
        if value.get('error'):
            return None
        for key in ('is_final', 'final', 'is_end', 'speech_final'):
            if key in value and value[key] not in (True, 1, 'true', 'True', '1'):
                return None
        if value.get('type') in ('partial', 'interim') or value.get('status') in ('partial', 'interim', 'error', 'failed'):
            return None
        # Phanthy ASR emits final utterances with these Unix timestamps.
        # Reject delayed/replayed control results, without aging from speech onset.
        for key, max_age in (('asr_complete_ts', 2.), ('audio_end_ts', 3.)):
            if key in value:
                stamp = value[key]
                if not _finite_number(stamp) or not -.1 <= now-stamp <= max_age:
                    return None
        if 'timestamp' in value:
            stamp = value['timestamp']
            if not _finite_number(stamp):
                return None
            if stamp > 1e11:  # Unix milliseconds
                stamp /= 1000.
            if not -.1 <= now-stamp <= 2.:
                return None
        for key in ('text', 'transcript', 'recognized_text', 'result', 'data'):
            if key in value:
                value = value[key]
                break
        else:
            return None
    return None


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
        self._voice_sub = None
        self._voice_topic = ""
        self._voice_last_source_at = None
        self._voice_generation = 0
        self._voice_paused = False
        self._voice_last_action = None
        self._voice_last_at = None
        self._voice_last_received = None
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
        self._last_source_at = None
        self._reset_stamp = None
        self._reset_frames = 0
        self._cleanup_fault = None
        self._retired_node = None
        self._command_until = 0.0
        self._next_send = 0.0
        self._stop_result = None
        self._cleanup_runner_lock = threading.Lock()
        self._input_error = None
        self._source_resets = 0
        self._last_decision = {"command": "none", "reason": "idle"}

    def get_tool(self):
        return {
            "name": self.PREFIX, "type": "actuator", "multiInstance": False,
            "description": "G1 人体位置原地跟随（位置/速度滤波、相位补偿限幅、防反向保护）：连接 pose 的 poses/skeleton，通过官方 LocoClient 原地转向，无需人物 ID。已确认单人后，短暂断检最多缓冲0.3秒并降速；多人、坏帧和断流立即进入暂停逻辑。启动卡片后可说“停止”暂停、“启动”恢复；接收范式 ASR 主输出的 text 字段，请连接 ASR 的 /asr 输出口。",
            "inputSchema": {
                "type": "object", "required": ["action"],
                "properties": {
                    "action": {"type": "string", "enum": ["start", "stop", "info"]},
                    "input_topic": {"type": "string", "description": "pose /poses/skeleton 骨架话题（sensor/pose2d）"},
                    "asr_topic": {"type": "string", "description": "范式 ASR 主识别结果话题，例如 /ubuntu/mic/audio/asr；可由画布连接自动确定"},
                },
                "x-action-params": {"start": {"params": ["input_topic", "asr_topic"]},
                                    "stop": {"params": []}, "info": {"params": []}},
                "x-resource": "base",
            },
            "topic_in": [{"format": "sensor/pose2d", "desc": "pose 人体骨架流（/poses/skeleton）"},
                         {"format": "data/json", "desc": "范式 ASR 主识别输出（/asr，text 字段）"}],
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
            try:
                topic, asr_topic = resolve_follow_topics(args)
            except ValueError as exc:
                return {"state": "error", "error": str(exc)}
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
                    self._voice_generation += 1
                    generation = self._voice_generation
                    voice_sub = node.create_subscription(
                        String, asr_topic,
                        lambda msg: self._on_voice_message(msg, generation), qos)
                    self._executor.add_node(node)
                except Exception as exc:
                    if "node" in locals():
                        node.destroy_node()
                    return {"state": "error", "error": f"无法初始化 Pose/语音订阅: {exc}"}
                self._sdk = sdk
                self._voice_sub = voice_sub
                self._voice_topic = asr_topic
                self._voice_last_source_at = None
                self._voice_paused = False
                self._voice_last_action = self._voice_last_at = None
                self._voice_last_received = None
                self._last_motion_at = 0.0
                self._command_until = self._next_send = 0.0
                self._stop_result = None
                self._cleanup_fault = None
                self._input_error = None
                self._source_resets = 0
                self._node = node
                self._publisher = publisher
                self._message_type = String
                self._topic = topic
                self._last_received = None
                self._last_source_stamp = None
                self._last_source_at = self._reset_stamp = None
                self._reset_frames = 0
                self._last_decision = self._controller.start()
                self._shutdown.clear()
                self._worker = threading.Thread(target=self._control_loop, daemon=True,
                                                name="g1_stationary_follow")
                self._worker.start()
            return {"state": "running", "input": topic, "asr_topic": asr_topic,
                    "topic_out": [{"topic": self._output, "format": "data/json"}]}
        if action == "stop":
            return self._stop()
        if action == "info":
            with self._lock:
                return {"state": "fault" if self._cleanup_fault else
                        "stopping" if self._cleanup_in_progress else
                        "running" if self._node is not None else "idle",
                        "input": self._topic,
                        "voice": self._voice_status(),
                        "cleanup_fault": self._cleanup_fault,
                        "input_error": self._input_error,
                        "source_resets": self._source_resets,
                        "stop_result": self._stop_result,
                        "topic_out": [{"topic": self._output, "format": "data/json"}],
                        "last_decision": dict(self._last_decision)}
        return None

    def _voice_status(self):
        return {"topic": self._voice_topic, "source": "phanthy_asr", "subscribed": self._voice_sub is not None,
                "paused": self._voice_paused,
                "last_action": self._voice_last_action,
                "last_received_monotonic": self._voice_last_received,
                "requires_robot_asr_service": False}

    def _on_voice_message(self, message, generation=None):
        # A short ROS callback. The existing sole motion worker sends
        # SetVelocity(0,0,0), preserving RPC serialization and error handling.
        action = parse_voice_command(getattr(message, "data", None))
        with self._lock:
            if (self._node is None or self._shutdown.is_set() or
                    self._cleanup_in_progress or self._cleanup_fault or
                    generation is not None and generation != self._voice_generation):
                return
            now = self._clock()
            self._voice_last_received = now
            if action is None:
                return
            try:
                payload = json.loads(message.data)
            except (ValueError, TypeError):
                payload = None
            if isinstance(payload, dict) and "asr_complete_ts" in payload:
                source_at = payload["asr_complete_ts"]
                if (self._voice_last_source_at is not None and
                        source_at <= self._voice_last_source_at):
                    return
                self._voice_last_source_at = source_at
            if (action == self._voice_last_action and self._voice_last_at is not None
                    and 0 <= now-self._voice_last_at < .6):
                return
            self._voice_last_action, self._voice_last_at = action, now
            if action == "stop":
                self._voice_paused = True
                self._last_decision = self._controller.stop("voice_stop")
            elif self._voice_paused:
                self._voice_paused = False
                self._last_received = None  # old Pose must never resume motion
                self._last_decision = self._controller.start()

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
                    # Restart recovery needs 2 s without an accepted frame AND
                    # three advancing, wall-time-valid frames below the old epoch.
                    if self._last_source_at is None or received_at-self._last_source_at < 2.0:
                        return
                    if self._reset_stamp is None or source_stamp <= self._reset_stamp:
                        self._reset_frames = 0
                    self._reset_stamp = source_stamp
                    self._reset_frames += 1
                    if self._reset_frames < 3:
                        return
                    self._last_decision = self._controller.pause("source_clock_reset")
                    self._source_resets += 1
                self._reset_stamp, self._reset_frames = None, 0
                self._last_source_stamp = source_stamp
                self._last_source_at = received_at
                self._last_decision = self._controller.ingest(frame)
                self._input_error = None
            except ValueError as exc:
                reason = str(exc) if not isinstance(exc, json.JSONDecodeError) else "invalid_pose_json"
                self._last_decision = self._controller.pause(reason)
                self._input_error = reason
                self._reset_stamp, self._reset_frames = None, 0
                return
            except (TypeError, KeyError, UnicodeDecodeError):
                self._last_decision = self._controller.pause("invalid_pose_structure")
                self._input_error = "invalid_pose_structure"
                return
            self._last_received = received_at

    def _publish(self, decision, result=None):
        if self._publisher is None:
            return
        payload = {"timestamp": time.time(), "decision": decision,
                   "motion_result": result, "motion_enabled": self._sdk is not None,
                   "voice": self._voice_status(),
                   "stop_result": self._stop_result, "input_error": self._input_error,
                   "cleanup_fault": self._cleanup_fault, "source_resets": self._source_resets}
        self._publisher.publish(self._message_type(data=json.dumps(payload, ensure_ascii=False)))

    COMMAND_S = .25
    REFRESH_S = .15
    LOOP_S = .05

    def _decision_now(self):
        with self._lock:
            if self._shutdown.is_set():
                return {"command": "stop_move", "reason": "manual_stop"}
            if self._voice_paused:
                return {"command": "stop_move", "reason": "voice_stop"}
            if self._last_received is None:
                return {"command": "none", "reason": "waiting_for_pose"}
            watchdog = self._controller.tick(self._clock()-self._last_received)
            if watchdog["command"] != "none":
                self._last_decision = watchdog
            return dict(self._last_decision)

    def _request_stop(self):
        if not self._owned:
            return None
        # Use the official primitive: StopMove discards its RPC return code.
        # A successful RPC still does not prove physical standstill.
        ret = self._sdk.SetVelocity(0., 0., 0., .1)
        self._stop_result = {"ret": ret, "physical_stop_confirmed": False}
        if ret != 0:
            raise RuntimeError("stop_rpc_failed:"+str(ret))
        self._owned = False
        self._command_until = max(self._command_until, self._clock()+.1)
        self._next_send = self._clock()+.1
        return self._stop_result

    def _fault(self, reason):
        with self._lock:
            self._last_decision = self._controller.stop(reason)

    def _control_step(self):
        decision = self._decision_now()
        if decision.get("command") != "move":
            return decision, self._request_stop()
        if self._clock() < self._next_send:
            return decision, {"status": "waiting_for_refresh"}
        if self._motion is None or self._sdk is None:
            self._fault("motion_unavailable")
            return self._decision_now(), self._request_stop()
        with self._base_lock:
            if self._shutdown.is_set():
                return self._decision_now(), self._request_stop()
            ready = self._admission() if self._admission else {"admitted": False}
            state = self._motion.get_state()
            # These queries may block. Re-read cancellation and latest input.
            decision = self._decision_now()
            if (decision.get("command") != "move" or ready.get("admitted") is not True
                    or state.get("base_available") is not True):
                if decision.get("command") == "move":
                    decision = {"command": "stop_move", "reason": "base_not_ready"}
                return decision, {"status": decision["reason"],
                                  "admission": ready, "base": state,
                                  "stop": self._request_stop()}
            sent_at = self._clock()
            # Track POSSIBLY accepted commands before RPC, including exceptions.
            self._owned = True
            self._last_motion_at = sent_at
            self._command_until = max(self._command_until, sent_at+self.COMMAND_S)
            self._next_send = sent_at+self.REFRESH_S
            # A held observation must not buy a full new .25 s command near its
            # deadline. Recomputed after admission queries, on every send.
            duration = min(self.COMMAND_S, decision.get("duration", self.COMMAND_S))
            if not _finite_number(duration) or duration <= 0:
                return {"command": "stop_move", "reason": "expired_command"}, self._request_stop()
            self._command_until = max(self._command_until, sent_at+duration)
            ret = self._sdk.SetVelocity(0., 0., decision["vyaw"], duration)
            # Conservatively include RPC latency in expiry bookkeeping.
            self._command_until = max(self._command_until, self._clock()+duration)
            if ret != 0:
                raise RuntimeError("motion_rpc_failed:"+str(ret))
            return decision, {"ret": ret, "interface": "LocoClient.SetVelocity"}

    def _control_loop(self):
        try:
            while not self._shutdown.wait(self.LOOP_S):
                decision, result = self._control_step()
                self._publish(decision, result)
        except Exception as exc:
            # Timeout is an unknown outcome: no automatic movement retry.
            self._fault("motion_or_worker_error:"+str(exc))
            self._cleanup_fault = "worker_exited_after_error:"+str(exc)
        finally:
            try:
                self._request_stop()
            except Exception as exc:
                self._cleanup_fault = "stop_outcome_unknown:"+str(exc)
                self._stop_result = {"error": str(exc), "physical_stop_confirmed": False}
            try:
                self._publish(self._decision_now(), self._stop_result)
            except Exception:
                pass

    def _finish_cleanup(self, worker):
        if not self._cleanup_runner_lock.acquire(blocking=False):
            return {"state": "stopping", "base_locked": True}
        try:
            return self._cleanup_once(worker)
        finally:
            self._cleanup_runner_lock.release()

    def _cleanup_once(self, worker):
        if worker is not None and worker is not threading.current_thread():
            worker.join(timeout=3.5)
        if worker is not None and worker.is_alive():
            # Do not falsely release ownership while an old RPC can still return.
            # No unbounded cleanup thread. A later stop retries this check.
            self._cleanup_fault = "worker_stuck_restart_driver_required"
            return {"state": "fault", "error": self._cleanup_fault,
                    "base_locked": True}
        if self._cleanup_fault and self._owned:
            return {"state": "fault", "error": self._cleanup_fault,
                    "base_locked": True}
        remaining = self._command_until-self._clock()
        if remaining > 0:
            time.sleep(min(remaining, self.COMMAND_S+.1))
        node = self._retired_node
        try:
            if node is not None:
                self._executor.remove_node(node)
                node.destroy_node()
        except Exception as exc:
            self._cleanup_fault = "node_cleanup_failed:"+str(exc)
            return {"state": "fault", "error": self._cleanup_fault, "base_locked": True}
        with self._lock:
            self._retired_node = None
            self._voice_sub = None
            self._voice_topic = ""
            self._publisher = self._message_type = None
            self._worker = None
            self._cleanup_in_progress = False
            self._cleanup_fault = None
        return {"state": "idle", "stop_result": self._stop_result}

    def _stop(self):
        with self._lock:
            if self._cleanup_in_progress:
                worker = self._worker
                if worker is not None and worker.is_alive():
                    return {"state": "fault" if self._cleanup_fault else "stopping",
                            "error": self._cleanup_fault, "base_locked": True}
            else:
                self._voice_generation += 1
                self._cleanup_in_progress = True
                self._retired_node, self._node = self._node, None
                self._topic = ""
                self._shutdown.set()
                self._last_decision = self._controller.stop()
                worker = self._worker
        # The sole motion worker sends the stop, so it cannot race a new move.
        if worker is not None and worker.is_alive():
            threading.Thread(target=self._finish_cleanup, args=(worker,), daemon=True,
                             name="g1_follow_cleanup").start()
            return {"state": "stopping", "base_locked": True}
        return self._finish_cleanup(worker)
