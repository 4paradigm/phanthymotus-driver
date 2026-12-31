"""Cross-driver card contracts and documented ROSA behavior adapters."""
from copy import deepcopy
import hashlib
import json
from pathlib import Path
import math
import threading
import time
import xml.etree.ElementTree as ET
from uuid import uuid4

from common.odom import MAX_CLOCK_SKEW_MS, build_interface, build_sample, is_fresh, resolve_stamp_ms
from telemetry import MS, ODOM_AGE_MS, display_fields, planar_yaw, source_timing
from joint_contract import model_path, lift_identity
from common.vendor_runtime import action_schema, tool
from device import (_JsonSensorPlugin, WorkerClient, WorkerError, _finite_number,
                    _require_confirmation, _motion_schema, _acp_notify)


class ModelPlugin:
    PREFIX = "model"

    def __init__(self, config):
        self.path = model_path(config)
        self.urdf = None
        self.joint_names = set()
        self.joint_types = {}
        self.joint_indices = {}
        self.sha256 = None
        self.error = "official_urdf_not_supplied; configure plugins.model.urdf_path"
        if self.path:
            try:
                source = Path(self.path).read_text(encoding="utf-8")
                robot = ET.fromstring(source)
                if robot.tag != "robot":
                    raise ValueError("URDF root must be robot")
                self.joint_names = {j.attrib["name"] for j in robot.findall("joint")}
                if not self.joint_names:
                    raise ValueError("URDF has no joints")
                self.joint_types = {j.attrib["name"]: j.attrib.get("type", "unknown") for j in robot.findall("joint")}
                self.joint_indices = {j.attrib["name"]:i for i,j in enumerate(robot.findall("joint"))}
                self.sha256 = hashlib.sha256(source.encode()).hexdigest()
                self.urdf, self.error = source, ""
            except (OSError, ValueError, ET.ParseError) as exc:
                self.error = str(exc)

    def get_tool(self):
        return tool("model", "resource", "Cruzr Y1 实际 URDF 模型；由部署配置提供，不使用其他机器人的模型。")

    def start(self):
        pass

    def stop(self):
        pass

    def dispatch(self, action, args):
        if action == "start":
            return {"state": "ready"}
        if action == "stop":
            return {"state": "idle"}
        if self.urdf is None:
            return {"state": "unavailable", "available": False, "error": self.error}
        # Keep the model and live joint values in the same URDF coordinates.
        # Core renders prismatic displacement and fixed-axis RPY directly.
        return {'urdf': self.urdf, 'model_sha256': self.sha256,
                'source_model_sha256': self.sha256, 'source': self.path,
                'lift_joint_mapping': lift_identity()}


class LocoStatePlugin(_JsonSensorPlugin):
    PREFIX = "loco_state"
    DESCRIPTION = "Cruzr Y1 当前位姿展示 + Navi motus.odom/1 里程计；明确区分 map 定位与 odom。"
    FORMAT = "state/odom"

    def __init__(self, config, namespace, worker, ros2):
        super().__init__(config, namespace, worker, ros2)
        # Y1 030's factory ROS /odom linear velocity follows the odom axes
        # despite child_frame_id=base_link. Firmware reporting body twist
        # must select "body" explicitly. Non-ROS sources already use body axes.
        self._ros_twist_frame = config.get("ros_twist_frame", "odom")
        if self._ros_twist_frame not in ("body", "odom"):
            raise ValueError("loco_state.ros_twist_frame must be body or odom")
        self._topic = f"/{namespace}/state/odom"
        # Discovery can precede the first observation. Keep the clock policy
        # stable and identify the actual source on each sample and snapshot.
        self._odom_contract = build_interface(
            provides=["vx", "vy", "wz"], rate_hz=self._hz, pose_drift="unbounded",
            timing={"stamp_source": "received"})
        self._odom_contract["topic"] = self._topic
        self._odom_contract["slam_pose"] = {"available": True, "profile": "motus_slam/1"}
        self._odom_contract["vendor"] = {"stamp_policy": {
            "preferred": "robot", "fallback": "received", "max_skew_ms": MAX_CLOCK_SKEW_MS,
            "unverified_ros": "source_or_relative_delay", "max_age_ms": ODOM_AGE_MS}}
        self._display_topic = f"/{namespace}/loco/state"
        self._display_publisher = None
        self._source_stamp = object()
        self._segment_id = f"cruzr_y1_odom_{uuid4().hex[:12]}"
        self._last_slam_stamp_ns = None
        self._last_slam_frames = None
        self._chassis_at=float("-inf")
        self._chassis_status={}
        self._chassis_error=None

    def start(self):
        self._segment_id = f"cruzr_y1_odom_{uuid4().hex[:12]}"
        self._last_slam_stamp_ns = None
        self._last_slam_frames = None
        return super().start()

    def _input_metadata(self):
        return {
            self._topic: {
                "schema": "motus.slam_input/1",
                "topic": self._topic,
                "format": "state/odom",
                "frame_id": "odom",
                "child_frame_id": "base_link",
                "clock_id": "host_realtime",
            }
        }

    def _topics(self):
        return [{"topic": self._display_topic, "format": "data/json",
                 "desc": "当前位姿、朝向和速度；标明定位来源与坐标系"},
                {"topic": self._topic, "format": "state/odom",
                 "desc": "Navi 速度反馈与 SLAM 里程计，motus.odom/1 (motus_slam/1)，body SI 单位"}]

    def get_tool(self):
        out = super().get_tool()
        out["topic_out"] = self._topics()
        out["odom_interface"] = self._odom_interface(self._last.get("vendor") or {})
        out["input_metadata"] = self._input_metadata()
        return out

    def _odom_interface(self, vendor):
        declaration = deepcopy(self._odom_contract)
        if "stamp_source" in vendor:
            declaration["timing"]["stamp_source"] = vendor["stamp_source"]
        return declaration

    def _ensure_ros(self):
        super()._ensure_ros()
        if self._display_publisher is None:
            from std_msgs.msg import String
            self._display_publisher = self._node.create_publisher(String, self._display_topic, 1)

    def _body_twist(self, raw):
        twist = (raw.get("twist") or {}).get("twist") or {}
        linear, angular = twist.get("linear") or {}, twist.get("angular") or {}

        def finite(value):
            return value if type(value) in (int, float) and math.isfinite(value) else None

        vx, vy, wz = finite(linear.get("x")), finite(linear.get("y")), finite(angular.get("z"))
        source_frame = self._ros_twist_frame if raw.get("source") == "ros-adapter" else "body"
        yaw = None
        if source_frame == "odom":
            if ((raw.get("header") or {}).get("frame_id") != "odom" or
                    raw.get("child_frame_id") != "base_link"):
                raise ValueError("odom_unexpected_frames")
            # Only the orientation from this exact wheel sample transforms its
            # velocity. The asynchronous SLAM pose may have a different origin.
            pose = (raw.get("pose") or {}).get("pose") or {}
            yaw = planar_yaw(pose.get("orientation"))
            if yaw is None:
                raise ValueError("odom_invalid_orientation")
            if vx is None or vy is None:
                raise ValueError("odom_incomplete_planar_velocity")
            c, s = math.cos(yaw), math.sin(yaw)
            vx, vy = c*vx + s*vy, -s*vx + c*vy
        return [vx, vy, None, None, None, wz], {
            "input_frame": source_frame, "output_frame": "body", "odom_yaw_used_rad": yaw}

    @staticmethod
    def _slam_pose(raw, stamp_ms):
        """Normalize ROS PoseWithCovariance into motus_slam/1 pose dict."""
        raw_pose = raw.get("pose")
        if not isinstance(raw_pose, dict):
            return None
        inner = raw_pose.get("pose") if isinstance(raw_pose.get("pose"), dict) else raw_pose
        pos = inner.get("position")
        ori = inner.get("orientation")
        if not isinstance(pos, dict) or not isinstance(ori, dict):
            return None
        try:
            x = float(pos["x"])
            y = float(pos["y"])
            z = float(pos.get("z", 0.0))
            qx = float(ori["x"])
            qy = float(ori["y"])
            qz = float(ori["z"])
            qw = float(ori["w"])
        except (KeyError, TypeError, ValueError):
            return None
        if not all(math.isfinite(v) for v in (x, y, z, qx, qy, qz, qw)):
            return None
        norm = math.hypot(qx, qy, qz, qw)
        if norm <= 0.0:
            return None
        cov = raw_pose.get("covariance")
        if (isinstance(cov, (list, tuple)) and len(cov) == 36
                and all(type(v) in (int, float) and math.isfinite(v) for v in cov)):
            cov = [float(v) for v in cov]
        else:
            cov = None
        frame_id = (raw.get("header") or {}).get("frame_id") or raw.get("frame_id") or "odom"
        child_frame_id = raw.get("child_frame_id") or "base_link"
        return {
            "frame_id": frame_id,
            "child_frame_id": child_frame_id,
            "stamp_ms": stamp_ms,
            "position": [x, y, z],
            "quaternion": [qx / norm, qy / norm, qz / norm, qw / norm],
            "covariance": cov,
        }

    def _read(self):
        # Only the preview needs chassis status. Finish its occasional slow
        # RPC before fetching the latest wheel sample from the ROS reader.
        if time.monotonic() - self._chassis_at >= .5:
            try:
                self._chassis_status = self._worker.call("chassis.status")
                self._chassis_error = None
            except Exception as exc:
                self._chassis_status = {}
                self._chassis_error = type(exc).__name__
            self._chassis_at = time.monotonic()
        raw = self._worker.call("chassis.odometry")
        stamp = raw.get("timestamp")
        if stamp is not None and stamp == self._source_stamp:
            return None
        if stamp is not None:
            self._source_stamp = stamp
        values, conversion = self._body_twist(raw)
        # A cached ROS sample must carry its original reader receipt. Older
        # synchronous (non-caching) adapters may only have read-completion time.
        ros_sample = raw.get('source') == 'ros-adapter'
        if ros_sample and not isinstance(raw.get('timing'), dict):
            raise ValueError('odom_reader_receipt_missing')
        timing = source_timing(raw)
        receipt_ns, source_ns = timing.get('receipt_stamp_ns'), timing.get('source_stamp_ns')
        if type(receipt_ns) is not int or receipt_ns <= 0:
            raise ValueError('odom_reader_receipt_invalid')
        source_ms = source_ns // MS if type(source_ns) is int and source_ns > 0 else None
        stamp_ms, provenance = resolve_stamp_ms(vendor_ms=source_ms, received_ms=receipt_ns // MS)
        stamp_ns = stamp_ms * MS
        slam_stamp_source = "receipt_estimated"
        if ros_sample:
            if source_ms is None:
                raise ValueError('odom_source_stamp_missing')
            if provenance['stamp_source'] == 'robot':
                if not 0 <= receipt_ns - source_ns <= ODOM_AGE_MS * MS:
                    raise ValueError('odom_stale_or_future')
                stamp_ns = source_ns
                slam_stamp_source = "measurement"
            else:
                # A known measurement may not fall back to a newer host receipt.
                # For disjoint clocks use the reader's paired, host-based estimate.
                mapping = timing.get('clock_mapping')
                if not isinstance(mapping, dict):
                    raise ValueError('odom_clock_unavailable')
                if mapping.get('verified') is True:
                    raise ValueError('odom_stale_or_future')
                delay = mapping.get('extra_delay_ns')
                if (mapping.get('method') != 'ros_relative_delay'
                        or mapping.get('reference') not in ('pose', 'scan')
                        or timing.get('receipt_monotonic_s') is None or type(delay) is not int
                        or delay < 0 or type(mapping.get('offset_ns')) is not int
                        or source_ns + mapping['offset_ns'] != receipt_ns - delay):
                    raise ValueError(mapping.get('error') or 'odom_clock_unavailable')
                if delay > ODOM_AGE_MS * MS:
                    raise ValueError('odom_stale_or_future')
                stamp_ns = receipt_ns - delay
                stamp_ms = stamp_ns // MS
                provenance['stamp_reason'] = 'first reader receipt minus estimated ROS queue delay'
        slam_pose = self._slam_pose(raw, stamp_ms)
        if slam_pose is not None:
            frames = (slam_pose["frame_id"], slam_pose["child_frame_id"])
            if ((self._last_slam_frames is not None and frames != self._last_slam_frames)
                    or (self._last_slam_stamp_ns is not None and stamp_ns <= self._last_slam_stamp_ns)):
                self._segment_id = f"cruzr_y1_odom_{uuid4().hex[:12]}"
            self._last_slam_frames = frames
            self._last_slam_stamp_ns = stamp_ns
        motus_slam = {
            "status": "tracking" if slam_pose is not None else "lost",
            "stamp_source": slam_stamp_source if slam_pose is not None else "unknown",
            "segment_id": self._segment_id,
            "clock_id": "host_realtime",
            "stamp_ns": stamp_ns,
            "pose_reference": "body",
            "pose_source": "chassis_odometry",
            "pose_kind": "measured",
            "planar": True,
        }
        sample = build_sample(stamp_ms=stamp_ms, twist=values, pose=slam_pose,
                              vendor={**raw, 'timing': timing, **provenance,
                                      "twist_conversion": conversion,
                                      "motus_slam": motus_slam})
        sample["motion_model"] = "planar"
        # A separately received map pose may be absent/stale. Never relabel wheel
        # odometry as localization or inject map-frame position into body twist.
        localization = raw.get("localization") or {}
        localized = localization.get("source_state") == "running"
        pose = localization.get("pose") if localized else (raw.get("pose") or {}).get("pose")
        header = localization.get("header", {}) if localized else raw.get("header", {})
        frame = header.get("frame_id") or raw.get("frame_id") or "odom"
        position = (pose or {}).get("position")
        orientation = (pose or {}).get("orientation")
        yaw = planar_yaw(orientation)
        pose_timing = source_timing(localization) if localized else timing
        self._check_odom_age(sample)
        self._display = {"timestamp_ms": pose_timing['stamp_ns'] // 1_000_000,
                         "timing": pose_timing, "odom_timing": timing, "frame_id": frame,
                         "pose_source": "slam" if localized else "odometry",
                         "localization_state": localization.get("source_state", "unavailable"),
                         "twist_conversion": conversion,
                         "odom_stamp_source": provenance["stamp_source"],
                         "position": position, "orientation": orientation,
                         "yaw_rad": yaw, "velocity_body_mps": {"x": values[0], "y": values[1]},
                         "yaw_rate_rad_s": values[5]}
        self._display.update(chassis_available=bool(self._chassis_status),chassis_error=self._chassis_error,
                             **{'chassis_'+k:v for k,v in self._chassis_status.items()})
        return sample

    @staticmethod
    def _check_odom_age(sample):
        timing = sample['vendor']['timing']
        first = timing.get('receipt_monotonic_s')
        now_ms = time.time_ns() // MS
        receipt_ms = timing['receipt_stamp_ns'] // MS
        spent = max(0, receipt_ms - sample['stamp_ms'])
        if (not is_fresh(sample, now_ms, ODOM_AGE_MS)
                or not 0 <= now_ms - receipt_ms <= ODOM_AGE_MS
                or (first is not None and not 0 <= time.monotonic() - first <= (ODOM_AGE_MS - spent) / 1000)):
            raise ValueError('odom_stale_or_future')

    def _publish_payload(self, payload):
        message = super()._make_message(payload)
        self._check_odom_age(payload)
        self._publisher.publish(message)
        if self._display_publisher is not None:
            self._display_publisher.publish(super()._make_message(display_fields(self._display)))

    def _state(self):
        out = super()._state()
        out["topic_out"] = self._topics()
        out["display"] = getattr(self, "_display", {})
        vendor = out['latest'].get('vendor') or {}
        out['ros_twist_frame'] = self._ros_twist_frame
        out['twist_conversion'] = vendor.get('twist_conversion')
        out['source_timing'] = vendor.get('timing') or {}
        if out["state"] == "running" and out["latest"]:
            first = out["source_timing"].get("receipt_monotonic_s")
            if first is not None:
                out["age_s"] = time.monotonic() - first
            try:
                self._check_odom_age(out["latest"])
            except ValueError as exc:
                out.update(state="stale", message=str(exc))
        out['odom_clock'] = {key: vendor.get(key) for key in ('stamp_source', 'stamp_reason')}
        out['odom_clock'].update({key: out['source_timing'].get(key)
                                  for key in ('clock_status', 'stamp_skew_ms', 'clock_mapping')})
        out["odom_interface"] = self._odom_interface(vendor)
        out["input_metadata"] = self._input_metadata()
        return out


class MotionGate:
    """Ownership is retained after uncertain physical outcomes until explicit stop."""
    def __init__(self):
        self.lock = threading.RLock()
        self.owner = None
        self._servo_owner = self._pause_servo = self._handover = None

    def bind_servo(self, owner, pause):
        """Only the single continuous velocity card may volunteer to yield."""
        with self.lock:
            if self._pause_servo is not None:
                raise ValueError('base_servo_already_bound')
            self._servo_owner, self._pause_servo = owner, pause

    def claim(self, owner):
        with self.lock:
            if self._handover is not None:
                raise ValueError('base_handover_pending:' + self._handover)
            if self.owner is not None:
                raise ValueError("base_busy:" + self.owner)
            self.owner = owner

    def claim_explicit(self, owner, reason):
        """Call only after validating the requested motion and its confirmation."""
        with self.lock:
            if self.owner is None or self.owner != self._servo_owner or self._handover is not None:
                return self.claim(owner)
            # Reserve the gap between release and takeover, including against
            # a concurrent resume. Never hold the gate lock across a stop RPC.
            self._handover = owner
        try:
            try:
                confirmed = self._pause_servo(reason)
            except Exception as exc:
                raise ValueError('base_servo_stop_unconfirmed') from exc
            with self.lock:
                if confirmed is not True or self.owner is not None:
                    raise ValueError('base_servo_stop_unconfirmed')
                self.owner = owner
        finally:
            with self.lock:
                self._handover = None

    def release(self, owner):
        with self.lock:
            if self.owner == owner:
                self.owner = None


class BaseDrivePlugin:
    def __init__(self, config, worker, gate, notify=None):
        self._worker = (WorkerClient(worker.base_url, timeout_s=1., transport=worker._transport if worker._transport != worker._http_transport else None)
                        if isinstance(worker, WorkerClient) else worker)
        self._io_lock = threading.Lock()
        self._max_linear = float(config.get("max_linear_speed_mps", 0.8))
        self._max_angular = float(config.get("max_angular_speed_rad_s", 1.0))
        self._watchdog_ms = int(config.get("watchdog_ms", 100))
        for key, value in (("max_linear_speed_mps", self._max_linear),
                           ("max_angular_speed_rad_s", self._max_angular)):
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f"{key} must be positive")
        if not 20 <= self._watchdog_ms <= 1000:
            raise ValueError("watchdog_ms must be between 20 and 1000")
        self.gate = gate
        self.notify = notify or _acp_notify
        self._active = None
        self._lock = threading.RLock()

    def get_tool(self):
        angular = math.degrees(self._max_angular)
        props = {
            'vx':{'type':'number','minimum':-self._max_linear,'maximum':self._max_linear,'default':0,
                  'description':f'本体前向速度，m/s；平移合速度 <= {self._max_linear:g}。'},
            'vy':{'type':'number','minimum':-self._max_linear,'maximum':self._max_linear,'default':0,
                  'description':f'本体左向速度，m/s；平移合速度 <= {self._max_linear:g}。'},
            'vyaw':{'type':'number','minimum':-angular,'maximum':angular,'default':0,
                    'description':f'逆时针角速度，deg/s；范围 ±{angular:.4f}。'},
            'duration':{'type':'number','minimum':-1,'maximum':10,
                        'description':'运动时长，秒；0.1–10，或 -1 持续至 stop_move。'},
            'x':{'type':'number','description':'相对机身 X 位移，米；合位移 <= 5m。'},
            'y':{'type':'number','description':'相对机身 Y 位移，米；合位移 <= 5m。'},
            'yaw':{'type':'number','description':'相对偏航转角，度；范围 [-180,180]，正值逆时针。'},
            'speed':{'type':'string','enum':['low','medium','high'],'default':'low',
                     'description':f'low/medium/high：限速的30%/60%/100%；最高{self._max_linear:g}m/s、{angular:.2f}deg/s。'}}
        schema = action_schema({
            'start':([], '就绪，不发运动指令。'), 'stop':([], '停止本卡运动。'), 'info':([], '读取底盘状态与限速。'),
            'move':(['vx','vy','vyaw','duration'], '本体速度运动，0.1–10秒或-1持续至stop_move；无避障。'),
            'move_relative':(['x','y','yaw','speed'], '按里程计反馈完成相对机身位移/角度，米/度；无避障。'),
            'stop_move':([], '取消本卡运动并等待停车反馈，不制动其他卡片导航。')}, props)
        _motion_schema(schema, ('move', 'move_relative'))
        schema.update({'x-resource':'base','x-is-dangerous':True,
                       'x-completion':{'actions':['move','move_relative'],'timeout':180},
                       'x-hooks':{'on_interrupt_motion':{'action':'stop_move'},'on_interrupt_all':{'action':'stop_move'}}})
        return tool('base_drive','actuator','Y1全向底盘；角度制，速度/相对位移接口与Kuavo 5-W一致，无避障。',schema)

    def _release_motion(self, ident):
        with self._io_lock:
            self.gate.release(ident)

    def _stop_hardware(self, owner):
        # Serialize with drive, but never block lifecycle cancellation on I/O.
        # _drive takes _io_lock then _lock while this path holds _lock and wants
        # _io_lock, so the timeout is what prevents a deadlock, not a tuning
        # knob: on contention stop reports itself unconfirmed and keeps
        # ownership rather than waiting.
        if not self._io_lock.acquire(timeout=.15):
            raise WorkerError('base_io_busy_stop_unconfirmed')
        try:
            with self.gate.lock:
                if self.gate.owner != owner:
                    raise WorkerError('base_ownership_changed')
            result = self._worker.call('chassis.stop', if_driver_owned=True)
            return result, self._worker.call('chassis.status').get('moving') is False
        finally:
            self._io_lock.release()

    def _drive(self, ident, cancelled, velocity):
        with self._io_lock:
            with self._lock:
                if cancelled.is_set() or self._active is None or self._active[0] != ident:
                    return
            self._worker.call('chassis.drive', **velocity, watchdog_ms=self._watchdog_ms,
                              expires_wall_ms=int(time.time()*1000)+self._watchdog_ms)

    def _stop_action(self, action):
        with self._lock:
            with self.gate.lock:
                owner = self.gate.owner
                if not (owner and owner.startswith('cruzr_move_') and
                        (self._active is None or self._active[0] == owner)):
                    return {'state': 'idle'}
                if self._active:
                    self._active[1].set()
        try:
            result, stationary = self._stop_hardware(owner)
        except Exception as exc:
            return {'state': 'error', 'error': str(exc), 'action_id': owner,
                    'physical_state': 'unknown', 'terminal_confirmed': False}
        with self._lock:
            release = stationary and self._active is None
        if release:
            self._release_motion(owner)
        return {**result, 'state': 'idle' if action == 'stop' else 'stopped',
                'action_id': owner, 'terminal_confirmed': stationary,
                'physical_state': 'stopped' if stationary else 'stopping'}

    def dispatch(self, action, args):
        if action in ('stop', 'stop_move'):
            return self._stop_action(action)
        if action == 'info':
            # Three vendor RPCs must not hold the lock stop_move needs; nothing
            # here reads mutable state, so the lock buys nothing either.
            try:
                return {'state': 'ready', 'worker': self._worker.health(),
                        'chassis': self._worker.call('chassis.info'),
                        'limits': {'max_linear_speed_mps': self._max_linear,
                                   'max_angular_speed_deg_s': math.degrees(self._max_angular),
                                   'watchdog_ms': self._watchdog_ms}}
            except (ValueError, WorkerError) as exc:
                return {'state': 'error', 'error': str(exc)}
        with self._lock:
            try:
                if action in ("move", "move_relative"):
                    _require_confirmation(args)
                if action == "move":
                    duration = _finite_number(args.get("duration"), "duration")
                    if duration != -1 and not .1 <= duration <= 10:
                        raise ValueError("duration must be -1 or in [0.1,10] seconds")
                    velocity = {k: _finite_number(args.get(k,0), k) for k in ("vx", "vy")}
                    yaw_deg_s = _finite_number(args.get("vyaw",0), "vyaw")
                    if abs(yaw_deg_s) > math.degrees(self._max_angular):
                        raise ValueError("vyaw exceeds configured driver cap (deg/s)")
                    velocity["wz"] = math.radians(yaw_deg_s)
                    if math.hypot(velocity["vx"],velocity["vy"]) > self._max_linear + 1e-9 or abs(velocity["wz"]) > self._max_angular + 1e-9:
                        raise ValueError("velocity exceeds configured driver cap")
                    ident, cancelled = "cruzr_move_" + uuid4().hex, threading.Event()
                    self.gate.claim_explicit(ident, 'base_drive.move')
                    self._active = (ident, cancelled)
                    threading.Thread(target=self._move, args=(ident, cancelled, duration, velocity), daemon=True).start()
                    return {"state": "moving", "action_id": ident}
                if action == 'move_relative':
                    x,y,yaw = [_finite_number(args.get(k),k) for k in ('x','y','yaw')]
                    if math.hypot(x,y)>5 or abs(yaw)>180:
                        raise ValueError('relative_target_exceeds_5m_or_180deg')
                    speed=args.get('speed','low')
                    if speed not in ('low','medium','high'):
                        raise ValueError('invalid_speed_preset')
                    ident,cancelled='cruzr_move_'+uuid4().hex,threading.Event()
                    self.gate.claim_explicit(ident, 'base_drive.move_relative')
                    # The origin must be measured after the previous owner stopped.
                    try:
                        self._relative_frame=None
                        px,py,pa=self._odom_pose()
                    except Exception:
                        self.gate.release(ident)
                        raise
                    target=(px+math.cos(pa)*x-math.sin(pa)*y,py+math.sin(pa)*x+math.cos(pa)*y,pa+math.radians(yaw))
                    self._active=(ident,cancelled)
                    threading.Thread(target=self._relative,args=(ident,cancelled,target,speed),daemon=True).start()
                    return {'state':'moving','action_id':ident}
                if action == 'start':
                    return {'state': 'ready'}
                return {'state': 'error', 'error': 'unknown_action:' + action}
            except (ValueError, WorkerError) as exc:
                return {"state": "error", "error": str(exc)}

    def _move(self, ident, cancelled, duration, velocity):
        status, result = "completed", {}
        try:
            deadline = float("inf") if duration == -1 else time.monotonic() + duration
            while not cancelled.is_set() and time.monotonic() < deadline:
                self._drive(ident, cancelled, velocity)
                cancelled.wait(min(self._watchdog_ms / 3000.0, max(0, deadline-time.monotonic())))
            self._stop_hardware(ident)
            stationary_deadline = time.monotonic() + 5
            while self._worker.call("chassis.status").get("moving") is not False:
                if time.monotonic() >= stationary_deadline:
                    raise WorkerError("stop_not_confirmed")
                time.sleep(0.05)
            status = "cancelled" if cancelled.is_set() else "completed"
            self._release_motion(ident)
        except Exception as exc:
            status, result = "error", {"error": str(exc), "physical_outcome": "unknown"}
            try:
                self._stop_hardware(ident)
            except Exception:
                pass
        finally:
            with self._lock:
                if self._active and self._active[0] == ident:
                    self._active = None
            self.notify(ident, status, result, "base_drive")

    def start(self):
        return {'state': 'idle'}

    def stop(self):
        return self.dispatch("stop", {})

    def _odom_pose(self):
        raw=self._worker.call('chassis.odometry')
        frame=(raw.get('header') or {}).get('frame_id') or raw.get('frame_id')
        if not isinstance(frame,str) or not frame:
            raise ValueError('odometry_frame_required')
        previous=getattr(self,'_relative_frame',None)
        if previous is not None and previous != frame:
            raise ValueError('odometry_frame_changed')
        self._relative_frame=frame
        pose=(raw.get('pose') or {}).get('pose') or {}
        p,q=pose.get('position') or {},pose.get('orientation') or {}
        x,y=[_finite_number(p.get(k),k) for k in ('x','y')]
        qx,qy,qz,qw=[_finite_number(q.get(k),k) for k in ('x','y','z','w')]
        if abs(qx*qx+qy*qy+qz*qz+qw*qw-1)>.05:
            raise ValueError('invalid_odometry_orientation')
        return x,y,math.atan2(2*(qw*qz+qx*qy),1-2*(qy*qy+qz*qz))

    def _relative(self,ident,cancelled,target,speed):
        fraction={'low':.3,'medium':.6,'high':1.}[speed]
        linear,angular=self._max_linear*fraction,self._max_angular*fraction
        status,result='error',{}
        try:
            deadline=time.monotonic()+120
            stable_since=None
            best_distance=float('inf')
            last_progress=time.monotonic()
            while not cancelled.is_set():
                x,y,yaw=self._odom_pose()
                dx,dy=target[0]-x,target[1]-y
                angle=math.atan2(math.sin(target[2]-yaw),math.cos(target[2]-yaw))
                distance=math.hypot(dx,dy)+abs(angle)*.2
                if distance < best_distance-.005:
                    best_distance=distance
                    last_progress=time.monotonic()
                if time.monotonic()-last_progress>8:
                    raise TimeoutError('relative_move_stalled')
                if math.hypot(dx,dy)<=.02 and abs(angle)<=math.radians(1):
                    stable_since=stable_since or time.monotonic()
                    velocity={'vx':0.,'vy':0.,'wz':0.}
                    if time.monotonic()-stable_since>=.5:
                        break
                else:
                    stable_since=None
                    scale=min(1.,linear/max(math.hypot(dx,dy),1e-9))
                    wx,wy=dx*scale,dy*scale
                    velocity={'vx':math.cos(yaw)*wx+math.sin(yaw)*wy,
                              'vy':-math.sin(yaw)*wx+math.cos(yaw)*wy,
                              'wz':max(-angular,min(angular,angle))}
                if time.monotonic()>deadline:
                    raise TimeoutError('relative_move_timeout')
                self._drive(ident, cancelled, velocity)
                cancelled.wait(self._watchdog_ms/3000.)
            self._stop_hardware(ident)
            until=time.monotonic()+5
            while self._worker.call('chassis.status').get('moving') is not False:
                if time.monotonic()>until:
                    raise RuntimeError('stop_not_confirmed')
                time.sleep(.05)
            status='cancelled' if cancelled.is_set() else 'completed'
            result={'target':{'x_m':target[0],'y_m':target[1],'yaw_deg':math.degrees(target[2])}}
            self._release_motion(ident)
        except Exception as exc:
            result={'error':str(exc),'physical_outcome':'unknown'}
            try:self._stop_hardware(ident)
            except Exception:pass
        finally:
            with self._lock:
                if self._active and self._active[0] == ident:
                    self._active=None
            self.notify(ident,status,result,'base_drive')


class BuiltinSkillPlugin:
    """Internal workflow runner for navigation, localization and factory presets."""
    def __init__(self, config, worker, name, skill, gate=None, notify=None, *,
                 allow_servo_handover=False):
        self.config, self.worker = config, worker
        self.name, self.skill = name, skill
        self.gate, self.notify = gate, notify or _acp_notify
        # Only the workflow constructor may opt in. Canvas arguments cannot grant ownership.
        self._allow_servo_handover = allow_servo_handover is True
        self.lock = threading.RLock()
        self.active, self.latest = None, None
        self.cancel_requested = threading.Event()
        self.started = False

    def _action_name(self):
        return "move_to" if self.skill == "Navigation" else "localize"


    def start(self):
        return self.dispatch("start", {})

    def stop(self):
        return self.dispatch("stop", {})

    def _instruction(self, args):
        if self.skill == "Localization":
            return {}
        x, y, yaw = [_finite_number(args.get(k), k) for k in ("x", "y", "yaw")]
        speed = _finite_number(args.get("speed", 0.1), "speed")
        if not 0 < speed <= float(self.config.get("max_speed_mps", 0.1)):
            raise ValueError("navigation speed exceeds driver cap")
        instruction = {"operation": "navigateTo", "destination": {"position": {"x": x, "y": y}, "rotation": yaw},
                       "linearSpeed": speed, "ignoreCollision": False}
        if args.get("map_uuid"):
            instruction["mapUuid"] = args["map_uuid"]
        return instruction

    def dispatch(self, action, args):
        if action in ("stop", "cancel"):
            with self.lock:
                self.cancel_requested.set()
                active, started = self.active, self.started
            if not active:
                return {"state": "idle"}
            if started:
                try:
                    out = self.worker.call("skills.stop", action_id=active)
                except WorkerError as exc:
                    return {"state": "error", "error": str(exc),
                            "action_id": active, "physical_state": "unknown",
                            "terminal_confirmed": False}
                if action == "cancel":
                    return out
            elif action == "cancel":
                return {"state": "cancelling"}
            return {"state": "idle", "action_id": active,
                    "physical_state": "cancelling", "terminal_confirmed": False}
        if action == "action_status":
            with self.lock:
                active, latest = self.active, self.latest
            if not active:
                return latest or {"state": "idle"}
            try:
                out = self.worker.call("skills.status", action_id=active)
            except WorkerError as exc:
                return {"state": "error", "error": str(exc)}
            with self.lock:
                if out.get("state") in ("succeeded", "failed", "stopped") and self.active == active:
                    if self.gate:
                        self.gate.release(active)
                    self.active = None
                self.latest = out
            return out
        with self.lock:
            try:
                if action == "start":
                    return {"state": "ready"}
                if action == "info":
                    return {"state": "running" if self.active else "idle", "active": self.active, "latest": self.latest}
                expected = self._action_name()
                if action != expected:
                    return {"state": "error", "error": "unknown action:" + action}
                _require_confirmation(args)
                instruction = self._instruction(args)
                if self.active:
                    raise ValueError("skill_action_active")
                ident = f"cruzr_{self.name}_{uuid4().hex}"
                if self.gate:
                    if self._allow_servo_handover:
                        self.gate.claim_explicit(ident, self.name + '.' + action)
                    else:
                        self.gate.claim(ident)
                self.cancel_requested = threading.Event()
                self.started = False
                self.active = ident
                threading.Thread(target=self._run, args=(ident, instruction), daemon=True).start()
                return {"state": "running", "action_id": ident}
            except (ValueError, WorkerError) as exc:
                return {"state": "error", "error": str(exc)}

    def _run(self, ident, instruction):
        status, result = "error", {}
        confirmed_terminal = False
        try:
            with self.lock:
                if self.cancel_requested.is_set() or self.active != ident:
                    status, confirmed_terminal = "cancelled", True
                    return
                cancelled = self.cancel_requested
            self.worker.call("skills.start", action_id=ident, skill=self.skill, instruction=instruction)
            with self.lock:
                self.started = True
                need_stop = cancelled.is_set()
            if need_stop:
                self.worker.call("skills.stop", action_id=ident)
            deadline = time.monotonic() + 290
            while True:
                result = self.worker.call("skills.status", action_id=ident)
                self.latest = result
                state = result.get("state")
                if state in ("succeeded", "failed", "stopped"):
                    status = {"succeeded": "completed", "failed": "error", "stopped": "cancelled"}[state]
                    confirmed_terminal = True
                    break
                if time.monotonic() >= deadline:
                    self.worker.call("skills.stop", action_id=ident)
                    raise WorkerError("skill_timeout; stop requested; terminal state unconfirmed")
                time.sleep(0.1)
        except Exception as exc:
            result = {"error": str(exc), "physical_outcome": "unknown", "action_id": ident}
            try:
                stopped = self.worker.call("skills.stop", action_id=ident)
                if stopped.get("state") in ("succeeded", "failed", "stopped"):
                    result = stopped
                    confirmed_terminal = True
                    status = "cancelled" if stopped["state"] == "stopped" else "error"
            except Exception:
                pass
            if not confirmed_terminal:
                # A rejected CreateWorkflow has no workflow id to stop. Ask the
                # backend for its local terminal rejection record so the card can
                # release its gate instead of retaining a phantom active action.
                try:
                    reconciled = self.worker.call("skills.status", action_id=ident)
                    if reconciled.get("state") in ("succeeded", "failed", "stopped"):
                        result = reconciled
                        confirmed_terminal = True
                        status = "cancelled" if reconciled["state"] == "stopped" else "error"
                except Exception:
                    pass
        finally:
            if confirmed_terminal:
                if self.gate:
                    self.gate.release(ident)
                with self.lock:
                    if self.active == ident:
                        self.active = None
            self.latest = result
            self.notify(ident, status, result, self.name)


class FactoryMotionPlugin(BuiltinSkillPlugin):
    """One categorized preset card, using the canvas action-parameter contract."""
    CATEGORIES = json.loads((Path(__file__).parent/'resource/motion_presets.json').read_text())
    PRESETS = {p['id']:p for c in CATEGORIES for p in c['presets']}
    BLOCKED_REASONS = {
        'maintenance_not_validated':'Calibration, servo and controller maintenance workflows have not been validated; execution is disabled.',
        'vendor_parameters_not_integrated':'This factory workflow requires target parameters that are not integrated into this interface.',
        'electric_end_effector_not_verified':'This workflow controls electric end effectors; compatibility with the installed clamp is unverified.',
        'planning_example_parameters_not_verified':'The workstation and input parameters required by this planning example are unverified.',
        'simulation_preset_not_verified':'This simulation preset has not been validated on physical hardware.',
    }
    BLOCKED_LABELS = {
        'maintenance_not_validated':'Maintenance disabled',
        'vendor_parameters_not_integrated':'Parameters not integrated',
        'electric_end_effector_not_verified':'End-effector compatibility unverified',
        'planning_example_parameters_not_verified':'Example inputs unverified',
        'simulation_preset_not_verified':'Simulation use unverified',
    }
    NAME = 'arm_gesture'
    DESCRIPTION = 'Y1 factory motion presets. Select a category, then a preset from its dropdown. Restricted presets show their reason and cannot execute.'

    def __init__(self, config, worker, gate):
        super().__init__(config, worker, self.NAME, 'Motion', gate=gate)

    def get_tool(self):
        actions,properties={},{}
        for category in self.CATEGORIES:
            key=category['id']
            parameter=key+'_preset'
            actions[key]=([parameter],'Execute the selected '+category['label']+' preset and wait for its terminal state.')
            properties[parameter]={'type':'string','enum':[p['id'] for p in category['presets']],
                'oneOf':[{'const':p['id'],'title':p['label']+(' ('+self.BLOCKED_LABELS[p['blocked_reason']]+')' if p.get('blocked_reason') else '')}
                         for p in category['presets']],
                'description':'Select a preset from this category only. Unavailable presets are never sent to hardware.',
                'x-preset-availability':{p['id']:{'executable':not bool(p.get('blocked_reason')),
                    'reason':self.BLOCKED_REASONS.get(p.get('blocked_reason'))} for p in category['presets']}}
        actions.update({'start':([], 'Ready without executing motion.'), 'stop':([], 'Cancel this card workflow.'),
                        'cancel':([], 'Cancel this card workflow.'), 'action_status':([], 'Query this card action.'),
                        'info':([], 'Read card status.')})
        schema=action_schema(actions,properties)
        schema['properties']['action'].update(description='Select a motion category to display its preset dropdown.',
            default='posture',oneOf=[{'const':c['id'],'title':c['label']} for c in self.CATEGORIES]+
                [{'const':k,'title':v} for k,v in [('start','Ready'),('stop','Stop'),('cancel','Cancel'),
                                                 ('action_status','Action status'),('info','Info')]])
        for category in self.CATEGORIES:
            key=category['id']
            schema['x-action-params'][key]['required']=[key+'_preset']
        _motion_schema(schema, tuple(c['id'] for c in self.CATEGORIES))
        schema.update({'x-resource':['base','torso','arm_l','arm_r'],'x-is-dangerous':True,
                       'x-completion':{'actions':[c['id'] for c in self.CATEGORIES],'timeout':310},
                       'x-hooks':{'on_interrupt_motion':{'action':'cancel'},'on_interrupt_all':{'action':'cancel'}}})
        return tool(self.NAME,'actuator',self.DESCRIPTION,schema)

    def dispatch(self,action,args):
        category=next((c for c in self.CATEGORIES if c['id']==action),None)
        if category:
            selected=args.get(action+'_preset')
            if not isinstance(selected,str) or not any(p['id']==selected for p in category['presets']):
                return {'state':'error','error':'select_preset_from_category:'+action}
            return super().dispatch('execute',{'preset_id':selected,'confirm_motion':args.get('confirm_motion')})
        if action not in ('start', 'stop', 'cancel', 'action_status', 'info'):
            return {'state': 'error', 'error': 'unknown action:' + action}
        return super().dispatch(action,args)

    def _instruction(self,args):
        selected = args.get('preset_id')
        if not isinstance(selected, str) or selected not in self.PRESETS:
            raise ValueError('select_preset_from_category')
        preset = self.PRESETS[selected]
        if preset.get('blocked_reason'):
            raise ValueError('preset_not_available:' + self.BLOCKED_REASONS[preset['blocked_reason']])
        return {'actionId': 'avatar/' + selected, 'args': {}, 'completionTimeoutMs': 280000}

    def _action_name(self):
        return 'execute'
