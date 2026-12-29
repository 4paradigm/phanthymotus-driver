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

from common.odom import build_interface, build_sample
from base_servo import matches_servo_status, matches_servo_stop
from telemetry import ReaderSessionLost, source_timing, display_fields
from joint_contract import model_path, lift_identity
from common.vendor_runtime import action_schema, tool
from device import (_JsonSensorPlugin, WorkerClient, WorkerError, finite_number,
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
        self._topic = f"/{namespace}/state/odom"
        self._display_topic = f"/{namespace}/loco/state"
        self._display_publisher = None
        self._source_stamp = object()
        self._chassis_at=float("-inf")
        self._chassis_status={}
        self._chassis_error=None

    def _topics(self):
        return [{"topic": self._display_topic, "format": "data/json",
                 "desc": "当前位姿、朝向和速度；标明定位来源与坐标系"},
                {"topic": self._topic, "format": "state/odom",
                 "desc": "Navi 速度反馈，motus.odom/1，body SI 单位"}]

    def get_tool(self):
        out = super().get_tool()
        out["topic_out"] = self._topics()
        return out

    def _ensure_ros(self):
        super()._ensure_ros()
        if self._display_publisher is None:
            from std_msgs.msg import String
            self._display_publisher = self._node.create_publisher(String, self._display_topic, 1)

    def _read(self):
        raw = self._worker.call("chassis.odometry")
        stamp = raw.get("timestamp")
        if stamp is not None and stamp == self._source_stamp:
            return None
        if stamp is not None:
            self._source_stamp = stamp
        twist = (raw.get("twist") or {}).get("twist") or {}
        linear, angular = twist.get("linear") or {}, twist.get("angular") or {}
        def finite(value):
            return value if isinstance(value, (int, float)) and math.isfinite(value) else None
        values = [finite(linear.get("x")), finite(linear.get("y")), None,
                  None, None, finite(angular.get("z"))]
        timing = source_timing(raw)
        sample = build_sample(stamp_ms=timing['stamp_ns'] // 1_000_000, twist=values,
                              pose=raw.get("pose"), vendor={**raw, 'timing': timing})
        # A separately received map pose may be absent/stale. Never relabel wheel
        # odometry as localization or inject map-frame position into body twist.
        localization = raw.get("localization") or {}
        localized = localization.get("source_state") == "running"
        pose = localization.get("pose") if localized else (raw.get("pose") or {}).get("pose")
        header = localization.get("header", {}) if localized else raw.get("header", {})
        frame = header.get("frame_id") or raw.get("frame_id") or "odom"
        position = (pose or {}).get("position")
        orientation = (pose or {}).get("orientation")
        yaw = None
        if orientation and all(finite(orientation.get(k)) is not None for k in ("x", "y", "z", "w")):
            x, y, z, w = [orientation[k] for k in ("x", "y", "z", "w")]
            if x*x+y*y+z*z+w*w > 0:
                yaw = math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))
        pose_timing = source_timing(localization) if localized else timing
        if time.monotonic()-self._chassis_at >= .5:
            try:
                self._chassis_status=self._worker.call('chassis.status')
                self._chassis_error=None
            except Exception as exc:
                self._chassis_status={}
                self._chassis_error=type(exc).__name__
            self._chassis_at=time.monotonic()
        self._display = {"timestamp_ms": pose_timing['stamp_ns'] // 1_000_000,
                         "timing": pose_timing, "odom_timing": timing, "frame_id": frame,
                         "pose_source": "slam" if localized else "odometry",
                         "localization_state": localization.get("source_state", "unavailable"),
                         "position": position, "orientation": orientation,
                         "yaw_rad": yaw, "velocity_body_mps": {"x": values[0], "y": values[1]},
                         "yaw_rate_rad_s": values[5]}
        self._display.update(chassis_available=bool(self._chassis_status),chassis_error=self._chassis_error,
                             **{'chassis_'+k:v for k,v in self._chassis_status.items()})
        return sample

    def _make_message(self, payload):
        message = super()._make_message(payload)
        if self._display_publisher is not None:
            self._display_publisher.publish(super()._make_message(display_fields(self._display)))
        return message

    def _state(self):
        out = super()._state()
        out["topic_out"] = self._topics()
        out["display"] = getattr(self, "_display", {})
        out["odom_interface"] = build_interface(
            provides=["vx", "vy", "wz"], rate_hz=self._hz,
            pose_drift="unbounded", timing={"stamp_source": "robot" if
                ((self._last.get('vendor') or {}).get('timing') or {}).get('source_stamp_ns') else "received"})
        out['source_timing'] = ((self._last.get('vendor') or {}).get('timing') or {})
        out["odom_interface"]["topic"] = self._topic
        return out


class MotionGate:
    """Ownership is retained after uncertain physical outcomes until explicit stop."""
    def __init__(self):
        self.lock = threading.RLock()
        self.owner = None

    def claim(self, owner):
        with self.lock:
            if self.owner is not None:
                raise ValueError("base_busy:" + self.owner)
            self.owner = owner

    def release(self, owner):
        with self.lock:
            if self.owner == owner:
                self.owner = None

    def transfer(self, current, successor):
        with self.lock:
            if not current or self.owner != current:
                raise ValueError('base_ownership_changed')
            self.owner = successor


class BaseDrivePlugin:
    def __init__(self, config, worker, gate, notify=None, *, servo=None):
        self._worker = worker.clone(timeout_s=1.) if isinstance(worker, WorkerClient) else worker
        self._servo = servo
        self._reader_error = None
        self._pending = self._session = self._inflight = None
        self._write_seq = 0
        self._stop_receipt = None
        self._brake_failed = self._session_wrote = False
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
        # Like live servo confirmation, takeover is a direct operator argument.
        # Never persist it or expose it as an automatically filled action field.
        schema['properties']['takeover_servo'] = {
            'type':'boolean','description':'接管正在实控的底盘伺服时，本次还须明确填 true。先暂停、核验停车，完成后不自动恢复。'}
        schema.update({'x-resource':['base'],'x-is-dangerous':True,
                       'x-completion':{'actions':['move','move_relative'],'timeout':180},
                       'x-hooks':{'on_interrupt_motion':{'action':'stop_move'},'on_interrupt_all':{'action':'stop_move'}}})
        return tool('base_drive','actuator','Y1全向底盘；角度制，速度/相对位移接口与Kuavo 5-W一致，无避障。',schema)

    def _release_motion(self, ident):
        with self._io_lock:
            if self.gate.owner == ident:
                self._session = None
                self._stop_receipt = None
            self.gate.release(ident)

    def _verify_servo_stop(self):
        # An ordered brake already proved a stop. Any later disagreement
        # or missing axis invalidates it and needs an explicit operator check.
        status = self._worker.call('chassis.status',servo_id=self._session,write_seq=self._write_seq)
        if not matches_servo_status(status,self._session,self._write_seq):
            raise WorkerError('base_stop_unconfirmed')
        return True

    def _wait_stationary(self):
        if self._session is not None:
            self._verify_servo_stop()
            return
        # A legacy Stop receipt only acknowledges the request. Wait for the
        # original five-second settling window without issuing another Stop.
        deadline = time.monotonic()+5
        while self._worker.call('chassis.status').get('moving') is not False:
            if time.monotonic() >= deadline:
                raise WorkerError('stop_not_confirmed')
            time.sleep(.05)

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
            if self._reader_error:
                raise ReaderSessionLost(self._reader_error)
            if self._session is None:
                result = self._worker.call('chassis.stop', if_driver_owned=True)
                return result, self._worker.call('chassis.status').get('moving') is False
            if self._brake_failed:
                raise WorkerError('base_stop_requires_explicit_retry')
            if self._stop_receipt is not None:
                # The receipt avoids duplicate brake writes only. It cannot
                # establish that the base is stationary at this later instant.
                return deepcopy(self._stop_receipt), self._verify_servo_stop()
            self._write_seq += 1
            try:
                result = self._worker.call('chassis.stop',if_driver_owned=True,
                                           servo_id=self._session,write_seq=self._write_seq)
                if not matches_servo_stop(result,self._session,self._write_seq,wrote=self._session_wrote):
                    raise WorkerError('base_stop_unconfirmed')
            except Exception:
                self._brake_failed = True
                raise
            self._stop_receipt = deepcopy(result)
            return result,self._verify_servo_stop()
        except ReaderSessionLost as exc:
            self._reader_error = str(exc)
            raise
        finally:
            self._io_lock.release()

    def _drive(self, ident, cancelled, velocity):
        with self._io_lock:
            with self._lock:
                if cancelled.is_set() or self._active is None or self._active[0] != ident:
                    return
                if self.gate.owner != ident:
                    raise WorkerError('base_ownership_changed')
                if self._session is None:
                    params = dict(watchdog_ms=self._watchdog_ms,
                                  expires_wall_ms=int(time.time()*1000)+self._watchdog_ms)
                else:
                    if self._stop_receipt is not None or self._brake_failed:
                        raise WorkerError('base_drive_after_stop')
                    self._write_seq += 1
                    self._inflight = (self._session,self._write_seq)
                    # Preflight has 100 ms, as in base_servo. The hardware
                    # watchdog starts on delivery and can be as short as 20 ms.
                    params = dict(servo_id=self._session,write_seq=self._write_seq,
                                  watchdog_ms=min(100,self._watchdog_ms),
                                  expires_wall_ms=time.time()*1000+100,
                                  expires_mono_ms=time.monotonic()*1000+100)
            try:
                reply = self._worker.call('chassis.drive', **velocity, **params)
                if self._session is not None:
                    if reply.get('accepted') is True:
                        self._session_wrote = True
                    elif not cancelled.is_set():
                        exc = WorkerError('base_drive_expired' if reply.get('expired') else 'base_drive_not_accepted')
                        exc.drive_timing = reply.get('drive_timing')
                        raise exc
                    return reply.get('drive_timing')
            except ReaderSessionLost as exc:
                self._reader_error = str(exc)
                raise
            finally:
                with self._lock:
                    self._inflight = None

    def _stop_action(self, action):
        with self._lock:
            if self._pending:
                self._pending[1].set()
                return {'state':'error','error':'base_move_admission_cancelling',
                        'action_id':self._pending[0],'terminal_confirmed':False}
            with self.gate.lock:
                owner = self.gate.owner
                if not (owner and owner.startswith('cruzr_move_') and
                        (self._active is None or self._active[0] == owner)):
                    return {'state': 'idle'}
                if self._active:
                    self._active[1].set()
                inflight = self._inflight
                self._brake_failed = False  # Explicit retry only.
        if inflight:
            self._servo.cancel_write(*inflight)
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
        if self._reader_error:
            return {'state':'error','error':self._reader_error,'action_id':self.gate.owner,
                    'terminal_confirmed':False,'physical_state':'unknown'}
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
        if action == 'start':
            return {'state':'ready'}
        if action not in ('move','move_relative'):
            return {'state':'error','error':'unknown_action:'+action}
        try:
            _require_confirmation(args)
            if action == 'move':
                duration = finite_number(args.get("duration"), "duration")
                if duration != -1 and not .1 <= duration <= 10:
                    raise ValueError("duration must be -1 or in [0.1,10] seconds")
                velocity = {k: finite_number(args.get(k,0), k) for k in ("vx", "vy")}
                yaw_deg_s = finite_number(args.get("vyaw",0), "vyaw")
                if abs(yaw_deg_s) > math.degrees(self._max_angular):
                    raise ValueError("vyaw exceeds configured driver cap (deg/s)")
                velocity["wz"] = math.radians(yaw_deg_s)
                if math.hypot(velocity["vx"],velocity["vy"]) > self._max_linear + 1e-9 or abs(velocity["wz"]) > self._max_angular + 1e-9:
                    raise ValueError("velocity exceeds configured driver cap")
                return self._begin_move(args,duration,velocity)
            x,y,yaw = [finite_number(args.get(k),k) for k in ('x','y','yaw')]
            if math.hypot(x,y)>5 or abs(yaw)>180:
                raise ValueError('relative_target_exceeds_5m_or_180deg')
            speed=args.get('speed','low')
            if speed not in ('low','medium','high'):
                raise ValueError('invalid_speed_preset')
            return self._begin_move(args,(x,y,math.radians(yaw)),speed,relative=True)
        except Exception as exc:
            return {'state':'error','error':str(exc)}

    def _begin_move(self, args, target, settings, *, relative=False):
        ident,cancelled = 'cruzr_move_'+uuid4().hex,threading.Event()
        with self._lock:
            # A completed worker can still own an unconfirmed brake. Never
            # replace its session or intercept the operator's stop retry.
            if self._pending or self._active or self._session is not None:
                raise ValueError('base_busy:move')
            with self.gate.lock:
                if self.gate.owner and self.gate.owner.startswith('cruzr_move_'):
                    raise ValueError('base_busy:'+self.gate.owner)
            self._pending = (ident,cancelled)
        try:
            # Never hold _lock across a brake, admission RPC or odometry read.
            # stop_move must be able to invalidate this exact pending request.
            if self._servo is not None:
                session = self._servo.claim_for_move(ident,cancelled,args)
            else:
                if args.get('takeover_servo') is True:
                    raise ValueError('no_active_servo_to_take_over')
                self.gate.claim(ident)
                session = None
            if relative:
                self._relative_frame=None
                px,py,pa = self._odom_pose()
                x,y,yaw = target
                target = (px+math.cos(pa)*x-math.sin(pa)*y,py+math.sin(pa)*x+math.cos(pa)*y,pa+yaw)
            with self._lock:
                if cancelled.is_set() or self.gate.owner != ident:
                    raise RuntimeError('base_move_cancelled_or_ownership_lost')
                self._session,self._write_seq = session,0
                self._stop_receipt = None
                self._brake_failed = self._session_wrote = False
                self._active = self._pending
                self._pending = None
                threading.Thread(target=self._relative if relative else self._move,
                                 args=(ident,cancelled,target,settings),daemon=True).start()
            return {'state':'moving','action_id':ident}
        except Exception:
            with self._lock:
                if self._pending and self._pending[0] == ident:
                    self._pending = None
                if self._active and self._active[0] == ident:
                    self._active = self._session = None
                self.gate.release(ident)
            raise

    def _move(self, ident, cancelled, duration, velocity):
        status, result = "completed", {}
        timing = None
        try:
            deadline = float("inf") if duration == -1 else time.monotonic() + duration
            while not cancelled.is_set() and time.monotonic() < deadline:
                timing = self._drive(ident, cancelled, velocity)
                cancelled.wait(min(self._watchdog_ms / 3000.0, max(0, deadline-time.monotonic())))
            self._stop_hardware(ident)
            self._wait_stationary()
            status = "cancelled" if cancelled.is_set() else "completed"
            self._release_motion(ident)
        except Exception as exc:
            status, result = "error", {"error": str(exc), "physical_outcome": "unknown"}
            timing = getattr(exc,'drive_timing',None)
            try:
                self._stop_hardware(ident)
            except ReaderSessionLost as lost:
                result['stop_error'] = str(lost)
            except Exception:
                pass
        finally:
            with self._lock:
                if self._active and self._active[0] == ident:
                    self._active = None
            if timing:
                result['drive_timing'] = timing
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
        x,y=[finite_number(p.get(k),k) for k in ('x','y')]
        qx,qy,qz,qw=[finite_number(q.get(k),k) for k in ('x','y','z','w')]
        if abs(qx*qx+qy*qy+qz*qz+qw*qw-1)>.05:
            raise ValueError('invalid_odometry_orientation')
        return x,y,math.atan2(2*(qw*qz+qx*qy),1-2*(qy*qy+qz*qz))

    def _relative(self,ident,cancelled,target,speed):
        fraction={'low':.3,'medium':.6,'high':1.}[speed]
        linear,angular=self._max_linear*fraction,self._max_angular*fraction
        status,result='error',{}
        timing=None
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
                timing=self._drive(ident, cancelled, velocity)
                cancelled.wait(self._watchdog_ms/3000.)
            self._stop_hardware(ident)
            self._wait_stationary()
            status='cancelled' if cancelled.is_set() else 'completed'
            result={'target':{'x_m':target[0],'y_m':target[1],'yaw_deg':math.degrees(target[2])}}
            self._release_motion(ident)
        except Exception as exc:
            result={'error':str(exc),'physical_outcome':'unknown'}
            timing=getattr(exc,'drive_timing',None)
            try:self._stop_hardware(ident)
            except ReaderSessionLost as lost:result['stop_error']=str(lost)
            except Exception:pass
        finally:
            with self._lock:
                if self._active and self._active[0] == ident:
                    self._active=None
            if timing:
                result['drive_timing']=timing
            self.notify(ident,status,result,'base_drive')


class BuiltinSkillPlugin:
    """Internal workflow runner for navigation, localization and factory presets."""
    def __init__(self, config, worker, name, skill, gate=None, notify=None):
        self.config, self.worker = config, worker
        self.name, self.skill = name, skill
        self.gate, self.notify = gate, notify or _acp_notify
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
        x, y, yaw = [finite_number(args.get(k), k) for k in ("x", "y", "yaw")]
        speed = finite_number(args.get("speed", 0.1), "speed")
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
