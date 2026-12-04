"""Cross-driver card contracts and documented ROSA behavior adapters."""
import hashlib
import json
from pathlib import Path
import math
import threading
import time
import xml.etree.ElementTree as ET
from uuid import uuid4

from common.odom import build_interface, build_sample
from telemetry import source_timing, display_fields
from joint_contract import model_path, lift_identity
from common.vendor_runtime import action_schema, tool
from device import (_JsonSensorPlugin, BaseDriveAdapter, WorkerError, _finite_number,
                    _require_confirmation, _acp_notify)


class ModelPlugin:
    PREFIX = "model"

    def __init__(self, config):
        self.path = model_path(config)
        self.urdf = None
        self.joint_names = set()
        self.joint_types = {}
        self.joint_indices = {}
        self.sha256 = None
        self.render_positions = {}
        self.render_stamp_ms = None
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
        # Core's current joint-chain renderer skips prismatic bones. Provide
        # a display-only fixed transform at the latest measured lift position;
        # keep the authoritative resource file/type and control limits intact.
        root = ET.fromstring(self.urdf)
        snapshots, reference = {}, []
        positions = self.render_positions
        for joint in root.findall('joint'):
            if joint.get('type') != 'prismatic':
                continue
            name = joint.get('name')
            position = positions.get(name)
            if position is None:
                # Still draw the source URDF reference pose before the first
                # measurement; never advertise that reference as a sensor value.
                reference.append(name)
                position = 0.
            else:
                snapshots[name] = position
            origin = joint.find('origin')
            if origin is None:
                origin = ET.SubElement(joint, 'origin', {'xyz':'0 0 0', 'rpy':'0 0 0'})
            xyz = [float(v) for v in origin.get('xyz', '0 0 0').split()]
            r, p, y = [float(v) for v in origin.get('rpy', '0 0 0').split()]
            axis = joint.find('axis')
            vector = [float(v) for v in (axis.get('xyz', '1 0 0') if axis is not None else '1 0 0').split()]
            norm = math.sqrt(sum(v*v for v in vector))
            if not norm or not math.isfinite(position):
                return {'state':'error', 'error':'invalid_prismatic_display_transform'}
            vector = [v/norm for v in vector]
            cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
            rotation = ((cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr),
                        (sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr), (-sp, cp*sr, cp*cr))
            offset = [sum(row[i]*vector[i] for i in range(3))*position for row in rotation]
            origin.set('xyz', ' '.join(str(a+b) for a,b in zip(xyz,offset)))
            joint.set('type', 'fixed')
        # URDF RPY means Rz(yaw) Ry(pitch) Rx(roll). The deployed skeleton
        # viewer uses Three Euler XYZ (Rx Ry Rz), so a multi-axis origin rotates
        # the arm chain incorrectly. Factor it into single-axis fixed joints:
        # the resulting model is equivalent under both conventions, including
        # ordinary URDF consumers. Never alter measured joint angles/axes.
        used = {e.get('name') for tag in ('link','joint') for e in root.findall(tag)}
        factored = []
        for joint in list(root.findall('joint')):
            origin = joint.find('origin')
            if origin is None:continue
            roll,pitch,yaw = [float(v) for v in origin.get('rpy','0 0 0').split()]
            if sum(abs(v)>1e-12 for v in (roll,pitch,yaw)) < 2:continue
            parent = joint.find('parent')
            parent_name = parent.get('link')
            xyz = origin.get('xyz','0 0 0')
            for suffix,rotation in (('yaw',(0.,0.,yaw)),('pitch',(0.,pitch,0.))):
                if not any(rotation):continue
                helper = 'display_'+joint.get('name')+'_'+suffix
                index = 0
                while helper in used or helper+'_fixed' in used:
                    index += 1
                    helper = 'display_'+joint.get('name')+'_'+suffix+'_'+str(index)
                used.update((helper,helper+'_fixed'))
                ET.SubElement(root,'link',{'name':helper})
                fixed = ET.SubElement(root,'joint',{'name':helper+'_fixed','type':'fixed'})
                ET.SubElement(fixed,'parent',{'link':parent_name})
                ET.SubElement(fixed,'child',{'link':helper})
                ET.SubElement(fixed,'origin',{'xyz':xyz,'rpy':' '.join(map(str,rotation))})
                parent_name,xyz = helper,'0 0 0'
            parent.set('link',parent_name)
            origin.set('xyz',xyz)
            origin.set('rpy',f'{roll} 0 0')
            factored.append(joint.get('name'))
        rendered = ET.tostring(root, encoding='unicode') if snapshots or reference or factored else self.urdf
        return {'urdf':rendered, 'model_sha256':hashlib.sha256(rendered.encode()).hexdigest(),
                'source_model_sha256':self.sha256, 'source':self.path,
                'prismatic_display':'fixed_snapshot; reload model after lift movement',
                'prismatic_positions_m':snapshots, 'prismatic_reference_only':reference,
                'snapshot_timestamp_ms':self.render_stamp_ms, 'lift_joint_mapping':lift_identity(),
                'display_rotation':'equivalent_single_axis_fixed_chain',
                'factored_origin_joints':factored}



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
                self._chassis_status=self._worker.call('chassis.status');self._chassis_error=None
            except Exception as exc:
                self._chassis_status={};self._chassis_error=type(exc).__name__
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


class BaseDrivePlugin(BaseDriveAdapter):
    def __init__(self, config, worker, gate, notify=None):
        super().__init__(config, worker)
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
        schema.update({'x-resource':'base','x-is-dangerous':True,
                       'x-completion':{'actions':['move','move_relative'],'timeout':180},
                       'x-hooks':{'on_interrupt_motion':{'action':'stop_move'},'on_interrupt_all':{'action':'stop_move'}}})
        return tool('base_drive','actuator','Y1全向底盘；角度制，速度/相对位移接口与Kuavo 5-W一致，无避障。',schema)

    def dispatch(self, action, args):
        with self._lock:
            try:
                if action in ("stop", "brake", "stop_move"):
                    with self.gate.lock:
                        owner = self.gate.owner
                        owns_move = bool(owner and owner.startswith("cruzr_move_") and
                                         (self._active is None or self._active[0] == owner))
                        if action in ("stop", "stop_move") and not owns_move:
                            # Card-local cancellation must not brake another card.
                            # Explicit brake remains a chassis-wide command.
                            return {"state": "idle"}
                        ident = self._active[0] if self._active else owner
                        if self._active:
                            self._active[1].set()
                        result = super().dispatch("brake", {**args,"if_driver_owned": action != "brake"})
                        if result.get("state") == "error":
                            return {**result, "action_id": ident, "physical_state": "unknown",
                                    "terminal_confirmed": False}
                        stationary = self._worker.call("chassis.status").get("moving") is False
                        if stationary and not self._active and owner and owner.startswith("cruzr_move_"):
                            # An active thread still owes its final stop and ACP;
                            # do not let another move start before those finish.
                            self.gate.release(owner)
                        if action == "stop":
                            return {"state": "idle", "action_id": ident,
                                    "physical_state": "stopped" if stationary else "stopping",
                                    "terminal_confirmed": stationary}
                        return result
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
                    self.gate.claim(ident)
                    self._active = (ident, cancelled)
                    threading.Thread(target=self._move, args=(ident, cancelled, duration, velocity), daemon=True).start()
                    return {"state": "moving", "action_id": ident}
                if action in ("drive", "park", "enter_free_drive"):
                    with self.gate.lock:
                        if self.gate.owner:
                            raise ValueError("base_busy:" + self.gate.owner)
                        return super().dispatch(action, args)
                if action == 'move_relative':
                    with self.gate.lock:
                        if self.gate.owner:raise ValueError('base_busy:'+self.gate.owner)
                    x,y,yaw = [_finite_number(args.get(k),k) for k in ('x','y','yaw')]
                    if math.hypot(x,y)>5 or abs(yaw)>180:raise ValueError('relative_target_exceeds_5m_or_180deg')
                    speed=args.get('speed','low')
                    if speed not in ('low','medium','high'):raise ValueError('invalid_speed_preset')
                    self._relative_frame=None
                    initial=self._odom_pose()
                    px,py,pa=initial
                    target=(px+math.cos(pa)*x-math.sin(pa)*y,py+math.sin(pa)*x+math.cos(pa)*y,pa+math.radians(yaw))
                    ident,cancelled='cruzr_move_'+uuid4().hex,threading.Event()
                    self.gate.claim(ident);self._active=(ident,cancelled)
                    threading.Thread(target=self._relative,args=(ident,cancelled,target,speed),daemon=True).start()
                    return {'state':'moving','action_id':ident}
                return super().dispatch(action, args)
            except (ValueError, WorkerError) as exc:
                return {"state": "error", "error": str(exc)}

    def _move(self, ident, cancelled, duration, velocity):
        status, result = "completed", {}
        try:
            deadline = float("inf") if duration == -1 else time.monotonic() + duration
            while not cancelled.is_set() and time.monotonic() < deadline:
                with self._lock:
                    if cancelled.is_set():
                        break
                    self._worker.call("chassis.drive", **velocity, watchdog_ms=self._watchdog_ms)
                cancelled.wait(min(self._watchdog_ms / 3000.0, max(0, deadline-time.monotonic())))
            self._worker.call("chassis.stop", if_driver_owned=True)
            stationary_deadline = time.monotonic() + 5
            while self._worker.call("chassis.status").get("moving") is not False:
                if time.monotonic() >= stationary_deadline:
                    raise WorkerError("stop_not_confirmed")
                time.sleep(0.05)
            status = "cancelled" if cancelled.is_set() else "completed"
            self.gate.release(ident)
        except Exception as exc:
            status, result = "error", {"error": str(exc), "physical_outcome": "unknown"}
            try:
                self._worker.call("chassis.stop", if_driver_owned=True)
            except Exception:
                pass
        finally:
            with self._lock:
                self._active = None
            self.notify(ident, status, result, "base_drive")

    def stop(self):
        return self.dispatch("stop", {})

    def _odom_pose(self):
        raw=self._worker.call('chassis.odometry')
        frame=(raw.get('header') or {}).get('frame_id') or raw.get('frame_id')
        if not isinstance(frame,str) or not frame:raise ValueError('odometry_frame_required')
        previous=getattr(self,'_relative_frame',None)
        if previous is not None and previous != frame:raise ValueError('odometry_frame_changed')
        self._relative_frame=frame
        pose=(raw.get('pose') or {}).get('pose') or {}
        p,q=pose.get('position') or {},pose.get('orientation') or {}
        x,y=[_finite_number(p.get(k),k) for k in ('x','y')]
        qx,qy,qz,qw=[_finite_number(q.get(k),k) for k in ('x','y','z','w')]
        if abs(qx*qx+qy*qy+qz*qz+qw*qw-1)>.05:raise ValueError('invalid_odometry_orientation')
        return x,y,math.atan2(2*(qw*qz+qx*qy),1-2*(qy*qy+qz*qz))

    def _relative(self,ident,cancelled,target,speed):
        fraction={'low':.3,'medium':.6,'high':1.}[speed]
        linear,angular=self._max_linear*fraction,self._max_angular*fraction
        status,result='error',{}
        try:
            deadline=time.monotonic()+120
            stable_since=None
            best_distance=float('inf');last_progress=time.monotonic()
            while not cancelled.is_set():
                x,y,yaw=self._odom_pose()
                dx,dy=target[0]-x,target[1]-y
                angle=math.atan2(math.sin(target[2]-yaw),math.cos(target[2]-yaw))
                distance=math.hypot(dx,dy)+abs(angle)*.2
                if distance < best_distance-.005:
                    best_distance=distance;last_progress=time.monotonic()
                if time.monotonic()-last_progress>8:raise TimeoutError('relative_move_stalled')
                if math.hypot(dx,dy)<=.02 and abs(angle)<=math.radians(1):
                    stable_since=stable_since or time.monotonic()
                    velocity={'vx':0.,'vy':0.,'wz':0.}
                    if time.monotonic()-stable_since>=.5:break
                else:
                    stable_since=None
                    scale=min(1.,linear/max(math.hypot(dx,dy),1e-9))
                    wx,wy=dx*scale,dy*scale
                    velocity={'vx':math.cos(yaw)*wx+math.sin(yaw)*wy,
                              'vy':-math.sin(yaw)*wx+math.cos(yaw)*wy,
                              'wz':max(-angular,min(angular,angle))}
                if time.monotonic()>deadline:raise TimeoutError('relative_move_timeout')
                with self._lock:
                    if cancelled.is_set():break
                    self._worker.call('chassis.drive',**velocity,watchdog_ms=self._watchdog_ms)
                cancelled.wait(self._watchdog_ms/3000.)
            self._worker.call('chassis.stop',if_driver_owned=True)
            until=time.monotonic()+5
            while self._worker.call('chassis.status').get('moving') is not False:
                if time.monotonic()>until:raise RuntimeError('stop_not_confirmed')
                time.sleep(.05)
            status='cancelled' if cancelled.is_set() else 'completed'
            result={'target':{'x_m':target[0],'y_m':target[1],'yaw_deg':math.degrees(target[2])}}
            self.gate.release(ident)
        except Exception as exc:
            result={'error':str(exc),'physical_outcome':'unknown'}
            try:self._worker.call('chassis.stop',if_driver_owned=True)
            except Exception:pass
        finally:
            with self._lock:self._active=None
            self.notify(ident,status,result,'base_drive')



class BuiltinSkillPlugin:
    """Navigation, localization and lift share one documented workflow adapter."""
    def __init__(self, config, worker, name, skill, resource, gate=None, notify=None, require_confirmation=True):
        self.config, self.worker = config, worker
        # Public Y1 cards use CanvasCard admission and Core actuator policy.
        # Keep explicit per-call confirmation only for legacy/internal clients
        # that opt into this contract; never synthesize an acknowledgement.
        self.require_confirmation = require_confirmation
        self.name, self.skill, self.resource = name, skill, resource
        self.gate, self.notify = gate, notify or _acp_notify
        self.lock = threading.RLock()
        self.active, self.latest = None, None
        self.cancel_requested = threading.Event()
        self.started = False

    def _action_name(self):
        return "move_to" if self.skill == "Navigation" else "localize"

    def get_tool(self):
        action = self._action_name()
        actions = {action: (["confirm_motion"], "调用机器人已注册的内置技能，终态通过 ACP 上报。"),
                   "info": ([], "查看当前 action_id 和执行状态。"),
                   "list": ([], "查询真实技能目录和指令 schema。"),
                   "cancel": ([], "请求停止本卡创建的工作流，等待终态。"),
                   "action_status": ([], "读取本卡工作流状态，恢复通信后确认终态。")}
        props = dict(x={'type':'number','description':'地图 X 坐标，米；有限实数，须在当前地图范围内。'},
                     y={'type':'number','description':'地图 Y 坐标，米；有限实数，须在当前地图范围内。'},
                     yaw={'type':'number','description':'朝向，弧度；有限实数，常用范围 [-π, π]。'},
                     map_uuid={'type':'string','description':'list_maps 返回的已有地图 UUID。'},
                     speed={'type':'number','exclusiveMinimum':0,'maximum':float(self.config.get('max_speed_mps',.1)),
                            'description':f"线速度，m/s；范围 (0, {self.config.get('max_speed_mps',.1)}]。"},
                     confirm_motion={'type':'boolean','description':'true/false；执行必须为 true，确认运动区域安全并准备急停。'})
        params = ["x", "y", "yaw", "map_uuid", "speed", "confirm_motion"] if self.skill == "Navigation" else ["confirm_motion"]
        actions[action] = (params, actions[action][1])
        schema = action_schema(actions, props)
        schema.update({"x-resource": self.resource, "x-completion": {"actions": [action], "timeout": 310}})
        return tool(self.name, "actuator", f"Cruzr Y1 内置 {self.skill}；通过目录发现版本，使用官方工作流执行并观察终态。", schema)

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
        with self.lock:
            try:
                if action == "start":
                    return {"state": "ready"}
                if action == "stop":
                    self.cancel_requested.set()
                    if not self.active:
                        return {"state": "idle"}
                    if self.started:
                        try:
                            self.worker.call("skills.stop", action_id=self.active)
                        except WorkerError as exc:
                            return {"state": "error", "error": str(exc),
                                    "action_id": self.active, "physical_state": "unknown",
                                    "terminal_confirmed": False}
                    return {"state": "idle", "action_id": self.active,
                            "physical_state": "cancelling", "terminal_confirmed": False}
                if action == "info":
                    return {"state": "running" if self.active else "idle", "active": self.active, "latest": self.latest}
                if action == "list":
                    return self.worker.call("skills.list")
                if action == "cancel":
                    self.cancel_requested.set()
                    return self.worker.call("skills.stop", action_id=self.active) if self.active and self.started else {"state": "cancelling" if self.active else "idle"}
                if action == "action_status":
                    if not self.active:
                        return self.latest or {"state": "idle"}
                    out = self.worker.call("skills.status", action_id=self.active)
                    if out.get("state") in ("succeeded", "failed", "stopped"):
                        if self.gate:
                            self.gate.release(self.active)
                        self.active = None
                    self.latest = out
                    return out
                expected = self._action_name()
                if action != expected:
                    return {"state": "error", "error": "unknown action:" + action}
                if self.require_confirmation:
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
                if self.cancel_requested.is_set():
                    status, confirmed_terminal = "cancelled", True
                    return
                self.worker.call("skills.start", action_id=ident, skill=self.skill, instruction=instruction)
                self.started = True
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
                self.worker.call("skills.stop", action_id=ident)
            except Exception:
                pass
        finally:
            if confirmed_terminal:
                if self.gate:
                    self.gate.release(ident)
                with self.lock:
                    self.active = None
            self.latest = result
            self.notify(ident, status, result, self.name)


class FactoryMotionPlugin(BuiltinSkillPlugin):
    """One categorized preset card, using the canvas action-parameter contract."""
    CATEGORIES = json.loads((Path(__file__).parent/'resource/motion_presets.json').read_text())
    PRESETS = {p['id']:p for c in CATEGORIES for p in c['presets']}
    BLOCKED_REASONS = {
        'maintenance_not_validated':'标定/伺服/控制器维护流程尚未验证，未开放执行。',
        'vendor_parameters_not_integrated':'原厂动作需要额外目标参数，当前尚未接入对应参数接口。',
        'electric_end_effector_not_verified':'该流程包含电动末端控制，当前机械夹具未验证兼容。',
        'planning_example_parameters_not_verified':'规划示例所需的工位/输入参数尚未确认。',
        'simulation_preset_not_verified':'尚未确认该仿真命名预设能否用于真实硬件。',
    }
    BLOCKED_LABELS = {
        'maintenance_not_validated':'维护功能暂未开放',
        'vendor_parameters_not_integrated':'待接入参数',
        'electric_end_effector_not_verified':'待确认末端兼容性',
        'planning_example_parameters_not_verified':'示例用途待确认',
        'simulation_preset_not_verified':'仿真用途待确认',
    }
    GESTURES = {
        'greetings':('挥手问候','avatar/greetings'),
        'arms_down':('双臂下垂','avatar/avatar_downward'),
        'ready':('双臂准备姿态','avatar/clamp_avatar_ready'),
        'home':('双臂平举','avatar/avatar_home'),
        'navigation_ready':('搬运导航准备姿态','avatar/clamp_avatar_ready_for_nav'),
        'short_side_ready':('短边夹持准备','avatar/clamp_avatar_ready_short_side'),
        'long_side_ready':('长边夹持准备','avatar/clamp_avatar_ready_long_side'),
    }

    NAME = 'arm_gesture'
    DESCRIPTION = 'Y1原厂动作：先用action选择类别，再从该类动作下拉选择预设。标为未接通的项目仅供查看，执行会明确拒绝；不是任意关节角度控制。'
    PARAMETER = 'gesture'

    def __init__(self, config, worker, gate):
        super().__init__(config, worker, self.NAME, 'Motion', 'body', gate=gate, require_confirmation=False)

    def get_tool(self):
        actions,properties={},{}
        for category in self.CATEGORIES:
            key=category['id']
            parameter=key+'_preset'
            actions[key]=([parameter],'执行所选'+category['label']+'预设，等待真实终态。')
            properties[parameter]={'type':'string','enum':[p['id'] for p in category['presets']],
                'oneOf':[{'const':p['id'],'title':p['label']+('（'+self.BLOCKED_LABELS[p['blocked_reason']]+'）' if p.get('blocked_reason') else '')}
                         for p in category['presets']],
                'description':'仅选择本类别下拉项；未接通项不会下发。',
                'x-preset-availability':{p['id']:{'executable':not bool(p.get('blocked_reason')),
                    'reason':self.BLOCKED_REASONS.get(p.get('blocked_reason'))} for p in category['presets']}}
        actions.update({'start':([], '就绪，不执行动作。'), 'stop':([], '取消本卡工作流。'),
                        'cancel':([], '取消本卡工作流。'), 'action_status':([], '查询本卡动作。'),
                        'info':([], '读取本卡状态。')})
        schema=action_schema(actions,properties)
        schema['properties']['action'].update(description='选择动作类别，随后显示该类别专属的动作下拉。',
            default='posture',oneOf=[{'const':c['id'],'title':c['label']} for c in self.CATEGORIES]+
                [{'const':k,'title':v} for k,v in [('start','就绪'),('stop','停止'),('cancel','取消'),
                                                 ('action_status','动作状态'),('info','信息')]])
        for category in self.CATEGORIES:
            key=category['id']
            schema['x-action-params'][key]['required']=[key+'_preset']
        schema.update({'x-resource':['base','torso','arm_l','arm_r'],'x-is-dangerous':True,
                       'x-completion':{'actions':[c['id'] for c in self.CATEGORIES]+['execute'],'timeout':310},
                       'x-hooks':{'on_interrupt_motion':{'action':'cancel'},'on_interrupt_all':{'action':'cancel'}}})
        return tool(self.NAME,'actuator',self.DESCRIPTION,schema)

    def dispatch(self,action,args):
        if action=='list':
            return {'state':'error','error':'unknown action:list'}
        category=next((c for c in self.CATEGORIES if c['id']==action),None)
        if category:
            selected=args.get(action+'_preset')
            if not isinstance(selected,str) or not any(p['id']==selected for p in category['presets']):
                return {'state':'error','error':'select_preset_from_category:'+action}
            return super().dispatch('execute',{'preset_id':selected})
        return super().dispatch(action,args)

    def _instruction(self,args):
        if 'preset_id' in args:
            selected=args['preset_id']
            if not isinstance(selected,str) or selected not in self.PRESETS:
                raise ValueError('select_preset_from_category')
            preset=self.PRESETS[selected]
            if preset.get('blocked_reason'):
                raise ValueError('preset_not_available:'+self.BLOCKED_REASONS[preset['blocked_reason']])
            # Multi-stage factory jobs need more than the old 30s gesture
            # budget, but must still finish before the 290s supervisor limit.
            return {'actionId':'avatar/'+selected,'args':{},'completionTimeoutMs':280000}
        # Retain old execute(gesture) calls for already-saved workflows. The
        # canvas advertises only categories, never two competing selectors.
        gesture=args.get(self.PARAMETER)
        if gesture not in self.GESTURES:raise ValueError('select_gesture_from_list')
        return {'actionId':self.GESTURES[gesture][1],'args':{},'completionTimeoutMs':30000}

    def _action_name(self):
        return 'execute'
