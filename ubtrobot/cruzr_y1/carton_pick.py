"""Vision-guided carton pick and place: one card that runs the whole flow in code.

The flow is a deterministic state machine over abilities the robot already
has: vop detections from the perception topic, base alignment through the
odometry loop of base_drive, the lift, and joint targets found by inverse
kinematics from the URDF and reached with the joint control of arm_control.
The robot decides how to grasp from what it sees: the box's distance, sideways
offset and width give the base motion, the lift position and both wrist
positions, and those give the joint angles. The language model only starts,
places or cancels it.

The robot's own dimensions come from configuration and have to be measured on
the robot first; until they are marked measured, the card refuses to grasp.
"""
import json
import threading
import time
import urllib.request
from uuid import uuid4

from camera import CameraCard
from carton_kinematics import (ARM_JOINT_FIELDS, ArmModel, left_raw_to_symmetric_deg, mirror_signs,
                               right_raw_to_symmetric_deg, symmetric_deg_to_left_raw, symmetric_deg_to_right_raw)
from carton_plan import aligned, base_moves, box_geometry, lift_target, wrist_targets
from cards import BaseDrivePlugin, _acp_notify
from common.vendor_runtime import tool, action_schema
from lift import LiftPlugin

try:
    from arm_control import ArmControlPlugin
except ImportError:  # the joint control card arrives with its own pull request
    ArmControlPlugin = None

TERMINAL = ('succeeded', 'failed', 'stopped')
BOX_NAMES = ('cardboard box', 'box')
ROBOT_DIMENSIONS = ('cm_per_pixel', 'grasp_distance_cm', 'forward_scale', 'sideways_scale', 'align_tolerance_cm',
                    'grip_below_top_cm', 'clamp_below_wrist_m', 'shoulder_height_m', 'front_offset_m', 'hook_depth_m',
                    'wrist_behind_tip_m', 'min_spread_m', 'max_spread_m', 'lift_range_m')
# Bottom edge of the box in the image (640 wide) against its distance from the
# robot's front, in centimetres. Replace with the values from calibration.
DEFAULT_DISTANCE_TABLE = [[300, 112], [310, 105], [320, 98], [330, 92], [340, 86], [350, 80], [360, 74],
                          [370, 69], [380, 64], [390, 59], [400, 55], [410, 50], [420, 46]]
JOINT_TOLERANCE_DEG = 1.0
STEP_MARGIN_DEG = 2.0
MAX_STEPS_PER_TARGET = 12
APPROACH_ABOVE_M = 0.10


class Cancelled(Exception):
    pass


class VopClient:
    """Calls the vop tool of the perception server on this robot."""

    def __init__(self, url):
        self.url, self._id = url, 0

    def call(self, arguments):
        self._id += 1
        payload = json.dumps({'jsonrpc': '2.0', 'id': self._id, 'method': 'tools/call',
                              'params': {'name': 'vop', 'arguments': arguments}}).encode()
        request = urllib.request.Request(self.url, data=payload, headers={'Content-Type': 'application/json'})
        try:
            with urllib.request.urlopen(request, timeout=15) as response:
                reply = json.loads(response.read())
        except OSError as exc:
            raise RuntimeError('vop_unreachable:' + type(exc).__name__) from None
        if 'error' in reply:
            raise RuntimeError('vop_error:' + str(reply['error']))
        return json.loads(reply['result']['content'][0]['text'])


class Vision:
    """Latest vop frame on the robot's core DDS domain."""

    def __init__(self, namespace, ros2, topic):
        self.lock = threading.Lock()
        self.frame = None
        self.topic = topic
        self.node = None
        if topic:
            from rclpy.node import Node
            from rclpy.qos import qos_profile_sensor_data
            from std_msgs.msg import String
            self.node = Node('cruzr_carton_pick', namespace=namespace, context=ros2.ctx_core)
            ros2.executor_core.add_node(self.node)
            self.node.create_subscription(String, topic, self._receive, qos_profile_sensor_data)

    def _receive(self, message):
        try:
            frame = json.loads(message.data)
        except ValueError:
            return
        with self.lock:
            self.frame = frame

    def latest(self, after=None, timeout_s=5.0):
        """The newest frame newer than `after`, or None."""
        deadline = time.monotonic() + timeout_s
        while True:
            with self.lock:
                frame = self.frame
            if frame is not None and (after is None or frame.get('timestamp', 0) > after):
                return frame
            if time.monotonic() >= deadline:
                return None
            time.sleep(0.05)


class CartonPickPlugin:
    def __init__(self, config, worker, gate, urdf, namespace, ros2, parts=None):
        self.worker = worker
        self.gate = gate
        self.namespace, self.ros2 = namespace, ros2
        self.lock = threading.RLock()
        self.cancelled = threading.Event()
        self.thread = None
        self.active = None
        self.latest = None
        self.state = 'idle'
        self.records = []
        self.robot = dict(config.get('robot') or {})
        self.left_model = ArmModel(urdf, 'left')
        self.right_model = ArmModel(urdf, 'right')
        self.signs = mirror_signs(urdf)
        self.table = [list(row) for row in config.get('distance_table', DEFAULT_DISTANCE_TABLE)]
        self.max_moves = int(config.get('max_align_moves', 8))
        self.retry_cm = [float(v) for v in config.get('retry_distances_cm', [44, 52])]
        self.lift_m = float(config.get('lift_position_m', -0.32))
        self.max_forward_m = float(config.get('max_forward_m', 1.5))
        self.min_confidence = float(config.get('min_confidence', 0.6))
        self.vop_url = config.get('vop_url', 'http://127.0.0.1:15720/mcp')
        self.camera_instance = config.get('camera_instance', 'carton_pick')
        self.owns_vision = 'vision' not in (parts or {})
        self.base_done = {}
        self.base_events = {}
        parts = parts or {}
        if not parts.get('arm') and ArmControlPlugin is None:
            raise RuntimeError('arm_control_unavailable: the joint control card is not installed')
        self.base = parts.get('base') or BaseDrivePlugin(config.get('base_drive', {}), worker, gate, notify=self._base_notified)
        self.arm = parts.get('arm') or ArmControlPlugin(config.get('arm_control', {}), worker, gate, urdf)
        self.lift = parts.get('lift') or LiftPlugin(config.get('lifting', {}), worker, gate, urdf)
        self.camera = parts.get('camera') or CameraCard({}, namespace, worker, ros2)
        self.vop = parts.get('vop') or VopClient(self.vop_url)
        self.vision = parts.get('vision')
        self.camera_topic = ''

    def _open_vision(self):
        """Start a head camera and the detector on it, then follow the detections."""
        reply = self.camera.dispatch('start', {'instance_id': self.camera_instance, 'device_path': 'camera-head-rgbd',
                                               'channel': 'rgb'})
        topics = [entry.get('topic') for entry in reply.get('topic_out') or []]
        self._check(bool(topics) and isinstance(topics[0], str), 'camera_not_available:' + str(reply.get('error')))
        self.camera_topic = topics[0]
        self.vop.call({'action': 'start', 'input_topic': self.camera_topic})
        self.vision = Vision(self.namespace, self.ros2, self.camera_topic + '/objects')
        self._check(self._frame() is not None, 'no_vision_frame')

    def _close_vision(self):
        """Release what the card started; leaves cameras and detectors started by others alone."""
        if not self.owns_vision:
            return
        try:
            self.vop.call({'action': 'stop'})
        except Exception:
            pass
        try:
            self.camera.dispatch('stop', {'instance_id': self.camera_instance})
        except Exception:
            pass
        self.vision = None
        self.camera_topic = ''

    def _base_notified(self, ident, status, result, name):
        with self.lock:
            self.base_done[ident] = (status, result)
            event = self.base_events.get(ident)
        if event is not None:
            event.set()

    def get_tool(self):
        schema = action_schema({
            'start': ([], '启动一个头部相机和物体识别，并检查标定和手臂状态；不产生运动。'),
            'info': ([], '读取卡片状态、标定参数和机器人尺寸是否已测量。'),
            'status': ([], '查询当前动作的进度和最近结果。'),
            'snapshot': ([], '读取双臂当前的关节角度，用于测量。'),
            'pick': ([], '识别前方的纸箱，根据它的位置和大小决定动作：对准、降下机身、双臂夹住并抬起。'),
            'place': ([], '把夹着的纸箱放到地面，手臂收回。'),
            'cancel': ([], '取消当前动作，机器人保持安全姿势。'),
            'stop': ([], '关闭卡片；不改变机器人姿势。')},
            {})
        schema.update({'x-resource': 'carton_pick', 'x-is-dangerous': True,
                       'x-completion': {'actions': ['pick', 'place'], 'timeout': 900}})
        return tool('carton_pick', 'actuator', 'Y1 视觉抓取纸箱：自动识别、对准、夹起并确认夹稳，可放下或取消。', schema)

    def start(self):
        return self.dispatch('start', {})

    def stop(self):
        return self.dispatch('stop', {})

    def _log(self, event, **fields):
        self.records.append({'event': event, 'time': time.time(), **fields})

    def _check(self, condition, error):
        if self.cancelled.is_set():
            raise Cancelled()
        if not condition:
            raise RuntimeError(error)

    def _safety_clear(self):
        safety = self.worker.call('estop.latest')
        safety = safety if isinstance(safety, dict) else {}
        sources = safety.get('sources')
        sources = [s for s in sources.values() if isinstance(s, dict)] if isinstance(sources, dict) else []
        if any(s.get('estop') is True or s.get('fault') is True for s in sources) or safety.get('estop') is True:
            raise RuntimeError('estop_active')
        self._check(any(s.get('available') for s in sources), 'safety_status_unknown')

    def _frame(self, after=None):
        frame = self.vision.latest(after=after)
        self._check(frame is not None, 'no_vision_frame')
        return frame

    def _box(self, frame):
        best = None
        for item in frame.get('objects') or []:
            if (item.get('name') or '').lower() not in BOX_NAMES or item.get('confidence', 0) < self.min_confidence:
                continue
            left, top, right, bottom = item['bbox']
            box = {'width': right - left, 'height': bottom - top, 'bottom': bottom, 'center': (left + right) / 2.0}
            if best is None or box['width'] * box['height'] > best['width'] * best['height']:
                best = box
        return best

    def _person_in_path(self, frame):
        for item in frame.get('objects') or []:
            if (item.get('name') or '').lower() != 'person':
                continue
            left, top, right, bottom = item['bbox']
            if bottom > 330 and 160 <= (left + right) / 2.0 <= 480:
                return True
        return False

    def _distance_cm(self, bottom):
        return min(self.table, key=lambda row: abs(row[0] - bottom))[1]

    def _move(self, x, y):
        frame = self._frame()
        self._check(not self._person_in_path(frame), 'person_in_path')
        self._safety_clear()
        if x > 0:
            self.forward_m += x
            self._check(self.forward_m <= self.max_forward_m, 'forward_limit_exceeded')
        before = frame['timestamp']
        reply = self.base.dispatch('move_relative', {'x': x, 'y': y, 'yaw': 0, 'speed': 'low', 'confirm_motion': True})
        self._check(reply.get('state') != 'error', str(reply.get('error')))
        ident = reply.get('action_id')
        event = threading.Event()
        with self.lock:
            # Register first, then look: a fast move may have reported already.
            self.base_events[ident] = event
            done = self.base_done.get(ident)
        if done is None:
            self._check(event.wait(130), 'base_move_timeout')
            done = self.base_done.get(ident, ('error', {}))
        status, result = done
        self._check(status == 'completed', 'base_move_failed:' + str(result.get('error')))
        self._check(self._frame(after=before) is not None, 'no_vision_frame')
        self._log('move', x=x, y=y)

    def _current_deg(self):
        info = self.arm.dispatch('info', {})
        self._check(info.get('state') != 'error', str(info.get('error')))
        current = info.get('current_deg') or {}
        return ({field: current.get('l_' + field) for field in ARM_JOINT_FIELDS},
                {field: current.get('r_' + field) for field in ARM_JOINT_FIELDS})

    def _wait_arm(self):
        deadline = time.monotonic() + 320
        while time.monotonic() < deadline:
            status = self.arm.dispatch('action_status', {})
            if status.get('state') in TERMINAL:
                self._check(status['state'] == 'succeeded', 'arm_failed:' + status['state'])
                return
            time.sleep(0.5)
        raise RuntimeError('arm_timeout')

    def _move_joints(self, left_raw, right_raw):
        """Step both arms towards raw URDF joint values, at most 30 degrees per move."""
        left_target = dict(zip(ARM_JOINT_FIELDS, left_raw_to_symmetric_deg(left_raw)))
        right_target = dict(zip(ARM_JOINT_FIELDS, right_raw_to_symmetric_deg(right_raw, self.signs)))
        self._log('arm_target', left=[round(v, 1) for v in left_target.values()],
                  right=[round(v, 1) for v in right_target.values()])
        for _ in range(MAX_STEPS_PER_TARGET):
            left_now, right_now = self._current_deg()
            step = {}
            for prefix, target, now in (('l_', left_target, left_now), ('r_', right_target, right_now)):
                for field in ARM_JOINT_FIELDS:
                    delta = target[field] - now[field]
                    if abs(delta) > JOINT_TOLERANCE_DEG:
                        step[prefix + field] = round(now[field] + max(-30.0 + STEP_MARGIN_DEG, min(30.0 - STEP_MARGIN_DEG, delta)), 2)
            if not step:
                return
            reply = self.arm.dispatch('move_separate', {**step, 'confirm_motion': True})
            self._check(reply.get('state') != 'error', str(reply.get('error')))
            self._wait_arm()
        raise RuntimeError('joints_not_reached')

    def _lift(self, position):
        self._log('lift', position_m=position)
        reply = self.lift.dispatch('set_position', {'position_m': position, 'confirm_motion': True})
        self._check(reply.get('state') != 'error', str(reply.get('error')))
        deadline = time.monotonic() + 60
        while time.monotonic() < deadline:
            status = self.lift.dispatch('action_status', {})
            if status.get('state') == 'idle':
                outcome = (status.get('latest') or {}).get('status')
                self._check(outcome == 'completed', 'lift_failed:' + str(outcome))
                return
            time.sleep(0.2)
        raise RuntimeError('lift_timeout')

    def _measure(self):
        box = self._box(self._frame())
        self._check(box is not None, 'no_box')
        self.last_box = box
        return box_geometry(box, self._distance_cm(box['bottom']), self.robot['cm_per_pixel'])

    def _align(self, robot):
        """Move the base until the box is level with the robot at grasp distance."""
        for _ in range(self.max_moves):
            geometry = self._measure()
            if aligned(geometry, robot):
                self._log('aligned', **geometry)
                return geometry
            moves = base_moves(geometry, robot)
            self._check(bool(moves), 'align_failed')
            self._move(*moves[0])
        raise RuntimeError('align_failed')

    def _grasp(self, robot, lift, height_offset_m=0.0):
        """Joint values that put the clamp on the box, optionally raised by `height_offset_m`."""
        geometry = self._measure()
        targets = wrist_targets(geometry, robot, lift)
        if targets is None:
            raise RuntimeError('box_too_wide')
        targets = tuple((x, y, z + height_offset_m) for x, y, z in targets)
        left = self.left_model.inverse(targets[0], lift)
        right = self.right_model.inverse(targets[1], lift)
        self._check(left is not None and right is not None, 'wrists_out_of_reach')
        return left, right, targets

    def _lift_to(self, position):
        self._lift(position)
        self.lift_position = position

    def _verify_grasp(self):
        """Whether the box came up with the clamp.

        A box that was lifted rises in the image and looks larger; a box left
        on the floor looks the same as before the lift. Judged on the change,
        not on one fixed size, so boxes of other sizes are not mistaken.
        """
        before = self.last_box
        after = self._box(self._frame())
        if after is not None and before is not None and (after['bottom'] - before['bottom'] >= 40
                                                        or after['width'] >= before['width'] * 1.2):
            self._log('grasped', before=before, after=after)
            return True
        self._move(-0.11, 0.0)
        retreated = self._box(self._frame())
        grasped = (retreated is not None and after is not None
                   and abs(retreated['width'] - after['width']) <= 10 and abs(retreated['bottom'] - after['bottom']) <= 10)
        self._log('grasp_check', grasped=grasped)
        return grasped

    def _pick(self):
        self._check(self.robot.get('measured') is True and all(k in self.robot for k in ROBOT_DIMENSIONS),
                    'robot_dimensions_not_measured')
        position = self.lift.dispatch('info', {}).get('position')
        self._check(position is not None, 'lift_position_unavailable')
        self.initial_lift = position
        started = self.arm.dispatch('start', {})
        self._check(started.get('state') == 'ready', str(started.get('error')))
        self._check(not self.arm.dispatch('action_status', {}).get('action_id'), 'arm_action_active')
        left_now, right_now = self._current_deg()
        self.home_left = symmetric_deg_to_left_raw([left_now[field] for field in ARM_JOINT_FIELDS])
        self.home_right = symmetric_deg_to_right_raw([right_now[field] for field in ARM_JOINT_FIELDS], self.signs)
        self._safety_clear()
        self._measure()
        for attempt, distance in enumerate([self.robot['grasp_distance_cm']] + self.retry_cm):
            robot = {**self.robot, 'grasp_distance_cm': distance}
            geometry = self._align(robot)
            self._lift_to(lift_target(geometry, robot) or self._fail('lift_out_of_range'))
            self._move_joints(*self._grasp(robot, self.lift_position, APPROACH_ABOVE_M)[:2])
            self._move_joints(*self._grasp(robot, self.lift_position)[:2])
            self._log('grasp', **geometry)
            self._lift_to(self.initial_lift)
            if self._verify_grasp():
                return {'result': 'holding', 'retried': attempt > 0, 'box': geometry}
            self._retract()
        raise RuntimeError('not_grasped')

    def _fail(self, error):
        raise RuntimeError(error)

    def _retract(self):
        """Put the arms back where they were before the grasp began."""
        self._move_joints(self.home_left, self.home_right)

    def _place(self):
        self._check(self.initial_lift is not None, 'nothing_held')
        self._lift(self.lift_m)
        self._retract()
        self._lift(self.initial_lift)
        return {'result': 'placed'}

    def _safe_stop(self):
        for plugin, action in ((self.lift, 'stop'), (self.arm, 'cancel'), (self.base, 'stop_move')):
            try:
                plugin.dispatch(action, {})
            except Exception:
                pass

    def _run(self, ident, step):
        status, result = 'error', {}
        try:
            result = step()
            status = 'completed'
        except Cancelled:
            status, result = 'cancelled', {}
            self._safe_stop()
        except Exception as exc:
            result = {'error': str(exc) or 'cancelled'}
            self._safe_stop()
        finally:
            with self.lock:
                self.active = None
                self.latest = {'status': status, 'result': result, 'step': step.__name__, 'records': self.records}
                self.state = 'idle' if status != 'error' else 'error'
            _acp_notify(ident, status, result, 'carton_pick')

    def _begin(self, step):
        with self.lock:
            if self.active:
                return {'state': 'error', 'error': 'carton_pick_busy'}
            ident = 'cruzr_carton_' + uuid4().hex
            self.active = ident
            self.cancelled.clear()
            self.records = []
            self.forward_m = 0.0
            self.state = 'running'
            self.thread = threading.Thread(target=self._run, args=(ident, step), daemon=True)
            self.thread.start()
            return {'state': 'running', 'action_id': ident}

    def dispatch(self, action, args):
        if action == 'stop':
            if self.active:
                self.cancelled.set()
            self._close_vision()
            return {'state': 'idle'}
        if action == 'info':
            return {'state': self.state, 'camera_topic': self.camera_topic, 'vision_open': self.vision is not None,
                    'target_distance_cm': self.robot.get('grasp_distance_cm'), 'dimensions_measured': self.robot.get('measured') is True,
                    'latest': self.latest}
        if action == 'status':
            with self.lock:
                active, latest = self.active, self.latest
            return {'state': 'running' if active else self.state, 'action_id': active, 'latest': latest}
        if action == 'snapshot':
            try:
                left, right = self._current_deg()
                return {'state': 'ready', 'left_deg': left, 'right_deg': right}
            except Exception as exc:
                return {'state': 'error', 'error': str(exc)}
        if action == 'start':
            try:
                if self.vision is None:
                    self._open_vision()
                self._safety_clear()
            except Exception as exc:
                return {'state': 'error', 'error': str(exc) or 'cancelled'}
            return {'state': 'ready', 'target_distance_cm': self.robot.get('grasp_distance_cm'),
                    'dimensions_measured': self.robot.get('measured') is True}
        if action == 'cancel':
            with self.lock:
                active = self.active
            if not active:
                return {'state': 'idle'}
            self.cancelled.set()
            self._safe_stop()
            return {'state': 'cancelling', 'action_id': active}
        if action == 'pick':
            return self._begin(self._pick)
        if action == 'place':
            return self._begin(self._place)
        return {'state': 'error', 'error': 'unknown_action:' + action}
