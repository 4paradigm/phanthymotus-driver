"""Vision-guided carton pick and place: one card that runs the whole flow in code.

The flow is a deterministic state machine over abilities the robot already
has: vop detections from the perception topic, base alignment through the
odometry loop of base_drive, the lift, and joint targets found by inverse
kinematics from the URDF and reached with the joint control of arm_control.
The robot decides how to grasp from what it sees: the box's distance, sideways
offset and width give the base motion, the lift position, where on its two
side walls the clamps are to hold the box, and from that the wrist positions
and the joint angles. The language model only starts, places or cancels it.

The robot's own dimensions come from configuration and have to be measured on
the robot first; until they are marked measured, the card refuses to grasp.
"""
import json
import math
import threading
import time
import urllib.request
from uuid import uuid4

from camera import CameraCard
from carton_camera import Camera
from carton_gripper import CLAMPING_LINE_M, axes_in_world, hold_point, in_wrist, tray_level
from carton_kinematics import (ARM_JOINT_FIELDS, ArmModel, left_raw_to_symmetric_deg, mirror_signs, rotation_of,
                               right_raw_to_symmetric_deg, symmetric_deg_to_left_raw, symmetric_deg_to_right_raw)
from carton_plan import aligned, approach_moves, base_moves, box_geometry, hold_targets, lift_target, wrist_targets
from cards import BaseDrivePlugin, _acp_notify
from common.vendor_runtime import tool, action_schema
from device import _motion_schema, _require_confirmation
from lift import LiftPlugin

from arm_control import ArmControlPlugin, parse_arm_urdf
from arm_collision import MARGIN_M, STEP_M

TERMINAL = ('succeeded', 'failed', 'stopped')
BOX_NAMES = ('cardboard box', 'box')
# What the card has to be told about the robot before it grasps. The three
# about the clamp: how far below the top of the box the top of its pad is to
# be, how far behind the box's front face it holds a side wall, and how far
# along the wrist's axis its clamping line is from the face that meets the
# wrist (see carton_gripper.py; 0 until it is measured on the robot).
ROBOT_DIMENSIONS = ('grasp_distance_cm', 'align_distance_cm', 'forward_scale', 'sideways_scale', 'align_tolerance_cm',
                    'hold_below_top_cm', 'clamp_behind_front_m', 'clamp_axial_m', 'shoulder_height_m', 'front_offset_m',
                    'max_spread_m', 'lift_range_m')
# How the head camera is mounted: its height above the floor, how far it looks
# down, and how far behind the robot's front edge it sits. Measured on
# 2026-12-23 from a board lying on the floor at a measured distance.
DEFAULT_CAMERA = {'height_m': 1.581, 'pitch_down_deg': 40.8, 'yaw_deg': 0.4, 'front_offset_m': 0.19,
                  'distance_correction_m': 0.035}
JOINT_TOLERANCE_DEG = 0.3
STEP_MARGIN_DEG = 2.0
MAX_STEPS_PER_TARGET = 12
APPROACH_ABOVE_M = 0.10
# Limits that keep a single mistake small, whatever the camera or the planner says.
MAX_STEP_FORWARD_M = 0.20
MAX_STEP_SIDEWAYS_M = 0.30
# A box is only taken whole from the picture when its bottom is in view, which
# it is from the align distance onwards; below that the picture cuts it off.
BOX_DISTANCE_CM = (45.0, 150.0)
# How far the width and the height of a box may differ from those of the box
# the card is told about, which is what decides whether a box is that kind.
BOX_WIDTH_TOLERANCE_CM = 4.0
BOX_HEIGHT_TOLERANCE_CM = 5.0
WRIST_X_M = (0.25, 0.85)
WRIST_Y_M = 0.60
WRIST_Z_M = (0.02, 1.30)
WRIST_TOLERANCE_M = 0.005
# The arms must be raised before the torso goes down, so that they are not
# carried towards the floor. They are raised to the pose the factory calls
# box handling preparation: the arms held out wide and high, the clamps
# facing each other. These are the joint angles of that pose as the robot
# reported them after running it, on 2026-12-24, in symmetric degrees as the
# arm card reports angles: the same for both arms, shoulder to wrist.
# Measured on the robot in that pose: the clamps 95 cm apart and 123 cm
# above the floor, hanging below the wrists with their trays up. That is
# the pose from which how a clamp sits on its wrist is worked out, and the
# one whose wrist orientation the wrists keep wherever they go to hold a box.
ARMS_UP_DEG = (-90.33, -68.20, -126.89, -108.19, 17.10, -4.72, -40.28)
# How far each joint may be from that pose for the arms to count as raised.
ARMS_UP_TOLERANCE_DEG = 3.0
DEFAULT_MAX_FRAME_AGE_S = 1.5
# How long the card looks back for the box when the newest frame does not
# show it. The detector finds a box in some frames and not in others, so
# one frame without it is not the box being gone; a frame older than this
# is not used, for the robot may have moved since.
KEEP_FRAMES_S = 3.0
# How long the card waits for a frame that shows the box when none has yet.
WAIT_FOR_BOX_S = 2.0
DEFAULT_MAX_RUN_S = 600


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
    """The vop frames on the robot's core DDS domain, newest last."""

    def __init__(self, namespace, ros2, topic):
        self.lock = threading.Lock()
        self.frames = []
        self.topic = topic
        self.ros2 = ros2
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
            self.frames.append(frame)
            # A few seconds' worth, for the detector misses a box in some
            # frames and finds it in others.
            self.frames = [kept for kept in self.frames if frame.get('timestamp', 0) - kept.get('timestamp', 0) <= KEEP_FRAMES_S]

    def latest(self, after=None, timeout_s=5.0):
        """The newest frame newer than `after`, or None."""
        deadline = time.monotonic() + timeout_s
        while True:
            with self.lock:
                frames = [frame for frame in self.frames if after is None or frame.get('timestamp', 0) > after]
            if frames:
                return frames[-1]
            if time.monotonic() >= deadline:
                return None
            time.sleep(0.05)

    def recent(self, after=None, within_s=0.0):
        """The frames newer than `after` and at most `within_s` older than the newest of them."""
        with self.lock:
            frames = [frame for frame in self.frames if after is None or frame.get('timestamp', 0) > after]
        if not frames:
            return []
        newest = frames[-1].get('timestamp', 0)
        return [frame for frame in frames if newest - frame.get('timestamp', 0) <= within_s]

    def close(self):
        if self.node is not None:
            try:
                self.ros2.executor_core.remove_node(self.node)
                self.node.destroy_node()
            except Exception:
                pass
            self.node = None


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
        # Where the torso was when an action began, to put it back after.
        self.initial_lift = None
        self.robot = dict(config.get('robot') or {})
        self.left_model = ArmModel(urdf, 'left')
        self.right_model = ArmModel(urdf, 'right')
        self.signs = mirror_signs(urdf)
        self.ready_raw = {'left': symmetric_deg_to_left_raw(ARMS_UP_DEG),
                          'right': symmetric_deg_to_right_raw(ARMS_UP_DEG, self.signs)}
        self.models = {'left': self.left_model, 'right': self.right_model}
        # How each clamp is fixed to its wrist, worked out from the ready
        # pose, and the orientation of each wrist in that pose.
        self.clamp_fixed = {side: in_wrist(model, self.ready_raw[side]) for side, model in self.models.items()}
        self.ready_turn = {side: rotation_of(model.forward(self.ready_raw[side], 0.0)) for side, model in self.models.items()}
        self.eye = Camera(**{**DEFAULT_CAMERA, **(config.get('camera') or {})})
        # The camera's pose was measured from a board on the floor. The card
        # still does not grasp until what it measures has been compared with
        # a rule on the robot itself, box by box.
        self.camera_trusted = config.get('camera_trusted') is True
        # The boxes the robot may pick, front to back and across. A box seen
        # from above shows its top as well as its front, and the depth is
        # what tells the height of it from the picture, which the picture
        # cannot: it is told. The width is measured in the picture, and has
        # to agree with what is told, or the box is another kind and is left
        # alone. Where only the depth is told, the boxes are taken to be as
        # wide as they are deep.
        self.box_depth_m = float(config.get('box_depth_m', 0.51))
        self.box_width_m = float(config.get('box_width_m', self.box_depth_m))
        self.box_height_m = float(config.get('box_height_m', 0.22))
        self.max_moves = int(config.get('max_align_moves', 8))
        self.retry_cm = [float(v) for v in config.get('retry_distances_cm', [30, 40])]
        self.lift_m = float(config.get('lift_position_m', -0.32))
        self.max_forward_m = float(config.get('max_forward_m', 1.5))
        self.min_confidence = float(config.get('min_confidence', 0.6))
        self.vop_url = config.get('vop_url', 'http://127.0.0.1:15720/mcp')
        self.max_frame_age_s = float(config.get('max_frame_age_s', DEFAULT_MAX_FRAME_AGE_S))
        self.max_run_s = float(config.get('max_run_s', DEFAULT_MAX_RUN_S))
        self.deadline = None
        self.camera_instance = config.get('camera_instance', 'carton_pick')
        self.owns_vision = 'vision' not in (parts or {})
        self.base_done = {}
        self.base_events = {}
        self.grasp_lift = None
        parts = parts or {}
        self.base = parts.get('base') or BaseDrivePlugin(config.get('base_drive', {}), worker, gate, notify=self._base_notified)
        self.arm = parts.get('arm') or ArmControlPlugin(config.get('arm_control', {}), worker, gate, urdf)
        self.collision = getattr(self.arm, 'collision_model', None) or parse_arm_urdf(urdf)[2]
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
        if self.vision is not None:
            try:
                self.vision.close()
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
            'info': ([], '读取卡片状态，以及机器人尺寸是否已测量、相机姿态是否已复核。'),
            'status': ([], '查询当前动作的进度和最近结果。'),
            'snapshot': ([], '读取双臂当前的关节角度，用于测量。'),
            'align': ([], '识别前方的纸箱，只移动底盘对准它，停在离它约 55 厘米处。机身和双臂不动。'),
            'raise': ([], '只把双臂抬到搬箱准备的姿势并停住。底盘和机身不动，不识别纸箱。'),
            'approach': ([], '【尚未在真机上验证安全，暂勿使用】对准纸箱后走到夹取位置，降下机身，把双臂伸到纸箱上方停住，不夹取。会移动底盘、机身和双臂。'),
            'pick': ([], '【尚未在真机上验证安全，暂勿使用】识别前方的纸箱，根据它的位置和大小决定动作：对准、降下机身、双臂夹住并抬起。会移动底盘、机身和双臂。'),
            'retract': ([], '在 raise 或 approach 之后，把双臂收回、机身升回原来的高度。会移动机身和双臂。'),
            'place': ([], '把夹着的纸箱放到地面，手臂收回。会移动机身和双臂。'),
            'cancel': ([], '取消当前动作，机器人保持安全姿势。'),
            'stop': ([], '关闭卡片；不改变机器人姿势。')},
            {})
        _motion_schema(schema, ('align', 'raise', 'approach', 'pick', 'retract', 'place'))
        schema.update({'x-resource': ['base', 'torso', 'arm_l', 'arm_r'], 'x-is-dangerous': True,
                       'x-completion': {'actions': ['align', 'raise', 'approach', 'pick', 'retract', 'place'], 'timeout': 660},
                       'x-hooks': {'on_interrupt_motion': {'action': 'cancel'}, 'on_interrupt_all': {'action': 'cancel'}}})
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
        """Refuse unless the safety sources can be read and none reports e-stop or fault."""
        self._check(self.cancelled.is_set() is False, '')
        if self.deadline is not None:
            self._check(time.monotonic() < self.deadline, 'run_timeout')
        safety = self.worker.call('estop.latest')
        safety = safety if isinstance(safety, dict) else {}
        sources = safety.get('sources')
        sources = [s for s in sources.values() if isinstance(s, dict)] if isinstance(sources, dict) else []
        if any(s.get('estop') is True or s.get('fault') is True for s in sources) or safety.get('estop') is True:
            raise RuntimeError('estop_active')
        self._check(any(s.get('available') for s in sources), 'safety_status_unknown')

    def _person_near(self, frame=None):
        """Whether someone stands in front of the robot, close enough to be in the way."""
        frame = frame or self.vision.latest(timeout_s=0.0)
        if frame is None:
            return False
        for item in frame.get('objects') or []:
            if (item.get('name') or '').lower() != 'person':
                continue
            left, top, right, bottom = item['bbox']
            if bottom > 330 and 160 <= (left + right) / 2.0 <= 480:
                return True
        return False

    def _area_clear(self):
        """Before any motion: safety sources clean, and nobody in front of the robot."""
        self._safety_clear()
        frame = self._frame()
        self._check(not self._person_near(frame), 'person_in_path')

    def _frame(self, after=None):
        """A frame younger than `max_frame_age_s`, otherwise the camera or the detector is stale."""
        self._check(self.vision is not None, 'vision_closed')
        return self._fresh(self.vision.latest(after=after))

    def _fresh(self, frame):
        self._check(frame is not None, 'no_vision_frame')
        try:
            age = time.time() - float(frame.get('timestamp'))
        except (TypeError, ValueError):
            age = float('inf')
        self._check(age <= self.max_frame_age_s, 'vision_frame_stale')
        return frame

    def _box(self, frame):
        best = None
        for item in frame.get('objects') or []:
            if (item.get('name') or '').lower() not in BOX_NAMES or item.get('confidence', 0) < self.min_confidence:
                continue
            left, top, right, bottom = item['bbox']
            box = {'width': right - left, 'height': bottom - top, 'bottom': bottom, 'center': (left + right) / 2.0,
                   'bbox': [left, top, right, bottom]}
            if best is None or box['width'] * box['height'] > best['width'] * best['height']:
                best = box
        return best

    def _move(self, x, y):
        """One base move, watched while it runs.

        Before it starts the area in front must be clear and the safety sources
        clean. While it runs the same is watched about twice a second; at the
        first sign of trouble the base is stopped and the whole action ends.
        """
        self._check(abs(x) <= MAX_STEP_FORWARD_M + 1e-9 and abs(y) <= MAX_STEP_SIDEWAYS_M + 1e-9, 'move_too_large')
        if x > 0:
            self._check(self.forward_m + x <= self.max_forward_m, 'forward_limit_exceeded')
        before = self._frame()['timestamp']
        self._area_clear()
        reply = self.base.dispatch('move_relative', {'x': x, 'y': y, 'yaw': 0, 'speed': 'low', 'confirm_motion': True})
        self._check(reply.get('state') != 'error', str(reply.get('error')))
        if x > 0:
            self.forward_m += x
        ident = reply.get('action_id')
        event = threading.Event()
        with self.lock:
            # Register first, then look: a fast move may have reported already.
            self.base_events[ident] = event
            done = self.base_done.get(ident)
        limit = time.monotonic() + 130
        try:
            while done is None:
                self._check(event.wait(0.5) or time.monotonic() < limit, 'base_move_timeout')
                done = self.base_done.get(ident)
                if done is None:
                    self._safety_clear()
                    self._check(not self._person_near(), 'person_in_path')
        except BaseException:
            self._stop_base()
            raise
        status, result = done
        self._check(status == 'completed', 'base_move_failed:' + str(result.get('error')))
        self._check(self._frame(after=before) is not None, 'no_vision_frame')
        self._log('move', x=x, y=y)

    def _stop_base(self):
        try:
            self.base.dispatch('stop_move', {})
        except Exception:
            pass

    def _current_deg(self):
        info = self.arm.dispatch('info', {})
        self._check(info.get('state') != 'error', str(info.get('error')))
        current = info.get('current_deg') or {}
        return ({field: current.get('l_' + field) for field in ARM_JOINT_FIELDS},
                {field: current.get('r_' + field) for field in ARM_JOINT_FIELDS})

    def _wait_arm(self):
        """Wait for one arm move, stopping it if e-stop, a fault or a timeout comes in between."""
        deadline = time.monotonic() + 320
        try:
            while time.monotonic() < deadline:
                self._safety_clear()
                status = self.arm.dispatch('action_status', {})
                if status.get('state') in TERMINAL:
                    self._check(status['state'] == 'succeeded', 'arm_failed:' + status['state'])
                    return
                time.sleep(0.5)
        except Cancelled:
            raise
        except BaseException:
            self._stop_arm()
            raise
        raise RuntimeError('arm_timeout')

    def _stop_arm(self):
        try:
            self.arm.dispatch('cancel', {})
        except Exception:
            pass

    def _lift_now(self):
        """Where the torso is, in metres.

        The lift card tells its position as one number once it has moved,
        and, before that, as a record about the joint with the number in it.
        """
        position = self.lift.dispatch('info', {}).get('position')
        if isinstance(position, dict):
            position = position.get('position')
        self._check(isinstance(position, (int, float)) and not isinstance(position, bool), 'lift_position_unavailable')
        return float(position)

    def _require_arms_idle(self):
        """Stop before anything moves if the arm card still has an action of its own.

        The arm card tells the id of its action, or of the last one it ran,
        even when it is idle, only then as None. It is the state that says
        whether an action is running: looking for the id alone found one on
        the robot after the first move had run, and stopped the card there.
        """
        status = self.arm.dispatch('action_status', {})
        self._check(status.get('state') != 'error', str(status.get('error')))
        self._check(status.get('state') == 'idle' and not status.get('action_id'), 'arm_action_active')

    def _wrists_now(self):
        """Where both wrists are, from the joints the arms report now."""
        lift = self._lift_now()
        left_now, right_now = self._current_deg()
        left = self.left_model.position(
            symmetric_deg_to_left_raw([left_now[field] for field in ARM_JOINT_FIELDS]), lift)
        right = self.right_model.position(
            symmetric_deg_to_right_raw([right_now[field] for field in ARM_JOINT_FIELDS], self.signs), lift)
        return left, right

    def _raw_pose(self, angles):
        left, right = angles
        return {'left': symmetric_deg_to_left_raw([left[f] for f in ARM_JOINT_FIELDS]),
                'right': symmetric_deg_to_right_raw([right[f] for f in ARM_JOINT_FIELDS], self.signs)}

    def _joint_goal(self, left, right):
        return (dict(zip(ARM_JOINT_FIELDS, left_raw_to_symmetric_deg(left))),
                dict(zip(ARM_JOINT_FIELDS, right_raw_to_symmetric_deg(right, self.signs))))

    @staticmethod
    def _step(now, goal):
        limit = 30.0 - STEP_MARGIN_DEG
        step = {}
        for prefix, current, target in zip(('l_', 'r_'), now, goal):
            for field in ARM_JOINT_FIELDS:
                delta = target[field] - current[field]
                if abs(delta) > JOINT_TOLERANCE_DEG:
                    step[prefix + field] = round(current[field] + max(-limit, min(limit, delta)), 2)
        return step

    def _preflight(self, stages):
        """Replay the same capped, rounded commands as execution. A number is a lift stage."""
        now, lift = self._current_deg(), self._lift_now()
        pose = self._raw_pose(now)
        for name, target in stages:
            self._safety_clear()
            try:
                if isinstance(target, (int, float)):
                    count = math.ceil(abs(target - lift) / STEP_M)
                    for i in range(1, count + 1):
                        height = lift + (target - lift) * i / count
                        for pair, gap in self.collision.clearances(pose, height).items():
                            if gap < MARGIN_M:
                                raise ValueError(f'self_collision: {pair} at lift {height:.3f} m')
                    lift = target
                    continue
                goal = self._joint_goal(*target)
                if name == 'arms_up' and all(abs(a[f] - b[f]) <= ARMS_UP_TOLERANCE_DEG
                                             for a, b in zip(now, goal) for f in ARM_JOINT_FIELDS):
                    continue
                for _ in range(MAX_STEPS_PER_TARGET):
                    step = self._step(now, goal)
                    if not step:
                        break
                    now = tuple({f: step.get(prefix + f, arm[f]) for f in ARM_JOINT_FIELDS}
                                for prefix, arm in zip(('l_', 'r_'), now))
                    end = self._raw_pose(now)
                    self.collision.check_path(pose, end, lift)
                    pose = end
                else:
                    raise ValueError('joint_step_limit')
            except ValueError as exc:
                raise RuntimeError(f'preflight:{name}:{exc}') from exc

    def _move_joints(self, left_raw, right_raw, targets=None):
        """Step both arms towards raw URDF joint values, at most 30 degrees per move.

        With `targets` (where both wrists have to end up) the arms are stepped
        until the wrists really are there, within WRIST_TOLERANCE_M: a joint
        that is a degree off can put the wrist centimetres away from the box.
        """
        left_target, right_target = self._joint_goal(left_raw, right_raw)
        self._log('arm_target', left=[round(v, 1) for v in left_target.values()],
                  right=[round(v, 1) for v in right_target.values()])
        for _ in range(MAX_STEPS_PER_TARGET):
            self._area_clear()
            step = self._step(self._current_deg(), (left_target, right_target))
            if not step:
                break
            reply = self.arm.dispatch('move_separate', {**step, 'confirm_motion': True})
            self._check(reply.get('state') != 'error', str(reply.get('error')))
            self._wait_arm()
        if targets is not None:
            for wrist, target in zip(self._wrists_now(), targets):
                self._check(all(abs(a - b) <= WRIST_TOLERANCE_M for a, b in zip(wrist, target)), 'wrist_target_not_reached')
        else:
            left_now, right_now = self._current_deg()
            for target, now in ((left_target, left_now), (right_target, right_now)):
                self._check(all(abs(target[field] - now[field]) <= JOINT_TOLERANCE_DEG for field in ARM_JOINT_FIELDS),
                            'joints_not_reached')

    def _lift(self, position):
        self._log('lift', position_m=position)
        reply = self.lift.dispatch('set_position', {'position_m': position, 'confirm_motion': True})
        self._check(reply.get('state') != 'error', str(reply.get('error')))
        deadline = time.monotonic() + 60
        try:
            while time.monotonic() < deadline:
                self._safety_clear()
                status = self.lift.dispatch('action_status', {})
                if status.get('state') == 'idle':
                    outcome = (status.get('latest') or {}).get('status')
                    self._check(outcome == 'completed', 'lift_failed:' + str(outcome))
                    return
                time.sleep(0.2)
        except Cancelled:
            raise
        except BaseException:
            try:
                self.lift.dispatch('stop', {})
            except Exception:
                pass
            raise
        raise RuntimeError('lift_timeout')

    def _see_box(self, after=None):
        """The box as the detector shows it, waiting a moment and looking back if the newest frame does not show it.

        The detector finds a box in some frames and not in others, so one
        frame without it is not the box being gone. The newest frame is
        looked at first, and it alone decides whether the picture is fresh.
        When it has no box, the card waits for more frames, a couple of
        seconds at most, and looks through each of them and through the
        frames of the last few seconds; the box that fills the most of the
        picture is taken. Only when no frame of that while shows a box is
        there no box.
        """
        newest = self._frame(after=after)
        box = self._box(newest)
        if box is not None:
            return box
        deadline = time.monotonic() + WAIT_FOR_BOX_S
        while True:
            for frame in reversed(self.vision.recent(after=after, within_s=KEEP_FRAMES_S)):
                box = self._box(frame)
                if box is not None:
                    self._log('box_seen_in_an_earlier_frame', age_s=round(newest['timestamp'] - frame['timestamp'], 2))
                    return box
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                return None
            newer = self.vision.latest(after=newest.get('timestamp'), timeout_s=remaining)
            if newer is None:
                return None
            newest = self._fresh(newer)
            box = self._box(newest)
            if box is not None:
                return box

    def _measure(self):
        box = self._see_box()
        self._check(box is not None, 'no_box')
        self.last_box = box
        measured = self.eye.measure_box(box['bbox'], self.box_depth_m)
        self._check(measured is not None, 'box_not_on_the_floor')
        geometry = box_geometry(measured)
        # A misdetection must not turn into a wild motion: only a box of the
        # kind the card is told about, within reach, is ever approached.
        #
        # Three things are checked, and all three are needed. The width is
        # read in the picture, and says whether this is the box that is
        # expected. The height is worked out from the depth the card is
        # told, since a picture does not show depth; so a box that is less
        # deep than the card assumes reads too low, by more than its width
        # differs, and the height is what gives it away. A box 47 cm wide
        # and 35 cm deep, taken for one 51 cm wide and deep, reads 51 cm
        # wide but 10 cm high instead of 29: wide enough to pass, and far
        # too low to grasp.
        self._check(abs(geometry['width_cm'] - self.box_width_m * 100.0) <= BOX_WIDTH_TOLERANCE_CM, 'box_width_unreasonable')
        self._check(abs(geometry['height_cm'] - self.box_height_m * 100.0) <= BOX_HEIGHT_TOLERANCE_CM, 'box_height_unreasonable')
        self._check(BOX_DISTANCE_CM[0] <= geometry['distance_cm'] <= BOX_DISTANCE_CM[1], 'box_distance_unreasonable')
        return geometry

    def _align(self, robot):
        """Move the base until the box is level with the robot, at the distance it can be seen whole.

        Closer than this the bottom of the picture cuts the box off, and its
        distance can no longer be read from the picture.
        """
        for _ in range(self.max_moves):
            geometry = self._measure()
            if aligned(geometry, robot):
                self._log('aligned', **geometry)
                return geometry
            moves = base_moves(geometry, robot)
            self._check(bool(moves), 'align_failed')
            self._move(*moves[0])
        raise RuntimeError('align_failed')

    def _grasp(self, geometry, robot, lift, height_offset_m=0.0):
        """Joint values that put the clamps on the two side walls of the box, optionally raised by `height_offset_m`.

        The wrists go where the clamps, hanging below them as they do in the
        ready pose, hold at the top edges of the walls; to keep the clamps
        hanging that way, each wrist keeps the orientation it has in the
        ready pose. `geometry` is the box as measured where it could be seen
        whole, with its distance set to where the base has driven since:
        close in, the picture no longer shows where the box is.
        """
        self._check(geometry['width_cm'] / 200.0 + CLAMPING_LINE_M <= robot['max_spread_m'], 'box_too_wide')
        holds = tuple((x, y, z + height_offset_m) for x, y, z in hold_targets(geometry, robot))
        targets = wrist_targets(holds, robot)
        for x, y, z in targets:
            self._check(WRIST_X_M[0] <= x <= WRIST_X_M[1] and abs(y) <= WRIST_Y_M and WRIST_Z_M[0] <= z <= WRIST_Z_M[1],
                        'wrist_target_out_of_bounds')
        self._area_clear()
        sides = ('left', 'right')
        solutions = [self.models[side].inverse(targets[index], lift, seed=self.ready_raw[side],
                                               orientation=self.ready_turn[side]) for index, side in enumerate(sides)]
        self._check(all(solution is not None for solution in solutions), 'wrists_out_of_reach')
        # The solution must really make the clamps hold there, within a
        # centimetre, and with their trays level.
        for index, side in enumerate(sides):
            held = hold_point(self.models[side], solutions[index], lift, self.clamp_fixed[side], robot['clamp_axial_m'])
            self._check(all(abs(a - b) <= 0.01 for a, b in zip(held, holds[index])), 'hold_target_out_of_reach')
            self._check(tray_level(axes_in_world(self.models[side], solutions[index], lift, self.clamp_fixed[side])),
                        'clamp_not_level')
        return solutions[0], solutions[1], targets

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

    def _arms_up(self):
        """Whether both arms are in the pose that keeps them clear when the torso goes down.

        Every joint of each arm is compared with that pose; the arms count
        as up when the one that is furthest from it is within
        ARMS_UP_TOLERANCE_DEG. Looking at where the wrists are does not do:
        arms hanging at the robot's sides are as far forward as arms held
        up, and on the robot the torso began to go down with them hanging.
        """
        left_now, right_now = self._current_deg()
        return all(max(abs(left_now[field] - wanted), abs(right_now[field] - wanted)) <= ARMS_UP_TOLERANCE_DEG
                   for field, wanted in zip(ARM_JOINT_FIELDS, ARMS_UP_DEG))

    def _raise_arms(self):
        """Raise the arms when they are not raised, and make sure they really are.

        The arms go to the angles of the factory box handling preparation,
        joint by joint. The card moves them itself rather than running the
        factory's preset, so that it need not change how the arm card is set
        up for others, and so that it can read the angles afterwards.
        """
        if self._arms_up():
            return
        self._area_clear()
        self._log('arms_up')
        self._move_joints(self.ready_raw['left'], self.ready_raw['right'])
        self._check(self._arms_up(), 'arms_not_raised')

    def _approach(self, robot):
        """Drive the last stretch up to the box, as far as the base is told it has gone."""
        for move in approach_moves(robot):
            self._move(*move)
        self._log('approached', distance_cm=robot['grasp_distance_cm'])

    def _begin_pick(self):
        """What a pick needs before anything moves: the robot and the camera known, the box seen.

        Both guards are looked at here, so that no action which moves the
        robot can skip them.
        """
        self._check(self.robot.get('measured') is True and all(k in self.robot for k in ROBOT_DIMENSIONS),
                    'robot_dimensions_not_measured')
        self._check(self.camera_trusted, 'camera_pose_not_checked')
        self.deadline = time.monotonic() + self.max_run_s
        self.initial_lift = self._lift_now()
        started = self.arm.dispatch('start', {})
        self._check(started.get('state') == 'ready', str(started.get('error')))
        self._require_arms_idle()
        left_now, right_now = self._current_deg()
        self.home_left = symmetric_deg_to_left_raw([left_now[field] for field in ARM_JOINT_FIELDS])
        self.home_right = symmetric_deg_to_right_raw([right_now[field] for field in ARM_JOINT_FIELDS], self.signs)
        self._area_clear()
        self._measure()

    def _align_only(self):
        """Move the base until the box is level with the robot where it can be seen whole, and stop there.

        Nothing but the base moves: the torso and the arms are left as they
        are. This is the first step of trying the card on the robot, before
        the arms are trusted near a box.
        """
        self._begin_pick()
        seen = self._align(self.robot)
        return {'result': 'aligned', 'box': seen, 'distance_cm': self.robot['align_distance_cm']}

    def _return_stages(self):
        return [('arms_up', (self.ready_raw['left'], self.ready_raw['right'])),
                ('lift_home', self.initial_lift), ('home', (self.home_left, self.home_right))]

    def _reach_over_box(self, robot, picking=False):
        """Get the arms to above the box, and stop there.

        Drives the last stretch up to the box on the base's own measure of
        the distance, raises the arms, lowers the torso, and puts the arms
        out so that the clamps hang a little above the top edges of the box's
        two side walls, trays up. Returns the box as it will be grasped.

        The arms are raised before the torso moves, and the card reads their
        angles to make sure they are: with the arms hanging at the robot's
        sides, a torso going down would carry them towards the floor.
        """
        # The box is measured where it can be seen whole; the base then
        # drives the rest of the way on the base's own measure of the distance.
        seen = self._align(robot)
        geometry = {**seen, 'distance_cm': robot['grasp_distance_cm']}
        height = lift_target(geometry, robot)
        self._check(height is not None, 'lift_out_of_range')
        above = self._grasp(geometry, robot, height, APPROACH_ABOVE_M)
        stages = [('arms_up', (self.ready_raw['left'], self.ready_raw['right'])),
                  ('lower', height), ('above', above[:2])]
        grasp = None
        if picking:
            grasp = self._grasp(geometry, robot, height)
            stages.extend([('grasp', grasp[:2]), ('pick_up', self.initial_lift), ('place', height)])
        self._preflight(stages + self._return_stages())
        self._area_clear()
        self._approach(robot)
        # The arms are raised before the torso moves, so that a torso going
        # down cannot carry them into the floor.
        self._raise_arms()
        self._lift_to(height)
        self._move_joints(above[0], above[1], above[2])
        return geometry, grasp

    def _raise_only(self):
        """Raise the arms to the pose they are raised to before the torso goes down, and stop there.

        For trying that pose on the robot on its own: neither the base nor
        the torso moves, and nothing is looked for in the picture. Where the
        arms were is kept, and `retract` puts them back.
        """
        self._check(self.robot.get('measured') is True and all(k in self.robot for k in ROBOT_DIMENSIONS),
                    'robot_dimensions_not_measured')
        self._check(self.camera_trusted, 'camera_pose_not_checked')
        self.deadline = time.monotonic() + self.max_run_s
        self.initial_lift = self._lift_now()
        started = self.arm.dispatch('start', {})
        self._check(started.get('state') == 'ready', str(started.get('error')))
        self._require_arms_idle()
        left_now, right_now = self._current_deg()
        self.home_left = symmetric_deg_to_left_raw([left_now[field] for field in ARM_JOINT_FIELDS])
        self.home_right = symmetric_deg_to_right_raw([right_now[field] for field in ARM_JOINT_FIELDS], self.signs)
        self._raise_arms()
        self._log('raised', left=[round(v, 1) for v in left_now.values()], right=[round(v, 1) for v in right_now.values()])
        return {'result': 'raised', 'arms_deg': dict(zip(ARM_JOINT_FIELDS, ARMS_UP_DEG))}

    def _approach_only(self):
        """Go up to the box and put the arms out above it, and stop there.

        The second step of trying the card on the robot: the arms come near
        the box for the first time, and do not touch it. The wrists end a
        little above the top edges of the box's two side walls, trays up and
        fingers over them. What the card did is left as it is, for someone to
        look at; `retract` puts it back.
        """
        self._begin_pick()
        geometry, _ = self._reach_over_box(self.robot)
        self._log('over_the_box', **geometry)
        return {'result': 'over_the_box', 'box': geometry, 'torso_m': self.lift_position}

    def _retract_only(self):
        """Put the arms back where they were, and the torso where it was, after a raise or an approach.

        If the torso is lower than it was, as it is after an approach, the
        arms are raised first, if they are not already: the torso then goes
        back up without carrying arms that hang or reach out. Only when the
        torso is back are the arms put back where they were, so that they do
        not hang while the torso is low. After a raise the torso has not
        moved, and the arms are simply put back.
        """
        self._check(self.initial_lift is not None, 'nothing_to_put_back')
        self.deadline = time.monotonic() + self.max_run_s
        self._area_clear()
        torso_is_low = self._lift_now() < self.initial_lift - 0.005
        self._preflight(self._return_stages() if torso_is_low else self._return_stages()[-1:])
        if torso_is_low:
            self._raise_arms()
            self._lift(self.initial_lift)
        self._retract()
        self.grasp_lift = None
        return {'result': 'retracted', 'torso_was_low': torso_is_low}

    def _pick(self):
        self._begin_pick()
        for attempt, distance in enumerate([self.robot['grasp_distance_cm']] + self.retry_cm):
            robot = {**self.robot, 'grasp_distance_cm': distance}
            geometry, grasp = self._reach_over_box(robot, picking=True)
            self._move_joints(grasp[0], grasp[1], grasp[2])
            self._log('grasp', **geometry)
            self._lift_to(self.initial_lift)
            if self._verify_grasp():
                self.grasp_lift = lift_target(geometry, robot)
                return {'result': 'holding', 'retried': attempt > 0, 'box': geometry}
            self._preflight(self._return_stages()[-1:])
            self._retract()
        raise RuntimeError('not_grasped')

    def _fail(self, error):
        raise RuntimeError(error)

    def _retract(self):
        """Put the arms back where they were before the grasp began."""
        self._move_joints(self.home_left, self.home_right)

    def _place(self):
        """Set the box down: the torso returns to the height it grasped at, then the arms open."""
        self._check(self.grasp_lift is not None, 'nothing_held')
        self.deadline = time.monotonic() + self.max_run_s
        self._area_clear()
        self._preflight([('place', self.grasp_lift)] + self._return_stages())
        self._area_clear()
        self._lift(self.grasp_lift)
        self._raise_arms()
        self._lift(self.initial_lift)
        self._retract()
        self.grasp_lift = None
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
                    'camera_pose_checked': self.camera_trusted, 'latest': self.latest}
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
                    'dimensions_measured': self.robot.get('measured') is True, 'camera_pose_checked': self.camera_trusted}
        if action == 'cancel':
            with self.lock:
                active = self.active
            if not active:
                return {'state': 'idle'}
            self.cancelled.set()
            self._safe_stop()
            return {'state': 'cancelling', 'action_id': active}
        if action in ('align', 'raise', 'approach', 'pick', 'retract', 'place'):
            try:
                _require_confirmation(args if isinstance(args, dict) else {})
            except ValueError as exc:
                return {'state': 'error', 'error': str(exc)}
            return self._begin({'align': self._align_only, 'raise': self._raise_only, 'approach': self._approach_only,
                                'pick': self._pick, 'retract': self._retract_only, 'place': self._place}[action])
        return {'state': 'error', 'error': 'unknown_action:' + action}
