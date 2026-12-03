"""Read-only PiPER follower feedback for a shared task start profile."""

from dataclasses import asdict, dataclass, replace
from hashlib import sha256
import json
import math
import os
from pathlib import Path
import re
import struct
import tempfile
import threading
import time
from uuid import uuid4

from common.vendor_runtime import action_schema, tool


NAME = 'piper_start_readiness'
SIDES = ('left', 'right')
ARM_STATUS = 0x2A1
JOINT_PAIRS = (0x2A5, 0x2A6, 0x2A7)
GRIPPER = 0x2A8
FEEDBACK_IDS = (ARM_STATUS, *JOINT_PAIRS, GRIPPER)
DASHBOARD_FPS = 20
VERIFY = '核验当前是否到位'
RECORD = '记录当前位置为起始姿态'
VERIFY_ACTIONS = ('Verify start pose', VERIFY)
RECORD_ACTIONS = ('Record current pose', RECORD)


def bounded(value, low, high, name):
    if type(value) not in (float, int) or not low <= value <= high:
        raise ValueError(f'{name} must be a number between {low} and {high}')
    return float(value)


@dataclass(frozen=True)
class Target:
    interface: str
    joints_deg: tuple
    gripper_mm: float


@dataclass(frozen=True)
class Settings:
    profile: str
    arms: dict
    joint_tolerance_deg: float
    gripper_tolerance_mm: float
    stale_s: float
    skew_s: float
    settle_s: float

    @classmethod
    def from_config(cls, config):
        profile = config.get('profile')
        if not isinstance(profile, str) or not re.fullmatch(r'[a-zA-Z0-9][a-zA-Z0-9_.-]{0,31}', profile):
            raise ValueError('profile must identify the shared capture and inference start configuration')
        arms = {}
        for side in SIDES:
            arm = config.get(side)
            if not isinstance(arm, dict):
                raise ValueError(f'{side} follower configuration is required')
            interface = arm.get('interface')
            if not isinstance(interface, str) or not re.fullmatch(r'[a-zA-Z0-9_.-]{1,15}', interface):
                raise ValueError(f'{side}.interface must name the verified follower CAN interface')
            joints = arm.get('joints_deg', [0] * 6)
            if not isinstance(joints, list) or len(joints) != 6:
                raise ValueError(f'{side}.joints_deg must contain six target angles')
            arms[side] = Target(interface, tuple(bounded(value, -180, 180, f'{side}.joints_deg')
                                                for value in joints),
                                bounded(arm.get('gripper_mm'), -100, 100, f'{side}.gripper_mm'))
        if arms['left'].interface == arms['right'].interface:
            raise ValueError('left and right followers require distinct CAN interfaces')
        def number(name, default, low, high):
            return bounded(config.get(name, default), low, high, name)

        stale_ms = number('stale_ms', 350, 100, 2000)
        return cls(profile, arms, number('joint_tolerance_deg', 0.5, 0.01, 20),
                   number('gripper_tolerance_mm', 1, 0.01, 20), stale_ms / 1000,
                   number('max_skew_ms', 100, 10, stale_ms) / 1000,
                   number('settle_ms', 300, 50, 5000) / 1000)

    def with_recorded_pose(self, profile, arms):
        recorded = replace(self, profile=profile, arms=arms)
        identity = sha256(json.dumps(asdict(recorded), sort_keys=True).encode()).hexdigest()
        return replace(recorded, profile=f'pose-{identity[:24]}')


def open_receiver(interface):
    import can

    return can.Bus(interface='socketcan', channel=interface, ignore_config=True,
                   receive_own_messages=False, ignore_rx_error_frames=True,
                   can_filters=[{'can_id': frame, 'can_mask': 0x7FF, 'extended': False}
                                for frame in FEEDBACK_IDS])


def decode_feedback(message, wall_time, monotonic_time, stale_s):
    frame = message.arbitration_id
    data = message.data
    if (frame not in FEEDBACK_IDS or not message.is_rx or message.is_extended_id
            or message.is_fd or message.is_error_frame or message.is_remote_frame
            or len(data) != 8):
        return None
    age = wall_time - message.timestamp
    if not math.isfinite(age) or not -0.005 <= age <= stale_s:
        return None
    if frame in JOINT_PAIRS:
        values = tuple(raw / 1000 for raw in struct.unpack('>ii', data))
    elif frame == GRIPPER:
        # Legacy width feedback is a signed micrometre count. Byte six holds
        # six fault bits plus the enable and homing indicators.
        values = (struct.unpack_from('>i', data)[0] / 1000, data[6] & 0x3F)
    else:
        values = (data[1], int.from_bytes(data[6:8], 'big'))
    return frame, monotonic_time - max(age, 0), values


def deviation(actual, target):
    # Legacy feedback is quantized to 0.001 degrees or millimetres.
    return round(actual - target, 6)


def metric(name, target, actual, tolerance):
    delta = deviation(actual, target) if actual is not None else None
    return {'name': name, 'target': target, 'actual': actual, 'deviation': delta,
            'tolerance': tolerance, 'state': 'unavailable' if delta is None else
            'outside_tolerance' if abs(delta) > tolerance else 'in_tolerance'}


class Readiness:
    """Track fresh, coherent received samples. The caller serializes access."""

    def __init__(self, settings):
        self.settings = settings
        self.samples = {side: {} for side in SIDES}
        self.connection_errors = dict.fromkeys(SIDES)
        self.stable_since = None

    def set_error(self, side, error):
        self.connection_errors[side] = error
        if error is not None:
            self.samples[side].clear()
            self.stable_since = None

    def accept(self, side, frame, stamp, values):
        samples = self.samples[side]
        previous = samples.get(frame)
        if previous and stamp <= previous[0]:
            return
        if previous and stamp - previous[0] > self.settings.stale_s:
            self.stable_since = None
        samples[frame] = (stamp, values)
        arm = self.settings.arms[side]
        if frame in JOINT_PAIRS:
            index = 2 * JOINT_PAIRS.index(frame)
            tolerance = self.settings.joint_tolerance_deg
            outside = any(abs(deviation(actual, target)) > tolerance
                          for actual, target in zip(values, arm.joints_deg[index:index + 2]))
        elif frame == GRIPPER:
            width, fault = values
            outside = fault or abs(deviation(width, arm.gripper_mm)) > self.settings.gripper_tolerance_mm
        else:
            outside = any(values)
        if outside:
            self.stable_since = None

    def snapshot(self, now):
        blockers = []
        arms = {}
        stamps = []
        for side in SIDES:
            target = self.settings.arms[side]
            fresh = {frame: sample for frame, sample in self.samples[side].items()
                     if 0 <= now - sample[0] <= self.settings.stale_s}
            stamps.extend(sample[0] for sample in fresh.values())
            pairs = [fresh[frame][1] if frame in fresh else (None, None) for frame in JOINT_PAIRS]
            joints = [metric(f'J{index}', desired, actual, self.settings.joint_tolerance_deg)
                      for index, (desired, actual) in
                      enumerate(zip(target.joints_deg, (value for pair in pairs for value in pair)), 1)]
            width, gripper_fault = fresh[GRIPPER][1] if GRIPPER in fresh else (None, None)
            gripper = metric('gripper', target.gripper_mm, width, self.settings.gripper_tolerance_mm)
            arm_status = fresh[ARM_STATUS][1] if ARM_STATUS in fresh else None
            if len(fresh) < len(FEEDBACK_IDS):
                blockers.append({'side': side, 'code': 'feedback_unavailable'})
            if (arm_status and any(arm_status)) or gripper_fault:
                blockers.append({'side': side, 'code': 'controller_status',
                                 'arm_status': arm_status, 'gripper_fault_bits': gripper_fault})
            for reading in (*joints, gripper):
                if reading['state'] == 'outside_tolerance':
                    blockers.append({'side': side, 'code': 'outside_tolerance', **reading})
            arms[side] = {'interface': target.interface, 'joints': joints, 'gripper': gripper,
                          'feedback_age_ms': round(1000 * (now - min(s[0] for s in fresh.values())))
                          if fresh else None, 'connection_error': self.connection_errors[side]}

        complete = len(stamps) == len(FEEDBACK_IDS) * len(SIDES)
        coherent = complete and max(stamps) - min(stamps) <= self.settings.skew_s
        if complete and not coherent:
            blockers.append({'code': 'feedback_unsynchronized'})
        if blockers:
            self.stable_since = None
            readiness = 'not_ready' if coherent else 'unavailable'
        else:
            if self.stable_since is None:
                self.stable_since = max(stamps)
            readiness = ('ready' if min(stamps) >= self.stable_since + self.settings.settle_s
                         else 'settling')
        return {'profile': self.settings.profile, 'readiness': readiness, 'ready': readiness == 'ready',
                'arms': arms, 'blockers': blockers}


class StartReadiness:
    def __init__(self, config, namespace, ros2, data_dir=None):
        namespace = namespace.strip('/')
        base = f'/{namespace}/{NAME}'
        self.node_name = f'{NAME}_{namespace.split("/", 1)[0]}'
        self.topics = [{'topic': base, 'format': 'data/json'},
                       {'topic': f'{base}/dashboard', 'format': 'image/jpeg'}]
        self.ros2 = ros2
        self.enabled = config.get('enabled') is True
        self.chinese_ui = config.get('ui_language') == 'zh'
        self.pose_file = (Path(data_dir) / 'start-readiness-pose.json'
                          if data_dir is not None and config.get('allow_pose_recording') is True else None)
        self.configuration_error = None
        self.monitor = None
        if self.enabled:
            try:
                settings = Settings.from_config(config)
                if self.pose_file is not None and self.pose_file.exists():
                    settings = self._load_pose(config, settings)
                self.monitor = Readiness(settings)
            except (OSError, TypeError, ValueError) as exc:
                self.configuration_error = str(exc)
        self.lifecycle_lock = threading.RLock()
        self.data_lock = threading.Lock()
        self.stopped = threading.Event()
        self.node = None
        self.workers = []
        self.record_lock = threading.Lock()

    def _load_pose(self, config, settings):
        saved = json.loads(self.pose_file.read_text())
        recorded = Settings.from_config({**config, **saved})
        if any(recorded.arms[side].interface != settings.arms[side].interface for side in SIDES):
            raise ValueError('Saved start pose belongs to a different follower CAN mapping')
        return settings.with_recorded_pose(recorded.profile, recorded.arms)

    def get_tool(self):
        verify = VERIFY if self.chinese_ui else VERIFY_ACTIONS[0]
        record = RECORD if self.chinese_ui else RECORD_ACTIONS[0]
        actions = {
            verify: ([], 'Check the current pose against the active start pose'),
            'info': (['profile'], 'Read monitor state, optionally checking the expected task profile'),
            'start': ([], 'Start read-only follower feedback monitoring'),
            'stop': ([], 'Stop monitoring'),
        }
        if self.pose_file is not None:
            actions[record] = ([], 'Record the current stationary pose as the reference. Does not move the arms.')
        schema = action_schema(actions, {'profile': {'type': 'string',
                                                     'title': '任务配置编号' if self.chinese_ui else 'Task start profile'}})
        schema['properties']['action']['title'] = '操作' if self.chinese_ui else 'Action'
        definition = tool(NAME, 'sensor',
                          'Verify both PiPER followers and grippers against a shared capture '
                          'and inference start profile. View deviations and blockers in Monitor.',
                          schema, topic_out=self.topics)
        definition['title'] = 'PiPER Dual-Arm Start Readiness'
        return definition

    def start(self):
        with self.lifecycle_lock:
            if not self.enabled or self.node is not None:
                return {'state': 'running' if self.node is not None else 'idle'}
            if self.configuration_error:
                raise ValueError(self.configuration_error)
            if self.ros2.executor_core is None:
                raise RuntimeError('Start readiness requires a Core DDS domain')
            from sensor_msgs.msg import CompressedImage
            from std_msgs.msg import String

            self.monitor = Readiness(self.monitor.settings)
            self.stopped.clear()
            node = self.ros2.rclpy.create_node(self.node_name, context=self.ros2.ctx_core)
            self.node = node
            try:
                state = node.create_publisher(String, self.topics[0]['topic'], 10)
                image = node.create_publisher(CompressedImage, self.topics[1]['topic'], 1)
                node.create_timer(0.2, lambda: self._publish_state(node, state, String))
                node.create_timer(1 / DASHBOARD_FPS, lambda: self._publish_dashboard(node, image, CompressedImage))
                self.ros2.executor_core.add_node(node)
                for side, target in self.monitor.settings.arms.items():
                    worker = threading.Thread(target=self._receive, args=(side, target.interface),
                                              name=f'{NAME}_{side}', daemon=True)
                    worker.start()
                    self.workers.append(worker)
            except Exception:
                self.stop()
                raise
            return {'state': 'running'}

    def stop(self):
        with self.lifecycle_lock:
            if self.node is not None:
                self.stopped.set()
                for worker in self.workers:
                    worker.join()
                self.workers.clear()
                node, self.node = self.node, None
                self.ros2.executor_core.remove_node(node)
                node.destroy_node()
            return {'state': 'idle'}

    def _receive(self, side, interface):
        from can import CanError

        while not self.stopped.is_set():
            try:
                with open_receiver(interface) as receiver:
                    with self.data_lock:
                        self.monitor.set_error(side, None)
                    while not self.stopped.is_set():
                        message = receiver.recv(0.15)
                        if message is None:
                            continue
                        feedback = decode_feedback(message, time.time(), time.monotonic(),
                                                   self.monitor.settings.stale_s)
                        if feedback is not None:
                            with self.data_lock:
                                self.monitor.accept(side, *feedback)
            except (OSError, CanError) as exc:
                with self.data_lock:
                    self.monitor.set_error(side, str(exc))
                self.stopped.wait(0.5)

    def info(self):
        with self.lifecycle_lock, self.data_lock:
            state = {'state': 'running' if self.node is not None else 'idle', 'topic_out': self.topics}
            if self.node is not None:
                return {**state, **self.monitor.snapshot(time.monotonic())}
            profile = self.monitor.settings.profile if self.monitor is not None else None
            if not self.enabled:
                blocker = {'code': 'disabled_by_config'}
            elif self.configuration_error:
                blocker = {'code': 'invalid_configuration', 'detail': self.configuration_error}
            else:
                blocker = {'code': 'monitor_stopped'}
            return {**state, 'profile': profile, 'readiness': 'unavailable', 'ready': False,
                    'arms': {}, 'blockers': [blocker]}

    def _publish_state(self, node, publisher, message_type):
        with self.lifecycle_lock:
            if self.node is node:
                message = message_type()
                message.data = json.dumps(self.info(), allow_nan=False)
                publisher.publish(message)

    def _publish_dashboard(self, node, publisher, message_type):
        from agilex.piper.start_readiness_dashboard import render_dashboard

        with self.lifecycle_lock:
            if self.node is not node or publisher.get_subscription_count() == 0:
                return
            result = self.info()
            logger = node.get_logger()
        try:
            image = render_dashboard(result)
        except Exception as exc:
            logger.error(f'Start readiness dashboard render failed: {exc}', throttle_duration_sec=5.0)
            return
        with self.lifecycle_lock:
            if self.node is node:
                message = message_type()
                message.header.stamp = node.get_clock().now().to_msg()
                message.format, message.data = 'jpeg', image
                publisher.publish(message)

    def _record_feedback(self):
        result = self.info()
        if result['readiness'] == 'unavailable' or any(
                item['code'] == 'controller_status' for item in result['blockers']):
            raise ValueError('双臂反馈缺失、不同步或有故障，未记录位置。')
        return {side: Target(arm['interface'], tuple(float(joint['actual']) for joint in arm['joints']),
                             float(arm['gripper']['actual']))
                for side, arm in result['arms'].items()}

    def record(self):
        if self.pose_file is None:
            raise ValueError('当前配置未启用记录位置。')
        with self.record_lock:
            with self.lifecycle_lock:
                node = self.node
                first = self._record_feedback()
            deadline = time.monotonic() + 0.3
            while True:
                time.sleep(0.05)
                latest = self._record_feedback()
                for side, arm in latest.items():
                    initial = first[side]
                    if (any(abs(deviation(a, b)) > 0.2 for a, b in zip(arm.joints_deg, initial.joints_deg))
                            or abs(deviation(arm.gripper_mm, initial.gripper_mm)) > 0.5):
                        raise ValueError('请保持两台从臂和夹爪静止后再记录位置。')
                if time.monotonic() >= deadline:
                    break
            with self.lifecycle_lock, self.data_lock:
                if self.node is not node:
                    raise ValueError('监控已重启，请重新记录位置。')
                profile = f'pose-{uuid4().hex[:24]}'
                saved = {'profile': profile, **{side: asdict(arm) for side, arm in latest.items()}}
                settings = self.monitor.settings.with_recorded_pose(profile, latest)
                self._save_pose(saved)
                self.monitor.settings = settings
                self.monitor.stable_since = None
            return {'status': '已记录当前位置为起始姿态', 'profile': settings.profile}

    def _save_pose(self, saved):
        path = self.pose_file
        temporary = None
        try:
            with tempfile.NamedTemporaryFile('w', dir=path.parent, prefix='.start-readiness-', delete=False) as stream:
                temporary = Path(stream.name)
                json.dump(saved, stream, allow_nan=False)
                stream.flush()
                os.fsync(stream.fileno())
            temporary.replace(path)
        except OSError as exc:
            raise ValueError('无法保存起始姿态，请检查工位存储。') from exc
        finally:
            if temporary is not None:
                temporary.unlink(missing_ok=True)

    def dispatch(self, action, args):
        if action == 'start':
            return self.start()
        if action == 'stop':
            return self.stop()
        if action in RECORD_ACTIONS:
            return self.record()
        if action not in (*VERIFY_ACTIONS, 'check', 'info', NAME):
            raise ValueError('Start readiness supports only read-only checks and monitor lifecycle')

        check_profile = action == 'check' or (action == 'info' and 'profile' in args)
        profile = args.get('profile') if check_profile else None
        if check_profile and (not isinstance(profile, str) or not profile):
            raise ValueError('Expected task profile must be a nonempty string')
        result = self.info()
        if action in VERIFY_ACTIONS:
            messages = {'ready': '双臂已到达起始姿态', 'not_ready': '双臂尚未到位，请查看监控',
                        'settling': '等待双臂反馈稳定', 'unavailable': '暂时无法核验，请查看监控'}
            return {'status': messages[result['readiness']], 'ready': result['ready'],
                    'blockers': result['blockers']}
        if check_profile and result['profile'] != profile:
            result.update(ready=False, readiness='unavailable')
            result['blockers'].append({'code': 'profile_mismatch', 'expected_profile': profile})
        return result
