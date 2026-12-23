"""Read-only PiPER follower feedback for a shared task start profile."""

from contextlib import ExitStack
from dataclasses import dataclass, replace
from functools import partial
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

from common.vendor_runtime import action_schema, jsonable, tool


NAME = 'piper_start_readiness'
SIDES = ('left', 'right')
ARM_STATUS = 0x2A1
JOINT_PAIRS = (0x2A5, 0x2A6, 0x2A7)
GRIPPER = 0x2A8
FEEDBACK_IDS = (ARM_STATUS, *JOINT_PAIRS, GRIPPER)
DASHBOARD_FPS = 20
VERIFY = '核验当前是否到位'
RECORD = '记录当前位置为起始姿态'
VERIFY_EN = 'Verify start pose'
RECORD_EN = 'Record current pose'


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
        stale_ms = bounded(config.get('stale_ms', 350), 100, 2000, 'stale_ms')
        return cls(profile, arms,
                   bounded(config.get('joint_tolerance_deg', 0.5), 0.01, 20, 'joint_tolerance_deg'),
                   bounded(config.get('gripper_tolerance_mm', 1), 0.01, 20, 'gripper_tolerance_mm'),
                   stale_ms / 1000,
                   bounded(config.get('max_skew_ms', 100), 10, stale_ms, 'max_skew_ms') / 1000,
                   bounded(config.get('settle_ms', 300), 50, 5000, 'settle_ms') / 1000)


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
        samples[frame] = (stamp, values)
        if self.stable_since is None:
            return
        interrupted = previous and stamp - previous[0] > self.settings.stale_s
        if interrupted or self._out_of_spec(side, frame, values):
            self.stable_since = None

    def _out_of_spec(self, side, frame, values):
        target = self.settings.arms[side]
        if frame == GRIPPER:
            width, fault = values
            return fault or abs(deviation(width, target.gripper_mm)) > self.settings.gripper_tolerance_mm
        if frame in JOINT_PAIRS:
            index = 2 * JOINT_PAIRS.index(frame)
            return any(abs(deviation(a, b)) > self.settings.joint_tolerance_deg
                       for a, b in zip(values, target.joints_deg[index:index + 2]))
        return any(values)

    def snapshot(self, now):
        blockers = []
        arms = {}
        stamps = []
        for side in SIDES:
            target = self.settings.arms[side]
            samples = self.samples[side]
            feedback = {frame: values for frame, (stamp, values) in samples.items()
                        if 0 <= now - stamp <= self.settings.stale_s}
            timestamps = [samples[frame][0] for frame in feedback]
            stamps.extend(timestamps)
            actuals = [angle for frame in JOINT_PAIRS for angle in feedback.get(frame, (None, None))]
            joints = [metric(f'J{index}', desired, actual, self.settings.joint_tolerance_deg)
                      for index, (desired, actual) in enumerate(zip(target.joints_deg, actuals), 1)]
            width, gripper_fault = feedback.get(GRIPPER, (None, None))
            gripper = metric('gripper', target.gripper_mm, width, self.settings.gripper_tolerance_mm)
            arm_status = feedback.get(ARM_STATUS)
            if len(feedback) < len(FEEDBACK_IDS):
                blockers.append({'side': side, 'code': 'feedback_unavailable'})
            if (arm_status and any(arm_status)) or gripper_fault:
                blockers.append({'side': side, 'code': 'controller_status',
                                 'arm_status': arm_status, 'gripper_fault_bits': gripper_fault})
            blockers.extend({'side': side, 'code': 'outside_tolerance', **row}
                            for row in (*joints, gripper) if row['state'] == 'outside_tolerance')
            arms[side] = {'interface': target.interface, 'joints': joints, 'gripper': gripper,
                          'feedback_age_ms': round(1000 * (now - min(timestamps))) if timestamps else None,
                          'connection_error': self.connection_errors[side]}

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
        self.monitor = self.configuration_error = None
        if self.enabled:
            try:
                self.monitor = Readiness(self._load_pose(config))
            except (OSError, TypeError, ValueError) as exc:
                self.configuration_error = str(exc)
        self.lifecycle_lock = threading.RLock()
        self.data_lock = threading.Lock()
        self.stopped = threading.Event()
        self.node = None
        self.workers = []
        self.record_lock = threading.Lock()

    def _load_pose(self, config):
        settings = Settings.from_config(config)
        if self.pose_file is None or not self.pose_file.exists():
            return settings
        recorded = Settings.from_config({**config, **json.loads(self.pose_file.read_text())})
        if any(recorded.arms[side].interface != settings.arms[side].interface for side in SIDES):
            raise ValueError('Saved start pose belongs to a different follower CAN mapping')
        return replace(settings, profile=recorded.profile, arms=recorded.arms)

    def get_tool(self):
        actions = {
            (VERIFY if self.chinese_ui else VERIFY_EN): ([], 'Check the current pose against the active start pose'),
            'info': (['profile'], 'Read monitor state, optionally checking the expected task profile'),
            'start': ([], 'Start read-only follower feedback monitoring'),
            'stop': ([], 'Stop monitoring'),
        }
        if self.pose_file is not None:
            record = RECORD if self.chinese_ui else RECORD_EN
            actions[record] = ([], 'Record the current stationary pose as the reference. Does not move the arms.')
        schema = action_schema(actions, {'profile': {'type': 'string',
                                                     'title': '任务配置编号' if self.chinese_ui else 'Task start profile'}})
        schema['properties']['action']['title'] = '操作' if self.chinese_ui else 'Action'
        description = ('Verify both PiPER followers and grippers against a shared capture '
                       'and inference start profile. View deviations and blockers in Monitor.')
        return {**tool(NAME, 'sensor', description, schema, topic_out=self.topics),
                'title': 'PiPER Dual-Arm Start Readiness'}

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
            from agilex.piper.start_readiness_dashboard import render_dashboard

            self.monitor = Readiness(self.monitor.settings)
            self.stopped.clear()
            node = self.ros2.rclpy.create_node(self.node_name, context=self.ros2.ctx_core)
            self.node = node
            try:
                streams = ((String, 10, 0.2, None), (CompressedImage, 1, 1 / DASHBOARD_FPS, render_dashboard))
                for output, (message_type, depth, period, renderer) in zip(self.topics, streams):
                    publisher = node.create_publisher(message_type, output['topic'], depth)
                    node.create_timer(period, partial(self._publish, node, publisher, message_type, renderer))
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

    def _publish(self, node, publisher, message_type, renderer):
        with self.lifecycle_lock:
            if self.node is not node or (renderer is not None and publisher.get_subscription_count() == 0):
                return
            result = self.info()
            message = message_type()
            if renderer is None:
                message.data = json.dumps(result, allow_nan=False)
                publisher.publish(message)
                return
            logger = node.get_logger()
        try:
            message.format, message.data = 'jpeg', renderer(result)
        except Exception as exc:
            logger.error(f'Start readiness dashboard render failed: {exc}', throttle_duration_sec=5.0)
            return
        with self.lifecycle_lock:
            if self.node is node:
                message.header.stamp = node.get_clock().now().to_msg()
                publisher.publish(message)

    def _record_feedback(self):
        result = self.info()
        if result['readiness'] == 'unavailable' or any(
                item['code'] == 'controller_status' for item in result['blockers']):
            raise ValueError('双臂反馈缺失、不同步或有故障，未记录位置。')
        return {side: Target(arm['interface'], tuple(joint['actual'] for joint in arm['joints']),
                             arm['gripper']['actual']) for side, arm in result['arms'].items()}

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
                self._save_pose({'profile': profile, **jsonable(latest)})
                self.monitor.settings = replace(self.monitor.settings, profile=profile, arms=latest)
                self.monitor.stable_since = None
            return {'status': '已记录当前位置为起始姿态', 'profile': profile}

    def _save_pose(self, saved):
        try:
            with ExitStack() as cleanup:
                with tempfile.NamedTemporaryFile('w', dir=self.pose_file.parent,
                                                 prefix='.start-readiness-', delete=False) as stream:
                    temporary = Path(stream.name)
                    cleanup.callback(temporary.unlink, missing_ok=True)
                    json.dump(saved, stream, allow_nan=False)
                    stream.flush()
                    os.fsync(stream.fileno())
                temporary.replace(self.pose_file)
        except OSError as exc:
            raise ValueError('无法保存起始姿态，请检查工位存储。') from exc

    def dispatch(self, action, args):
        if action == 'start':
            return self.start()
        if action == 'stop':
            return self.stop()
        if action in (RECORD, RECORD_EN):
            return self.record()
        if action not in (VERIFY, VERIFY_EN, 'check', 'info', NAME):
            raise ValueError('Start readiness supports only read-only checks and monitor lifecycle')
        check = action == 'check' or (action == 'info' and 'profile' in args)
        profile = args.get('profile') if check else None
        if check and (not isinstance(profile, str) or not profile):
            raise ValueError('Expected task profile must be a nonempty string')
        result = self.info()
        if check and result['profile'] != profile:
            result.update(ready=False, readiness='unavailable')
            result['blockers'].append({'code': 'profile_mismatch', 'expected_profile': profile})
        if action not in (VERIFY, VERIFY_EN):
            return result
        messages = {'ready': '双臂已到达起始姿态', 'not_ready': '双臂尚未到位，请查看监控',
                    'settling': '等待双臂反馈稳定', 'unavailable': '暂时无法核验，请查看监控'}
        return {'status': messages[result['readiness']], 'ready': result['ready'], 'blockers': result['blockers']}
