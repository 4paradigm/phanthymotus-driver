"""TRON2 teach card: drag recording, local trajectory management, and guarded ServoJ playback.

Designed to match the Dobot CRA `teach` card contract (`start_trajectory`,
`stop_trajectory`, `list_trajectories`, `delete_trajectory`, `play`, `pause`,
`resume`, `stop_motion`, `info`, `start`, `stop`) while reusing TRON2's native
asyncio RobotReader, 16-axis ServoJ stream, paired gripper transport, and ACP
completion delivery.
"""

from __future__ import annotations

import asyncio
import json
import math
import os
import time
from collections import deque
from uuid import uuid4

from completion import (
    STABILITY_DEG,
    STABILITY_SECONDS,
    TOLERANCE_DEG,
    VELOCITY_RAW_TOLERANCE,
)
from gripper import state_data as parse_gripper_state
from skeleton import skeleton_stream
from teach_store import (
    DEFAULT_MAX_RECORDING_S,
    MAX_BYTES,
    MAX_POINTS,
    MAX_RECORDING_S_LIMIT,
    SAMPLE_MS,
    TrajectoryStore,
    check_joints,
    resample_raw_samples,
)
from trajectory import MAX_ACCEL_DEG, MAX_FEEDBACK_AGE, TRACKING_DEG, smooth
from vendor import MoveError, motion_readiness

SERVO_PERIOD_S = 0.02
SERVO_RAMP_S = 0.5
SERVO_STALL_S = 0.1
SERVO_TRACKING_DEG = TRACKING_DEG
SERVO_TRACKING_WINDOW_S = 0.5
SERVO_SETTLE_S = 10.0

DEFAULT_POLL_INTERVAL_S = 0.05
DEFAULT_MAX_GAP_MS = 500.0
DEFAULT_DRAG_START_TIMEOUT_S = 15.0
DEFAULT_DRAG_EXIT_TIMEOUT_S = 15.0
DRAG_EXIT_DEBOUNCE_S = 0.05

GRIPPER_POLL_INTERVAL_S = 0.2
GRIPPER_CHANGE_THRESHOLD = 0.02

SPEED_TIERS = {'0.25x': 0.25, '0.5x': 0.5, '1x': 1.0, '1.5x': 1.5, '2x': 2.0}
APPROACH_TIERS_DEG_S = {'slow': 15.0, 'normal': 30.0, 'fast': 45.0}

ASYNC_ACTIONS = ('start_trajectory', 'stop_trajectory', 'play', 'pause', 'resume', 'stop_motion')
SYNC_ACTIONS = ('info', 'start', 'stop', 'list_trajectories', 'delete_trajectory')
ALL_ACTIONS = SYNC_ACTIONS + ASYNC_ACTIONS
ALLOWED_PARAMS = {
    'action', 'name', 'speed', 'approach_speed', 'pause_at_start',
    'return_to_start', 'include_gripper', 'confirm_move', 'instance_id', '_trace_id',
}


def _positive_number(value, label: str, *, maximum: float) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
        raise ValueError(f'{label} must be a positive number')
    if value > maximum:
        raise ValueError(f'{label} must not exceed {maximum:g}')
    return float(value)


def _flag(args: dict, field: str, default: bool) -> bool:
    value = args.get(field)
    if value is None:
        return default
    if type(value) is bool:
        return value
    if type(value) is str and value.strip().lower() in ('true', 'false'):
        return value.strip().lower() == 'true'
    raise ValueError(f'{field} must be true or false')


def _require_confirm(args: dict) -> None:
    if args.get('confirm_move') is not True:
        raise ValueError('confirm_move=true is required')


def _upper_limb_feedback(reader) -> tuple[dict, list[float], list[float]]:
    sample = reader.sample('joint_state')
    packet = skeleton_stream(sample, reader.configuration)
    if not packet['status']['available'] or len(packet['joints']) != 16:
        raise MoveError('Fresh 16-joint DACH feedback is required', False, 'teach_feedback')
    joints = {j['idx']: j for j in packet['joints']}
    q = [joints[i]['q'] for i in range(16)]
    dq = [joints[i].get('dq') for i in range(16)]
    check_joints(q)
    return sample, q, dq


def _max_angle_deg(a: list[float], b: list[float]) -> float:
    return max(abs(math.degrees(x - y)) for x, y in zip(a, b))


def _stationary_velocity(dq: list) -> bool:
    return all(
        v is not None and not isinstance(v, bool) and isinstance(v, (int, float))
        and math.isfinite(v) and abs(v) <= VELOCITY_RAW_TOLERANCE
        for v in dq
    )


def _approach_duration(start_q: list[float], target_q: list[float], speed_deg_s: float) -> float:
    travel = _max_angle_deg(start_q, target_q)
    if travel <= 1e-6:
        return 0.0
    # Quintic peak velocity is 15/8 * travel / duration; peak accel is 10/sqrt(3) * travel / duration^2.
    by_vel = (15.0 / 8.0) * travel / speed_deg_s
    by_acc = math.sqrt((10.0 / math.sqrt(3.0)) * travel / MAX_ACCEL_DEG)
    return max(0.2, by_vel, by_acc)


class _ApproachSegment:
    """Smooth C2 quintic transition between two 16-axis poses (supports pause/resume)."""

    def __init__(self, start_q: list[float], target_q: list[float], duration_s: float,
                 target_grippers: list[float] | None = None, *, label: str = 'approach'):
        self.start_q = list(start_q)
        self.target_q = list(target_q)
        self.duration_ms = max(1.0, float(duration_s) * 1000.0)
        self.target_grippers = list(target_grippers) if target_grippers is not None else None
        self.label = label
        self.position_ms = 0.0

    def at(self, position_ms: float) -> tuple[list[float], list[float] | None]:
        t = max(0.0, min(1.0, position_ms / self.duration_ms))
        s = smooth(t)
        q = [a + s * (b - a) for a, b in zip(self.start_q, self.target_q)]
        return q, self.target_grippers


class ServoPlayback:
    """Time-indexed position along one resampled TRON2 recording (in ms of original take)."""

    def __init__(self, name: str, points: list[dict], sample_ms: int, speed: float, plan: dict | None = None):
        self.name = name
        self.points = points
        self.sample_ms = int(sample_ms)
        self.speed = float(speed)
        self.plan = plan or {}
        self.duration_ms = float((len(points) - 1) * self.sample_ms)
        self.position_ms = 0.0

    def at(self, position_ms: float) -> tuple[list[float], list[float] | None]:
        clamped = max(0.0, min(self.duration_ms, float(position_ms)))
        index = min(int(clamped // self.sample_ms), len(self.points) - 2)
        alpha = max(0.0, min(1.0, (clamped - index * self.sample_ms) / self.sample_ms))
        p0, p1 = self.points[index], self.points[index + 1]
        q = [a + alpha * (b - a) for a, b in zip(p0['joints_rad'], p1['joints_rad'])]
        g0, g1 = p0.get('grippers'), p1.get('grippers')
        if g0 is not None and g1 is not None:
            g = [a + alpha * (b - a) for a, b in zip(g0, g1)]
        else:
            g = list(g1) if g1 is not None else (list(g0) if g0 is not None else None)
        return q, g


class _Finished(Exception):
    """Internal signal that play/resume already produced its terminal status and result."""


class _RecorderSession:
    """Live drag-mode recording session running on the TRON2 asyncio loop."""

    def __init__(self, plugin: TeachPlugin, record: dict, *, include_gripper: bool):
        self.plugin = plugin
        self.record = record
        self.include_gripper = include_gripper
        self.stop_event = asyncio.Event()
        self.drag_started = asyncio.Event()
        self.finished = asyncio.Event()
        self.task: asyncio.Task | None = None
        self.reason: str | None = None
        self._sealed = False
        self.reported = False
        self.limit_reached = False
        self.drag_exited = False
        self.raw_samples: list[dict] = []
        self.points: list[dict] = []

    def request_stop(self, reason: str | None = None) -> bool:
        """reason=None is a normal stop_trajectory; any reason irrevocably marks incomplete."""
        if reason and self.reason is None and not self._sealed:
            self.reason = reason
        accepted = not self._sealed
        self.stop_event.set()
        return accepted

    def seal(self, reason: str | None) -> str | None:
        self._sealed = True
        if self.reason and (reason is None or self.reason not in reason):
            return f'{reason}; {self.reason}' if reason else self.reason
        return reason


class TeachPlugin:
    """TRON2 teach card aligned with Dobot CRA's teach interface and safety guarantees."""

    PREFIX = 'teach'

    def __init__(self, adapter, config: dict | None = None, *, store: TrajectoryStore | None = None,
                 drag_controller=None):
        self.adapter = adapter
        self.reader = adapter.reader
        settings = config or {}
        self.max_recording_s = _positive_number(
            settings.get('max_recording_s', DEFAULT_MAX_RECORDING_S),
            'teach.max_recording_s',
            maximum=MAX_RECORDING_S_LIMIT,
        )
        self.sample_ms = int(_positive_number(
            settings.get('sample_ms', SAMPLE_MS),
            'teach.sample_ms',
            maximum=500,
        ))
        if self.sample_ms < 10:
            raise ValueError('teach.sample_ms must be >= 10')
        self.poll_interval_s = _positive_number(
            settings.get('poll_interval_seconds', DEFAULT_POLL_INTERVAL_S),
            'teach.poll_interval_seconds',
            maximum=0.5,
        )
        self.max_gap_ms = _positive_number(
            settings.get('max_gap_ms', DEFAULT_MAX_GAP_MS),
            'teach.max_gap_ms',
            maximum=2000.0,
        )
        self.drag_start_timeout_s = _positive_number(
            settings.get('drag_start_timeout_s', DEFAULT_DRAG_START_TIMEOUT_S),
            'teach.drag_start_timeout_s',
            maximum=120.0,
        )
        self.drag_exit_timeout_s = _positive_number(
            settings.get('drag_exit_timeout_s', DEFAULT_DRAG_EXIT_TIMEOUT_S),
            'teach.drag_exit_timeout_s',
            maximum=600.0,
        )
        data_dir = os.environ.get('TRON2_TEACH_DATA_DIR') or settings.get('data_dir') or '/opt/phanthy-motus/data/tron2-teach'
        self.store = store if store is not None else TrajectoryStore(data_dir)
        # Optional hook: async def enter_drag() / async def exit_drag() if vendor SDK adds remote drag toggle.
        self.drag_controller = drag_controller

        self.closed = False
        self._shutting_down = False
        self._active: dict | None = None
        self._jobs: dict[str, dict] = {}
        self._recorder: _RecorderSession | None = None
        self._resume_context: dict | None = None
        self._blocked_reason: str | None = None
        self._last: dict | None = None
        self.contract_timeout = int(math.ceil(self.max_recording_s / 0.25 + 90))

    def get_tool(self, metadata_props: dict | None = None) -> dict:
        meta = metadata_props or {}
        action_descs = {
            'info': ([], '查看 TRON2 示教卡功能说明与参数契约（无运动副作用）'),
            'start_trajectory': (['name', 'include_gripper', 'confirm_move'],
                                 '开始录制本地轨迹（同名报错不覆盖）；确认 DACH 构型并进入柔顺拖拽模式后回调完成，随后后台持续采集 16 轴关节与可选双夹爪；操作者退出拖拽、达上限或异常时会主动回调通知'),
            'stop_trajectory': (['confirm_move'],
                                '结束录制：退出拖拽并等待 16 轴停稳后保存为本地轨迹；若操作者已提前退出拖拽，直接返回该录制结果'),
            'list_trajectories': ([], '列出本地轨迹名称、录制时间、时长、点数与完整性'),
            'delete_trajectory': (['name', 'confirm_move'], '按名称删除本地轨迹（录制、回放或暂停占用中禁止删除）'),
            'play': (['name', 'speed', 'approach_speed', 'pause_at_start', 'return_to_start', 'confirm_move'],
                     '核验碰撞保护开启且非拖拽模式后，平滑运动到轨迹起点并验到位（已在起点则跳过）；pause_at_start=true 时停在起点等待 resume；否则按 50 Hz ServoJ 同步回放 16 轴及双夹爪，return_to_start=true 时结束后回起点'),
            'pause': (['confirm_move'], '回放或过渡中沿路径 0.5 秒线性减速停稳并保持占用，等待 resume 或 stop_motion'),
            'resume': (['confirm_move'], '确认停稳、安全状态正常且仍在暂停位置（1° 内）后，沿路径 0.5 秒线性加速继续回放'),
            'stop_motion': (['confirm_move'], '立即停止 ServoJ 流发帧或中止录制，等待停稳并释放上肢占用'),
            'start': ([], '生命周期启用（不产生任何物理运动）'),
            'stop': ([], '生命周期停用并中止本卡在途录制或回放'),
        }
        return {
            'name': self.PREFIX,
            'type': 'actuator',
            'multiInstance': False,
            'description': 'TRON2 双臂 14 轴 + 头部 2 轴 + 左右双夹爪示教录制、本地轨迹管理与 ServoJ 安全限速回放（对齐越疆 teach 契约）',
            'inputSchema': {
                'type': 'object',
                'additionalProperties': False,
                'properties': {
                    'action': {
                        'type': 'string',
                        'enum': list(ALL_ACTIONS),
                        'description': '示教动作类型',
                    },
                    'name': {
                        'type': 'string',
                        'maxLength': 80,
                        'description': '轨迹名称（1–80 可见字符，唯一标识；录制时同名报错，回放和删除按名称查找）',
                    },
                    'speed': {
                        'type': 'string',
                        'enum': list(SPEED_TIERS),
                        'default': '0.5x',
                        'description': '回放速度档位：0.25x / 0.5x（默认）/ 1x / 1.5x / 2x',
                    },
                    'approach_speed': {
                        'type': 'string',
                        'enum': list(APPROACH_TIERS_DEG_S),
                        'default': 'slow',
                        'description': '平滑运动到起点/回起点的速度档位：slow（默认，15°/s）、normal（30°/s）、fast（45°/s）',
                    },
                    'pause_at_start': {
                        'type': 'string',
                        'enum': ['true', 'false'],
                        'default': 'false',
                        'description': 'true：平滑到达并核验起点后暂停等待 resume；false：到位后直接开始回放',
                    },
                    'return_to_start': {
                        'type': 'string',
                        'enum': ['true', 'false'],
                        'default': 'false',
                        'description': 'true：回放结束后平滑运动回轨迹起点并核验；false：停在终点',
                    },
                    'include_gripper': {
                        'type': 'string',
                        'enum': ['true', 'false'],
                        'default': 'true',
                        'description': '录制时是否同步采集左右双夹爪开口（默认 true）',
                    },
                    'confirm_move': {
                        'type': 'boolean',
                        'description': '手动输入 true，确认本次示教/运动操作（无默认值）',
                    },
                    **meta,
                },
                'required': ['action'],
                'x-action-params': {
                    act: {'params': params, 'description': desc}
                    for act, (params, desc) in action_descs.items()
                },
                'x-completion': {'actions': list(ASYNC_ACTIONS), 'timeout': self.contract_timeout},
                'x-hooks': {'on_interrupt_motion': {'action': 'stop_motion', 'params': {'confirm_move': True}}},
                'x-is-dangerous': True,
                'x-resource': ['arm_l', 'arm_r', 'head', 'gripper_l', 'gripper_r'],
            },
        }

    def _recording_active(self) -> bool:
        return self._recorder is not None and not self._recorder.finished.is_set()

    def is_busy(self) -> bool:
        """True whenever teach holds upper-limb ownership (recording, moving, paused, or blocked)."""
        return bool(
            self._active is not None
            or self._recording_active()
            or self._resume_context is not None
            or self._blocked_reason is not None
        )

    @property
    def active(self) -> dict | None:
        """Peer-compatible ownership view for ArmCompletion, HeadCompletion, and MotionPeers."""
        if not self.is_busy():
            return None
        if self._active is not None:
            return self._active
        if self._blocked_reason is not None:
            return {'state': 'blocked_requires_operator_check', 'action': 'teach'}
        if self._recording_active():
            return {'state': 'recording', 'action': 'start_trajectory'}
        return {'state': 'paused', 'action': 'pause'}

    @property
    def task(self):
        return self._active.get('task') if self._active is not None else None

    def summary(self) -> dict:
        state = 'idle'
        if self._blocked_reason:
            state = 'blocked_requires_operator_check'
        elif self._active:
            state = self._active['state']
        elif self._recording_active():
            state = 'recording'
        elif self._resume_context is not None:
            state = 'paused'
        return {
            'state': state,
            'busy': self.is_busy(),
            'active_action': self._active['action'] if self._active else None,
            'recording_name': self._recorder.record['name'] if self._recording_active() else None,
            'paused_name': self._resume_context['name'] if self._resume_context else None,
            'blocked_reason': self._blocked_reason,
            'last': self._last,
        }

    def info(self) -> dict:
        return {
            'tool': self.PREFIX,
            'description': 'TRON2 双臂 14 轴 + 头部 2 轴 + 双夹爪示教录制与安全回放卡',
            'actions': list(ALL_ACTIONS),
            'speed_tiers': list(SPEED_TIERS),
            'approach_tiers': list(APPROACH_TIERS_DEG_S),
            'sample_ms': self.sample_ms,
            'max_recording_s': self.max_recording_s,
            'confirm_move_required': True,
            'read_only': True,
            'motion_sent': False,
        }

    def validate_call(self, args: dict) -> dict:
        """Pure synchronous validation called by Adapter.call()."""
        if not isinstance(args, dict) or set(args) - ALLOWED_PARAMS:
            raise ValueError('teach contains unsupported parameter(s)')
        action = args.get('action')
        if not isinstance(action, str) or action not in ALL_ACTIONS:
            raise ValueError(f'unsupported teaching action: {action!r}')
        if action == 'info':
            return self.info()
        if action == 'list_trajectories':
            return {'trajectories': self.store.list_trajectories(), 'read_only': True, 'motion_sent': False}
        if action == 'start':
            return {'state': 'ready', 'lifecycle_only': True, 'motion_sent': False}
        if action == 'stop':
            return {'state': 'idle', 'lifecycle_only': True, 'motion_sent': False, 'status': 'validated'}
        _require_confirm(args)
        if action == 'delete_trajectory':
            name = self.store.normalize(args.get('name'))
            return {'action': action, 'name': name, 'status': 'validated', 'motion_sent': False}
        if action == 'start_trajectory':
            name = self.store.check_new(args.get('name'))
            include_gripper = _flag(args, 'include_gripper', True)
            return {'action': action, 'name': name, 'include_gripper': include_gripper,
                    'status': 'validated', 'motion_sent': False}
        if action == 'play':
            name = self.store.normalize(args.get('name'))
            self.store.load(name)
            speed = args.get('speed', '0.5x')
            approach = args.get('approach_speed', 'slow')
            if type(speed) is not str or speed not in SPEED_TIERS:
                raise ValueError(f"speed must be one of {', '.join(SPEED_TIERS)}")
            if type(approach) is not str or approach not in APPROACH_TIERS_DEG_S:
                raise ValueError(f"approach_speed must be one of {', '.join(APPROACH_TIERS_DEG_S)}")
            pause_at_start = _flag(args, 'pause_at_start', False)
            return_to_start = _flag(args, 'return_to_start', False)
            return {
                'action': action, 'name': name, 'speed': speed, 'approach_speed': approach,
                'pause_at_start': pause_at_start, 'return_to_start': return_to_start,
                'status': 'validated', 'motion_sent': False,
            }
        return {'action': action, 'status': 'validated', 'motion_sent': False}

    def _check_upper_limb_peers_free(self) -> None:
        if self.adapter.motion.active or self.adapter.motion.closed:
            raise MoveError('双臂控制或预设动作正在占用上肢，请等待结束', False, 'teach_peer_busy')
        if self.adapter.head.active or self.adapter.head.closed or getattr(self.adapter.head, 'recovering', False):
            raise MoveError('头部控制正在占用上肢，请等待结束', False, 'teach_peer_busy')
        for owner in getattr(self.adapter, 'grippers', {}).values():
            if owner.active or owner.closed or owner.recovering or owner.pose_step or owner.waiting:
                raise MoveError('夹爪动作正在占用控制权，请等待结束', False, 'teach_peer_busy')
        follow = getattr(self.adapter, 'follow_runtime', None)
        if follow is not None and follow.info().get('state') not in ('idle', 'paused', 'stopped', 'settled'):
            raise MoveError('请先暂停人物头部跟随再使用示教卡', False, 'teach_peer_busy')
        if self.reader.move_pending or self.reader.head_pending or self.reader._pose_servo is not None:
            raise MoveError('底层运动通道正忙，请等待结束', False, 'teach_transport_busy')

    def _check_dach_connected(self) -> None:
        if not self.reader.connected or self.reader.ws is None or getattr(self.reader.ws, 'closed', False):
            raise MoveError('TRON2 未连接，无法执行示教操作', False, 'teach_disconnected')
        if self.reader.configuration.get('mode') != 'upper_limb':
            raise MoveError('示教卡仅支持 DACH 双臂上肢构型', False, 'teach_wrong_config')

    def _check_motion_ready(self, context: str) -> dict:
        self._check_dach_connected()
        status = self.reader.sample('robot_status')
        if not status['available'] or status['data'] is None:
            raise MoveError(f'机器人状态反馈不可用（{context}）', False, 'teach_not_ready')
        readiness = motion_readiness(status['data'])
        if not readiness['ready']:
            raise MoveError(f"机器人未处于安全就绪状态（{context}）: {readiness['reason']}", False, 'teach_not_ready')
        if status['data'].get('motor') != 'OK':
            raise MoveError(f"电机状态异常（{context}）: {status['data'].get('motor')}", False, 'teach_motor_fault')
        return status['data']

    def _check_record_status(self) -> dict:
        self._check_dach_connected()
        status = self.reader.sample('robot_status')
        if not status['available'] or status['data'] is None:
            raise MoveError('录制期间机器人状态反馈不可用', False, 'teach_feedback')
        data = status['data']
        if data.get('motor') != 'OK':
            raise MoveError(f"录制中断：电机状态异常 ({data.get('motor')})", False, 'teach_motor_fault')
        if data.get('compliant_enable_valid') is not True:
            raise MoveError('录制中断：柔顺/拖拽模式状态无效', False, 'teach_drag_invalid')
        return data

    async def execute(self, args: dict) -> dict:
        """Async execution entry called by Adapter.execute_tool()."""
        validated = self.validate_call(args)
        action = args['action']
        if action in ('info', 'list_trajectories', 'start'):
            return validated
        if action == 'stop':
            await self.stop_lifecycle()
            return {'state': 'idle', 'lifecycle_only': True, 'motion_sent': False}
        if action == 'delete_trajectory':
            if self.is_busy():
                raise ValueError('stop the teaching operation before deleting a trajectory')
            return self.store.delete(validated['name'])

        return await self._start_async(action, validated)

    async def _start_async(self, action: str, params: dict) -> dict:
        if self.closed:
            raise MoveError('teach card is closed', False, 'teach_closed')
        recording = self._recording_active()
        if self._blocked_reason is not None and action != 'stop_motion':
            raise MoveError(f'示教卡处于安全锁定状态（{self._blocked_reason}），请先执行 stop_motion 复核', False, 'teach_blocked')
        if action == 'stop_trajectory' and self._recorder is None:
            raise ValueError('no recording has been started')
        if action in ('pause', 'resume') and self._resume_context is None and self._active is None:
            raise ValueError('no teaching motion is available to pause or resume')
        if self._resume_context is not None and self._active is None and action not in ('resume', 'stop_motion'):
            raise ValueError('resume or stop the paused teaching motion first')
        if recording and action not in ('stop_trajectory', 'stop_motion'):
            raise ValueError('stop recording before starting another teaching action')
        if self._active is not None and action not in ('pause', 'stop_motion'):
            raise ValueError('another teach action is active')
        if action == 'pause' and self._active is not None and self._active['action'] == 'pause':
            raise ValueError('a pause is already in progress')
        if action == 'pause' and (self._active is None or self._active['action'] not in ('play', 'resume')):
            raise ValueError('only an active play or resume motion can be paused')

        if action in ('start_trajectory', 'play'):
            if getattr(self.adapter, 'arm_servo', None) is not None:
                await self.adapter.arm_servo.preempt()
            self._check_upper_limb_peers_free()
        if action == 'start_trajectory':
            self._check_record_status()
            _upper_limb_feedback(self.reader)
        elif action == 'play':
            self._check_motion_ready('play')
            _upper_limb_feedback(self.reader)
            self.store.playback(
                params['name'],
                robot_serial=self.reader.serial or '',
                config_mode=self.reader.configuration.get('mode', 'unknown'),
            )
        elif action == 'resume':
            if self._resume_context is None:
                raise ValueError('no paused teaching motion is available to resume')
            self._check_motion_ready('resume')
            _upper_limb_feedback(self.reader)

        interrupted = self._active
        stream_pause = action == 'pause' and interrupted is not None and 'pause' in interrupted
        if action == 'stop_motion':
            for job in list(self._jobs.values()):
                job['cancel'].set()
        elif interrupted is not None:
            if stream_pause:
                interrupted['pause'].set()
            else:
                interrupted['cancel'].set()

        action_id = f'tron2_teach_{action}_{uuid4().hex}'
        active = {
            'action_id': action_id,
            'action': action,
            'state': 'running',
            'cancel': asyncio.Event(),
            'interrupted': interrupted,
            'stream_pause': stream_pause,
            'motion_sent': False,
            'hold': False,
        }
        if action in ('play', 'resume'):
            active['pause'] = asyncio.Event()
        self._active = active
        self._jobs[action_id] = active
        active['task'] = asyncio.create_task(self._run_action(active, action, params))
        return {'state': 'running', 'action_id': action_id, 'action': action, 'completion_protocol': 'acp'}

    def _claim_report(self, recorder: _RecorderSession) -> bool:
        if recorder.reported:
            return False
        recorder.reported = True
        return True

    async def _report(self, action_id: str, status: str, result: dict) -> bool:
        delivered = False
        try:
            delivered = await self.adapter._report_completion(self.PREFIX, action_id, status, result)
        except Exception:
            delivered = False
        self._last = {'action_id': action_id, 'status': status, 'callback_delivered': delivered, **result}
        return delivered

    async def _read_gripper_openings(self) -> list[float] | None:
        reply = await self.reader.read_gripper()
        left = parse_gripper_state(reply, 'left')['left']['opening']
        right = parse_gripper_state(reply, 'right')['right']['opening']
        return [max(0.0, min(1.0, float(left) / 100.0)), max(0.0, min(1.0, float(right) / 100.0))]

    async def _confirm_stationary(self, cancel: asyncio.Event, *, expected_q: list[float] | None = None,
                                  timeout_s: float = SERVO_SETTLE_S, require_non_drag: bool = True,
                                  context: str = 'settle') -> dict:
        deadline = time.monotonic() + timeout_s
        last_stamp = None
        window: list[tuple[float, list[float]]] = []
        while time.monotonic() < deadline:
            if cancel.is_set():
                raise MoveError('teaching interrupted', True, 'teach_cancelled')
            self._check_dach_connected()
            status = self.reader.sample('robot_status')
            if not status['available'] or status['data'] is None:
                raise MoveError(f'feedback unavailable during {context}', True, 'teach_feedback')
            sdata = status['data']
            if sdata.get('motor') != 'OK':
                raise MoveError(f"motor fault during {context}: {sdata.get('motor')}", True, 'teach_motor_fault')
            if require_non_drag:
                if sdata.get('compliant_enable_valid') is not True or sdata.get('compliant_enable') is not False:
                    await asyncio.sleep(0.02)
                    continue
            sample, q, dq = _upper_limb_feedback(self.reader)
            age = sample.get('reception_age_seconds')
            current = sample['data'].get('robot_timestamp')
            if age is None or age > MAX_FEEDBACK_AGE:
                raise MoveError(f'feedback stale during {context}', True, 'teach_feedback')
            fresh = last_stamp is None or (current is not None and current != last_stamp)
            if fresh:
                last_stamp = current
                now = time.monotonic()
                vel_ok = _stationary_velocity(dq)
                err_ok = expected_q is None or _max_angle_deg(q, expected_q) <= TOLERANCE_DEG
                if not vel_ok or not err_ok:
                    window.clear()
                else:
                    if window and _max_angle_deg(q, window[0][1]) > STABILITY_DEG:
                        window.clear()
                    window.append((now, q))
                    if len(window) >= 2 and (now - window[0][0] >= STABILITY_SECONDS or (len(window) >= 3 and expected_q is None and now - window[0][0] >= 0.05)):
                        res = {'reason': 'target_reached' if expected_q is not None else 'stationary',
                               'verified_samples': len(window)}
                        if expected_q is not None:
                            res['max_error_deg'] = round(_max_angle_deg(q, expected_q), 4)
                        return res
            await asyncio.sleep(0.02)
        if expected_q is not None:
            raise MoveError('trajectory terminal arrival not verified', True, 'target_not_reached')
        raise MoveError(f'fresh stationary feedback not verified during {context}', True, 'teach_settle_timeout')

    async def _begin_record(self, active: dict, params: dict) -> dict:
        record = self.store.create(
            params['name'],
            robot_serial=self.reader.serial or '',
            config_mode=self.reader.configuration.get('mode', 'upper_limb'),
            sample_ms=self.sample_ms,
            include_gripper=params['include_gripper'],
        )
        session = _RecorderSession(self, record, include_gripper=params['include_gripper'])
        self._recorder = session
        try:
            if self.drag_controller is not None:
                await self.drag_controller.enter_drag()
            session.task = asyncio.create_task(self._run_recorder(session))
            deadline = time.monotonic() + self.drag_start_timeout_s + 2.0
            while not session.drag_started.is_set():
                if active['cancel'].is_set():
                    raise MoveError('teaching interrupted', False, 'teach_cancelled')
                if session.finished.is_set():
                    raise MoveError(session.record.get('reason') or 'recording ended before drag mode started',
                                    False, 'teach_record_failed')
                if time.monotonic() >= deadline:
                    raise MoveError(f'arm did not enter drag mode within {self.drag_start_timeout_s:g} s',
                                    False, 'teach_drag_timeout')
                await asyncio.sleep(0.02)
            return {**self.store.summary(record), 'drag': 'entered'}
        except Exception as exc:
            if not session.finished.is_set():
                self._claim_report(session)
                session.request_stop(str(exc))
                if session.task is not None:
                    try:
                        await asyncio.wait_for(asyncio.shield(session.task), timeout=self.drag_exit_timeout_s + 5.0)
                    except asyncio.TimeoutError:
                        session.task.cancel()
            if not session.raw_samples:
                try:
                    self.store.discard(record['name'])
                except Exception:
                    pass
                if self._recorder is session:
                    self._recorder = None
            raise

    async def _run_recorder(self, session: _RecorderSession) -> None:
        reason: str | None = None
        armed_at = time.monotonic()
        origin_at: float | None = None
        last_sample_at: float | None = None
        last_stamp = None
        exit_since: float | None = None
        last_gripper_at = 0.0
        cached_grippers: list[float] | None = None
        raw_path = self.store.raw_path(session.record['name'])
        ws_ref, serial_ref = self.reader.ws, self.reader.serial

        try:
            with self.reader.teach_feedback(self.poll_interval_s):
                with raw_path.open('x', encoding='utf-8') as handle:
                    while not session.stop_event.is_set():
                        now = time.monotonic()
                        if self.reader.ws is not ws_ref or self.reader.serial != serial_ref or not self.reader.connected:
                            raise MoveError('recording interrupted: robot disconnected', False, 'teach_disconnected')
                        sdata = self._check_record_status()
                        in_drag = bool(sdata.get('compliant_enable'))
                        sample, q, _ = _upper_limb_feedback(self.reader)
                        age = sample.get('reception_age_seconds')
                        if age is None or age > max(MAX_FEEDBACK_AGE, self.max_gap_ms / 1000.0):
                            raise MoveError('recording interrupted: feedback stale', False, 'teach_feedback')

                        if in_drag:
                            session.drag_started.set()
                            exit_since = None
                        elif session.drag_started.is_set():
                            exit_since = now if exit_since is None else exit_since
                            if now - exit_since >= DRAG_EXIT_DEBOUNCE_S:
                                session.drag_exited = True
                                break
                        else:
                            if now - armed_at >= self.drag_start_timeout_s:
                                raise MoveError(f'arm did not enter drag mode within {self.drag_start_timeout_s:g} s',
                                                False, 'teach_drag_timeout')
                            await asyncio.sleep(0.02)
                            continue

                        stamp = sample['data'].get('robot_timestamp')
                        if last_sample_at is not None and last_stamp is not None and stamp == last_stamp:
                            if (now - last_sample_at) * 1000.0 > self.max_gap_ms:
                                raise MoveError('recording interrupted: feedback frozen/missing', False, 'teach_feedback')
                            await asyncio.sleep(min(0.01, self.poll_interval_s / 2.0))
                            continue

                        if origin_at is None:
                            origin_at = now
                            elapsed_ms = 0.0
                        else:
                            gap_ms = (now - last_sample_at) * 1000.0
                            if gap_ms > self.max_gap_ms:
                                raise MoveError('recording timestamps are discontinuous or feedback is missing',
                                                False, 'teach_gap')
                            elapsed_ms = (now - origin_at) * 1000.0

                        if session.include_gripper and (cached_grippers is None or now - last_gripper_at >= GRIPPER_POLL_INTERVAL_S):
                            cached_grippers = await self._read_gripper_openings()
                            last_gripper_at = now

                        raw = {
                            'time_ms': round(elapsed_ms, 3),
                            'robot_timestamp': stamp,
                            'compliant_enable': in_drag,
                            'joints_rad': q,
                            'grippers': list(cached_grippers) if cached_grippers is not None else None,
                        }
                        session.raw_samples.append(raw)
                        last_sample_at = now
                        last_stamp = stamp

                        handle.write(json.dumps(raw, allow_nan=False, separators=(',', ':')) + '\n')
                        handle.flush()
                        if handle.tell() > MAX_BYTES:
                            raise MoveError('recording exceeds storage size limit', False, 'teach_size_limit')
                        if elapsed_ms >= self.max_recording_s * 1000.0 or len(session.raw_samples) >= MAX_POINTS:
                            session.limit_reached = True
                            break
                        await asyncio.sleep(min(0.01, self.poll_interval_s / 2.0))
                    handle.flush()
                    os.fsync(handle.fileno())
            reason = session.reason
        except asyncio.CancelledError:
            reason = session.reason or 'driver stopped during recording'
        except Exception as exc:
            reason = str(exc)
        finally:
            if not session.raw_samples:
                reason = reason or 'the arm did not enter drag mode before the recording ended'

            # Exit drag & confirm stationary rest (or mark blocked on failure).
            cleanup_error: str | None = None
            try:
                if self.drag_controller is not None:
                    s = self.reader.sample('robot_status')
                    if s['available'] and s['data'] and s['data'].get('compliant_enable') is True:
                        await self.drag_controller.exit_drag()
                if session.drag_started.is_set() and not self._shutting_down:
                    wait_s = min(self.drag_exit_timeout_s, 3.0) if reason else self.drag_exit_timeout_s
                    await self._confirm_stationary(asyncio.Event(), timeout_s=wait_s,
                                                   require_non_drag=True, context='drag_exit')
            except Exception as exc:
                cleanup_error = f'could not confirm exit from drag: {exc}'
                self._blocked_reason = cleanup_error

            if cleanup_error:
                reason = f'{reason}; {cleanup_error}' if reason else cleanup_error

            reason = session.seal(reason)
            points: list[dict] = []
            if session.raw_samples and reason is None:
                try:
                    points = resample_raw_samples(session.raw_samples, sample_ms=self.sample_ms, max_points=MAX_POINTS)
                except Exception as exc:
                    reason = str(exc)

            end_reason = (
                'interrupted' if reason else
                'limit_reached' if session.limit_reached else
                'drag_exited' if session.drag_exited else
                'stop_trajectory'
            )

            try:
                if not session.raw_samples and not self.store.exists(session.record['name']):
                    pass
                elif points and reason is None:
                    session.points = points
                    session.record.update(state='recorded', end_reason=end_reason)
                    if end_reason == 'drag_exited':
                        session.record['note'] = 'the arm left drag; recording stopped automatically and is usable'
                    self.store.save_samples(session.record, points, sample_ms=self.sample_ms)
                else:
                    if not session.raw_samples:
                        self.store.discard(session.record['name'])
                    else:
                        session.record.update(
                            state='incomplete',
                            end_reason='interrupted',
                            reason=reason,
                            point_count=len(session.raw_samples),
                            duration_s=round(session.raw_samples[-1]['time_ms'] / 1000.0, 3),
                        )
                        self.store.save(session.record)
            except Exception as exc:
                session.record.update(state='incomplete', end_reason='interrupted',
                                      reason=f'recording persistence failed: {exc}')
            finally:
                session.finished.set()
                if self._claim_report(session):
                    summary = self.store.summary(session.record)
                    acp_status = 'completed' if session.record.get('state') == 'recorded' else 'error'
                    auto_id = f"tron2_teach_recording_{session.record.get('end_reason', 'interrupted')}_{uuid4().hex}"
                    asyncio.create_task(self._report(auto_id, acp_status, summary))

    async def _end_record(self, *, aborted: bool = False) -> dict:
        session = self._recorder
        if session is None:
            raise ValueError('no recording has been started')
        if not session.finished.is_set():
            self._claim_report(session)
            session.request_stop('recording cancelled' if aborted else None)
            if session.task is not None:
                try:
                    await asyncio.wait_for(asyncio.shield(session.task), timeout=self.drag_exit_timeout_s + 5.0)
                except asyncio.TimeoutError as exc:
                    raise MoveError('recording cleanup did not finish', False, 'teach_cleanup_timeout') from exc
        result = self.store.summary(session.record)
        if session.record.get('state') != 'recorded' and not aborted:
            raise MoveError(f"recording incomplete ({result.get('name')}): {result.get('reason')}",
                            False, 'teach_incomplete')
        return result

    async def _stream_segment(self, active: dict, segment, *, speed: float, ramp_in: bool,
                              token: dict) -> str:
        """Stream a ServoPlayback or _ApproachSegment at SERVO_PERIOD_S with 0.5s pause/resume ramps."""
        cancel, pause = active['cancel'], active['pause']
        if pause.is_set():
            return 'paused'

        rate = 0.0 if ramp_in else speed
        change = speed * SERVO_PERIOD_S / SERVO_RAMP_S if SERVO_RAMP_S > 0 else speed
        init_q, _ = segment.at(segment.position_ms)
        sent = deque([(time.monotonic(), init_q)])
        last_grippers: list[float] | None = None
        ws_ref, serial_ref = self.reader.ws, self.reader.serial
        deadline = time.monotonic()

        while True:
            if cancel.is_set() or self.closed:
                raise MoveError('teaching interrupted', active['motion_sent'], 'teach_cancelled')
            wanted = 0.0 if pause.is_set() else speed
            rate = min(wanted, rate + change) if rate < wanted else max(wanted, rate - change)
            if pause.is_set() and rate <= 1e-9:
                return 'paused'
            if segment.position_ms >= segment.duration_ms:
                return 'finished'

            next_pos = min(segment.duration_ms, segment.position_ms + rate * SERVO_PERIOD_S * 1000.0)
            target_q, target_g = segment.at(next_pos)
            now = time.monotonic()
            while len(sent) > 1 and now - sent[0][0] > SERVO_TRACKING_WINDOW_S:
                sent.popleft()

            if self.reader.ws is not ws_ref or self.reader.serial != serial_ref or not self.reader.connected:
                raise MoveError('playback interrupted: robot disconnected', active['motion_sent'], 'teach_disconnected')
            self._check_motion_ready('playback')
            sample, actual_q, _ = _upper_limb_feedback(self.reader)
            age = sample.get('reception_age_seconds')
            if age is None or age > MAX_FEEDBACK_AGE:
                raise MoveError('playback interrupted: feedback stale', active['motion_sent'], 'teach_feedback')
            err = min(_max_angle_deg(actual_q, ref_q) for _, ref_q in sent)
            if err > SERVO_TRACKING_DEG:
                raise MoveError(f'playback interrupted: arm is {err:.2f} deg away from streamed path',
                                active['motion_sent'], 'teach_tracking')

            active['motion_sent'] = True
            await self.reader.send_arm_servoj(target_q, token)
            if target_g is not None and (
                last_grippers is None
                or max(abs(a - b) for a, b in zip(target_g, last_grippers)) >= GRIPPER_CHANGE_THRESHOLD
            ):
                await self.reader.send_arm_grippers(tuple(target_g), token)
                last_grippers = list(target_g)

            segment.position_ms = next_pos
            sent.append((time.monotonic(), target_q))
            deadline += SERVO_PERIOD_S
            delay = deadline - time.monotonic()
            if delay < 0:
                if -delay > SERVO_STALL_S:
                    raise MoveError(f'ServoJ stream stalled for {-delay * 1000:.0f} ms', True, 'teach_stall')
                deadline = time.monotonic()
            else:
                try:
                    await asyncio.wait_for(cancel.wait(), timeout=delay)
                    raise MoveError('teaching interrupted', True, 'teach_cancelled')
                except asyncio.TimeoutError:
                    pass

    async def _run_playback(self, active: dict, playback: ServoPlayback, *, ramp_in: bool,
                            moved_to_start: bool) -> tuple[str, dict]:
        with self.reader.teach_feedback(self.poll_interval_s), self.reader.pose_servo(active) as token:
            outcome = await self._stream_segment(active, playback, speed=playback.speed,
                                                 ramp_in=ramp_in, token=token)
            if outcome == 'paused':
                self._resume_context = {'name': playback.name, 'kind': 'playback', 'playback': playback,
                                        'moved_to_start': moved_to_start}
                return 'cancelled', {
                    'reason': 'paused',
                    'name': playback.name,
                    'position_s': round(playback.position_ms / 1000.0, 3),
                }
            final_q, _ = playback.at(playback.duration_ms)
            result = await self._confirm_stationary(active['cancel'], expected_q=final_q,
                                                    timeout_s=SERVO_SETTLE_S, context='playback_finish')
            result['name'] = playback.name
            result['moved_to_start'] = moved_to_start

            if playback.plan.get('return_to_start'):
                start_q = playback.points[0]['joints_rad']
                start_g = playback.points[0].get('grippers')
                _, cur_q, _ = _upper_limb_feedback(self.reader)
                if _max_angle_deg(cur_q, start_q) > TOLERANCE_DEG:
                    dur = _approach_duration(cur_q, start_q, playback.plan['approach_deg_s'])
                    ret_seg = _ApproachSegment(cur_q, start_q, dur, start_g, label='return_to_start')
                    try:
                        ret_out = await self._stream_segment(active, ret_seg, speed=1.0, ramp_in=False, token=token)
                        if ret_out == 'paused':
                            self._resume_context = {'name': playback.name, 'kind': 'return_to_start',
                                                    'segment': ret_seg, 'moved_to_start': moved_to_start}
                            return 'cancelled', {
                                'reason': 'paused',
                                'name': playback.name,
                                'stage': 'return_to_start',
                                'position_s': round(ret_seg.position_ms / 1000.0, 3),
                            }
                        back = await self._confirm_stationary(active['cancel'], expected_q=start_q,
                                                              timeout_s=SERVO_SETTLE_S, context='return_to_start')
                    except Exception as exc:
                        if active['cancel'].is_set():
                            raise
                        raise MoveError(f'playback finished but returning to the start failed: {exc}',
                                        True, 'teach_return_failed') from exc
                    result.update(returned_to_start=True, return_max_error_deg=back.get('max_error_deg', 0.0))
                else:
                    result['returned_to_start'] = True
            else:
                result['returned_to_start'] = False
            self._resume_context = None
            return 'completed', result

    async def _run_approach_then_play(self, active: dict, segment: _ApproachSegment, plan: dict,
                                      *, ramp_in: bool) -> tuple[str, dict]:
        with self.reader.teach_feedback(self.poll_interval_s), self.reader.pose_servo(active) as token:
            outcome = await self._stream_segment(active, segment, speed=1.0, ramp_in=ramp_in, token=token)
            if outcome == 'paused':
                self._resume_context = {'name': plan['name'], 'kind': 'approach', 'segment': segment, 'plan': plan}
                return 'cancelled', {
                    'reason': 'paused',
                    'name': plan['name'],
                    'stage': 'approach',
                    'position_s': round(segment.position_ms / 1000.0, 3),
                }
            await self._confirm_stationary(active['cancel'], expected_q=segment.target_q,
                                           timeout_s=SERVO_SETTLE_S, context='approach_start')
        return await self._after_start_verified(active, plan, moved=True)

    async def _after_start_verified(self, active: dict, plan: dict, *, moved: bool) -> tuple[str, dict]:
        playback = ServoPlayback(plan['name'], plan['points'], plan['sample_ms'], plan['speed'], plan)
        if plan['pause_at_start']:
            if active['cancel'].is_set():
                raise MoveError('teaching interrupted', active['motion_sent'], 'teach_cancelled')
            self._resume_context = {'name': plan['name'], 'kind': 'playback', 'playback': playback,
                                    'moved_to_start': moved}
            active['hold'] = True
            return 'cancelled', {'reason': 'paused_at_start', 'name': plan['name'], 'moved_to_start': moved}
        return await self._run_playback(active, playback, ramp_in=False, moved_to_start=moved)

    def _verify_resume_pose(self, expected_q: list[float]) -> None:
        self._check_motion_ready('resume')
        _, actual_q, dq = _upper_limb_feedback(self.reader)
        if not _stationary_velocity(dq):
            raise MoveError('cannot resume playback: arm is not stationary', False, 'teach_not_stationary')
        if _max_angle_deg(actual_q, expected_q) > TOLERANCE_DEG:
            raise MoveError('arm moved away from the paused playback position; stop_motion, then play again',
                            False, 'teach_resume_drift')

    async def _run_action(self, active: dict, action: str, params: dict) -> None:
        status, result = 'error', {'reason': 'unknown'}
        keep_owner = False
        began = time.monotonic()
        try:
            if action == 'start_trajectory':
                result = await self._begin_record(active, params)
                keep_owner = True
            elif action == 'stop_trajectory':
                result = await self._end_record(aborted=False)
                self._blocked_reason = None
            elif action == 'stop_motion':
                interrupted = active.get('interrupted')
                if interrupted is not None and interrupted.get('task') is not None:
                    try:
                        await asyncio.wait_for(asyncio.shield(interrupted['task']), timeout=5.0)
                    except (asyncio.TimeoutError, Exception):
                        pass
                if self._recording_active() or (self._recorder is not None and self._blocked_reason):
                    self._blocked_reason = None
                    result = await self._end_record(aborted=True)
                    if self._blocked_reason:
                        raise MoveError(self._blocked_reason, False, 'teach_drag_cleanup_failed')
                else:
                    try:
                        if self.reader.connected:
                            await self._confirm_stationary(asyncio.Event(), timeout_s=3.0,
                                                           require_non_drag=False, context='stop_motion')
                        result = {'reason': 'stopped', 'physical_stop_verified': True}
                        self._blocked_reason = None
                    except Exception as exc:
                        self._blocked_reason = str(exc)
                        result = {'reason': 'stopped', 'physical_stop_verified': False,
                                  'motion_may_continue': True, 'note': str(exc)}
                self._resume_context = None
            elif action == 'pause' and active['stream_pause']:
                stream = active['interrupted']
                if stream is not None and stream.get('task') is not None:
                    try:
                        await asyncio.wait_for(asyncio.shield(stream['task']), timeout=SERVO_RAMP_S + 5.0)
                    except asyncio.TimeoutError as exc:
                        raise MoveError('playback did not decelerate to a pause', True, 'teach_pause_timeout') from exc
                if self._resume_context is None:
                    raise MoveError('playback ended before it could be paused', False, 'teach_pause_missed')
                await self._confirm_stationary(active['cancel'], timeout_s=SERVO_SETTLE_S, context='pause')
                result = {'reason': 'paused', 'name': self._resume_context['name']}
                keep_owner = True
            elif action == 'resume':
                pending = self._resume_context
                if pending is None:
                    raise MoveError('no teaching motion is available to resume', False, 'teach_no_resume')
                kind = pending['kind']
                if kind == 'playback':
                    playback = pending['playback']
                    expected_q, _ = playback.at(playback.position_ms)
                    self._verify_resume_pose(expected_q)
                    self._resume_context = None
                    status, result = await self._run_playback(active, playback, ramp_in=True,
                                                              moved_to_start=pending.get('moved_to_start', False))
                    raise _Finished
                if kind == 'approach':
                    segment = pending['segment']
                    expected_q, _ = segment.at(segment.position_ms)
                    self._verify_resume_pose(expected_q)
                    self._resume_context = None
                    status, result = await self._run_approach_then_play(active, segment, pending['plan'], ramp_in=True)
                    raise _Finished
                if kind == 'return_to_start':
                    segment = pending['segment']
                    expected_q, _ = segment.at(segment.position_ms)
                    self._verify_resume_pose(expected_q)
                    self._resume_context = None
                    with self.reader.teach_feedback(self.poll_interval_s), self.reader.pose_servo(active) as token:
                        out = await self._stream_segment(active, segment, speed=1.0, ramp_in=True, token=token)
                        if out == 'paused':
                            self._resume_context = pending
                            status, result = 'cancelled', {'reason': 'paused', 'name': pending['name'],
                                                           'stage': 'return_to_start'}
                            raise _Finished
                        back = await self._confirm_stationary(active['cancel'], expected_q=segment.target_q,
                                                              timeout_s=SERVO_SETTLE_S, context='return_to_start')
                    status, result = 'completed', {'name': pending['name'], 'returned_to_start': True,
                                                   'return_max_error_deg': back.get('max_error_deg', 0.0)}
                    raise _Finished
                raise MoveError(f'unknown resume state: {kind}', False, 'teach_no_resume')
            elif action == 'play':
                record, data = self.store.playback(
                    params['name'],
                    robot_serial=self.reader.serial or '',
                    config_mode=self.reader.configuration.get('mode', 'upper_limb'),
                )
                points = data['points']
                plan = {
                    'name': record['name'],
                    'points': points,
                    'sample_ms': data.get('sample_ms', record.get('sample_ms', self.sample_ms)),
                    'speed': SPEED_TIERS[params['speed']],
                    'approach_deg_s': APPROACH_TIERS_DEG_S[params['approach_speed']],
                    'pause_at_start': params['pause_at_start'],
                    'return_to_start': params['return_to_start'],
                }
                start_q = points[0]['joints_rad']
                start_g = points[0].get('grippers')
                _, current_q, _ = _upper_limb_feedback(self.reader)
                if _max_angle_deg(current_q, start_q) > TOLERANCE_DEG:
                    dur = _approach_duration(current_q, start_q, plan['approach_deg_s'])
                    seg = _ApproachSegment(current_q, start_q, dur, start_g, label='approach_start')
                    status, result = await self._run_approach_then_play(active, seg, plan, ramp_in=False)
                else:
                    status, result = await self._after_start_verified(active, plan, moved=False)
                raise _Finished
            status = 'completed'
        except _Finished:
            if status == 'completed':
                result['elapsed_s'] = round(time.monotonic() - began, 3)
        except Exception as exc:
            status = 'cancelled' if active['cancel'].is_set() else 'error'
            result = {
                'reason': str(exc),
                'error_code': getattr(exc, 'code', None),
                'motion_sent': active.get('motion_sent', False),
            }
            if status == 'error' and active.get('motion_sent'):
                result['motion_may_continue'] = True
        finally:
            if self._active is active:
                self._active = None
            if active.get('hold') and self._resume_context is not None:
                keep_owner = True
            _ = keep_owner
            try:
                await self._report(active['action_id'], status, {**result, 'action': action})
            finally:
                self._jobs.pop(active['action_id'], None)

    async def stop_lifecycle(self) -> None:
        """Stop active teaching work on card lifecycle stop."""
        for job in list(self._jobs.values()):
            job['cancel'].set()
        if self._recording_active():
            self._claim_report(self._recorder)
            self._recorder.request_stop('teaching stopped by lifecycle stop')
            if self._recorder.task is not None:
                try:
                    await asyncio.wait_for(asyncio.shield(self._recorder.task), timeout=5.0)
                except (asyncio.TimeoutError, Exception):
                    self._recorder.task.cancel()
        tasks = [j['task'] for j in list(self._jobs.values()) if j.get('task') is not None]
        if tasks:
            await asyncio.gather(*tasks, return_exceptions=True)
        self._resume_context = None

    async def close(self) -> None:
        """Gracefully close during driver shutdown."""
        self._shutting_down = True
        self.closed = True
        try:
            await self.stop_lifecycle()
        finally:
            self._shutting_down = False
