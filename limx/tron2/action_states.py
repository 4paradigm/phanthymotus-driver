"""Read-only 15 Hz TRON2 VLA action_states card (18D joints + dual EEF, paired state & action).

Publishes 4 paired topics continuously at 15 Hz on a dedicated daemon thread
(never attaching transient ROS nodes to a shared executor):
  - /limx_tron2/action_states/state/joints   (state/joint,      motus.control/1, dof=18)
  - /limx_tron2/action_states/action/joints  (control/joint,    motus.control/1, dof=18)
  - /limx_tron2/action_states/state/eef      (state/eef,        motus.eef/1,     base_Link)
  - /limx_tron2/action_states/action/eef     (control/eef_pose, motus.eef/1,     base_Link)

CRITICAL: Gripper convention is strictly `opening_0_closed_1_open` (0.0=closed,
1.0=open, continuous [0, 1]), matching limx/tron2/arm_servo.py (NEVER inverted).
"""

from __future__ import annotations

import asyncio
import logging
import math
import threading
import time
from typing import Any, Callable, Dict, List, Optional, Sequence, Tuple

LOG = logging.getLogger('tron2.action_states')

PUBLISH_HZ = 15.0
STALE_MS = 500
GRIPPER_CONVENTION = 'opening_0_closed_1_open'
CONTROL_SCHEMA = 'motus.control/1'
EEF_SCHEMA = 'motus.eef/1'
FRAME = 'base_Link'
LEFT_TCP_FRAME = 'MoveP_left_TCP'
RIGHT_TCP_FRAME = 'MoveP_right_TCP'

TOPIC_STATE_JOINTS = '/limx_tron2/action_states/state/joints'
TOPIC_ACTION_JOINTS = '/limx_tron2/action_states/action/joints'
TOPIC_STATE_EEF = '/limx_tron2/action_states/state/eef'
TOPIC_ACTION_EEF = '/limx_tron2/action_states/action/eef'

ACTION_STATE_TOPICS: Tuple[Dict[str, str], ...] = (
    {'topic': TOPIC_STATE_JOINTS, 'format': 'state/joint'},
    {'topic': TOPIC_ACTION_JOINTS, 'format': 'control/joint'},
    {'topic': TOPIC_STATE_EEF, 'format': 'state/eef'},
    {'topic': TOPIC_ACTION_EEF, 'format': 'control/eef_pose'},
)

# Exact 18D joint order matching limx/tron2/arm_servo.py (CONTROL_JOINT_NAMES).
EXPECTED_18D: Tuple[str, ...] = (
    'proximal_pitch_L_Joint',
    'proximal_roll_L_Joint',
    'proximal_yaw_L_Joint',
    'elbow_L_Joint',
    'wrist_yaw_L_Joint',
    'wrist_pitch_L_Joint',
    'wrist_roll_L_Joint',
    'left_gripper',
    'proximal_pitch_R_Joint',
    'proximal_roll_R_Joint',
    'proximal_yaw_R_Joint',
    'elbow_R_Joint',
    'wrist_yaw_R_Joint',
    'wrist_pitch_R_Joint',
    'wrist_roll_R_Joint',
    'right_gripper',
    'head_pitch_Joint',
    'head_yaw_Joint',
)

# Verified live mapping from Tron2_ros2.py legacy names (and new URDF names) -> 16-axis SDK index.
JOINT_NAME_TO_16_INDEX: Dict[str, int] = {
    # Legacy Tron2_ros2.py names
    'abad_L_Joint': 0,
    'hip_L_Joint': 1,
    'yaw_L_Joint': 2,
    'knee_L_Joint': 3,
    'wrist_yaw_L_Joint': 4,
    'wrist_pitch_L_Joint': 5,
    'wrist_roll_L_Joint': 6,
    'abad_R_Joint': 7,
    'hip_R_Joint': 8,
    'yaw_R_Joint': 9,
    'knee_R_Joint': 10,
    'wrist_yaw_R_Joint': 11,
    'wrist_pitch_R_Joint': 12,
    'wrist_roll_R_Joint': 13,
    'head_pitch_Joint': 14,
    'head_yaw_Joint': 15,
    # New URDF / loco_servo_arm names
    'proximal_pitch_L_Joint': 0,
    'proximal_roll_L_Joint': 1,
    'proximal_yaw_L_Joint': 2,
    'elbow_L_Joint': 3,
    'proximal_pitch_R_Joint': 7,
    'proximal_roll_R_Joint': 8,
    'proximal_yaw_R_Joint': 9,
    'elbow_R_Joint': 10,
}


def _finite(val: Any) -> bool:
    try:
        return isinstance(val, (int, float)) and not isinstance(val, bool) and math.isfinite(val)
    except OverflowError:
        return False


def clamp_gripper_norm(val: Any) -> float:
    """Clamp continuous gripper opening to [0.0, 1.0] (0.0=closed, 1.0=open)."""
    if not _finite(val):
        return 0.0
    return max(0.0, min(1.0, float(val)))


def raw_gripper_to_norm(raw_0_100: Any) -> float:
    """Convert TRON2 raw gripper opening (0..100) to normalized [0.0, 1.0] (opening_0_closed_1_open)."""
    if not _finite(raw_0_100):
        return 0.0
    return clamp_gripper_norm(float(raw_0_100) / 100.0)


def normalize_pose_xyzw(pose: Sequence[Any]) -> Optional[List[float]]:
    """Validate and normalize a 7D [x, y, z, qx, qy, qz, qw] pose."""
    if not isinstance(pose, (list, tuple)) or len(pose) != 7 or not all(_finite(v) for v in pose):
        return None
    xyz = [float(pose[0]), float(pose[1]), float(pose[2])]
    qx, qy, qz, qw = (float(pose[3]), float(pose[4]), float(pose[5]), float(pose[6]))
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if norm <= 1e-9:
        return [*xyz, 0.0, 0.0, 0.0, 1.0]
    return [*xyz, qx / norm, qy / norm, qz / norm, qw / norm]


def reorder_ros_joints_to_16(
    names: Optional[Sequence[str]],
    values: Optional[Sequence[Any]],
) -> Optional[List[float]]:
    """Map ROS2 JointState (legacy Tron2_ros2.py or URDF names) into canonical 16-axis SDK order."""
    if not values or len(values) < 16:
        return None
    if not names or len(names) < 16:
        if not all(_finite(v) for v in values[:16]):
            return None
        return [float(v) for v in values[:16]]

    mapped: List[Optional[float]] = [None] * 16
    for nm, val in zip(names, values):
        idx = JOINT_NAME_TO_16_INDEX.get(str(nm))
        if idx is not None and _finite(val):
            mapped[idx] = float(val)
    if any(v is None for v in mapped):
        return None
    return [float(v) for v in mapped]  # type: ignore[arg-type]


def pack_18d(q16: Sequence[float], left_gripper: float, right_gripper: float) -> List[float]:
    """Assemble 18D vector matching EXPECTED_18D: L7 + L_grip + R7 + R_grip + Head2."""
    if len(q16) != 16:
        raise ValueError('Expected 16-axis SDK vector')
    return [
        *[float(v) for v in q16[:7]],
        clamp_gripper_norm(left_gripper),
        *[float(v) for v in q16[7:14]],
        clamp_gripper_norm(right_gripper),
        *[float(v) for v in q16[14:16]],
    ]


def extract_grippers_norm(gripper_msg: Optional[Dict[str, Any]]) -> Optional[Tuple[float, float]]:
    """Extract (left_norm, right_norm) from Tron2_ros2.py /gripper_state or /gripper_command.

    Returns None when telemetry is missing or invalid (NEVER defaults to closed 0.0).
    """
    if not isinstance(gripper_msg, dict):
        return None
    pos = gripper_msg.get('position')
    if not isinstance(pos, (list, tuple)) or len(pos) < 2:
        return None
    names = gripper_msg.get('name') or []
    left_raw: Any = pos[0]
    right_raw: Any = pos[1]
    if isinstance(names, (list, tuple)) and len(names) >= 2:
        for nm, val in zip(names, pos):
            low = str(nm).lower()
            if 'left' in low or low.endswith('_l'):
                left_raw = val
            elif 'right' in low or low.endswith('_r'):
                right_raw = val
    if not (_finite(left_raw) and _finite(right_raw)):
        return None
    return raw_gripper_to_norm(left_raw), raw_gripper_to_norm(right_raw)


def _is_fresh_msg(msg: Any, ref_ns: int, max_age_ns: int) -> Optional[int]:
    """Return validated recv_ns if msg is fresh on the SAME clock as ref_ns (bridge_ts_ns)."""
    if not isinstance(msg, dict):
        return None
    recv_ns = msg.get('recv_ns')
    if not isinstance(recv_ns, int) or isinstance(recv_ns, bool) or recv_ns <= 0:
        return None
    age_ns = ref_ns - recv_ns
    # Allow tiny negative skew (-50ms) for thread scheduling between callback and emitter on bridge host.
    if age_ns < -50_000_000 or age_ns > max_age_ns:
        return None
    return recv_ns


def build_state_joints_doc(
    *,
    stamp_ms: int,
    values_18: List[float],
    velocities_18: Optional[List[float]],
    efforts_18: Optional[List[float]],
    telemetry_source: str,
    motion_active: bool,
    phase: str,
) -> Dict[str, Any]:
    doc: Dict[str, Any] = {
        'schema': CONTROL_SCHEMA,
        'kind': 'joint_state',
        'stamp_ms': int(stamp_ms),
        'dof': 18,
        'joint_names': list(EXPECTED_18D),
        'values': list(values_18),
        'gripper_convention': GRIPPER_CONVENTION,
        'telemetry_source': str(telemetry_source),
        'motion_active': bool(motion_active),
        'phase': str(phase),
    }
    if velocities_18 is not None and len(velocities_18) == 18:
        doc['velocities'] = list(velocities_18)
    if efforts_18 is not None and len(efforts_18) == 18:
        doc['efforts'] = list(efforts_18)
    return doc


def build_action_joints_doc(
    *,
    seq: int,
    stamp_ms: int,
    obs_stamp_ms: int,
    values_18: List[float],
    action_source: str,
    telemetry_source: str,
    motion_active: bool,
    phase: str,
) -> Dict[str, Any]:
    names = list(EXPECTED_18D)
    return {
        'schema': CONTROL_SCHEMA,
        'mode': 'joint_position',
        'seq': int(seq),
        'stamp_ms': int(stamp_ms),
        'obs_stamp_ms': int(obs_stamp_ms),
        'ttl_ms': STALE_MS,
        'source': 'tron2.action_states',
        'action_source': str(action_source),
        'telemetry_source': str(telemetry_source),
        'priority': 50,
        'dof': 18,
        'joint_names': names,
        'names': names,
        'values': list(values_18),
        'gripper_convention': GRIPPER_CONVENTION,
        'motion_active': bool(motion_active),
        'phase': str(phase),
    }


def build_state_eef_doc(
    *,
    stamp_ms: int,
    left_pose: List[float],
    left_gripper: float,
    right_pose: List[float],
    right_gripper: float,
    telemetry_source: str,
    motion_active: bool,
    phase: str,
) -> Dict[str, Any]:
    return {
        'schema': EEF_SCHEMA,
        'kind': 'eef_state',
        'stamp_ms': int(stamp_ms),
        'frame': FRAME,
        'left': {
            'tcp_frame': LEFT_TCP_FRAME,
            'pose': list(left_pose),
            'gripper': clamp_gripper_norm(left_gripper),
        },
        'right': {
            'tcp_frame': RIGHT_TCP_FRAME,
            'pose': list(right_pose),
            'gripper': clamp_gripper_norm(right_gripper),
        },
        'gripper_convention': GRIPPER_CONVENTION,
        'telemetry_source': str(telemetry_source),
        'motion_active': bool(motion_active),
        'phase': str(phase),
    }


def build_action_eef_doc(
    *,
    seq: int,
    stamp_ms: int,
    obs_stamp_ms: int,
    left_pose: List[float],
    left_gripper: float,
    right_pose: List[float],
    right_gripper: float,
    action_source: str,
    telemetry_source: str,
    motion_active: bool,
    phase: str,
) -> Dict[str, Any]:
    return {
        'schema': EEF_SCHEMA,
        'kind': 'eef_action',
        'seq': int(seq),
        'stamp_ms': int(stamp_ms),
        'obs_stamp_ms': int(obs_stamp_ms),
        'frame': FRAME,
        'action_source': str(action_source),
        'left': {
            'tcp_frame': LEFT_TCP_FRAME,
            'pose': list(left_pose),
            'gripper': clamp_gripper_norm(left_gripper),
        },
        'right': {
            'tcp_frame': RIGHT_TCP_FRAME,
            'pose': list(right_pose),
            'gripper': clamp_gripper_norm(right_gripper),
        },
        'gripper_convention': GRIPPER_CONVENTION,
        'telemetry_source': str(telemetry_source),
        'motion_active': bool(motion_active),
        'phase': str(phase),
    }


def tool(metadata: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
    metadata = metadata or {}
    return {
        'name': 'action_states',
        'type': 'sensor',
        'multiInstance': False,
        'description': (
            'Read-only 15 Hz TRON2 paired state/action telemetry for VLA recording: '
            '18D joints (state/joints, action/joints) and dual-arm TCP + gripper '
            '(state/eef, action/eef) with opening_0_closed_1_open convention and '
            'RUA motion_active/phase annotations.'
        ),
        'inputSchema': {
            'type': 'object',
            'additionalProperties': False,
            'properties': {
                'action': {'type': 'string', 'enum': ['info', 'start', 'stop']},
                **metadata,
            },
            'required': ['action'],
        },
        'topic_out': [dict(entry) for entry in ACTION_STATE_TOPICS],
    }


class Tron2ActionStates:
    """Dedicated 15 Hz daemon-thread publisher for TRON2 paired state/action topics."""

    def __init__(
        self,
        publish: Callable[[str, Any], None],
        bridge: Any,
        *,
        eef_controller: Any = None,
        publish_hz: float = PUBLISH_HZ,
        max_telemetry_age_s: float = 2.0,
        wall_clock: Callable[[], float] = time.time,
        mono_clock: Callable[[], float] = time.monotonic,
    ) -> None:
        self._publish = publish
        self._bridge = bridge
        self._eef = eef_controller
        self._publish_hz = float(publish_hz)
        self._max_telemetry_age_s = float(max_telemetry_age_s)
        self._wall = wall_clock
        self._mono = mono_clock

        self._lock = threading.Lock()
        self._async_lock: Optional[asyncio.Lock] = None
        self._active = False
        self._observing = False
        self._stop_evt: Optional[threading.Event] = None
        self._thread: Optional[threading.Thread] = None
        self._seq = 0
        self._frames_published = 0
        self._last_publish_at: Optional[float] = None
        self._last_error: Optional[str] = None

    def set_eef_controller(self, eef_controller: Any) -> None:
        self._eef = eef_controller

    def info(self) -> Dict[str, Any]:
        with self._lock:
            active = self._active
            observing = self._observing
            frames = self._frames_published
            last_at = self._last_publish_at
            last_err = self._last_error
        age = None if last_at is None else max(0.0, self._mono() - last_at)
        available = active and observing and age is not None and age < 2.0
        state = 'running' if active else 'idle'
        return {
            'state': state,
            'read_only': True,
            'active': active,
            'observing': observing,
            'available': available,
            'publish_hz': self._publish_hz,
            'gripper_convention': GRIPPER_CONVENTION,
            'dof': 18,
            'frames_published': frames,
            'reception_age_seconds': age,
            'bridge_connected': bool(self._bridge is not None and self._bridge.connected),
            'last_error': last_err,
            'topic_out': [dict(entry) for entry in ACTION_STATE_TOPICS],
        }

    def start(self) -> Dict[str, Any]:
        already_active = False
        with self._lock:
            if self._active:
                already_active = True
            else:
                self._active = True
                self._observing = False
                self._last_error = None
                stop_evt = threading.Event()
                self._stop_evt = stop_evt
                if self._bridge is not None:
                    self._bridge.acquire('action_states', need_stream=False)
                self._thread = threading.Thread(
                    target=self._run_loop, args=(stop_evt,), name='tron2_action_states_15hz', daemon=True
                )
                self._thread.start()
        return self.info()

    def stop(self) -> Dict[str, Any]:
        thread: Optional[threading.Thread] = None
        with self._lock:
            was_active = self._active
            self._active = False
            self._observing = False
            if self._stop_evt is not None:
                self._stop_evt.set()
                self._stop_evt = None
            thread = self._thread
            self._thread = None
        if thread is not None and thread is not threading.current_thread() and thread.is_alive():
            thread.join(timeout=2.0)
        if was_active and self._bridge is not None:
            self._bridge.release('action_states')
        return self.info()

    def _get_async_lock(self) -> asyncio.Lock:
        if self._async_lock is None:
            self._async_lock = asyncio.Lock()
        return self._async_lock

    async def stop_async(self) -> Dict[str, Any]:
        """Non-blocking serialized async teardown wrapper."""
        async with self._get_async_lock():
            return await asyncio.to_thread(self.stop)

    def call(self, action: str) -> Dict[str, Any]:
        if action == 'info':
            return self.info()
        if action == 'start':
            return self.start()
        if action == 'stop':
            return self.stop()
        raise ValueError('Unsupported action_states action')

    async def call_async(self, action: str) -> Dict[str, Any]:
        if action == 'info':
            return self.info()
        if action not in ('start', 'stop'):
            raise ValueError('Unsupported action_states action')
        async with self._get_async_lock():
            if action == 'start':
                return await asyncio.to_thread(self.start)
            return await asyncio.to_thread(self.stop)

    def _run_loop(self, stop_evt: threading.Event) -> None:
        period = 1.0 / self._publish_hz
        next_t = self._mono()
        while not stop_evt.is_set():
            try:
                self.tick()
            except Exception as exc:
                with self._lock:
                    self._last_error = f'{type(exc).__name__}: {exc}'
                    self._observing = False
                LOG.warning('action_states tick failed: %s', exc)
            next_t += period
            now = self._mono()
            if next_t < now - period:
                next_t = now
            sleep_s = next_t - now
            if sleep_s > 0:
                stop_evt.wait(sleep_s)

    def _eef_runtime(self) -> Dict[str, Any]:
        if self._eef is not None and hasattr(self._eef, 'runtime_snapshot'):
            try:
                snap = self._eef.runtime_snapshot()
                if isinstance(snap, dict):
                    return snap
            except Exception:
                pass
        return {
            'motion_active': False,
            'phase': 'idle',
            'target_poses': {},
            'target_openings': {},
        }

    def build_sample(self) -> Optional[Tuple[Dict[str, Any], Dict[str, Any], Dict[str, Any], Dict[str, Any]]]:
        """Build 4 paired JSON payloads from latest bridge telemetry + EEF runtime snapshot.

        Validates per-key recv_ns freshness independently for joints, grippers, and both
        arms' EEF poses. Drops the entire tick if any required key is missing or stale.
        """
        if self._bridge is None:
            return None
        tel = self._bridge.get_latest_telemetry(max_age_s=self._max_telemetry_age_s)
        if not isinstance(tel, dict):
            return None

        # Same-clock per-key freshness: compare each item's bridge recv_ns strictly
        # against the packet's own bridge_ts_ns (never subtracting across two machine clocks).
        # Whole-packet arrival freshness is already enforced on local time.monotonic()
        # inside bridge.get_latest_telemetry(max_age_s=...).
        bridge_ts_ns = tel.get('bridge_ts_ns')
        if not isinstance(bridge_ts_ns, int) or isinstance(bridge_ts_ns, bool) or bridge_ts_ns <= 0:
            return None
        max_age_ns = int(self._max_telemetry_age_s * 1_000_000_000)

        # Validate per-key freshness independently for all 4 required state streams.
        js = tel.get('joint_states')
        gs = tel.get('gripper_state')
        l_ee = tel.get('left_ee_pose')
        r_ee = tel.get('right_ee_pose')

        js_ns = _is_fresh_msg(js, bridge_ts_ns, max_age_ns)
        gs_ns = _is_fresh_msg(gs, bridge_ts_ns, max_age_ns)
        lee_ns = _is_fresh_msg(l_ee, bridge_ts_ns, max_age_ns)
        ree_ns = _is_fresh_msg(r_ee, bridge_ts_ns, max_age_ns)
        if js_ns is None or gs_ns is None or lee_ns is None or ree_ns is None:
            return None

        q16_state = reorder_ros_joints_to_16(js.get('name'), js.get('position'))
        if q16_state is None:
            return None
        grippers_state = extract_grippers_norm(gs)
        if grippers_state is None:
            return None
        left_g_state, right_g_state = grippers_state

        left_pose_state = normalize_pose_xyzw(l_ee.get('pose'))
        right_pose_state = normalize_pose_xyzw(r_ee.get('pose'))
        if left_pose_state is None or right_pose_state is None:
            return None

        dq16 = reorder_ros_joints_to_16(js.get('name'), js.get('velocity'))
        tau16 = reorder_ros_joints_to_16(js.get('name'), js.get('effort'))

        # Optional command streams: only use if independently fresh on bridge clock.
        jc = tel.get('joint_command')
        q16_cmd = (reorder_ros_joints_to_16(jc.get('name'), jc.get('position'))
                   if _is_fresh_msg(jc, bridge_ts_ns, max_age_ns) is not None else None)
        has_joint_cmd = q16_cmd is not None
        if not has_joint_cmd:
            q16_cmd = list(q16_state)

        gc = tel.get('gripper_command')
        grippers_cmd = (extract_grippers_norm(gc)
                        if _is_fresh_msg(gc, bridge_ts_ns, max_age_ns) is not None else None)
        has_gripper_cmd = grippers_cmd is not None
        if has_gripper_cmd:
            left_g_cmd, right_g_cmd = grippers_cmd
        else:
            left_g_cmd, right_g_cmd = left_g_state, right_g_state

        l_ee_cmd = tel.get('left_ee_pose_cmd')
        r_ee_cmd = tel.get('right_ee_pose_cmd')
        left_pose_cmd = (normalize_pose_xyzw(l_ee_cmd.get('pose'))
                         if _is_fresh_msg(l_ee_cmd, bridge_ts_ns, max_age_ns) is not None else None)
        right_pose_cmd = (normalize_pose_xyzw(r_ee_cmd.get('pose'))
                          if _is_fresh_msg(r_ee_cmd, bridge_ts_ns, max_age_ns) is not None else None)
        has_eef_cmd = left_pose_cmd is not None and right_pose_cmd is not None
        if left_pose_cmd is None:
            left_pose_cmd = list(left_pose_state)
        if right_pose_cmd is None:
            right_pose_cmd = list(right_pose_state)

        # Link with eef.py runtime snapshot: motion_active, phase, and authoritative targets
        # when phase in ("moving", "settling"). Never drop idle frames!
        rt = self._eef_runtime()
        phase = str(rt.get('phase') or 'idle')
        motion_active = bool(rt.get('motion_active', False))
        rua_pose_override = False
        rua_gripper_override = False
        if phase in ('moving', 'settling'):
            rt_poses = rt.get('target_poses') or {}
            if 'left' in rt_poses:
                norm_l = normalize_pose_xyzw(rt_poses['left'])
                if norm_l is not None:
                    left_pose_cmd = norm_l
                    rua_pose_override = True
            if 'right' in rt_poses:
                norm_r = normalize_pose_xyzw(rt_poses['right'])
                if norm_r is not None:
                    right_pose_cmd = norm_r
                    rua_pose_override = True
            rt_openings = rt.get('target_openings') or {}
            if 'left' in rt_openings:
                left_g_cmd = clamp_gripper_norm(rt_openings['left'])
                rua_gripper_override = True
            if 'right' in rt_openings:
                right_g_cmd = clamp_gripper_norm(rt_openings['right'])
                rua_gripper_override = True

        # Accurately label action_source from actual sources of joints/poses and grippers.
        if has_joint_cmd:
            if rua_pose_override:
                joint_action_source = 'tron2_rua_movep_ik'
            elif rua_gripper_override:
                joint_action_source = 'tron2_ros2_joint_command+rua_gripper'
            elif has_gripper_cmd:
                joint_action_source = 'tron2_ros2_joint_command'
            else:
                joint_action_source = 'tron2_ros2_joint_command+gripper_state_hold'
        else:
            joint_action_source = 'tron2_ros2_state_hold+rua_gripper' if rua_gripper_override else 'tron2_ros2_state_hold'

        if rua_pose_override:
            eef_action_source = 'tron2_rua_eef'
        elif has_eef_cmd:
            eef_action_source = 'tron2_ros2_ee_pose_cmd+rua_gripper' if rua_gripper_override else 'tron2_ros2_ee_pose_cmd'
        else:
            eef_action_source = 'tron2_ros2_state_hold+rua_gripper' if rua_gripper_override else 'tron2_ros2_state_hold'

        values_state = pack_18d(q16_state, left_g_state, right_g_state)
        values_action = pack_18d(q16_cmd, left_g_cmd, right_g_cmd)
        velocities_18 = pack_18d(dq16, 0.0, 0.0) if dq16 is not None else None
        efforts_18 = pack_18d(tau16, 0.0, 0.0) if tau16 is not None else None

        # Preserve true observation timestamp on bridge clock; never overwrite with local wall time.
        obs_ms = min(js_ns, gs_ns, lee_ns, ree_ns) // 1_000_000
        act_ms = max(bridge_ts_ns // 1_000_000, obs_ms)

        with self._lock:
            self._seq += 1
            seq = self._seq

        tel_source = 'tron2_ros2_sdk'
        state_joints = build_state_joints_doc(
            stamp_ms=obs_ms,
            values_18=values_state,
            velocities_18=velocities_18,
            efforts_18=efforts_18,
            telemetry_source=tel_source,
            motion_active=motion_active,
            phase=phase,
        )
        action_joints = build_action_joints_doc(
            seq=seq,
            stamp_ms=act_ms,
            obs_stamp_ms=obs_ms,
            values_18=values_action,
            action_source=joint_action_source,
            telemetry_source=tel_source,
            motion_active=motion_active,
            phase=phase,
        )
        state_eef = build_state_eef_doc(
            stamp_ms=obs_ms,
            left_pose=left_pose_state,
            left_gripper=left_g_state,
            right_pose=right_pose_state,
            right_gripper=right_g_state,
            telemetry_source=tel_source,
            motion_active=motion_active,
            phase=phase,
        )
        action_eef = build_action_eef_doc(
            seq=seq,
            stamp_ms=act_ms,
            obs_stamp_ms=obs_ms,
            left_pose=left_pose_cmd,
            left_gripper=left_g_cmd,
            right_pose=right_pose_cmd,
            right_gripper=right_g_cmd,
            action_source=eef_action_source,
            telemetry_source=tel_source,
            motion_active=motion_active,
            phase=phase,
        )
        return state_joints, action_joints, state_eef, action_eef

    def tick(self) -> Optional[Tuple[Dict[str, Any], Dict[str, Any], Dict[str, Any], Dict[str, Any]]]:
        """Publish one synchronized 4-topic sample if fresh telemetry is available."""
        sample = self.build_sample()
        if sample is None:
            with self._lock:
                self._observing = False
            return None
        state_joints, action_joints, state_eef, action_eef = sample
        self._publish(TOPIC_STATE_JOINTS, state_joints)
        self._publish(TOPIC_ACTION_JOINTS, action_joints)
        self._publish(TOPIC_STATE_EEF, state_eef)
        self._publish(TOPIC_ACTION_EEF, action_eef)
        with self._lock:
            self._observing = True
            self._frames_published += 1
            self._last_publish_at = self._mono()
            self._last_error = None
        return sample
