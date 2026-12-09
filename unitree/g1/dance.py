"""Built-in G1_23 arm choreography, played through the shared trajectory owner."""

import hashlib
import json
import threading

from arm_stream import JOINT_NAMES, PROFILE


_MODEL_SHA = 'b1af86fb023c0b6f8e52723d224be6cad70916eaff2778e7dbe09e6f91faa9b9'
_REST = (-.06, .07, 0., .12, 0.)
_WAVE = (-.24, .14, 0., .62, 0.)
_OPEN = (-.14, .49, 0., .32, 0.)
_HIGH = (-.55, .42, 0., .76, .20)
_LOW = (-.10, .30, 0., .35, -.14)
_PULSE = (-.27, .60, 0., .48, .17)
_FINALE = (-.42, .46, 0., .67, .23)
_NANOSECONDS = 1_000_000_000
_FRAME_NS = 20_000_000


def _pose(left, right):
    # Shoulder roll axes have opposite signs for outward motion. Shoulder
    # pitch and elbow bend use the same signs on both sides. Mirror wrist roll.
    return (*left, right[0], -right[1], right[2], right[3], -right[4])


_KEYFRAMES = (
    # Alternating entrance and a synchronized accent.
    (0, _pose(_REST, _REST)),
    (1, _pose(_WAVE, _REST)),
    (2, _pose(_REST, _WAVE)),
    (3, _pose(_WAVE, _REST)),
    (4, _pose(_REST, _WAVE)),
    (5, _pose(_WAVE, _WAVE)),
    (6, _pose(_LOW, _LOW)),
    (7, _pose(_PULSE, _PULSE)),
    (8, _pose(_OPEN, _OPEN)),
    # Alternating high and low poses.
    (9, _pose(_LOW, _HIGH)),
    (10, _pose(_HIGH, _LOW)),
    (11, _pose(_LOW, _HIGH)),
    (12, _pose(_HIGH, _LOW)),
    (13, _pose(_WAVE, _PULSE)),
    (14, _pose(_PULSE, _WAVE)),
    (15, _pose(_OPEN, _OPEN)),
    (16, _pose(_WAVE, _WAVE)),
    # Left-right wrist accents and double opening.
    (17, _pose(_PULSE, _LOW)),
    (18, _pose(_LOW, _PULSE)),
    (19, _pose(_PULSE, _LOW)),
    (20, _pose(_LOW, _PULSE)),
    (21, _pose(_PULSE, _PULSE)),
    (22, _pose(_LOW, _LOW)),
    (23, _pose(_OPEN, _OPEN)),
    (24, _pose(_PULSE, _PULSE)),
    # Mirror the lead and bring both elbows up.
    (25, _pose(_HIGH, _LOW)),
    (26, _pose(_LOW, _HIGH)),
    (27, _pose(_HIGH, _LOW)),
    (28, _pose(_LOW, _HIGH)),
    (29, _pose(_PULSE, _WAVE)),
    (30, _pose(_WAVE, _PULSE)),
    (31, _pose(_OPEN, _PULSE)),
    (32, _pose(_PULSE, _OPEN)),
    # Finish together, lower, and settle.
    (33, _pose(_FINALE, _OPEN)),
    (34, _pose(_OPEN, _FINALE)),
    (35, _pose(_FINALE, _FINALE)),
    (36, _pose(_HIGH, _LOW)),
    (37, _pose(_LOW, _HIGH)),
    (38, _pose(_OPEN, _OPEN)),
    (39, _pose(_LOW, _LOW)),
    (40, _pose(_REST, _REST)),
)


def build_dance(arm):
    profile = arm.profile
    if (profile.get('profile_id') != PROFILE or profile.get('urdf_sha256') != _MODEL_SHA
            or tuple(profile.get('arm_joint_names', ())) != JOINT_NAMES):
        raise ValueError('dance_requires_g1_23_fixed_hand')

    feedback, _, velocity = arm._fresh()
    body = feedback.get('locked_joints', {})
    knees = (body.get('left_knee_joint'), body.get('right_knee_joint'))
    if (arm._fsm.get('fsm_mode') not in (0, 3)
            or not all(knee is not None and abs(knee) < .6 for knee in knees)
            or max(map(abs, velocity)) > .02):
        raise ValueError('dance_requires_stable_standing')

    frames = []
    peak_speed = 0.

    def add_frame(timestamp, target):
        frames.append({'kind': 'target', 't_ns': timestamp, 'target_q': list(target),
                       'source_sequence': len(frames), 'mapping_epoch': 0})

    add_frame(0, _KEYFRAMES[0][1])
    for (t0, q0), (t1, q1) in zip(_KEYFRAMES, _KEYFRAMES[1:]):
        delta = [end - start for start, end in zip(q0, q1)]
        # The quintic blend peaks at 1.875 times the average segment speed.
        peak_speed = max(peak_speed, max(map(abs, delta)) * 1.875 / (t1 - t0))
        if peak_speed > arm.velocity:
            raise ValueError('dance_joint_velocity_limit')
        if any(not lo <= q <= hi for q, (lo, hi) in zip(q1, arm.limits)):
            raise ValueError('dance_joint_position_limit')
        start_ns = int(t0 * _NANOSECONDS)
        count = int((t1 - t0) * _NANOSECONDS) // _FRAME_NS
        for index in range(1, count + 1):
            progress = index / count
            blend = progress**3 * (10 - 15 * progress + 6 * progress**2)
            target = q1 if index == count else [start + blend * d for start, d in zip(q0, delta)]
            add_frame(start_ns + index * _FRAME_NS, target)

    if any(not lo <= q <= hi for q, (lo, hi) in zip(frames[0]['target_q'], arm.limits)):
        raise ValueError('dance_joint_position_limit')
    return {'filename': 'builtin:g1_dual_arm_wave', 'duration_ns': frames[-1]['t_ns'],
            'max_speed_scale': arm.velocity / peak_speed,
            'frames': frames, 'sha256': hashlib.sha256(json.dumps(frames).encode()).hexdigest()}


class DanceCard:
    PREFIX = 'g1_dance'

    def __init__(self, control, notify):
        self.trajectory = control.trajectory
        self.notify = notify
        self._lock = threading.Lock()
        self._action_id = None

    def get_tool(self):
        return {'name': self.PREFIX, 'title': '舞动', 'type': 'actuator', 'multiInstance': False,
                'description': '舞动。宇树 G1_23 原地执行约 40 秒的快节奏双臂编舞，结束后交还控制权。',
                'inputSchema': {
                    'type': 'object', 'required': ['action'],
                    'x-is-dangerous': True,
                    'properties': {'action': {'type': 'string', 'enum': ['play', 'stop', 'action_status']},
                                   'workspace_clear': {'type': 'boolean', 'default': False,
                                       'description': '用户确认本次移向起点的路径及双臂活动空间已清空'},
                                   'take_control': {'type': 'boolean', 'default': False,
                                       'description': '用户确认本次接管双臂；每次执行均需确认'},
                                   'action_id': {'type': 'string'}},
                    'x-action-params': {'play': {'params': ['workspace_clear', 'take_control'],
                                                'required': ['workspace_clear', 'take_control'],
                                                'description': '确认本次活动空间和接管双臂后执行'},
                                        'stop': {'params': [], 'description': '停止本卡动作'},
                                        'action_status': {'params': ['action_id'], 'required': ['action_id']}},
                    'x-completion': {'actions': ['play'], 'timeout': 160},
                    'x-resource': ['arm_l', 'arm_r'],
                }}

    def start(self):
        return {'state': 'ready'}

    def stop(self):
        with self._lock:
            result = self.trajectory.stop_action(self._action_id)
            if result['status'] in ('idle', 'completed', 'cancelled'):
                return {**result, 'state': 'idle'}
            return result

    def dispatch(self, action, args):
        if action in ('start', 'info'):
            return self.start()
        try:
            if action == 'play':
                if args.get('workspace_clear') is not True or args.get('take_control') is not True:
                    raise ValueError('user_confirmation_required: 请取得用户本次路径、活动空间及双臂接管确认')
                with self._lock:
                    result = self.trajectory.play(args, load_recording=build_dance, notify=self.notify)
                    self._action_id = result['action_id']
                    return result
            if action == 'stop':
                return self.stop()
            if action == 'action_status':
                with self._lock:
                    if self._action_id is None or args.get('action_id') != self._action_id:
                        raise ValueError('unknown_action_id')
                    return self.trajectory.dispatch(action, args)
        except (OSError, ValueError, RuntimeError) as exc:
            return {'state': 'error', 'code': str(exc), 'error': str(exc)}
