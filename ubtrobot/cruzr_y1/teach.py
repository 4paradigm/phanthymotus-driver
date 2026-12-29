"""Teach card for the Cruzr Y1 arms: lead-through recording, and playing a recording back.

An operator leads one arm or both arms by hand while they give way, and the
card writes down the angles of their joints as they go; afterwards the card
moves the arms through the same angles again, in the same time.

The arm gives way when the robot's motion system runs its lead-through task
for that arm, and it stops giving way when the motion system runs the task
that ends it. Both are tasks of the motion system, sent as the presets of
`arm_gesture` are sent. The card keeps the arm to itself from the moment it
asks for lead-through until it has confirmed that lead-through has ended,
so that no other card can move an arm that is giving way.

Playback now runs a recorded trajectory in the motion container under
position control (the default `playback_backend=board`). The older factory
playback command remains refused behind `require_protected_playback`,
because a factory-protected, speed-bounded command has not been verified.
Offline tests exercise the planner with a fake board session and a fake
factory actuator.

Before each move of a playback the arms are checked against the robot: on
the way from where they are to where they are asked to go, no part of an
arm may come within two centimetres of the other arm, the torso, the head,
the column or the chassis. The arms and the body are taken as spheres and
boxes that enclose them, read from the robot model, as the `arm_control`
card takes them, with a box around the clamp on each wrist. Not covered:
what is carried, and people and objects near the robot. A move that fails the check is not made.

Lead-through itself is not checked: the arms are then moved by hand, and
the card only writes their angles down.
"""
import json
import math
import os
import xml.etree.ElementTree as ET
import re
import threading
import time
from pathlib import Path
from uuid import uuid4

import board_follow
import board_home
import board_login
import board_play
from arm_home import HOME_DEGREES
from arm_follow import FOLLOW_JOINTS
from arm_model import LEFT_ARM_JOINTS, RIGHT_ARM_JOINTS, parse_arm_urdf
from device import _motion_schema, _require_confirmation, _acp_notify
from common.vendor_runtime import action_schema, tool
from wrist_coupling import WRIST_COUPLING, wrist_coupling_ok

NAME = 'teach'
# The tasks of the motion system that begin and end lead-through, one pair
# for each arm. They take no arguments.
LEAD_THROUGH = {
    'left': ('lead_through_start_left_arm', 'lead_through_stop_left_arm'),
    'right': ('lead_through_start_right_arm', 'lead_through_stop_right_arm'),
}
# The joints of each arm, shoulder to wrist, as the robot names them.
ARM_JOINTS = {'left': LEFT_ARM_JOINTS, 'right': RIGHT_ARM_JOINTS}
# How often the angles of the arms are written down while they are led.
SAMPLE_MS = 50
# A recording is this long at most, and ends by itself there.
MAX_RECORDING_S = 500
# How long to wait for the motion system to say a task has ended, for the
# tasks that begin and end lead-through. Estimated; no Y1 teach measurements yet.
TASK_TIMEOUT_S = 30
# How long to wait for the hand-guiding session on the motion board to start and
# say its rest measurement is done. Estimated: the torque observer answers at
# 10 Hz, the rest is 25 samples, and the board has to unpack and compile first.
FOLLOW_READY_S = 20.0
# How long a home session may take to validate its starting pose and announce
# itself before the card gives up waiting for it.
HOME_READY_S = 20.0
# Playback validation can check every path segment on the board, so allow it
# longer to announce itself than a hand-guiding session.
PLAY_READY_S = 300.0
PLAY_MARGIN_S = 120.0
# How long to look for the outcome of a task after an answer was lost or it was
# asked to stop. Estimated: the worker's own calls take up to 3 s each.
SETTLE_S = 10
# Planner estimates only, not verified physical safety limits.
# No joint is turned more than this at a time on the way to a target.
MAX_STEP_DEG = 30.0
# How far a joint may be from its target for the arm to count as there.
TOLERANCE_DEG = 0.5
# Estimated feedback budgets, pending measurements on this hardware revision.
MAX_GAP_MS = 3 * SAMPLE_MS
STOP_REPLY_S = 1.0
# How long the driver's own shutdown waits for lead-through to end. Docker kills
# the container 10 s after asking it to stop, and other cards stop after this one.
# Estimated: how long the exit takes on this robot has not been measured.
SHUTDOWN_WAIT_S = 6.0
# Provisional watchdog budgets, not measured stop times. Safety RPCs run
# independently of the 20 Hz sampler; neither may silently stall the other.
SAFETY_POLL_S = 0.25
SAFETY_MAX_AGE_S = 1.0
# Playback speeds, as a share of the speed of the recording.
SPEEDS = ('0.25x', '0.5x', '1x', '2x')
# A trajectory is kept under a name made of these.
NAME_PATTERN = re.compile(r'^[A-Za-z0-9][A-Za-z0-9_-]{0,39}$')


class TeachError(Exception):
    """What the card answers when it will not do as asked."""

class TrajectoryStore:
    """The recordings, each in a folder of its own under a root folder."""

    def __init__(self, root):
        self.root = Path(root)

    @staticmethod
    def check_name(name):
        if not isinstance(name, str) or not NAME_PATTERN.fullmatch(name):
            raise TeachError('name must be 1 to 40 letters, digits, - or _, and begin with a letter or a digit')
        return name

    def folder(self, name):
        folder = self.root / self.check_name(name)
        if folder.is_symlink():
            raise TeachError('invalid_trajectory_folder')
        return folder

    def exists(self, name):
        return (self.folder(name) / 'trajectory.json').exists()

    def check_new(self, name):
        if self.exists(name):
            raise TeachError('a trajectory of this name already exists:' + name)

    def save(self, record):
        folder = self.folder(record['name'])
        folder.mkdir(parents=True, exist_ok=True)
        # Publish without overwriting another writer's recording. A failed
        # flush must not leave a readable, partially written trajectory.
        temporary = folder / (uuid4().hex + '.part')
        try:
            with temporary.open('x', encoding='utf-8') as stream:
                json.dump(record, stream, ensure_ascii=False, allow_nan=False)
                stream.flush()
                os.fsync(stream.fileno())
            try:
                os.link(temporary, folder / 'trajectory.json')
            except FileExistsError as exc:
                raise TeachError('a trajectory of this name already exists:' + record['name']) from exc
        finally:
            temporary.unlink(missing_ok=True)
        for directory in (folder, self.root):
            fd = os.open(directory, os.O_RDONLY | os.O_DIRECTORY)
            try:
                os.fsync(fd)
            finally:
                os.close(fd)

    def load(self, name):
        path = self.folder(name) / 'trajectory.json'
        if path.is_symlink():
            raise TeachError('invalid_trajectory_file')
        if not path.exists():
            raise TeachError('no trajectory of this name:' + name)
        record = json.loads(path.read_text(encoding='utf-8'))
        if not isinstance(record, dict) or record.get('name') != name or not isinstance(record.get('recorded_at'), str):
            raise TeachError('invalid_trajectory_metadata')
        return record

    def list(self):
        found = []
        for path in sorted(self.root.glob('*/trajectory.json')) if self.root.exists() else ():
            try:
                record = self.load(path.parent.name)
            except (ValueError, TeachError, OSError):
                continue
            found.append(summary(record))
        # Newest first.
        return sorted(found, key=lambda item: item['recorded_at'], reverse=True)

    def delete(self, name):
        record = self.load(name)
        folder = self.folder(name)
        (folder / 'trajectory.json').unlink()
        if not any(folder.iterdir()):
            folder.rmdir()
        return record

def summary(record):
    """What is listed for a trajectory, without its points."""
    return {key: record[key] for key in ('name', 'state', 'end_reason', 'recorded_at', 'duration_s', 'point_count',
                                         'arms', 'actual_hz', 'max_gap_ms') if key in record}

def skill(skill_name, timeout_s=TASK_TIMEOUT_S):
    """The instruction that runs one task of the motion system, by its name there."""
    return {'actionId': skill_name, 'args': {}, 'completionTimeoutMs': int(timeout_s * 1000)}

class Robot:
    """What the card asks of the robot, through the driver's worker: joint angles and tasks.

    Kept apart from the card so that tests can stand in for the robot.
    """

    def __init__(self, worker):
        self.worker = worker

    def start_reading_joints(self):
        self.worker.call('joints.start', owner=NAME)

    def stop_reading_joints(self):
        self.worker.call('joints.stop', owner=NAME)

    def check_safety(self):
        power = self.worker.call('battery.latest')
        level = power.get('soc_percent')
        if power.get('available') is not True or type(level) not in (int, float) or not 40 < level <= 100:
            raise TeachError('battery_unavailable_or_not_above_40_percent')
        # PowerManager reports current charging activity, not physical docking.
        # False at full charge is not proof that the robot is disconnected.
        if power.get('charging') is not False:
            raise TeachError('charging_active_or_unknown')
        status = self.worker.call('estop.latest')
        if (status.get('coverage_complete') is not True or status.get('estop') is not False
                or status.get('fault') is not False):
            raise TeachError('estop_or_fault_active_or_unknown')
        chassis = self.worker.call('chassis.status')
        # Teaching moves only the arms. Both an autonomous chassis and a
        # stationary parked (braked) chassis are safe to teach from; manual or
        # free-drive could be driven by another controller, so they stay out.
        if (chassis.get('moving') is not False
                or chassis.get('mode') not in ('CHASSIS_MODE_AUTONOMOUS', 'CHASSIS_MODE_PARKED')
                or chassis.get('estop') is not False or chassis.get('fault') is not False):
            raise TeachError('chassis_not_stationary_safe_mode')

    def arm_angles(self, arms):
        """The angles of the given arms, in degrees, each as a list of seven, shoulder to wrist.

        Raises TeachError when an angle is missing: a recording with a gap in it
        is not a recording of where the arm was.
        """
        return self.sample(arms)[0]

    def sample(self, arms):
        """The angles as arm_angles gives them, with the source stamp of that same reading."""
        raw = self.worker.call('joints.latest')
        stamp = (raw.get('timing') or {}).get('source_stamp_ns') if isinstance(raw, dict) else None
        age = (raw.get('transport') or {}).get('receive_age_s') if isinstance(raw, dict) else None
        if type(stamp) is not int or stamp <= 0 or type(age) not in (int, float) or not 0 <= age <= MAX_GAP_MS / 1000:
            raise TeachError('joint_feedback_stale_or_unknown')
        states = raw.get('states') if isinstance(raw, dict) else None
        if not isinstance(states, list):
            raise TeachError('joint_angles_unavailable')
        positions = {state.get('joint_id'): state.get('position') for state in states if isinstance(state, dict)}
        angles = {}
        for arm in arms:
            taken = []
            for joint in ARM_JOINTS[arm]:
                value = positions.get(joint)
                if not isinstance(value, (int, float)) or isinstance(value, bool) or not math.isfinite(value):
                    raise TeachError('joint_angles_unavailable:' + joint)
                taken.append(math.degrees(value))
            angles[arm] = taken
        return angles, stamp

    def torso_position(self):
        """Where the torso is, in metres, as the lift card tells it: a number, or a record with the number in it."""
        position = self.worker.call('lift.status').get('position')
        if isinstance(position, dict):
            position = position.get('position')
        if not isinstance(position, (int, float)) or isinstance(position, bool) or not math.isfinite(position):
            raise TeachError('torso_position_unavailable')
        return float(position)

    def require_protected_playback(self):
        # mode 1 omits factory collision protection. Never substitute an unverified mode.
        raise TeachError('factory_protected_playback_unverified')

    def run_move(self, angles, cancel):
        self.require_protected_playback()

    def run_task(self, task, cancel=None, timeout_s=None):
        """Run one task of the motion system and wait for it to end. Returns how it ended.

        The task is asked for by its name there. What comes back is the state
        the motion system reported: succeeded, failed or stopped.
        """
        timeout = TASK_TIMEOUT_S if timeout_s is None else timeout_s
        wait = timeout + 5
        return self._run('cruzr_teach_' + uuid4().hex, skill(task, timeout), wait, cancel,
                         leaving=any(task == pair[1] for pair in LEAD_THROUGH.values()))

    def _run(self, ident, instruction, wait_s, cancel, leaving=False):
        """Ask for one task and wait for it to end, stopping it if its status cannot be had or it runs too long.

        A task that ends lead-through (`leaving`) is not stopped because an
        answer was lost or the time is up: stopping it could leave the arm
        giving way. The arm stays kept and the caller is told. Only one the
        motion system reports interrupted is stopped: it no longer runs, and
        while it waits to be restored the exit cannot be asked for again.
        """
        if cancel is not None and cancel.is_set():
            raise TeachError('teach_cancelled')
        name = str(instruction.get('actionId'))
        try:
            self.worker.call('skills.start', action_id=ident, skill='Motion', instruction=instruction)
        except Exception as exc:
            # The task may have begun all the same. Find out before anything else
            # is asked for: the worker takes one task at a time.
            out = self._settle(ident, stop=not leaving)
            if leaving and out and out['state'] == 'succeeded':
                return 'succeeded'
            raise TeachError('task_start_failed:%s:%s' % (name, str(exc)[:120])) from exc
        deadline = time.monotonic() + wait_s
        while True:
            if cancel is not None and cancel.is_set():
                out = self._settle(ident, stop=True)
                if out is None:
                    raise TeachError('task_stop_unconfirmed:' + name)
            else:
                try:
                    out = self.worker.call('skills.status', action_id=ident)
                except Exception as exc:
                    if not leaving or 'unknown_driver_workflow' in str(exc):
                        self._settle(ident, stop=not leaving)
                        raise TeachError('task_status_lost:%s:%s' % (name, exc)) from exc
                    out = None
            state = out.get('state') if isinstance(out, dict) else None
            if state in ('succeeded', 'failed', 'stopped'):
                if state != 'succeeded':
                    raise TeachError('task_%s:%s:%s' % (state, name, str(out.get('error') or '')[:120]))
                return state
            if state == 'interrupted' or time.monotonic() >= deadline:
                if state == 'interrupted' or not leaving:
                    self._settle(ident, stop=True)
                raise TeachError(('task_interrupted:' if state == 'interrupted' else 'task_timeout:') + name)
            time.sleep(0.1)

    def _settle(self, ident, stop):
        """Wait up to SETTLE_S for a task to end, asking it to stop first if `stop`. Returns its last status, or None."""
        deadline = time.monotonic() + SETTLE_S
        while True:
            if stop:
                try:
                    self.worker.call('skills.stop', action_id=ident)
                    stop = False
                except Exception:
                    pass  # not submitted yet, or no answer: asked again below
            try:
                out = self.worker.call('skills.status', action_id=ident)
                if out.get('state') in ('succeeded', 'failed', 'stopped'):
                    return out
            except Exception as exc:
                if 'unknown_driver_workflow' in str(exc):
                    return None  # never taken on, or forgotten by a restarted worker
            if time.monotonic() >= deadline:
                return None
            time.sleep(0.1)

def step_towards(current, target, limit_deg=MAX_STEP_DEG):
    """The angles to ask for next: as far towards the target as one step may go."""
    step = {}
    for arm in current:
        step[arm] = [c + max(-limit_deg, min(limit_deg, t - c)) for c, t in zip(current[arm], target[arm])]
    return step

class Recorder:
    """Writes down the angles of the arms while they are led, every SAMPLE_MS.

    The first point is written at once, so that a recording begins with where
    the arms were when it began. The recording ends when it is stopped, when it
    reaches its length limit, or when the joints can no longer be read. It runs
    in a thread of its own; what it has written is kept however it ends.
    """

    def __init__(self, store, name, arms, robot, on_ended=None, max_recording_s=MAX_RECORDING_S, clock=time.monotonic):
        self.store, self.name, self.arms = store, name, tuple(arms)
        self.robot, self.on_ended = robot, on_ended
        self.max_recording_s, self.clock = max_recording_s, clock
        self.points = []
        self.times_ms = []
        self.source_ns = []
        self.started_at = None
        self.stop_requested = threading.Event()
        self.ended = threading.Event()
        self.lock = threading.Lock()
        self.thread = None
        self.record = {'format_version': 1, 'name': name, 'arms': list(self.arms), 'state': 'recording', 'sample_ms': SAMPLE_MS,
                       'angle_unit': 'deg', 'joint_names': {a: list(ARM_JOINTS[a]) for a in self.arms},
                       'recorded_at': time.strftime('%Y-%m-%dT%H:%M:%S%z'), 'end_reason': None, 'point_count': 0}

    def start(self):
        """Begin recording. Raises TeachError if the arms cannot be read at once."""
        first, self.last_stamp = self.robot.sample(self.arms)
        self.started_at = self.clock()
        self.last_sample_at = self.last_safe_at = self.started_at
        self.points.append(first)
        self.times_ms.append(0)
        self.source_ns.append(self.last_stamp)
        self.thread = threading.Thread(target=self._run, name='cruzr-teach-record', daemon=True)
        self.thread.start()

    def watchdog(self, abort):
        # No RPC here: a shared transport stall may block both readers.
        while not self.stop_requested.wait(SAMPLE_MS / 1000):
            if self.clock() - self.last_sample_at > MAX_GAP_MS / 1000:
                abort('sampling_stalled')
                return
            if self.clock() - self.last_safe_at > SAFETY_MAX_AGE_S:
                abort('safety_feedback_expired')
                return

    def monitor(self, check, abort):
        """Only the owner starts this read-only monitor. Late replies belong to this recorder only."""
        while not self.stop_requested.wait(SAFETY_POLL_S):
            try:
                began = self.clock()
                check()
                if self.clock() - self.last_safe_at > SAFETY_MAX_AGE_S:
                    raise TeachError('safety_feedback_expired')
                self.last_safe_at = began
            except Exception as exc:
                abort('safety_monitor:' + str(exc)[:120])
                return

    def request_stop(self, reason):
        with self.lock:
            if self.record['end_reason'] is None:
                self.record['end_reason'] = reason
        self.stop_requested.set()

    def stop(self, reason='stopped_by_user'):
        """End the recording and wait until it is written out. Returns the record."""
        self.request_stop(reason)
        if not self.ended.wait(5):
            raise TeachError('recorder_stop_unconfirmed')
        return self.record

    def _run(self):
        reason, state = self.record['end_reason'], 'recorded'
        try:
            period = 0
            while not self.stop_requested.is_set():
                period += 1
                # Each sample is due a whole number of periods after the start,
                # whatever time the one before took, so that the samples do not drift.
                due = self.started_at + period * SAMPLE_MS / 1000.0
                if period * SAMPLE_MS / 1000.0 > self.max_recording_s:
                    reason, state = 'length_limit', 'recorded'
                    break
                if self.stop_requested.wait(max(0.0, due - self.clock())):
                    reason = self._reason()
                    break
                try:
                    angles, stamp = self.robot.sample(self.arms)
                    if self.stop_requested.is_set():
                        break
                    if self.last_stamp is not None and not 0 < stamp - self.last_stamp <= MAX_GAP_MS * 1000000:
                        raise TeachError('joint_feedback_duplicate_or_gap')
                    self.last_stamp = stamp
                    self.last_sample_at = self.clock()
                    elapsed = int(round((self.last_sample_at - self.started_at) * 1000))
                    if not 0 < elapsed - self.times_ms[-1] <= MAX_GAP_MS:
                        raise TeachError('sampling_gap')
                except Exception as exc:
                    reason, state = str(exc), 'incomplete'
                    break
                with self.lock:
                    self.points.append(angles)
                    self.times_ms.append(elapsed)
                    self.source_ns.append(stamp)
        finally:
            with self.lock:
                if self.record['end_reason'] is None:
                    self.record['end_reason'] = reason
                if self.record['end_reason'] not in ('length_limit', 'stopped_by_user'):
                    state = 'incomplete'
                gaps = [b-a for a,b in zip(self.times_ms, self.times_ms[1:])]
                self.record.update(state=state, max_gap_ms=max(gaps, default=0),
                                   actual_hz=round(len(gaps)*1000/self.times_ms[-1], 2) if gaps else None,
                                   duration_s=round(self.times_ms[-1] / 1000.0, 3) if self.times_ms else 0.0,
                                   point_count=len(self.points))
            # Ask for exit before storage I/O; a blocked disk must not prolong traction.
            if self.on_ended is not None:
                try:
                    self.on_ended(dict(self.record))
                except Exception as exc:
                    print(f'[teach] recording cleanup failed: {type(exc).__name__}', flush=True)
            try:
                kept = {**self.record, 'points': self.points, 'times_ms': self.times_ms}
                if None not in self.source_ns:
                    # When the robot measured each point, not when it was read here.
                    kept['source_times_ms'] = [(ns - self.source_ns[0]) / 1e6 for ns in self.source_ns]
                self.store.save(kept)
            except Exception as exc:
                with self.lock:
                    self.record.update(state='incomplete', end_reason='could_not_save:' + str(exc)[:80])
            finally:
                self.ended.set()

    def _reason(self):
        with self.lock:
            return self.record['end_reason'] or 'stopped_by_user'

class TeachCard:
    """The card as the canvas sees it: one action to begin recording, one to end it, and so on.

    The card keeps the arms that are being led or played back to itself, so
    that no other card moves them meanwhile. It lets go of them when
    lead-through has been asked to end and the motion system has answered
    that it ended, and when a playback has finished or been stopped.
    """
    MOTION_ACTIONS = ('start_trajectory', 'play', 'home')

    def __init__(self, config, worker, gate, store=None, clock=time.monotonic, urdf=None, notify=None,
                 follower_factory=None, play_factory=None, home_factory=None):
        self.gate, self.notify = gate, notify or _acp_notify
        self.robot = Robot(worker)
        # The arm model as it was given, for the board session, which reads it
        # again in the motion container. None until one is configured.
        self.urdf = urdf if isinstance(urdf, str) else (config or {}).get('urdf')
        self.follower_factory = follower_factory or board_follow.BoardFollow
        self.play_factory = play_factory or board_play.BoardPlay
        self.home_factory = home_factory or board_home.BoardHome
        self.playback_backend = (config or {}).get('playback_backend', 'board')
        if self.playback_backend not in ('board', 'factory'):
            raise ValueError('invalid_playback_backend')
        # How the arms are built, for checking them against the robot before a
        # move. Until it is read no arm is moved: `arm_model_error` says why not.
        self.arm_model_error = None
        try:
            self.velocities = {}
            self.limits, _, self.collision_model = parse_arm_urdf(
                urdf if urdf is not None else (config or {}).get('urdf'), velocity_limits=self.velocities)
        except (ValueError, TypeError, ET.ParseError) as exc:
            self.collision_model = None
            self.arm_model_error = str(exc)[:160]
        settings = config or {}
        root = store.root if store is not None else Path(settings.get('data_dir') or os.environ.get('CRUZR_TEACH_DATA_DIR')
                                                        or '/opt/phanthy-motus/data/cruzr_y1/teach')
        self.store = store if store is not None else TrajectoryStore(root)
        self.max_recording_s = float(settings.get('max_recording_s', MAX_RECORDING_S))
        if not 0 < self.max_recording_s <= MAX_RECORDING_S:
            raise ValueError('invalid_max_recording_s')
        self.clock = clock
        self.lock = threading.RLock()
        # The arms the card is keeping to itself, with why: led, or playing back.
        self.held = {}
        self.recorder = None
        self.following = None
        self.following_arms = ()
        self.follow_status = None
        self.playing = None
        self.joints_started = False
        self.latest = {}
        self.active = None
        self.owner = self.stopping = None
        self.cancel = threading.Event()
        self.finished = threading.Event()
        self.finished.set()
        self.stop_result = None

    def get_tool(self):
        schema = action_schema({
            'info': ([], '查看示教卡片的状态、参数和已录制的轨迹。'),
            'motor_diagnostics': ([], '只读查看双臂14个电机的原始状态，不能据此判断急停或牵引状态。'),
            'inspect_trajectory': (['name', 'speed'], '只读检查轨迹文件和模型限位，估算速度与加速度；不代表可以运动。'),
            'list_trajectories': ([], '列出已录制的轨迹：名称、录制时间、时长、点数和是否完整。'),
            'start_trajectory': (['name', 'side', 'mode', 'joint'],
                                 '让手臂进入牵引状态并开始录制关节角度。由操作者牵引手臂完成动作，再执行 stop_trajectory。mode=follow 时手臂留在位置控制下；joint 可只放开一个关节用于定位抖动，默认 all。会改变手臂的状态。'),
            'stop_trajectory': ([], '请求结束录制；使用 info 确认退出结果。'),
            'play': (['name', 'speed'], '检查轨迹，并在板端位置控制下按倍率回放；需要安全检查和确认。'),
            'home': ([], '通过板端位置控制把双臂移回 Arms down 姿态；已在位的手臂跳过，未在位置控制的远处手臂会被拒绝。不是硬件归零。会改变手臂状态。'),
            'stop_motion': ([], '请求停止回放或录制，不是急停；使用 info 确认退出结果。'),
            'delete_trajectory': (['name'], '删除一条已录制的轨迹。'),
            'start': ([], '启动卡片：开始读取关节角度。不产生运动。'),
            'stop': ([], '关闭卡片：退出牵引状态，停止回放，停止读取关节角度。'),
            'config': (['board_key'], '保存在这张卡片的设置窗口里填写的内容。')},
            {'board_key': {'type': 'string', 'format': 'password', 'x-sensitive': True,
                           'description': '登录运控板的私钥，在卡片的设置窗口里填写。'},
             'name': {'type': 'string', 'maxLength': 40,
                      'description': '轨迹的名称，1 到 40 个字母、数字、- 或 _，以字母或数字开头。录制时不能与已有轨迹重名。'},
             'side': {'type': 'string', 'enum': ['left', 'right', 'both'], 'default': 'left',
                      'description': '哪条手臂进入牵引：left 左臂，right 右臂，both 双臂。'},
             'mode': {'type': 'string', 'enum': ['lead_through', 'follow'], 'default': 'follow',
                      'description': 'follow（默认）: 位置控制下随手推动，支持单臂或双臂；lead_through: 原厂牵引任务。'},
             'joint': {'type': 'string', 'enum': ['all'] + list(FOLLOW_JOINTS), 'default': 'all',
                       'description': 'follow 模式下可只放开这一个关节（肩 pitch/roll/yaw、肘 roll/yaw、腕 roll/pitch）；all 为整条手臂。仅单臂、follow 可用。'},
             'speed': {'type': 'string', 'enum': list(SPEEDS), 'default': '1x',
                       'description': '采样点之间的等待倍率，不限制机械臂速度。'}})
        _motion_schema(schema, self.MOTION_ACTIONS)
        schema['x-resource'] = ['arm_l', 'arm_r']
        schema['x-is-dangerous'] = True
        schema['x-completion'] = {'actions': list(self.MOTION_ACTIONS),
                                  'timeout': self.max_recording_s * 4 + 240}
        # Someone talking to the robot ends the action, not the card: `stop` would
        # close it. Ending lead-through is a request, not an emergency stop, and a
        # factory move or playback under way may still finish.
        schema['x-hooks'] = {hook: {'action': 'stop_motion'} for hook in ('on_interrupt_motion', 'on_interrupt_all')}
        definition = tool(NAME, 'actuator', 'Y1 牵引示教：查看电机状态、录制、检查和回放轨迹。', schema)
        # Behind the gear. A secret: masked, and never packed into a shared solution.
        definition['configSchema'] = {'type': 'object', 'properties': {'board_key': {
            'type': 'string', 'format': 'password', 'x-sensitive': True, 'scope': 'shared',
            'description': '登录运控板的 SSH 私钥，粘贴整个私钥文件的内容。留空不会删除已保存的私钥。'
                           '首次连接会信任并保存运控板的身份。'}}}
        return definition

    def _take_settings(self, args):
        """Take what was saved behind the gear. It is sent when saved, and again at every start."""
        given = args.get('board_key')
        if not isinstance(given, str) or not given.strip():
            return {'state': 'idle', 'board_key_saved': board_login.key_present()}
        before = board_login.kept_key()
        try:
            changed = board_login.store_key(given)
        except board_login.BoardError as exc:
            # A code only; nothing of the key is repeated.
            return {'state': 'error', 'error': 'board_key_rejected:' + exc.reason, 'adapter_ok': False}
        reply = {'state': 'completed', 'board_key_saved': True}
        if changed:
            try:
                board_login.check()
                reply['board_login'] = 'ok'
            except board_login.BoardError as exc:
                reply['board_login'] = exc.reason
                if exc.reason == 'driver_key_not_authorized':
                    # A key pasted by mistake must not shut out the one that worked.
                    board_login.put_back(before)
                    return {'state': 'error', 'error': 'board_key_rejected:not_accepted_by_the_board', 'adapter_ok': False}
        return reply

    def dispatch(self, action, args):
        """What the card does when asked. Returns a dict with a state, never raises to the caller."""
        args = args or {}
        try:
            if action == 'config':
                return self._take_settings(args)
            if action == 'inspect_trajectory':
                record = self.store.load(args.get('name'))
                report = self._inspect(record, args.get('speed', '1x'))
                return {'state': 'completed', 'read_only': True, 'report': report}
            if action == 'motor_diagnostics':
                return {'state':'completed', 'read_only':True,
                        'diagnostics':self.robot.worker.call('arm.diagnostics')}
            if action == 'info':
                with self.lock:
                    state = 'running' if self.owner else 'ready'
                    if self.owner and self.stop_result and self.stop_result['state'] == 'error':
                        state = 'error'
                    info = {'state': state, 'held': dict(self.held), 'action_id': self.active,
                            'recording': self.recorder.name if self.recorder and not self.recorder.ended.is_set() else None,
                            'playing': self.playing, 'following': self.following is not None,
                            'stopping': self.stopping is not None, 'hand_guiding': self.follow_status,
                            'last_stop': self.stop_result, 'latest': self.latest,
                            'arm_model_error': self.arm_model_error, 'playback_backend': self.playback_backend,
                            'hardware_playback_enabled': self.playback_backend == 'board',
                            'board_key_saved': board_login.key_present()}
                return {**info, 'trajectories': self.store.list()}
            if action == 'list_trajectories':
                return {'state': 'ready', 'trajectories': self.store.list()}
            if action == 'start':
                self._subscribe_joints()
                return {'state': 'ready'}
            if action == 'stop':
                return self._close()
            if action in ('stop_motion', 'stop_trajectory'):
                return self._request_stop('stopped_by_user' if action == 'stop_trajectory' else 'cancelled')
            if action == 'delete_trajectory':
                with self.lock:
                    if self.owner:
                        raise TeachError('stop the recording or playback before deleting a trajectory')
                    record = self.store.delete(args.get('name'))
                    return {'state': 'ready', 'deleted': summary(record)}
            if action in ('start_trajectory', 'play', 'home'):
                _require_confirmation(args)
                with self.lock:
                    if self.held:
                        raise TeachError('arms_are_in_use:' + ','.join(sorted(self.held)))
                    if self.owner is not None:
                        raise TeachError('a_teach_action_is_already_running')
                    ident = 'cruzr_teach_' + action + '_' + uuid4().hex
                    self.gate.claim(ident)
                    self.owner = self.active = ident
                    self.cancel = threading.Event()
                    self.finished = threading.Event()
                    self.stop_result = None
                    self.playing = args.get('name') if action == 'play' else None
                    self.latest = {}
                    try:
                        threading.Thread(target=self._run, args=(ident, action, dict(args)), name='cruzr-teach-' + action,
                                         daemon=True).start()
                    except Exception:
                        self.active = None
                        self.finished.set()
                        self._release()
                        raise
                return {'state': 'running', 'action_id': ident}
            return {'state': 'error', 'error': 'unknown_action:' + str(action)}
        except (TeachError, ValueError) as exc:
            return {'state': 'error', 'error': str(exc)}
        except Exception as exc:
            return {'state': 'error', 'error': 'teach_error:' + type(exc).__name__ + ':' + str(exc)[:160]}

    def _run(self, ident, action, args):
        """One action that takes time, in a thread: recording or playback."""
        status, result = 'error', {}
        try:
            self._check_cancel()
            if action == 'start_trajectory':
                result = self._begin_recording(args)
                status = 'completed'
            elif action == 'home':
                result = self._home(args)
                status = 'completed'
            else:
                result = self._play(args)
                status = 'completed'
        except Exception as exc:
            result = {'error': str(exc)[:200] or type(exc).__name__}
            if action == 'start_trajectory' and self.held:
                try:
                    self._end_held()
                except Exception as cleanup:
                    result['cleanup'] = str(cleanup)[:200]
        finally:
            with self.lock:
                self.active = self.playing = None
                if self.stopping is None and not self.held:
                    self._release()
                self.latest = {'action_id': ident, 'status': status, 'result': result, 'action': action}
                self.finished.set()
        try:
            self.notify(ident, status, result, NAME)
        except Exception as exc:
            print(f'[ACP] teach completion failed for {ident} ({type(exc).__name__})', flush=True)

    def _check_cancel(self):
        if self.cancel.is_set():
            raise TeachError('teach_cancelled')

    def _begin_recording(self, args):
        """Ask for lead-through on the arms asked for, then write down their angles from then on.

        The arms are kept by the card before lead-through is asked for, and
        are not let go until it has been asked to end and the motion system
        has answered that it did. A recording that cannot begin ends at once,
        with the arms let go of.
        """
        name = self.store.check_name(args.get('name'))
        self.store.check_new(name)
        mode = args.get('mode', 'follow')
        joint = args.get('joint', 'all')
        if joint not in ('all',) + FOLLOW_JOINTS:
            raise TeachError('joint must be all or one of: ' + ', '.join(FOLLOW_JOINTS))
        arms = _arms_of(args.get('side', 'left'))
        if self.collision_model is None:
            raise TeachError('arm_model_unavailable:' + str(self.arm_model_error))
        if mode not in ('lead_through', 'follow'):
            raise TeachError('mode must be lead_through or follow')
        if joint != 'all' and mode != 'follow':
            raise TeachError('joint_selection_requires_follow_mode')
        if joint != 'all' and len(arms) != 1:
            raise TeachError('joint_selection_requires_one_arm')
        self._subscribe_joints()
        self.robot.arm_angles(arms)
        if mode == 'follow':
            return self._begin_following(name, arms, joint)
        for arm in arms:
            # For each arm anew: starting the one before may have taken half a minute.
            self.robot.check_safety()
            self._check_cancel()
            # Reserve even an uncertain start: a lost reply is not a rejection.
            with self.lock:
                self.held[arm] = 'lead_through'
            self.robot.run_task(LEAD_THROUGH[arm][0], self.cancel)
        self._check_cancel()
        owner = self.owner
        def abort(reason):
            with self.lock:
                # A late end-of-recording callback must not repeat a stop that
                # has already been answered; after a failure the user retries.
                if owner == self.owner and not self.stopping and self.stop_result is None:
                    recorder.request_stop(reason)
                    self._request_stop(reason, wait=False)

        recorder = Recorder(self.store, name, arms, self.robot, max_recording_s=self.max_recording_s,
                            clock=self.clock, on_ended=lambda r: abort(r['end_reason']))
        recorder.start()
        with self.lock:
            self.recorder = recorder
        try:
            threading.Thread(target=recorder.watchdog, args=(abort,),
                             name='cruzr-teach-watchdog', daemon=True).start()
            threading.Thread(target=recorder.monitor, args=(self.robot.check_safety, abort),
                             name='cruzr-teach-safety', daemon=True).start()
        except Exception:
            recorder.request_stop('monitor_failed_to_start')
            raise
        return {'result': 'recording', 'name': name, 'arms': list(arms), 'basis': 'workflow_succeeded'}

    def _begin_following(self, name, arms, joint='all'):
        """Let a hand lead one or both arms under position control, and record their angles.

        The session runs on the motion board, which alone holds the arm's
        command buffers. The arms are kept before the session is asked to start,
        and is not let go until the session has reported that it ended and the
        arm has been seen at rest.
        """
        self.robot.check_safety()
        self._check_cancel()
        side = 'both' if len(arms) == 2 else arms[0]
        with self.lock:
            # Reserve even an uncertain start: a lost answer is not a rejection.
            for arm in arms:
                self.held[arm] = 'following'
            self.following_arms = arms
        try:
            follower = self.follower_factory(self.urdf)
            with self.lock:
                self.following = follower
            follower.start(self.max_recording_s, side, joint)
            deadline = time.monotonic() + FOLLOW_READY_S
            ready = None
            while time.monotonic() < deadline:
                self._check_cancel()
                event = follower.next_event(0.2)
                if event is None:
                    continue
                if event.get('event') == 'ready':
                    ready = event
                    break
                if event.get('event') in ('ended', 'eof'):
                    raise TeachError('hand_guiding_ended_before_ready:'
                                     + str(event.get('reason') or 'eof')[:120])
            if ready is None:
                raise TeachError('hand_guiding_not_ready')
        except TeachError:
            raise
        except board_follow.BoardFollowError as exc:
            raise TeachError('hand_guiding_start_failed:' + exc.reason) from None
        except Exception as exc:
            raise TeachError('hand_guiding_start_failed:' + type(exc).__name__ + ':' + str(exc)[:120]) from None
        owner = self.owner

        def abort(reason):
            with self.lock:
                if owner == self.owner and not self.stopping and self.stop_result is None:
                    recorder.request_stop(reason)
                    self._request_stop(reason, wait=False)

        recorder = Recorder(self.store, name, arms, self.robot, max_recording_s=self.max_recording_s,
                            clock=self.clock, on_ended=lambda r: abort(r['end_reason']))
        recorder.start()
        with self.lock:
            self.recorder = recorder
        try:
            threading.Thread(target=recorder.watchdog, args=(abort,),
                             name='cruzr-teach-watchdog', daemon=True).start()
            threading.Thread(target=recorder.monitor, args=(self.robot.check_safety, abort),
                             name='cruzr-teach-safety', daemon=True).start()
            threading.Thread(target=self._watch_follow, args=(follower, abort),
                             name='cruzr-teach-follow', daemon=True).start()
        except Exception:
            recorder.request_stop('monitor_failed_to_start')
            raise
        return {'result': 'recording', 'name': name, 'arms': list(arms), 'basis': 'position_following',
                'mode': 'follow', 'joint': joint}

    def _watch_follow(self, follower, abort):
        """Watch the board session; an end the card did not ask for aborts the recording."""
        try:
            while True:
                event = follower.next_event(0.5)
                if event is None:
                    continue
                kind = event.get('event')
                if kind == 'follow':
                    with self.lock:
                        self.follow_status = event
                elif kind == 'ended':
                    if not self.cancel.is_set():
                        abort('hand_guiding_ended:' + str(event.get('reason'))[:120])
                    return
                elif kind == 'eof':
                    if not self.cancel.is_set():
                        abort('hand_guiding_process_ended:' + str(follower.reason())[:160])
                    return
        except Exception as exc:
            if not self.cancel.is_set():
                abort('hand_guiding_monitor_failed:' + type(exc).__name__ + ':' + str(exc)[:120])

    def _end_held(self):
        """End whatever this card is keeping the arms for."""
        led = [arm for arm, why in self.held.items() if why != 'following']
        if led:
            self._end_lead_through(led)
        if any(why == 'following' for why in self.held.values()):
            self._end_following()

    def _end_following(self):
        """End the board session, and only then let go of the arms, once they are seen at rest."""
        arms = tuple(self.following_arms)
        with self.lock:
            follower = self.following
            if not arms:
                arms = tuple(arm for arm, why in self.held.items() if why == 'following')
        if follower is None:
            with self.lock:
                for arm in arms:
                    self.held.pop(arm, None)
                self.following_arms = ()
            return
        try:
            follower.stop()
        except board_follow.BoardFollowError as exc:
            raise TeachError('hand_guiding_stop_unconfirmed:' + exc.reason) from None
        except Exception as exc:
            raise TeachError('hand_guiding_stop_unconfirmed:'
                             + type(exc).__name__ + ':' + str(exc)[:120]) from None
        first, stamp = self.robot.sample(arms)
        for _ in range(3):
            time.sleep(SAMPLE_MS / 1000)
            now, latest = self.robot.sample(arms)
            if latest <= stamp or not self._are_there(arms, first, now):
                raise TeachError('arm_rest_unconfirmed:' + ','.join(arms))
            stamp = latest
        with self.lock:
            self.following = None
            self.following_arms = ()
            for arm in arms:
                self.held.pop(arm, None)

    def _end_lead_through(self, arms):
        """Ask for lead-through to end on these arms, and wait for the motion system to answer.

        The arms are kept until every one of them has been answered for. If
        the answer does not come for one of them, it stays kept, and the error
        says which: an arm may be left giving way, and no other card is to
        move it until that is seen to by hand.
        """
        failed = []
        if arms:
            # A worker that was restarted has lost the subscription, and without
            # it rest could never be confirmed. Asking again is harmless; failing
            # to must not keep the arms from being asked to leave lead-through.
            try:
                self.robot.start_reading_joints()
            except Exception as exc:
                print(f'[teach] joint subscription not renewed: {type(exc).__name__}', flush=True)
        for arm in arms:
            if self.held.get(arm) == 'settling':
                continue
            try:
                self.robot.run_task(LEAD_THROUGH[arm][1])
            except Exception as exc:
                failed.append(arm + ':' + str(exc))
                continue
            with self.lock:
                self.held[arm] = 'settling'
        # Independent advancing samples, not a blind delay. This is a rest
        # estimate only; firmware mode feedback still needs on-site verification.
        settling = [arm for arm in arms if self.held.get(arm) == 'settling']
        if settling:
            first, stamp = self.robot.sample(settling)
            for _ in range(3):
                time.sleep(SAMPLE_MS / 1000)
                now, latest = self.robot.sample(settling)
                if latest <= stamp or not self._are_there(settling, first, now):
                    raise TeachError('arm_rest_unconfirmed:' + ','.join(settling))
                stamp = latest
            with self.lock:
                for arm in settling:
                    self.held.pop(arm)
        if failed:
            raise TeachError('lead_through_may_not_have_ended:' + ';'.join(failed)[:200])

    def _release(self):
        # Called under self.lock, after the worker and any cleanup are done.
        # The joint subscription outlives the action: a failed exit from
        # lead-through needs feedback when the stop is tried again.
        self.gate.release(self.owner)
        self.owner = self.recorder = self.playing = None

    def _subscribe_joints(self):
        with self.lock:
            self.robot.start_reading_joints()
            self.joints_started = True

    def shutdown(self):
        """Stop the card as the driver exits, which would cut short a stop left in the background."""
        reply = self._close(SHUTDOWN_WAIT_S)
        if reply['state'] == 'error':
            print(f"[teach] shutdown left arms unconfirmed: {sorted(self.held)} {reply['error']}", flush=True)
        return reply

    def _close(self, wait_s=None):
        """Stop the card; give up its joint subscription only once nothing is going on."""
        reply = self._request_stop('card_stopped', wait_s=wait_s)
        # A stop that does not confirm idle leaves this card as the joints
        # stream owner for the life of the driver: the subscription is kept
        # so a retry can still read feedback. The held owner is visible in info
        # until a retry succeeds or the driver restarts.
        with self.lock:
            if reply['state'] == 'idle' and self.owner is None and self.joints_started:
                try:
                    self.robot.stop_reading_joints()
                except Exception as exc:
                    return {'state': 'error', 'error': 'joint_subscription_release_unconfirmed:' + str(exc)[:160]}
                self.joints_started = False
        return reply

    def _request_stop(self, reason, wait=True, wait_s=None):
        with self.lock:
            if not self.owner:
                return {'state': 'idle'}
            self.cancel.set()
            if self.stopping is None:
                self.stopping = {'done': threading.Event()}
                try:
                    threading.Thread(target=self._cleanup, args=(reason, self.stopping), daemon=True).start()
                except Exception:
                    self.stopping = None
                    raise
            pending = self.stopping
        if wait and pending['done'].wait(STOP_REPLY_S if wait_s is None else wait_s):
            return pending['reply']
        # CanvasCard must not close admission for retries on an unknown stop.
        return {'state': 'error', 'error': 'stop_pending_check_info', 'stopping': True}

    def _cleanup(self, reason, pending):
        self.finished.wait()
        outcome = {}
        try:
            if self.recorder:
                self.recorder.request_stop(reason)
            self._end_held()
            if self.recorder:
                outcome['recording'] = dict(self.recorder.stop(reason))
            outcome['physical_mode_confirmed'] = False
            with self.lock:
                self._release()
            reply = {'state': 'idle', 'result': outcome}
        except Exception as exc:
            reply = {'state': 'error', 'error': str(exc)[:240], 'held': sorted(self.held)}
        with self.lock:
            self.stop_result = pending['reply'] = reply
            self.stopping = None
            pending['done'].set()

    # ---- Playback ----

    def _inspect(self, record, speed_name, cancel=None):
        """File-only validation shared by inspection and playback, without robot I/O."""
        if cancel is not None and cancel.is_set():
            raise TeachError('teach_cancelled')
        if record.get('state') != 'recorded' or not isinstance(record.get('points'), list) or len(record['points']) < 2:
            raise TeachError('trajectory_is_not_complete:' + record['name'])
        if type(record.get('format_version', 1)) is not int or record.get('format_version', 1) != 1:
            raise TeachError('unsupported_trajectory_version')
        if speed_name not in SPEEDS:
            raise TeachError('speed must be one of ' + ', '.join(SPEEDS))
        share = float(speed_name.rstrip('x'))
        if not isinstance(record.get('arms'), list) or not isinstance(record.get('times_ms'), list):
            raise TeachError('invalid_trajectory_shape')
        arms = tuple(record['arms'])
        points, times_ms = record['points'], record['times_ms']
        if self.collision_model is None:
            raise TeachError('arm_model_unavailable:' + str(self.arm_model_error))
        if (arms not in (('left',), ('right',), ('left','right')) or len(times_ms) != len(points)
                or type(record.get('point_count')) is not int or len(points) != record['point_count']
                or len(points) > 1 + int(self.max_recording_s * 1000 / SAMPLE_MS)):
            raise TeachError('invalid_trajectory_shape')
        if record.get('angle_unit') != 'deg' or record.get('joint_names') != {a: list(ARM_JOINTS[a]) for a in arms}:
            raise TeachError('unknown_joint_order_or_units')
        for i, (point, stamp) in enumerate(zip(points, times_ms)):
            if cancel is not None and cancel.is_set():
                raise TeachError('teach_cancelled')
            if type(stamp) is not int or (stamp != 0 if i == 0 else not 0 < stamp - times_ms[i-1] <= MAX_GAP_MS):
                raise TeachError('invalid_trajectory_time')
            if not isinstance(point, dict) or set(point) != set(arms):
                raise TeachError('invalid_trajectory_shape')
            for arm in arms:
                if not isinstance(point[arm], list) or len(point[arm]) != 7:
                    raise TeachError('invalid_joint_count')
                for joint, value in zip(ARM_JOINTS[arm], point[arm]):
                    lo, hi = self.limits[joint]
                    if type(value) not in (float, int) or not lo <= math.radians(value) <= hi:
                        raise TeachError('joint_limit:' + joint)
        if times_ms[-1] > self.max_recording_s * 1000 + MAX_GAP_MS:
            raise TeachError('trajectory_too_long')
        duration = times_ms[-1] / 1000
        declared = record.get('duration_s', duration)
        if type(declared) not in (int, float) or declared != duration:
            raise TeachError('trajectory_duration_mismatch')
        source = record.get('source_times_ms')
        if source is not None and (
                not isinstance(source, list) or len(source) != len(points)
                or any(type(t) not in (int, float) or not math.isfinite(t) for t in source) or source[0] != 0
                or any(not 0 < b - a <= MAX_GAP_MS for a, b in zip(source, source[1:]))):
            raise TeachError('invalid_trajectory_source_time')
        measured = times_ms if source is None else source
        previous = {}
        peak_velocity = peak_acceleration = None
        max_gap = 0
        # Reject impossible source data even at slower playback. This bounds
        # segment averages only, not peak velocity, acceleration or braking.
        for i in range(1, len(points)):
            if cancel is not None and cancel.is_set():
                raise TeachError('teach_cancelled')
            # How fast the arm was led follows from the source times; how fast it
            # would be sent back, from times_ms. Neither may break the limit.
            dt = (measured[i] - measured[i-1]) / 1000
            shortest = min(dt, (times_ms[i] - times_ms[i-1]) / 1000)
            max_gap = max(max_gap, times_ms[i] - times_ms[i-1])
            for arm in arms:
                if not wrist_coupling_ok(arm, points[i-1][arm], points[i][arm]):
                    raise TeachError(f'wrist_coupling_limit:{arm}:point={i}')
                for j, joint in enumerate(ARM_JOINTS[arm]):
                    delta = math.radians(points[i][arm][j] - points[i-1][arm][j])
                    if abs(delta) * max(1.0, share) > self.velocities[joint] * shortest:
                        raise TeachError(f'joint_velocity_limit:{joint}:point={i}')
                    velocity = delta * share / dt
                    if peak_velocity is None or abs(velocity) > peak_velocity['rad_s']:
                        peak_velocity = {'joint': joint, 'segment_end': i, 'rad_s': abs(velocity)}
                    if joint in previous:
                        # Segment averages belong at interval midpoints, including irregular samples.
                        midpoint_dt = (measured[i] - measured[i-2]) / (2000 * share)
                        accel = abs(velocity - previous[joint]) / midpoint_dt
                        if peak_acceleration is None or accel > peak_acceleration['rad_s2']:
                            peak_acceleration = {'joint': joint, 'point': i-1, 'rad_s2': accel}
                    previous[joint] = velocity
        return {'name': record['name'], 'speed': speed_name, 'point_count': len(points),
                'duration_s': duration, 'scaled_duration_s': duration / share,
                'actual_hz': (len(points)-1) / duration, 'max_gap_ms': max_gap,
                'kinematics_basis': 'read_times' if source is None else 'source_times',
                'peak_segment_velocity': peak_velocity, 'peak_estimated_acceleration': peak_acceleration,
                'unchecked': ['acceleration_limits', 'collision', 'start_pose', 'hardware_safety'],
                'motion_authorized': False}

    def _play(self, args):
        """Check the same loaded snapshot, then check the live pose and path."""
        name = self.store.check_name(args.get('name'))
        record = self.store.load(name)
        speed_name = args.get('speed', '1x')
        self._inspect(record, speed_name, self.cancel)
        share = float(speed_name.rstrip('x'))
        arms = tuple(record['arms'])
        points, times_ms = record['points'], record['times_ms']
        self.robot.check_safety()
        self._subscribe_joints()
        current = self.robot.arm_angles(('left','right'))
        if not self._are_there(arms, points[0], current):
            raise TeachError('start_pose_mismatch')
        self._check_cancel()
        if self.playback_backend == 'board':
            return self._play_board(record, speed_name, share)
        lift = self.robot.torso_position()
        for point in points:
            self._check_cancel()
            self._check_the_way(arms, point, current, lift)
            current = {**current, **point}
        self._check_cancel()
        self.robot.require_protected_playback()
        began = self.clock()
        for point, stamp in zip(points[1:], times_ms[1:]):
            if self.cancel.wait(max(0, stamp / 1000 / share - (self.clock() - began))):
                raise TeachError('playback_cancelled')
            self._go_to(arms, point, self.cancel)
        self._check_cancel()
        return {'result': 'played', 'name': name, 'speed': speed_name, 'point_count': len(points),
                'recorded_s': times_ms[-1] / 1000, 'took_s': round(self.clock() - began, 3)}

    def _play_board(self, record, speed_name, share):
        """Run the checked trajectory in the motion container under position control."""
        name = record['name']
        arms = tuple(record['arms'])
        points, times_ms = record['points'], record['times_ms']
        duration = times_ms[-1] / 1000
        began = time.monotonic()
        player = self.play_factory(self.urdf)
        try:
            player.start(record, share, duration / share + PLAY_MARGIN_S)
        except board_play.BoardPlayError as exc:
            raise TeachError('playback_start_failed:' + str(exc.reason)) from None
        ready, ended, stopped = False, None, False
        ready_by = began + PLAY_READY_S
        finish_by = None
        safety_due = began
        try:
            while True:
                now = time.monotonic()
                if self.cancel.is_set():
                    raise TeachError('playback_cancelled')
                if not ready and now > ready_by:
                    raise TeachError('playback_not_ready')
                if ready and now > finish_by:
                    raise TeachError('playback_timeout')
                if now >= safety_due:
                    safety_due = now + 0.5
                    self.robot.check_safety()
                event = player.next_event(0.2)
                if event is None:
                    continue
                kind = event.get('event')
                if kind == 'ready' and not ready:
                    ready = True
                    finish_by = time.monotonic() + duration / share + PLAY_MARGIN_S
                elif kind == 'ended':
                    ended = event
                    break
                elif kind == 'eof':
                    raise TeachError('playback_session_ended:' + str(player.reason()))
            player.stop()
            stopped = True
            if ended.get('reason') != 'done':
                raise TeachError('playback_failed:' + str(ended.get('reason')))
            current = self.robot.arm_angles(arms)
            if not self._are_there(arms, points[-1], current):
                raise TeachError('arms_did_not_reach_the_recorded_angles')
            return {'result': 'played', 'name': name, 'speed': speed_name, 'backend': 'board',
                    'point_count': len(points), 'recorded_s': duration,
                    'took_s': round(time.monotonic() - began, 3)}
        finally:
            if not stopped:
                try:
                    player.stop()
                except board_play.BoardPlayError:
                    pass

    def _home(self, args):
        """Return both arms to Arms down through their direct position buffers.

        The factory avatar_downward task plans in the factory planner's own
        joint state. After the card's direct position sessions that state can
        still be at home while the physical arm is not, so the task plans an
        empty path and reports success without moving. The board session here
        therefore writes the home targets itself, checks the whole path and
        wrist coupling before moving, and leaves an arm already at home alone
        (including an arm whose control mode is inactive).
        """
        self.robot.check_safety()
        self._check_cancel()
        if self.collision_model is None:
            raise TeachError('arm_model_unavailable:' + str(self.arm_model_error))
        self._subscribe_joints()
        homing = self.home_factory(self.urdf)
        try:
            homing.start()
        except board_home.BoardHomeError as exc:
            raise TeachError('home_start_failed:' + exc.reason) from None
        ready, ended, stopped = False, None, False
        began = time.monotonic()
        safety_due = began
        try:
            while True:
                now = time.monotonic()
                if self.cancel.is_set():
                    raise TeachError('home_cancelled')
                if not ready and now > began + HOME_READY_S:
                    raise TeachError('home_not_ready')
                if now >= safety_due:
                    safety_due = now + .5
                    self.robot.check_safety()
                event = homing.next_event(0.2)
                if event is None:
                    continue
                kind = event.get('event')
                if kind == 'ready':
                    ready = True
                elif kind == 'ended':
                    ended = event
                    break
                elif kind == 'eof':
                    raise TeachError('home_session_ended:' + str(homing.reason())[:160])
            homing.stop()
            stopped = True
            if ended is None:
                raise TeachError('home_session_ended_without_result')
            if ended.get('reason') != 'done':
                raise TeachError('home_failed:' + str(ended.get('reason'))[:160])
            current = self.robot.arm_angles(('left', 'right'))
            if not self._are_there(('left', 'right'), HOME_DEGREES, current):
                raise TeachError('arms_did_not_reach_home')
            return {'result': 'home', 'backend': 'board', 'arms': ended.get('arms', []),
                    'skipped': ended.get('skipped', {}), 'off_home_deg': ended.get('off_home_deg', {})}
        finally:
            if not stopped:
                try:
                    homing.stop()
                except Exception:
                    pass

    def _check_the_way(self, arms, step, now=None, lift=None):
        """Whether the arms may go from where they are to the angles in `step`.

        The way is the straight path in the angles, for both arms: the arm
        that is to move towards `step`, and the other, which stays where it
        is. It is clear when no part of an arm comes within two centimetres of
        the other arm or of the body anywhere along it. Raises TeachError when
        it is not, and when the robot model could not be read, in which case
        no arm is moved at all.
        """
        if self.collision_model is None:
            raise TeachError('arm_model_unavailable:' + str(self.arm_model_error))
        # The check works in radians, as the joints report their angles; the
        # card keeps them in degrees.
        now = now if now is not None else self.robot.arm_angles(('left', 'right'))
        goal = {**now, **{arm: step[arm] for arm in arms}}
        try:
            self.collision_model.check_path({arm: [math.radians(v) for v in angles] for arm, angles in now.items()},
                                            {arm: [math.radians(v) for v in angles] for arm, angles in goal.items()},
                                            self.robot.torso_position() if lift is None else lift)
        except ValueError as exc:
            raise TeachError('move_not_made:' + str(exc)[:160]) from None

    def _are_there(self, arms, wanted, now=None):
        """Whether every joint of these arms is within TOLERANCE_DEG of the angles wanted."""
        now = now if now is not None else self.robot.arm_angles(arms)
        return all(abs(a - b) <= TOLERANCE_DEG for arm in arms for a, b in zip(now[arm], wanted[arm]))

    def _go_to(self, arms, target, cancel):
        """Turn the arms to these angles, no joint by more than MAX_STEP_DEG at a time, and confirm they are there.

        Each step is checked against the robot before it is made. The angles
        are confirmed by reading them back, and not taken from the motion
        system having said the move ended.
        """
        wanted = {arm: [float(value) for value in target[arm]] for arm in arms}
        if self._are_there(arms, wanted):
            return
        # The whole way is looked at before the arms are moved at all. Were only
        # each step looked at, an arm could go step by step towards a place it
        # cannot reach, and be stopped part of the way there, away from where it
        # began. The way is the same straight path in the angles that the steps
        # lie along, so what is clear for it is clear for every step.
        self._check_the_way(arms, wanted)
        # A long way round takes many steps, at most MAX_STEP_DEG each; an arm that
        # does not move at all is found out long before that.
        farthest = max(abs(t - c) for arm in arms for c, t in zip(self.robot.arm_angles(arms)[arm], wanted[arm]))
        for _ in range(int(farthest / MAX_STEP_DEG) + 3):
            if cancel.is_set():
                raise TeachError('playback_cancelled')
            now = self.robot.arm_angles(arms)
            if self._are_there(arms, wanted, now):
                return
            step = step_towards(now, wanted)
            self._check_the_way(arms, step)
            self.robot.check_safety()
            self._check_cancel()
            self.robot.run_move(step, cancel)
        raise TeachError('arms_did_not_reach_the_recorded_angles')


def _arms_of(side):
    if side not in ('left', 'right', 'both'):
        raise TeachError('side must be left, right or both')
    return ('left', 'right') if side == 'both' else (side,)
