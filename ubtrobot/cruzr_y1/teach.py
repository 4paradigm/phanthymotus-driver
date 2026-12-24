"""Teach card for the Cruzr Y1 arms: lead-through recording, and playing a recording back.

An operator leads an arm by hand while the arm gives way, and the card writes
down the angles of its joints as they go; afterwards the card moves the arm
through the same angles again, in the same time.

The arm gives way when the robot's motion system runs its lead-through task
for that arm, and it stops giving way when the motion system runs the task
that ends it. Both are tasks of the motion system, sent as the presets of
`arm_gesture` are sent. The card keeps the arm to itself from the moment it
asks for lead-through until it has confirmed that lead-through has ended,
so that no other card can move an arm that is giving way.

This card moves the joints itself: it reads them through the driver's joint
telemetry, as the `joints` card does, and sends joint targets to the motion
system in the form the motion system takes them. It does not go through the
`arm_control` card.

Before each move of a playback the arms are checked against the robot: on
the way from where they are to where they are asked to go, no part of an
arm may come within two centimetres of the other arm, the torso, the head,
the column or the chassis. The arms and the body are taken as spheres and
boxes that enclose them, read from the robot model, as the `arm_control`
card takes them. Not covered: the clamps, what is carried, and people and
objects near the robot. A move that fails the check is not made.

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

from arm_collision import MARGIN_M
from arm_model import parse_arm_urdf
from common.vendor_runtime import action_schema, tool

NAME = 'teach'
# The tasks of the motion system that begin and end lead-through, one pair
# for each arm. They take no arguments.
LEAD_THROUGH = {
    'left': ('lead_through_start_left_arm', 'lead_through_stop_left_arm'),
    'right': ('lead_through_start_right_arm', 'lead_through_stop_right_arm'),
}
# The joints of each arm, shoulder to wrist, as the robot names them.
ARM_JOINTS = {
    'left': ('L_shoulder_pitch_joint', 'L_shoulder_roll_joint', 'L_shoulder_yaw_joint', 'L_elbow_roll_joint',
             'L_elbow_yaw_joint', 'L_wrist_roll_joint', 'L_wrist_pitch_joint'),
    'right': ('R_shoulder_pitch_joint', 'R_shoulder_roll_joint', 'R_shoulder_yaw_joint', 'R_elbow_roll_joint',
              'R_elbow_yaw_joint', 'R_wrist_roll_joint', 'R_wrist_pitch_joint'),
}
# How often the angles of the arms are written down while they are led.
SAMPLE_MS = 50
# A recording is this long at most, and ends by itself there.
MAX_RECORDING_S = 500
# How long to wait for the motion system to say a task has ended, for the
# tasks that begin and end lead-through. They end at once on the robot.
TASK_TIMEOUT_S = 30
# How long to wait for a move to its target, as the arm_control card does.
MOVE_TIMEOUT_MS = 35000
# No joint is turned more than this at a time on the way to a target.
MAX_STEP_DEG = 30.0
# How far a joint may be from its target for the arm to count as there.
TOLERANCE_DEG = 0.5
# How long to wait for the arms to come to rest after lead-through is asked
# to end. It is to be found on the robot how the arms then behave.
SETTLE_TIMEOUT_S = 10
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
        if not isinstance(name, str) or not NAME_PATTERN.match(name):
            raise TeachError('name must be 1 to 40 letters, digits, - or _, and begin with a letter or a digit')
        return name

    def folder(self, name):
        return self.root / self.check_name(name)

    def exists(self, name):
        return (self.folder(name) / 'trajectory.json').exists()

    def check_new(self, name):
        if self.exists(name):
            raise TeachError('a trajectory of this name already exists:' + name)

    def save(self, record):
        folder = self.folder(record['name'])
        folder.mkdir(parents=True, exist_ok=True)
        # Written to a temporary file first, and moved into place: a file half
        # written is not read as a trajectory.
        temporary = folder / 'trajectory.json.part'
        temporary.write_text(json.dumps(record, ensure_ascii=False), encoding='utf-8')
        temporary.replace(folder / 'trajectory.json')

    def load(self, name):
        path = self.folder(name) / 'trajectory.json'
        if not path.exists():
            raise TeachError('no trajectory of this name:' + name)
        return json.loads(path.read_text(encoding='utf-8'))

    def list(self):
        found = []
        for path in sorted(self.root.glob('*/trajectory.json')) if self.root.exists() else ():
            try:
                record = json.loads(path.read_text(encoding='utf-8'))
            except ValueError:
                continue
            found.append(summary(record))
        # Newest first.
        return sorted(found, key=lambda item: item['recorded_at'], reverse=True)

    def delete(self, name):
        record = self.load(name)
        for path in self.folder(name).iterdir():
            path.unlink()
        self.folder(name).rmdir()
        return record

def summary(record):
    """What is listed for a trajectory, without its points."""
    return {key: record[key] for key in ('name', 'state', 'end_reason', 'recorded_at', 'duration_s', 'point_count',
                                         'arms') if key in record}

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
        self.worker.call('joints.start')

    def stop_reading_joints(self):
        self.worker.call('joints.stop')

    def arm_angles(self, arms):
        """The angles of the given arms, in degrees, each as a list of seven, shoulder to wrist.

        Raises TeachError when an angle is missing: a recording with a gap in it
        is not a recording of where the arm was.
        """
        raw = self.worker.call('joints.latest')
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
        return angles

    def torso_position(self):
        """Where the torso is, in metres, as the lift card tells it: a number, or a record with the number in it."""
        position = self.worker.call('lift.status').get('position')
        if isinstance(position, dict):
            position = position.get('position')
        if not isinstance(position, (int, float)) or isinstance(position, bool) or not math.isfinite(position):
            raise TeachError('torso_position_unavailable')
        return float(position)

    def run_move(self, angles):
        """Turn the arms to these angles, in degrees, and wait for the move to end.

        Sent as one task of the motion system, in the form the arm_control card
        sends it. That card sends its tasks through the same way; this is the
        card sending them itself, which has yet to be tried on the robot.
        """
        return self._run('cruzr_teach_move_' + uuid4().hex, move_instruction(angles), MOVE_TIMEOUT_MS / 1000.0 + 5)

    def run_task(self, task):
        """Run one task of the motion system and wait for it to end. Returns how it ended.

        The task is asked for by its name there. What comes back is the state
        the motion system reported: succeeded, failed or stopped.
        """
        return self._run('cruzr_teach_' + uuid4().hex, skill(task), TASK_TIMEOUT_S + 5)

    def _run(self, ident, instruction, wait_s):
        """Ask for one task and wait for it to end, stopping it if its status cannot be had or it runs too long."""
        self.worker.call('skills.start', action_id=ident, skill='Motion', instruction=instruction)
        deadline = time.monotonic() + wait_s
        while True:
            try:
                out = self.worker.call('skills.status', action_id=ident)
            except Exception as exc:
                self.worker.call('skills.stop', action_id=ident)
                raise TeachError('task_status_lost:%s:%s' % (instruction.get('actionId'), exc)) from exc
            state = out.get('state') if isinstance(out, dict) else None
            if state in ('succeeded', 'failed', 'stopped'):
                if state != 'succeeded':
                    raise TeachError('task_%s:%s:%s' % (state, instruction.get('actionId'), str(out.get('error') or '')[:120]))
                return state
            if time.monotonic() >= deadline:
                self.worker.call('skills.stop', action_id=ident)
                raise TeachError('task_timeout:' + str(instruction.get('actionId')))
            time.sleep(0.1)

def angles_between(before, after):
    """How far each joint was turned, in degrees, as a dict from arm to a list of seven."""
    return {arm: [b - a for a, b in zip(before[arm], after[arm])] for arm in before}

def turned_fully(moved, degrees):
    """Whether every joint of every arm turned by at least this many degrees, one way or the other."""
    return all(abs(value) >= degrees for arm in moved for value in moved[arm])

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
        self.started_at = None
        self.stop_requested = threading.Event()
        self.ended = threading.Event()
        self.lock = threading.Lock()
        self.thread = None
        self.record = {'name': name, 'arms': list(self.arms), 'state': 'recording', 'sample_ms': SAMPLE_MS,
                       'recorded_at': time.strftime('%Y-%m-%dT%H:%M:%S%z'), 'end_reason': None, 'point_count': 0}

    def start(self):
        """Begin recording. Raises TeachError if the arms cannot be read at once."""
        first = self.robot.arm_angles(self.arms)
        self.started_at = self.clock()
        self.points.append(first)
        self.times_ms.append(0)
        self.thread = threading.Thread(target=self._run, name='cruzr-teach-record', daemon=True)
        self.thread.start()

    def stop(self, reason='stopped_by_user'):
        """End the recording and wait until it is written out. Returns the record."""
        with self.lock:
            if self.record['end_reason'] is None:
                self.record['end_reason'] = reason
        self.stop_requested.set()
        self.ended.wait(5)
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
                    angles = self.robot.arm_angles(self.arms)
                except TeachError as exc:
                    reason, state = str(exc), 'incomplete'
                    break
                with self.lock:
                    self.points.append(angles)
                    self.times_ms.append(int(round((self.clock() - self.started_at) * 1000)))
        finally:
            with self.lock:
                if self.record['end_reason'] is None:
                    self.record['end_reason'] = reason
                self.record.update(state=state,
                                   duration_s=round(self.times_ms[-1] / 1000.0, 3) if self.times_ms else 0.0,
                                   point_count=len(self.points))
            try:
                self.store.save({**self.record, 'points': self.points, 'times_ms': self.times_ms})
            except OSError as exc:
                with self.lock:
                    self.record.update(state='incomplete', end_reason='could_not_save:' + str(exc)[:80])
            self.ended.set()
            if self.on_ended is not None:
                try:
                    self.on_ended(dict(self.record))
                except Exception:
                    pass

    def _reason(self):
        with self.lock:
            return self.record['end_reason'] or 'stopped_by_user'

def move_instruction(step):
    """The instruction that turns the arms to the given angles, in degrees.

    Written as the arm_control card writes it, in the form the motion system
    takes: one task, naming the arms and, for each, its seven targets in
    radians. Mode 1 goes straight to the goals, without the factory's own
    check against the robot hitting itself; that check is not made here.
    """
    arms = [arm for arm in ('left', 'right') if arm in step]
    return {'actionId': 'move_components_json',
            'args': {'component_names': [arm + '_arm' for arm in arms],
                     'mode': 1,
                     'goals': [[math.radians(value) for arm in arms for value in step[arm]]],
                     'durations': [1.0]},
            'completionTimeoutMs': MOVE_TIMEOUT_MS}

class TeachCard:
    """The card as the canvas sees it: one action to begin recording, one to end it, and so on.

    The card keeps the arms that are being led or played back to itself, so
    that no other card moves them meanwhile. It lets go of them when
    lead-through has been asked to end and the motion system has answered
    that it ended, and when a playback has finished or been stopped.
    """
    MOTION_ACTIONS = ('start_trajectory', 'stop_trajectory', 'play', 'stop_motion', 'delete_trajectory')

    def __init__(self, config, worker, store=None, clock=time.monotonic, urdf=None):
        self.robot = Robot(worker)
        # How the arms are built, for checking them against the robot before a
        # move. Until it is read no arm is moved: `arm_model_error` says why not.
        self.arm_model_error = None
        try:
            _, _, self.collision_model = parse_arm_urdf(urdf if urdf is not None else (config or {}).get('urdf'))
        except (ValueError, TypeError, ET.ParseError) as exc:
            self.collision_model = None
            self.arm_model_error = str(exc)[:160]
        settings = config.get('teach', {}) if isinstance(config, dict) else {}
        root = store.root if store is not None else Path(settings.get('data_dir') or os.environ.get('CRUZR_TEACH_DATA_DIR')
                                                        or 'data/cruzr-y1-teach')
        self.store = store if store is not None else TrajectoryStore(root)
        self.max_recording_s = float(settings.get('max_recording_s', MAX_RECORDING_S))
        self.clock = clock
        self.lock = threading.RLock()
        # The arms the card is keeping to itself, with why: led, or playing back.
        self.held = {}
        self.recorder = None
        self.playing = None
        self.latest = {}
        self.active = None

    def definition(self):
        schema = action_schema({
            'info': ([], '查看示教卡片的状态、参数和已录制的轨迹。'),
            'list_trajectories': ([], '列出已录制的轨迹：名称、录制时间、时长、点数和是否完整。'),
            'start_trajectory': (['name', 'side', 'confirm_motion'],
                                 '让手臂进入牵引状态并开始录制关节角度。由操作者牵引手臂完成动作，再执行 stop_trajectory。会改变手臂的状态。'),
            'stop_trajectory': (['confirm_motion'], '结束录制：让手臂退出牵引状态，确认后保存轨迹。'),
            'play': (['name', 'speed', 'confirm_motion'],
                     '回放一条轨迹：先运动到轨迹的起点，再按录制时的时间顺序重做关节角度。会移动手臂。'),
            'stop_motion': (['confirm_motion'], '停止正在进行的回放或录制。退出牵引状态并释放手臂。'),
            'delete_trajectory': (['name', 'confirm_motion'], '删除一条已录制的轨迹。'),
            'start': ([], '启动卡片：开始读取关节角度。不产生运动。'),
            'stop': ([], '关闭卡片：退出牵引状态，停止回放，停止读取关节角度。')},
            {'name': {'type': 'string', 'maxLength': 40,
                      'description': '轨迹的名称，1 到 40 个字母、数字、- 或 _，以字母或数字开头。录制时不能与已有轨迹重名。'},
             'side': {'type': 'string', 'enum': ['left', 'right', 'both'], 'default': 'left',
                      'description': '哪条手臂进入牵引：left 左臂，right 右臂，both 双臂。'},
             'speed': {'type': 'string', 'enum': list(SPEEDS), 'default': '1x',
                       'description': '回放速度，相对录制时的速度。'},
             'confirm_motion': {'type': 'boolean', 'description': '手动输入 true，确认本次操作会改变手臂的状态。'}})
        schema['x-resource'] = ['arm_l', 'arm_r']
        schema['x-is-dangerous'] = True
        schema['x-completion'] = {'actions': list(self.MOTION_ACTIONS), 'timeout': self.max_recording_s * 4 + 60}
        schema['x-hooks'] = {'on_interrupt_motion': {'action': 'stop_motion', 'params': {'confirm_motion': True}},
                             'on_interrupt_all': {'action': 'stop'}}
        return tool(NAME, 'actuator', 'Y1 牵引示教：牵引手臂录制动作，保存轨迹，并按录制的动作回放。', schema)

    def dispatch(self, action, args):
        """What the card does when asked. Returns a dict with a state, never raises to the caller."""
        args = args or {}
        try:
            if action == 'info':
                return {'state': 'ready' if not self.held else 'busy', 'held': dict(self.held),
                        'recording': self.recorder.name if self.recorder is not None and not self.recorder.ended.is_set() else None,
                        'trajectories': self.store.list(), 'latest': self.latest}
            if action == 'list_trajectories':
                return {'state': 'ready', 'trajectories': self.store.list()}
            if action == 'start':
                self.robot.start_reading_joints()
                return {'state': 'ready'}
            if action == 'stop':
                return self._interrupt()
            if action in ('stop_motion', 'stop_trajectory'):
                _confirm(args)
                return self._stop_what_is_going_on('stopped_by_user' if action == 'stop_trajectory' else 'cancelled')
            if action == 'delete_trajectory':
                _confirm(args)
                return self._delete(args)
            if action in ('start_trajectory', 'play'):
                _confirm(args)
                with self.lock:
                    if self.held:
                        raise TeachError('arms_are_in_use:' + ','.join(sorted(self.held)))
                    if self.active is not None:
                        raise TeachError('a_teach_action_is_already_running')
                    ident = 'cruzr_teach_' + action + '_' + uuid4().hex
                    self.active = ident
                    self.latest = {}
                threading.Thread(target=self._run, args=(ident, action, dict(args)), name='cruzr-teach-' + action,
                                 daemon=True).start()
                return {'state': 'running', 'action_id': ident}
            return {'state': 'error', 'error': 'unknown_action:' + str(action)}
        except TeachError as exc:
            return {'state': 'error', 'error': str(exc)}
        except Exception as exc:
            return {'state': 'error', 'error': 'teach_error:' + type(exc).__name__ + ':' + str(exc)[:160]}

    def _run(self, ident, action, args):
        """One action that takes time, in a thread: recording or playback."""
        status, result = 'error', {}
        try:
            if action == 'start_trajectory':
                result = self._begin_recording(args)
                status = 'completed'
            else:
                result = self._play(args)
                status = 'completed'
        except Exception as exc:
            result = {'error': str(exc)[:200] or type(exc).__name__}
            # Whatever went wrong, the arms are not left led or part-way through a move.
            try:
                self._stop_what_is_going_on('failed:' + action)
            except Exception as cleanup:
                result['cleanup'] = 'the arms may still be in use: ' + str(cleanup)[:120]
        finally:
            with self.lock:
                if self.active == ident:
                    self.active = None
                self.latest = {'status': status, 'result': result, 'action': action}
        return status, result

    def _begin_recording(self, args):
        """Ask for lead-through on the arms asked for, then write down their angles from then on.

        The arms are kept by the card before lead-through is asked for, and
        are not let go until it has been asked to end and the motion system
        has answered that it did. A recording that cannot begin ends at once,
        with the arms let go of.
        """
        name = self.store.check_name(args.get('name'))
        self.store.check_new(name)
        arms = _arms_of(args.get('side', 'left'))
        with self.lock:
            for arm in arms:
                self.held[arm] = 'lead_through'
        try:
            self.robot.start_reading_joints()
            # Written down before lead-through begins, so that the recording
            # begins with where the arms were.
            before = self.robot.arm_angles(arms)
            for arm in arms:
                self.robot.run_task(LEAD_THROUGH[arm][0])
            recorder = Recorder(self.store, name, arms, self.robot, max_recording_s=self.max_recording_s, clock=self.clock)
            recorder.points.append(before)
            recorder.times_ms.append(0)
            with self.lock:
                self.recorder = recorder
            # From here the recorder owns the first point.
            recorder.started_at = self.clock()
            recorder.thread = threading.Thread(target=recorder._run, name='cruzr-teach-record', daemon=True)
            recorder.thread.start()
            return {'result': 'recording', 'name': name, 'arms': list(arms),
                    'note': 'lead the arms by hand now, then run stop_trajectory'}
        except Exception:
            self._release(arms, 'failed_to_begin_recording')
            raise

    def _end_lead_through(self, arms):
        """Ask for lead-through to end on these arms, and wait for the motion system to answer.

        The arms are kept until every one of them has been answered for. If
        the answer does not come for one of them, it stays kept, and the error
        says which: an arm may be left giving way, and no other card is to
        move it until that is seen to by hand.
        """
        failed = []
        for arm in arms:
            try:
                self.robot.run_task(LEAD_THROUGH[arm][1])
            except TeachError as exc:
                failed.append(str(exc))
        if failed:
            raise TeachError('lead_through_may_not_have_ended:' + ';'.join(failed)[:200])
        # The arms are given a moment to come to rest after they stop giving way.
        time.sleep(0.3)

    def _release(self, arms, why=''):
        """Let go of these arms: no longer led, no longer moving."""
        with self.lock:
            for arm in arms:
                self.held.pop(arm, None)

    def _stop_what_is_going_on(self, reason):
        """End whatever is going on: a recording, a playback, or both, and let go of the arms."""
        recorder, playing = self.recorder, self.playing
        with self.lock:
            arms = sorted(self.held)
        outcome = {}
        if recorder is not None and not recorder.ended.is_set():
            with self.lock:
                led = [arm for arm in arms if self.held.get(arm) == 'lead_through']
            self._end_lead_through(led)
            outcome['recording'] = dict(recorder.stop(reason))
            with self.lock:
                self.recorder = None
        if playing is not None:
            playing['cancel'].set()
            playing['done'].wait(10)
            outcome['playback'] = dict(playing.get('result') or {})
        if not outcome:
            # Nothing was going on. If an arm is still kept, it was left led by an earlier failure.
            with self.lock:
                led = [arm for arm in arms if self.held.get(arm) == 'lead_through']
            if led:
                self._end_lead_through(led)
        self._release(arms)
        self.robot.stop_reading_joints()
        return {'state': 'idle', 'result': outcome}

    def _delete(self, args):
        name = self.store.check_name(args.get('name'))
        with self.lock:
            if self.recorder is not None and self.recorder.name == name and not self.recorder.ended.is_set():
                raise TeachError('stop the recording of this trajectory before deleting it')
            if self.playing is not None and self.playing.get('name') == name:
                raise TeachError('stop the playback of this trajectory before deleting it')
        record = self.store.delete(name)
        return {'state': 'ready', 'deleted': summary(record)}

    def _interrupt(self):
        """The card is being closed: end what is going on, and let go of the arms."""
        with self.lock:
            self.active = None
        try:
            reply = self._stop_what_is_going_on('card_stopped')
        except Exception as exc:
            reply = {'state': 'error', 'error': str(exc)[:200], 'held': sorted(self.held)}
        return reply

    # ---- Playback ----

    def _play(self, args):
        """Move the arms through the angles of a recording, in the order they were recorded.

        First the arms go to where the recording began. Then, for each point
        of the recording in turn, the arms are asked to go to its angles, and
        each move is waited for before the next is asked for. How fast the
        arms go is set by how fast the motion system makes a move, and the
        speed asked for is kept to by waiting between points: it cannot make
        the arms faster than they go.
        """
        name = self.store.check_name(args.get('name'))
        record = self.store.load(name)
        if record.get('state') != 'recorded' or len(record.get('points') or []) < 2:
            raise TeachError('trajectory_is_not_complete:' + name)
        speed_name = args.get('speed', '1x')
        if speed_name not in SPEEDS:
            raise TeachError('speed must be one of ' + ', '.join(SPEEDS))
        share = float(speed_name.rstrip('x'))
        arms = tuple(record['arms'])
        points, times_ms = record['points'], record['times_ms']
        with self.lock:
            self.playing = {'name': name, 'cancel': threading.Event(), 'done': threading.Event(), 'result': None}
            playing = self.playing
            for arm in arms:
                self.held[arm] = 'playing_back'
        began = self.clock()
        try:
            self.robot.start_reading_joints()
            self._go_to(arms, points[0], playing['cancel'])
            waited_total = 0.0
            for index in range(1, len(points)):
                if playing['cancel'].is_set():
                    raise TeachError('playback_cancelled')
                self._go_to(arms, points[index], playing['cancel'])
                # Each point is reached no sooner than it was reached in the recording.
                due = times_ms[index] / 1000.0 / share
                remaining = due - (self.clock() - began)
                if remaining > 0:
                    waited_total += remaining
                    if playing['cancel'].wait(remaining):
                        raise TeachError('playback_cancelled')
            result = {'result': 'played', 'name': name, 'speed': speed_name, 'point_count': len(points),
                      'recorded_s': round(times_ms[-1] / 1000.0, 3),
                      'took_s': round(self.clock() - began, 3), 'waited_s': round(waited_total, 3)}
            self._release(arms)
            playing['result'] = result
            return result
        except Exception as exc:
            self._release(arms)
            playing['result'] = {'result': 'not_played', 'name': name, 'error': str(exc)[:200]}
            raise
        finally:
            playing['done'].set()
            with self.lock:
                if self.playing is playing:
                    self.playing = None

    def _check_the_way(self, arms, step):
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
        now = self.robot.arm_angles(('left', 'right'))
        goal = {**now, **{arm: step[arm] for arm in arms}}
        try:
            self.collision_model.check_path({arm: [math.radians(v) for v in angles] for arm, angles in now.items()},
                                            {arm: [math.radians(v) for v in angles] for arm, angles in goal.items()},
                                            self.robot.torso_position())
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
            self.robot.run_move(step)
        raise TeachError('arms_did_not_reach_the_recorded_angles')


def _confirm(args):
    if args.get('confirm_motion') is not True:
        raise TeachError('confirm_motion=true is required for an action that changes the arms')


def _arms_of(side):
    if side not in ('left', 'right', 'both'):
        raise TeachError('side must be left, right or both')
    return ('left', 'right') if side == 'both' else (side,)

