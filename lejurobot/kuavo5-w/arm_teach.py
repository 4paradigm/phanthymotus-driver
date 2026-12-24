"""Kuavo arm teaching draft. Read measured angles and rehearse in software.

The only robot dependency is the existing sensor cache. No motor publisher,
mode change, PICO controller or whole-body stop belongs to a rehearsal.
"""
from __future__ import annotations

import json
import math
import os
import threading
import time
from dataclasses import dataclass, field, replace
from pathlib import Path
from uuid import uuid4

from common.snapshot_archive import AdmittedAction, CompletionGate, acp_notify
from kuavo_teleop.model import ARM_NAMES
from arm_teach_plan import plan_motion, sample, trim_frames
from arm_teach_schema import RATES, SIDES, teach_tool
from arm_teach_store import MAX_FRAMES, MAX_SECONDS, RECORD_HZ, TeachStore, validate_name


_ARM_SLICE = {'left': slice(0, 7), 'right': slice(7, 14), 'arms': slice(0, 14)}
_ARM_NAMES = ARM_NAMES['left'] + ARM_NAMES['right']


def _degrees(q):
    return [round(math.degrees(x), 5) for x in q]


def _margin(q, bounds):
    return min(min(x - lo, hi - x) for x, (lo, hi) in zip(q, bounds))


@dataclass
class _Take:
    name: str
    side: str
    model: str
    origin_ns: int
    frames: list
    stopped: threading.Event = field(default_factory=threading.Event)

    def append(self, model, stamp_ns, q):
        t = (stamp_ns - self.origin_ns) / 1e9
        gap = t - self.frames[-1][0]
        if model != self.model or gap < 0 or gap > .5:
            raise ValueError('录制期间模型变化或关节反馈不连续，请重新录制')
        if gap > 0 and t <= MAX_SECONDS:
            self.frames.append((t, q))
        return t >= MAX_SECONDS or len(self.frames) >= MAX_FRAMES


@dataclass
class _Rehearsal:
    name: str
    side: str
    timing: str
    rate: str
    approach: list
    path: list
    cursor: float  # Negative until the simulated approach finishes.
    updated: float = 0.
    action_id: str = ''
    paused: bool = False

    def advance(self):
        now = time.monotonic()
        dt = now - self.updated
        self.updated = now
        if not self.paused:
            if self.cursor < 0:
                step = min(dt, -self.cursor)
                self.cursor += step
                dt -= step
            self.cursor = min(self.path[-1][0], self.cursor + dt * RATES[self.rate])
        return max(0., -self.cursor) + (self.path[-1][0] - max(0., self.cursor)) / RATES[self.rate]

    def progress(self):
        approaching = self.cursor < 0
        q = (sample(self.approach, self.approach[-1][0] + self.cursor)
             if approaching else sample(self.path, self.cursor))
        return {'name': self.name, 'side': self.side, 'timing': self.timing, 'rate': self.rate,
                'phase': 'approach' if approaching else 'playback',
                'position_s': round(max(0., self.cursor), 4), 'duration_s': self.path[-1][0],
                'simulated_joints_deg': _degrees(q)}


class ArmTeachPlugin:
    def __init__(self, name, sensors, settings):
        self.PREFIX = name
        self._points = name == 'point2point_teach'
        schema = teach_tool(name)['inputSchema']
        self._actions = schema['x-action-params']
        self._timeout = schema['x-completion']['timeout']
        self._sensors = sensors
        root = Path(os.environ.get('KUAVO_DATA_DIR') or '/opt/phanthy-motus/data')
        self._store = TeachStore(root / 'kuavo5w' / 'arm_teach.db')
        self._configured_dry_run = settings.get('dry_run', True)
        self._ready = False
        self._changed = threading.Condition()
        self._gate = CompletionGate()
        self._take = None
        self._play = None
        self._latest_id = None
        self._last = None

    def get_tool(self):
        return teach_tool(self.PREFIX)

    def _snapshot(self, side):
        # teleop_snapshot checks capture freshness and runtime identity. Only
        # the selected arm angles leave this method, in native joint order.
        snap = self._sensors.teleop_snapshot()
        if tuple(snap['joint_names'][4:18]) != _ARM_NAMES:
            raise ValueError('双臂关节顺序与 Kuavo 5-W 不匹配')
        q = snap['q'][4:18][_ARM_SLICE[side]]
        if len(q) != len(_ARM_NAMES[_ARM_SLICE[side]]) or not all(map(math.isfinite, q)):
            raise ValueError('双臂实测角度无效')
        return snap['model_sha256'], snap['capture_ns'], q

    def _bounds(self, side):
        limits = self._sensors.joint_bounds('arm')
        if len(limits) != 14:
            raise ValueError('缺少双臂运行时限位')
        return limits[_ARM_SLICE[side]]

    def _record(self, side, name):
        if name in self._store.list(side, 'trajectory'):
            raise ValueError('该部位已有同名轨迹，请另取名称')
        model, stamp, q = self._snapshot(side)
        take = _Take(name, side, model, stamp, [(0., q)])
        self._take = take
        self._latest_id = None
        try:
            threading.Thread(target=self._collect, args=(take,), name='arm-teach-sampler',
                             daemon=True).start()
        except RuntimeError:
            self._take = None
            raise
        return {'state': 'running', 'recording': True, 'side': side, 'name': name,
                'source': 'measured', 'drag_enabled': False}

    def _collect(self, take):
        while not take.stopped.wait(1 / RECORD_HZ):
            with self._changed:
                if self._take is not take:
                    return
                try:
                    if take.append(*self._snapshot(take.side)):
                        self._save(take)
                        return
                except Exception as exc:
                    self._discard(take, str(exc))
                    return

    def _discard(self, take, reason):
        take.stopped.set()
        self._take = None
        self._last = {'name': take.name, 'side': take.side, 'saved': False, 'reason': reason}

    def _save(self, take):
        frames = trim_frames(take.frames)
        bounds = self._bounds(take.side)
        if any(_margin(q, bounds) < 0 for _, q in frames):
            raise ValueError('轨迹超出运行时限位，未保存')
        self._store.save_trajectory(take.side, take.name, take.model, frames)
        take.stopped.set()
        self._take = None
        self._last = {'name': take.name, 'side': take.side, 'saved': True,
                      'frames': len(frames), 'duration_s': frames[-1][0]}
        return {'state': 'ready', 'recording': False, **self._last}

    def _finish_recording(self):
        take = self._take
        if not take:
            raise ValueError('没有正在录制的轨迹，请查看 status.last_result')
        try:
            take.append(*self._snapshot(take.side))
            return self._save(take)
        except Exception as exc:
            self._discard(take, str(exc))
            raise

    def response_sent(self, action_id):
        self._gate.release(action_id)

    def _launch(self, play):
        # Even the slowest permitted rate must fit Core's completion budget.
        slowest = min(RATES.values()) if play.timing == 'recorded' else 1.
        remaining = play.path[-1][0] - max(0., play.cursor)
        if max(0., -play.cursor) + remaining / slowest > self._timeout - 15:
            raise ValueError('预演超过等待时间，请提高路径速度或缩短动作')
        aid = f'kuavo_{self.PREFIX}_{uuid4().hex}'
        run = replace(play, action_id=aid, updated=time.monotonic(), paused=False)
        self._gate.open(aid)
        try:
            threading.Thread(target=self._rehearse, args=(run,), name='arm-teach-preview',
                             daemon=True).start()
        except RuntimeError:
            self._gate.close(aid)
            raise
        self._play = run
        self._latest_id = aid
        self._changed.notify_all()
        return {'state': 'running', 'action_id': AdmittedAction(aid),
                'simulated': True, **run.progress()}

    def _rehearse(self, run):
        with self._changed:
            while self._play is run and not run.paused:
                remaining = run.advance()
                if remaining <= 0:
                    self._play = None
                    outcome, reason = 'completed', 'simulation_finished'
                    break
                self._changed.wait(remaining)
            else:
                outcome, reason = 'cancelled', 'paused' if run.paused else 'stopped'
            result = {'simulated': True, 'dry_run': True, 'executed': False,
                      'reason': reason, **run.progress()}
            if self._latest_id == run.action_id:
                self._last = dict(result, status=outcome, action_id=run.action_id)
        # Never hold the card lock while waiting for an HTTP response or ACP.
        self._gate.wait(run.action_id, 5)
        acp_notify(run.action_id, outcome, result, self.PREFIX, retries=2)

    def _adjust(self, action, args):
        play = self._play
        if not play or play.timing != 'recorded':
            raise ValueError('仅支持调整按录制节奏进行的预演')
        if play.advance() <= 0 or play.cursor < 0:
            raise ValueError('请在回到起点后、轨迹预演结束前操作')
        if action == 'resume':
            if not play.paused:
                raise ValueError('预演尚未暂停')
            return self._launch(play)
        if action == 'pause':
            play.paused = True
        else:
            if args.get('rate') not in RATES:
                raise ValueError('请选择有效倍率')
            play.rate = args['rate']
        self._changed.notify_all()
        return self._status()

    def _status(self):
        result = {'state': 'ready' if self._ready else 'idle', 'last_result': self._last,
                  'recording': False, 'actuation_enabled': False}
        if self._take:
            take = self._take
            result.update(state='running', recording=True, side=take.side, name=take.name,
                          frames=len(take.frames), duration_s=take.frames[-1][0], source='measured')
        if self._play:
            self._play.advance()
            result.update(state='paused' if self._play.paused else 'running', simulated=True,
                          action_id=self._play.action_id, **self._play.progress())
        return result

    def _cancel(self):
        if self._take:
            self._discard(self._take, 'cancelled')
        self._play = None
        self._changed.notify_all()

    def stop(self):
        with self._changed:
            self._ready = False
            self._cancel()
        return {'state': 'idle'}

    def dispatch(self, action, args):
        try:
            with self._changed:
                result = self._dispatch(action, args)
            if action in ('start', 'stop'):
                return result
            return dict(result, dry_run=True, executed=False)
        except (ValueError, TypeError, RuntimeError, OverflowError, OSError) as exc:
            return {'state': 'error', 'error': str(exc), 'dry_run': True, 'executed': False}

    def _dispatch(self, action, args):
        if action not in self._actions:
            raise ValueError('未知示教动作')
        if action == 'stop':
            return self.stop()
        if action == 'stop_motion':
            self._cancel()
            return {'state': 'idle', 'scope': 'this_card'}
        if action in ('info', 'status'):
            result = self._status()
            if action == 'info':
                result.update(sides=list(SIDES), gravity_compensation=False)
                try:
                    self._snapshot('arms')
                    result['feedback_ready'] = True
                except (ValueError, RuntimeError, OSError) as exc:
                    result.update(feedback_ready=False, feedback_error=str(exc))
            return result
        if action == 'stop_recording':
            return self._finish_recording()
        if self._configured_dry_run is not True or args.get('dry_run', True) is not True:
            raise ValueError('仅支持 dry_run=true，当前版本不支持真机拖动与回放')
        if action == 'start':
            self._ready = True
            return {'state': 'ready'}
        if action == 'config':
            return self._status()
        if not self._ready:
            raise ValueError('请先启动本示教卡')
        if 'confirm' in self._actions[action]['required'] and args.get('confirm') is not True:
            raise ValueError('请显式确认本次操作（confirm=true）')
        if action in ('begin_drag', 'end_drag'):
            raise ValueError('当前未接入 Kuavo 重力补偿拖动，手臂未接管')
        if action in ('pause', 'resume', 'set_rate'):
            return self._adjust(action, args)
        side = args.get('side')
        if side not in SIDES:
            raise ValueError('请选择 left、right 或 arms')
        kinds = ('point', 'sequence') if self._points else ('trajectory',)
        if action == 'list':
            return {'state': 'listed', 'side': side,
                    **{key: self._store.list(side, kind) for kind, key in
                       (('point', 'points'), ('sequence', 'sequences'), ('trajectory', 'trajectories'))
                       if kind in kinds}}
        if self._take or self._play:
            raise ValueError('请先结束当前采集或预演')
        name = validate_name(args.get('name'))
        if action == 'start_recording':
            return self._record(side, name)
        kind = args.get('kind', 'point') if self._points else 'trajectory'
        if kind not in kinds:
            raise ValueError('示教类型无效')
        if action == 'delete':
            self._store.delete(side, kind, name)
            return {'state': 'deleted', 'name': name, 'side': side, 'kind': kind}

        model, _, q = self._snapshot(side)
        if action == 'save_sequence':
            names = args.get('point_names')
            if isinstance(names, str):
                names = json.loads(names)
            self._store.save_sequence(side, name, model, names)
            return {'state': 'ready', 'side': side, 'name': name, 'point_names': names}
        bounds = self._bounds(side)
        if action == 'record_point':
            if _margin(q, bounds) < 0:
                raise ValueError('实测角度超出运行时限位，未保存')
            self._store.save_point(side, name, model, q)
            return {'state': 'ready', 'side': side, 'name': name, 'joints_deg': _degrees(q)}

        frames = self._store.load(side, kind, name, model)
        margin = min(_margin(target, bounds) for _, target in frames)
        if action == 'preview':
            first, last = frames[0][1], frames[-1][1]
            result = {'state': 'ready', 'kind': kind, 'name': name, 'side': side,
                      'frames': len(frames), 'current_deg': _degrees(q),
                      'within_limits': margin >= 0, 'min_margin_deg': math.degrees(margin),
                      'start_deg': _degrees(first), 'end_deg': _degrees(last),
                      'start_delta_deg': _degrees([x - y for x, y in zip(first, q)])}
            if self._points:
                result['points_deg'] = [_degrees(target) for _, target in frames]
            else:
                result.update(duration_s=frames[-1][0], rates=list(RATES))
            return result
        if action != 'play' or margin < 0 or _margin(q, bounds) < 0:
            raise ValueError('起点或目标超出运行时限位，无法预演')
        timing = 'path' if self._points else args.get('timing', 'recorded')
        rate = args.get('rate', '1x') if timing == 'recorded' else '1x'
        if rate not in RATES:
            raise ValueError('请选择有效倍率')
        approach, path = plan_motion(q, frames, kind, timing=timing,
                                     speed_pct=args.get('speed_pct', 10) if timing == 'path' else 10,
                                     blend_deg=args.get('blend_deg', 0) if self._points else 0)
        return self._launch(_Rehearsal(name, side, timing, rate, approach, path, -approach[-1][0]))
