"""Measured Kuavo arm teaching with rehearsal and opt-in BaseArm playback."""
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
from arm_teach_gravity import holding_torques
from arm_teach_live import ARM_SLICE, PERIOD, ArmStream, arm_snapshot, require_ready
from arm_teach_plan import live_rates, peak_speed, plan_motion, sample, trim_frames
from arm_teach_schema import RATES, SIDES, teach_tool
from arm_teach_store import MAX_FRAMES, MAX_SECONDS, RECORD_HZ, TeachStore, validate_name


DRAG_UNAVAILABLE = '当前控制器未提供已验证的双臂独立重力补偿与控制权交还接口，未进入手拖模式。请勿扳动机械臂。'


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
class _Playback:
    name: str
    side: str
    timing: str
    rate: str
    approach: list
    path: list
    cursor: float  # Negative until the approach finishes.
    stream: ArmStream | None = None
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
        result = {'name': self.name, 'side': self.side, 'timing': self.timing, 'rate': self.rate,
                  'position_s': round(max(0., self.cursor), 4), 'duration_s': self.path[-1][0],
                  'simulated': self.stream is None}
        if self.stream:
            return {**result, **self.stream.status()}
        approaching = self.cursor < 0
        q = (sample(self.approach, self.approach[-1][0] + self.cursor)
             if approaching else sample(self.path, self.cursor))
        return {**result, 'phase': 'approach' if approaching else 'playback',
                'simulated_joints_deg': _degrees(q)}


class ArmTeachPlugin:
    def __init__(self, name, sensors, settings, *, bundle=None):
        self.PREFIX = name
        self._points = name == 'point2point_teach'
        schema = teach_tool(name)['inputSchema']
        self._actions = schema['x-action-params']
        self._timeout = schema['x-completion']['timeout']
        self._sensors = sensors
        self._bundle = bundle
        root = Path(os.environ.get('KUAVO_DATA_DIR') or '/opt/phanthy-motus/data')
        self._store = TeachStore(root / 'kuavo5w' / 'arm_teach.db')
        self._configured_dry_run = settings.get('dry_run', True)
        self._dry_run = True
        self._ready = False
        self._changed = threading.Condition()
        self._gate = CompletionGate()
        self._take = None
        self._play = None
        self._latest_id = None
        self._last = None

    def get_tool(self):
        return teach_tool(self.PREFIX)

    def playing(self):
        with self._changed:
            return bool(self._play and self._play.stream and not self._play.paused)

    def _snapshot(self, side):
        snap, q = arm_snapshot(self._sensors)
        return snap['model_sha256'], snap['capture_ns'], q[ARM_SLICE[side]]

    def _bounds(self, side):
        limits = self._sensors.joint_bounds('arm')
        if len(limits) != 14:
            raise ValueError('缺少双臂运行时限位')
        return limits[ARM_SLICE[side]]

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
        # Even a later change to the slowest rate must fit Core's ACP budget.
        slowest = min(RATES.values()) if play.timing == 'recorded' else 1.
        remaining = play.path[-1][0] - max(0., play.cursor)
        if max(0., -play.cursor) + remaining / slowest > self._timeout - 15:
            raise ValueError('超过回放等待时间，请提高路径速度或缩短动作')
        aid = f'kuavo_{self.PREFIX}_{uuid4().hex}'
        run = replace(play, action_id=aid, updated=time.monotonic(), paused=False)
        if run.stream:
            if play.paused:
                run.stream = play.stream.checkpoint()
            run.stream.acquire()
        self._gate.open(aid)
        try:
            threading.Thread(target=self._run, args=(run,), name='arm-teach-playback',
                             daemon=True).start()
        except Exception:
            if run.stream:
                run.stream.release()
            self._gate.close(aid)
            raise
        self._play = run
        self._latest_id = aid
        self._changed.notify_all()
        return {'state': 'running', 'action_id': AdmittedAction(aid), **run.progress()}

    def _run(self, run):
        # Do not move before the MCP handler has delivered the admission reply.
        live = run.stream is not None
        accepted = not live or self._gate.wait(run.action_id, 5)
        with self._changed:
            deadline = run.updated + self._timeout - 5
            if live:
                run.updated = time.monotonic()
            try:
                while self._play is run and not run.paused:
                    if not accepted:
                        raise RuntimeError('未确认回放请求已送达，未发送运动指令')
                    if live:
                        now = time.monotonic()
                        if now >= deadline:
                            raise TimeoutError('回放超时')
                        dt = now - run.updated
                        if dt < PERIOD:
                            self._changed.wait(PERIOD - dt)
                            continue
                        done = run.stream.tick(run)
                        run.updated = time.monotonic()
                        if not done:
                            continue
                    else:
                        remaining = run.advance()
                        if remaining > 0:
                            self._changed.wait(remaining)
                            continue
                    outcome = 'completed'
                    reason = 'measured_joint_convergence' if live else 'simulation_finished'
                    break
                else:
                    outcome, reason = 'cancelled', 'paused' if run.paused else 'stopped'
            except InterruptedError as exc:
                outcome, reason = 'cancelled', str(exc)
            except Exception as exc:
                outcome, reason = 'error', str(exc)
            finally:
                if live:
                    run.stream.release()
                if self._play is run and not run.paused:
                    self._play = None
            result = {'dry_run': not live, 'executed': live and outcome == 'completed',
                      'reason': reason, **run.progress()}
            if self._latest_id == run.action_id:
                self._last = dict(result, status=outcome, action_id=run.action_id)
        # Only the card (never its internal channel leases) reports completion.
        if not live:
            self._gate.wait(run.action_id, 5)
        acp_notify(run.action_id, outcome, result, self.PREFIX, retries=2)

    def _adjust(self, action, args):
        play = self._play
        if not play or play.timing != 'recorded':
            raise ValueError('仅支持调整按录制节奏进行的回放')
        if play.stream:
            if play.stream.phase != 'playback' or play.cursor <= 0:
                raise ValueError('请在到达起点后、轨迹结束前操作')
        elif play.advance() <= 0 or play.cursor < 0:
            raise ValueError('请在回到起点后、轨迹预演结束前操作')
        if action == 'resume':
            if not play.paused:
                raise ValueError('请先暂停回放')
            return self._launch(play)
        if action == 'pause':
            play.paused = True
            if play.stream:
                play.stream.release()
        else:
            rate = args.get('rate')
            if rate not in RATES or (play.stream and rate not in play.stream.allowed_rates):
                raise ValueError('倍率无效或超过关节限速，请查看 preview.allowed_rates')
            play.rate = rate
        self._changed.notify_all()
        return self._status()

    def _status(self):
        result = {'state': 'ready' if self._ready else 'idle', 'last_result': self._last,
                  'recording': False, 'drag_enabled': False,
                  'actuation_enabled': self._ready and not self._dry_run}
        if self._take:
            take = self._take
            result.update(state='running', recording=True, side=take.side, name=take.name,
                          frames=len(take.frames), duration_s=take.frames[-1][0], source='measured')
        if self._play:
            if not self._play.stream:
                self._play.advance()
            result.update(state='paused' if self._play.paused else 'running',
                          action_id=self._play.action_id, **self._play.progress())
        return result

    def _cancel(self):
        if self._take:
            self._discard(self._take, 'cancelled')
        if self._play and self._play.stream:
            self._play.stream.release()
        self._play = None
        self._changed.notify_all()

    def stop(self):
        with self._changed:
            self._ready = False
            self._dry_run = True
            self._cancel()
        return {'state': 'idle'}

    def dispatch(self, action, args):
        with self._changed:
            try:
                result = self._dispatch(action, args)
                if action in ('start', 'stop') and self._dry_run:
                    return result
                return dict(result, dry_run=self._dry_run, executed=False)
            except (ValueError, TypeError, RuntimeError, OverflowError, OSError) as exc:
                return {'state': 'error', 'error': str(exc), 'dry_run': self._dry_run, 'executed': False}

    def _configure(self, action, args):
        default = self._configured_dry_run if action == 'start' else self._dry_run
        dry_run = args.get('dry_run', default)
        if type(dry_run) is not bool:
            raise ValueError('dry_run 必须是布尔值')
        if not dry_run:
            if args.get('dry_run') is not False or args.get('confirm') is not True:
                raise ValueError('开启真机回放需显式传入 dry_run=false 和 confirm=true')
            if self._play or self._take:
                raise ValueError('请先结束当前采集或回放')
            require_ready(self._bundle)
        elif not self._dry_run:
            self._cancel()
        self._dry_run = dry_run
        if action == 'start':
            self._ready = True
            if dry_run:
                return {'state': 'ready'}
        return self._status()

    def _dispatch(self, action, args):
        if action not in self._actions:
            raise ValueError('未知示教动作')
        if action == 'stop':
            return self.stop()
        if action == 'stop_motion':
            self._cancel()
            return {'state': 'idle', 'scope': 'this_card', 'physical_stop_confirmed': False}
        if action in ('info', 'status'):
            result = self._status()
            if action == 'info':
                result.update(sides=list(SIDES), gravity_compensation=False, live_ready=False,
                              drag_available=False, drag_error=DRAG_UNAVAILABLE)
                if not self._points:
                    result.update(rates=list(RATES), record_hz=RECORD_HZ)
                try:
                    snap, _ = arm_snapshot(self._sensors)
                    result['feedback_ready'] = True
                    # An inertial model can be inspected without owning the motors.
                    # A successful estimate never grants permission to guide by hand.
                    try:
                        result['static_hold_estimate_nm'] = [
                            round(x, 4) for x in holding_torques(snap)]
                    except (ValueError, OverflowError) as exc:
                        result['gravity_model_error'] = str(exc)
                    try:
                        require_ready(self._bundle)
                        result['live_ready'] = True
                    except (ValueError, RuntimeError, OSError) as exc:
                        result['live_error'] = str(exc)
                except (ValueError, RuntimeError, OSError) as exc:
                    result.update(feedback_ready=False, feedback_error=str(exc))
            return result
        if action == 'stop_recording':
            return self._finish_recording()
        if action in ('start', 'config'):
            return self._configure(action, args)
        if args.get('dry_run', self._dry_run) is not self._dry_run:
            raise ValueError('模式不一致，请先通过 start 或 config 设置 dry_run')
        if not self._ready:
            raise ValueError('请先启动本示教卡')
        if 'confirm' in self._actions[action]['required'] and args.get('confirm') is not True:
            raise ValueError('请显式确认本次操作（confirm=true）')
        if action in ('begin_drag', 'end_drag'):
            raise ValueError(DRAG_UNAVAILABLE)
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
            raise ValueError('请先结束当前采集或回放')
        name = validate_name(args.get('name'))
        if action == 'start_recording':
            return self._record(side, name)
        kind = args.get('kind', 'point') if self._points else 'trajectory'
        if kind not in kinds:
            raise ValueError('示教类型无效')
        if action == 'delete':
            self._store.delete(side, kind, name)
            return {'state': 'deleted', 'name': name, 'side': side, 'kind': kind}

        live = action == 'play' and not self._dry_run
        if live:
            session = self._bundle._stop_epoch, self._bundle.ros1.connection
        snap, arms = arm_snapshot(self._sensors)
        model, q = snap['model_sha256'], arms[ARM_SLICE[side]]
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
                result.update(duration_s=frames[-1][0], rates=list(RATES),
                              peak_speed_deg_s=round(math.degrees(peak_speed(frames)), 3),
                              allowed_rates=live_rates(frames, RATES))
            return result
        if action != 'play' or margin < 0 or _margin(q, bounds) < 0:
            raise ValueError('起点或目标超出运行时限位，无法回放')
        timing = 'path' if self._points else args.get('timing', 'recorded')
        rate = args.get('rate', '1x') if timing == 'recorded' else '1x'
        if rate not in RATES:
            raise ValueError('请选择有效倍率')
        approach, path = plan_motion(q, frames, kind, timing=timing,
                                     speed_pct=args.get('speed_pct', 10) if timing == 'path' else 10,
                                     blend_deg=args.get('blend_deg', 0) if self._points else 0)
        play = _Playback(name, side, timing, rate, approach, path, -approach[-1][0])
        if live:
            allowed = live_rates(frames, RATES) if timing == 'recorded' else ['1x']
            if rate not in allowed:
                raise ValueError('所选倍率超过关节限速，请查看 preview.allowed_rates 或选择 path 重新定速')
            play.stream = ArmStream(self._bundle, self.PREFIX, side, snap, arms, session, allowed)
            if play.cursor < 0:
                play.stream.phase = 'approach'
        return self._launch(play)
