#!/usr/bin/env python3
"""Adam Pro 左臂回放。Mac 端运行，每批最多 10 个路点，确认一次。
python3 adam_player_v3.py --check                     离线检查
python3 adam_player_v3.py --state                     读取驱动状态
python3 adam_player_v3.py --align-preview             只读实测，预览到内置 000 的过渡
python3 adam_player_v3.py --align                     单独确认并执行过渡，到 000 后保持
python3 adam_player_v3.py --from 1 --to 10            首批预览
python3 adam_player_v3.py --from 11 --to 313          分批续播，每批一次确认

批末七轴稳定偏差只记录。下一批需复核，未确认跟随时不续播。
--hold-wrist 用于内置空载抬臂段 001–066，可配合 --align-preview、--align、--check。
起始时记录腕三轴实测角，过渡和各批沿用同一组保持目标。手掌在空间中仍会转动。
新版路径 NO_FOLLOW 记入事件。PATH_LAG、断连和故障仍会拦截。
--seconds 是每点请求时长，默认 2 秒，可缩短。速度预算可能延长整批时间。
仅限开发者模式，空载、可靠支撑、路径净空、急停可用、全程监护。
首次接管为 31 轴。该程序不控制手指，不检查碰撞、平衡、腕部联合限位。
回车请求在下一路点暂停，断连后驱动冻结后续插值并继续保持。均非急停。
--file 可选 JSON，列表中第 0 项是起点，其余是路点。每项为左臂七轴绝对度数字典。
内置数据取自 Adam-Arm-Table.txt，仅回放七个臂关节，时间由 --seconds 决定。
"""
from pathlib import Path
import argparse
import hashlib
import json
import math
import select
import shlex
import subprocess
import sys
import time

HOST = 'pnd-humanoid@10.10.20.126'
CONTAINER = 'embodied-pndbotics-adam'
AXES = ('left_shoulder_pitch', 'left_shoulder_roll', 'left_shoulder_yaw',
        'left_elbow', 'left_wrist_yaw', 'left_wrist_pitch', 'left_wrist_roll')
# Start/alignment residual accepted as "in place". A live humanoid never
# settles to the recorded pose to a fraction of a degree.
TOL = 20.0
SECONDS = 2.0
# The driver requires positive row IDs. Keep the lead-in outside rows 001–313.
ALIGN_FIRST = 10001
HOLD_ALIGN_FIRST = 10011
WRIST = AXES[4:]
LIFT_END = 66
ALIGN_STEP = 1.0  # degrees per reference point, leaving room for review drift
ALIGN_MAX = 5.0   # local correction only, not a general return-to-home motion

# This process in the existing container only handles one synchronous request
# at a time. It has no path, queue, timer, replay loop or DDS publisher.
BRIDGE = r"""
import ast, json, sys
import arm_terminal as arm
for line in sys.stdin:
    seq, verb, args = json.loads(line)
    if verb not in ('get_state', 'start', 'prepare_step', 'commit_step', 'path_pulse'):
        sys.exit('unknown action')
    try:
        obj = arm.state() if verb == 'get_state' else arm.rpc(verb, **args)
    except ValueError as exc:
        try:
            obj = ast.literal_eval(str(exc))
            if not isinstance(obj, dict) or obj.get('success') is not False:
                raise ValueError()
        except Exception:
            obj = dict(success=False, code='RPC_ERROR', message=str(exc))
    print(json.dumps([seq, obj], allow_nan=False), flush=True)
"""


class Stop(RuntimeError):
    pass


def need(test, message):
    if not test:
        raise Stop(message)


def rows():
    need(hashlib.sha256(DATA.encode()).hexdigest() == TABLE_SHA, '内置轨迹校验失败')
    table = []
    for row in DATA.splitlines():
        num, stage, *angles = row.split()
        values = [float(x) for x in angles]
        need(int(num) == len(table) and len(values) == 7 and
             all(map(math.isfinite, values)), '关节表格式错误')
        q = dict(zip(AXES, values))
        table.append((stage, q))
    need(len(table) == 314 and table[0][1] == table[-1][1], '轨迹不完整')
    return table


class Link:
    def __init__(self):
        command = ('docker exec -i -w /work ' + CONTAINER + ' python3 -B -u -c '
                   + shlex.quote(BRIDGE))
        self.p = subprocess.Popen(
            ['ssh', '-T', '-o', 'ConnectTimeout=8', '-o', 'ServerAliveInterval=3',
             '-o', 'ServerAliveCountMax=2', HOST, command],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE)
        self.seq = 0

    def __call__(self, verb, **args):
        self.seq += 1
        msg = json.dumps([self.seq, verb, args], allow_nan=False) + '\n'
        self.p.stdin.write(msg.encode())
        self.p.stdin.flush()
        timeout = 75 if self.seq == 1 else 3
        need(select.select([self.p.stdout], [], [], timeout)[0], 'SSH 应答超时')
        line = self.p.stdout.readline()
        need(line, 'SSH 或容器连接已关闭')
        seq, obj = json.loads(line)
        need(seq == self.seq and isinstance(obj, dict), '应答序号或格式异常')
        if obj.get('success') is False:
            if (verb in ('prepare_step', 'commit_step') and obj.get('code') == 'NOT_STILL'
                    and type(obj.get('tick')) is int and obj.get('over_limit_deg_s')):
                return obj
            raise Stop(str(obj))
        return obj

    def close(self):
        try:
            self.p.stdin.close()
        except BrokenPipeError:
            pass
        try:
            self.p.wait(timeout=1)
        except subprocess.TimeoutExpired:
            self.p.terminate()


def live(s):
    need(s.get('path_api') == 1, '镜像中没有批量回放接口，未提交')
    need(s.get('state') in ('idle', 'active') and s.get('feedback_fresh') is True
         and s.get('worker_running') is True and s.get('power_ok') is True
         and s.get('dds_matched') is True and not s.get('motor_flags')
         and not s.get('last_error') and not s.get('feedback_error') and not s.get('tracking_fault')
         and type(s.get('lowstate_tick')) is int,
         f"状态异常 {s.get('state')} {s.get('last_error') or s.get('feedback_error') or s.get('motor_flags') or '请检查电源、反馈线程和 DDS'}")
    need((s['state'], s['owner']) in (('idle', None), ('active', 'terminal')),
         '控制权不在空闲或终端状态')
    need(all(math.isfinite(s['joints'][k]['measured_deg']) for k in AXES), '左臂反馈无效')


def measured(s):
    return {k: s['joints'][k]['measured_deg'] for k in AXES}


def difference(a, b):
    return max((abs(a[k]-b[k]), k) for k in AXES)


def show(s):
    print('驱动段', s['segment_id'], s['state'], s['motion_phase'], 'owner', s['owner'],
          'tick', s['lowstate_tick'], '反馈年龄(ms)', s['feedback_age_ms'])
    print('累计写入帧数', s.get('writes'), '  反馈线程', s.get('worker_running'))
    if 'path_lag_limit_deg' in s and 'tracking_limit_deg' in s:
        print(f"驱动返回阈值   路径暂停 ≥{s['path_lag_limit_deg']:g}°   全身终端故障 >{s['tracking_limit_deg']:g}°")
    else:
        print('驱动未报告阈值，不能确认当前使用的限制。')
    batch = s.get('path')
    partial = bool(batch and batch.get('written',0) < batch.get('count',0))
    if partial:
        written = batch['written']
        if written:
            print(f"最后写入路点 {batch['first']+written-1:03}，"
                  f"批末 {batch['first']+batch['count']-1:03} 尚未写入。")
        else:
            print('尚未写入第一个完整路点。')
        print('关节                     实测°       当前指令°   当前偏差°    批末目标°')
    else:
        print('关节                     实测°       指令°       目标°      误差°')
    for k in AXES:
        row = s['joints'][k]
        if partial:
            measured_now,cmd = row.get('measured_deg'),row.get('commanded_deg')
            gap = (round(abs(measured_now-cmd),5) if s.get('feedback_fresh')
                   and measured_now is not None and cmd is not None else None)
            data = (measured_now,cmd,gap,row.get('target_deg'))
        else:
            data = tuple(row.get(field) for field in
                         ('measured_deg','commanded_deg','target_deg','error_deg'))
        print(f'{k:21}', *(f'{str(value):>11}' for value in data))
    if batch:
        print('轨迹起始行', batch['first'], '已写入', batch['written'], '/', batch['count'],
              '暂停原因', batch['reason'])
        for event in batch.get('events', ()):
            if event.get('warning'):
                print(f"路点 {event['row']:03} 跟随告警", event['warning'])
        reason = batch.get('reason') or {}
        if reason:
            print({'LINK_LOST': '客户端心跳超时，已冻结后续插值。',
                   'NO_FOLLOW': '同一关节连续两点超差扩大且响应不足。',
                   'PATH_LAG': '下一条指令与实测值的偏差达到驱动暂停阈值，未继续插值。'
                   }.get(reason.get('code'), '轨迹暂停。'))
            if reason.get('code') == 'NO_FOLLOW' and len(batch.get('events', [])) >= 2:
                a,b = batch['events'][-2:]
                for k in reason.get('joints', []):
                    j = batch['names'].index(k)
                    dc = b['commanded_deg'][j] - a['commanded_deg'][j]
                    dx = b['measured_deg'][j] - a['measured_deg'][j]
                    print(f"{k} 路点 {a['row']:03} → {b['row']:03}，偏差 "
                          f"{a['error_deg'][j]:.3f}° → {b['error_deg'][j]:.3f}°，"
                          f"指令变化 {dc:+.5f}°，实测变化 {dx:+.5f}°。")
    for k in ('last_error', 'tracking_fault', 'feedback_error', 'motor_flags'):
        if s.get(k):
            print(k, s[k])
    if stable_offsets(s):
        print('本段已结束，稳定偏差已记录，未确认精确到位。')
    if s.get('owner') == 'card':
        print('当前由网页卡片控制，播放器未接管。')
    elif s['state'] == 'active' and s.get('next_block'):
        print(s['next_block'])


def read_table(filename):
    if not filename:
        return rows(), {131, 156, 181, 313}
    def pairs(items):
        need(len(dict(items)) == len(items), 'JSON 存在重复关节名')
        return dict(items)
    data = json.loads(Path(filename).read_text(encoding='utf-8'), object_pairs_hook=pairs)
    need(isinstance(data, list) and len(data) >= 2, 'JSON 需要起点及至少一个路点')
    table = []
    for i, q in enumerate(data):
        need(isinstance(q, dict) and set(q) == set(AXES) and
             all(type(v) in (int, float) and math.isfinite(v) for v in q.values()),
             f'第 {i} 行需要左臂全部七轴的绝对度数')
        table.append(('自定义', {k: q[k] for k in AXES}))
    return table, {len(table)-1}


def batches(start, end, size, stops):
    while start <= end:
        last = min(start+size-1, end, min(k for k in stops if k >= start))
        yield start, last
        start = last+1


def stable_offsets(s):
    """Read a stable end report. Never infer it from a small position error."""
    if s.get('motion_phase') != 'OFFSET_WARNING':
        return ()
    path = s.get('path') or {}
    events = path.get('events') or ()
    written = path.get('written')
    count = path.get('count')
    if (s.get('state') != 'active' or s.get('owner') != 'terminal'
            or s.get('feedback_fresh') is not True or s.get('arrival_mode') != 'fixed'
            or s.get('segment_complete', True) is not True
            or s.get('settled') is not False or s.get('moving') is not False
            or s.get('within_tolerance') is not False or s.get('motion_observed') is not True
            or s.get('tracking_fault') or s.get('motor_flags') or s.get('last_error')
            or s.get('feedback_error') or s.get('tracking_joint_count') != len(AXES)
            or tuple(path.get('names', ())) != AXES or path.get('reason')
            or type(written) is not int or type(count) is not int
            or not 0 < written <= count or written != len(events)
            or (written != count and path.get('pause_at') != written)
            or type(path.get('first')) is not int):
        return ()
    for n, event in enumerate(events, path['first']):
        if event.get('row') != n:
            return ()
        for field in ('measured_deg', 'commanded_deg'):
            vector = event.get(field) or ()
            if len(vector) != len(AXES) or not all(
                    type(v) in (int, float) and math.isfinite(v) for v in vector):
                return ()
    affected = set(s.get('offset_joints') or ())
    if not affected or not affected.issubset(AXES):
        return ()
    for j,k in enumerate(AXES):
        joint = s['joints'][k]
        actual, cmd, goal, gap = (joint.get(f) for f in
                                  ('measured_deg','commanded_deg','target_deg','error_deg'))
        # Validate data and identity of the command, not the amount of residual.
        if (not all(type(x) in (float,int) and math.isfinite(x) for x in (actual,cmd,goal,gap))
                or gap < 0 or abs(cmd-goal) > .00001
                or abs(events[-1]['commanded_deg'][j]-goal) > .00001):
            return ()
    return tuple(k for k in AXES if k in affected)


def follow_issues(s, affected):
    """A batch can end without evidence to continue. Retain the response checks."""
    issues = []
    for k in affected:
        joint = s['joints'][k]
        if joint.get('response') != 'moved':
            issues.append(k)
            continue
        events = s['path']['events']
        if len(events) > 1:
            j = AXES.index(k)
            cmd, actual = joint['commanded_deg'], joint['measured_deg']
            step = cmd - events[-2]['commanded_deg'][j]
            travel = actual - events[-2]['measured_deg'][j]
            if abs(step) >= .05 and (cmd-actual)*step > 0 and travel*math.copysign(1,step) < .05:
                issues.append(k)
    return tuple(issues)


def wrist_reference(s):
    """Capture once on idle. After takeover reuse commands, never integrate drift."""
    live(s)
    if s['state'] == 'idle':
        need(s.get('motion_phase') == 'IDLE' and not s.get('path'), '空闲状态不一致')
        return {k: s['joints'][k]['measured_deg'] for k in WRIST}
    p = s.get('path') or {}
    ev = p.get('events') or []
    need(s['motion_phase'] in ('AT_TARGET', 'OFFSET_WARNING') and not p.get('reason')
         and p.get('first') != ALIGN_FIRST and tuple(p.get('names', ())) == AXES
         and ev and len(ev) == p.get('written')
         and (len(ev) == p.get('count') or len(ev) == p.get('pause_at')),
         '上批未完成、已异常暂停或使用普通过渡，不能接入固定腕模式')
    hold = {k: s['joints'][k]['target_deg'] for k in WRIST}
    need(all(type(v) in (int,float) and math.isfinite(v) and
             s['joints'][k].get('commanded_deg') == v for k,v in hold.items())
         and all(e['commanded_deg'][4:] == [hold[k] for k in WRIST] for e in ev),
         '上一批腕部指令未保持恒定，不能切换轨迹模式')
    return hold


def held_pose(q, hold):
    return {**q, **hold} if hold is not None else q


def check_alignment_end(s, goal):
    """Require completed, measured alignment before joining the original path."""
    live(s)
    p = s.get('path') or {}
    n = p.get('count')
    events = p.get('events') or []
    hold = wrist_reference(s) if p.get('first') == HOLD_ALIGN_FIRST else None
    need(s['state'] == 'active' and s['owner'] == 'terminal'
         and s['motion_phase'] == 'AT_TARGET' and s['settled'] and s['within_tolerance']
         and s.get('segment_complete') is True and s.get('motion_observed') is True
         and s.get('tracking_joint_count') == len(AXES) and not s.get('moving')
         and p.get('first') in (ALIGN_FIRST, HOLD_ALIGN_FIRST) and tuple(p.get('names', ())) == AXES
         and type(n) is int and 1 <= n <= 10 and p.get('written') == n == len(events)
         and not p.get('reason') and p.get('pause_at') is None
         and all(e.get('row') == p['first']+i for i,e in enumerate(events)),
         '过渡尚未完整到位或已暂停，请检查 --state，不续播')
    need(goal == held_pose(rows()[0][1], hold)
         and events[-1].get('commanded_deg') == [goal[k] for k in AXES]
         and all(s['joints'][k].get(f) == goal[k] for k in AXES
                 for f in ('commanded_deg', 'target_deg'))
         and difference(measured(s), goal)[0] <= TOL,
         '过渡终点与内置 000 不一致或实测超出起点容差，不续播')


def anchor(s, prev):
    live(s)
    if s['state'] == 'idle':
        delta, k = difference(measured(s), prev)
        need(delta <= TOL, f'起点不匹配，{k} 相差 {delta:.3f}°。不会自动移到起点')
    else:
        if (s.get('path') or {}).get('first') in (ALIGN_FIRST, HOLD_ALIGN_FIRST):
            check_alignment_end(s, prev)
        need((s['motion_phase'] == 'AT_TARGET' and s['settled'] and s['within_tolerance'])
             or stable_offsets(s), f"上一批 {s['motion_phase']}，未达到续播条件，不追加")
        issues = follow_issues(s, stable_offsets(s))
        if issues:
            print(f'提示：以下关节响应未确认，仍继续续播 {issues}', flush=True)
        need(s['tracking_joint_count'] == 7 and all(
            s['joints'][k]['target_deg'] is not None and
            abs(s['joints'][k]['target_deg']-v) <= .00001
            for k,v in prev.items()), '请选择紧接上一批的起始行')
        if s.get('path'):
            need(s['path']['written'] > 0 and not s['path']['reason'], '上批未完成')


def key_pressed():
    if not select.select([sys.stdin], [], [], 0)[0]:
        return False
    if not sys.stdin.readline():
        raise Stop('输入终端已断开')
    return True


class Repreview(Stop):
    """The initial acquisition was rejected before a write. No consent transfers."""


def submit(call, s, prev, first, goals, seconds, out=None, *, reviewed=()):
    # Only retry a confirmed pre-write rejection while the same state remains.
    # No timeout, unknown result, written step or new owner is ever retried.
    deadline = time.monotonic() + 2
    blocked = None
    need(reviewed == stable_offsets(s), '上批偏差未经确认，未提交')
    offset_id = s['segment_id'] if reviewed else None
    def same(now):
        anchor(now, prev)
        need(stable_offsets(now) == reviewed, '复核期间到位状态已改变，未提交')
        for k in ('state', 'segment_id', 'owner'):
            need(now[k] == s[k], f'确认后 {k} 变化 {s[k]} → {now[k]}，停止本批')
        delta, axis = difference(measured(now), measured(s))
        need(delta <= .2, f'确认后 {axis} 实测变化 {delta:.5f}°，停止本批')
    while True:
        if blocked:
            time.sleep(.1)
        need(time.monotonic() < deadline, f'提交前等候超时 {blocked}')
        if key_pressed():
            raise Stop('已取消，未提交本批')
        cur = call('get_state')
        same(cur)
        if blocked and cur['lowstate_tick'] == blocked.get('tick'):
            continue
        if s['state'] == 'active' and not cur['ready_for_next']:
            blocked = cur.get('next_block') or {}
            need(blocked.get('code') == 'NOT_STILL', str(blocked))
            continue
        plan = call('prepare_step', first=first, points=goals,
                    previous=prev, duration_s=seconds)
        if plan.get('code') == 'NOT_STILL':
            blocked = plan
            continue
        need(plan.get('success') is True and plan.get('path_api') == 1
             and plan['first'] == first and plan['points'] == goals
             and plan['previous'] == prev and plan['seconds'] == seconds
             and plan['initial_takeover'] == (s['state'] == 'idle')
             and plan['offset_segment'] == offset_id and plan['hold_segment'] is None,
             '预览不匹配，未提交')
        same(plan['snapshot'])
        need(not key_pressed() and time.monotonic() < deadline, '取消或超时，未提交本批')
        token = plan['step_id']
        ack = {'confirm_offset': offset_id} if reviewed else {}
        result = call('commit_step', step_id=token, **ack)
        if result.get('code') == 'NOT_STILL':
            # A rejected acquisition can consume a segment ID before the first
            # DDS write. Never treat that ID as a successful write or silently
            # transfer the user's confirmation to another segment.
            if out is not None:
                log_record(out,kind='commit_rejected',first=first,segment=s['segment_id'],
                           writes=s.get('writes'),error=result)
            if s['state'] == 'idle':
                now = call('get_state')
                if now['segment_id'] != s['segment_id']:
                    print('接管被拒', result)
                    print('驱动段',s['segment_id'],'→',now['segment_id'],
                          '累计写入',s.get('writes'),'→',now.get('writes'),
                          '当前',now['state'],'owner',now['owner'])
                    if out is not None:
                        log_record(out,kind='after_rejection',first=first,state=now)
                    anchor(now,prev)
                    need(result.get('success') is False and not result.get('write_confirmed')
                         and plan.get('initial_takeover') is True
                         and now['state']=='idle' and now['owner'] is None
                         and now['segment_id']==s['segment_id']+1
                         and type(s.get('writes')) is int and s['writes']==now.get('writes')
                         and s['lowstate_tick'] < result['tick'] <= now['lowstate_tick']
                         and not now.get('path') and now.get('tracking_joint_count')==0
                         and difference(measured(now),measured(s))[0] <= .2,
                         '未能确认本次未写入，停止本批')
                    raise Repreview('本次未写入首帧，原确认已失效')
            blocked = result
            continue
        need(result.get('write_confirmed') is True and result['segment_id'] == s['segment_id']+1
             and result['protocol'] == 'rt/lowcmd', '首帧未确认。请检查状态，不要重发')
        return result, token


def log_record(out, **data):
    print(json.dumps(dict(time=time.time(), **data), allow_nan=False, ensure_ascii=False),
          file=out, flush=True)


def monitor(call, receipt, token, start, goals, out):
    seg = receipt['segment_id']
    last = 0
    pause = False
    settling = None
    deadline = time.monotonic() + receipt['span_s'] * 2 + 6
    while time.monotonic() < deadline:
        if not pause and key_pressed():
            pause = True
            print('已请求在下一路点暂停，驱动仍会保持。', flush=True)
        s = call('path_pulse', step_id=token, segment_id=seg, pause=pause)
        path = s.get('path')
        need(path and path['first'] == start and path['count'] == len(goals)
             and s['segment_id'] == seg and tuple(path['names']) == AXES, '批次已改变')
        phase = s['motion_phase']
        for event in path['events'][last:]:
            need(event['row'] == start+last, '回放行号异常')
            last += 1
            if event.get('warning'):
                print(f"[{event['row']:03}] 跟随告警",event['warning'],flush=True)
            j = max(range(7), key=event['error_deg'].__getitem__)
            print(f"[{event['row']:03}] 已写入，经过时最大偏差 {AXES[j]} "
                  f"{event['error_deg'][j]:.3f}°", flush=True)
        log_record(out, kind='sample', segment=seg, phase=phase, tick=s['lowstate_tick'],
                   elapsed=s['segment']['elapsed_s'], written=last, writes=s['writes'],
                   q=[s['joints'][k]['measured_deg'] for k in AXES],
                   cmd=[s['joints'][k]['commanded_deg'] for k in AXES],
                   warnings=[dict(row=e['row'], **e['warning']) for e in path['events']
                             if e.get('warning')],
                   reason=path['reason'] or s.get('tracking_fault') or s['last_error'])
        if phase not in ('INTERPOLATING', 'OBSERVING') or not s.get('feedback_fresh'):
            show(s)
            offset = stable_offsets(s)
            issues = follow_issues(s, offset)
            log_record(out, kind='result', state=s, stable_offsets=list(offset),
                       unconfirmed_follow=list(issues))
            live(s)
            need(((phase == 'AT_TARGET' and s['settled'] and s['within_tolerance']) or offset)
                 and not path['reason'] and last > 0,
                 f'批末未通过或轨迹已暂停，{phase}。不追加，不自动释放')
            need(last == len(goals) or (pause and path['pause_at'] == last), '未写完整批次')
            need(all(abs(s['joints'][k]['target_deg']-goals[last-1][k]) < .00001 for k in AXES),
                 '终点指令不符')
            if offset:
                print(f'已写至 {start+last-1:03}，本段结束。偏差只记录，驱动继续保持。')
                if issues:
                    print('提示：以下关节响应未确认，仍继续续播。', ', '.join(issues))
            else:
                print(f'已写至 {start+last-1:03}，批末实测到位。')
            return last, pause
        live(s)
        if phase == 'OBSERVING':
            settling = settling or time.monotonic()
            need(time.monotonic()-settling < 5., '批末仍未稳定')
        time.sleep(.10)
    raise Stop('等待超时，已停止心跳。检查驱动状态，不要重复发送')


def path_timing(state, start, goals, seconds):
    # Same Hermite derivative bound as ArmPath. State is read-only at preview.
    cfg = state or {}
    hz = cfg.get('path_control_hz', 50.)
    speed = cfg.get('path_speed_deg_s', min(math.degrees(.5), .2 * hz))
    peak = max(abs(q[k]-p[k]) for p,q in zip([start]+goals, goals) for k in AXES)
    dt = max(seconds, 3*peak/speed, 1./hz)
    if state is not None and cfg.get('no_follow_policy') != 'warn':
        print('驱动未声明新版路径策略，旧版仍可能拒绝稀疏路点、短时长或因 NO_FOLLOW 暂停。')
    label = '按驱动参数估算' if 'path_speed_deg_s' in cfg else '按默认参数估算'
    print(f'{label}每点 {dt:.3f} 秒，全批 {dt*len(goals):.3f} 秒，回车请求在下一点暂停。')
    return dt


def preview(table, first, end, seconds, *, offline_hold=False, hold=None):
    print(f'{first:03}–{end:03}  共 {end-first+1} 点，每点请求 {seconds:g} 秒。')
    if offline_hold:
        print('肩 Pitch / Roll / Yaw，肘。腕 Yaw / Pitch / Roll 保持新会话初始实测值。')
    for i in range(first,end+1):
        name,q = table[i]
        q = held_pose(q, hold)
        print(f'{i:03} {name}  ' + '  '.join(
            '    保持' if offline_hold and k in WRIST else f'{q[k]:8.3f}' for k in AXES))


def alignment(call, out=None, *, hold_wrist=False):
    """Preview with get_state only. A live run re-reads the pose and asks separately."""
    s = call('get_state')
    show(s)
    live(s)
    need(s['state'] == 'idle' and s['owner'] is None and s['motion_phase'] == 'IDLE'
         and not s.get('path'), '只允许从空闲状态过渡，请检查 --state')
    need('segment_complete' in s and 'tracking_limit_deg' in s and 'path_lag_limit_deg' in s,
         '驱动未报告完整的终端状态，请核对镜像版本')
    table = rows()
    hold = wrist_reference(s) if hold_wrist else None
    lead = HOLD_ALIGN_FIRST if hold_wrist else ALIGN_FIRST
    if hold is not None:
        print('固定腕模式，过渡与抬臂均保持腕部目标（度）', hold)
    prev, goal = measured(s), held_pose(table[0][1], hold)
    gap, axis = difference(prev, goal)
    print('过渡至内置 000，最大差值', axis, f'{gap:.5f}°')
    if gap <= TOL:
        print('实测已在 000 起点容差内，无需过渡。没有写入。')
        return
    need(gap <= ALIGN_MAX, f'超出短距离过渡范围 {ALIGN_MAX:g}°，请先核对姿态与环境')
    count = math.ceil(gap / ALIGN_STEP)
    need(1 <= count <= 10, '过渡超过一批，不提交')
    goals = [{k: round(prev[k] + (goal[k]-prev[k])*i/count, 5) for k in AXES}
             for i in range(1, count)] + [goal]
    for q in [prev] + goals:
        for k,x in q.items():
            lim = s['joints'][k]['limits_deg']
            need(lim['minimum'] <= x <= lim['maximum'], f'{k} 超出单轴范围')
    print('左臂绝对角度  肩 Pitch / Roll / Yaw，肘，腕 Yaw / Pitch / Roll')
    print(f'独立过渡 {count} 点，预计 {count*SECONDS:g} 秒。仅最后一点为 000，不发送 001。')
    for i,q in enumerate(goals):
        print(f'{lead+i}  ' + '  '.join(f'{q[k]:9.5f}' for k in AXES))
    k = 'left_shoulder_pitch'
    print(f'左肩 Pitch 实测 {prev[k]:.5f}° → 000 {goal[k]:.5f}°。'
          f'另行播放 001 时目标为 {table[1][1][k]:.5f}°，请核对方向。')
    if out is None:
        print('只读预览结束。未准备、未接管、未发送。')
        return
    print('首次接管全部 31 轴。仅限开发者模式、可靠悬挂、空载、净空、独占控制、急停可用、全程监护。')
    print('未检查碰撞、平衡和腕部联合限位。回车请求下一点暂停，退出仍可能保持，均非急停。')
    if input('只执行到 000 的过渡，输入 TAKEOVER 000 确认，回车取消 > ').strip() != 'TAKEOVER 000':
        print('已取消，未提交。')
        return
    log_record(out, kind='plan', purpose='align_000', first=lead, previous=prev, wrist_hold=hold,
               points=goals, seconds=SECONDS, axes=AXES, initial=prev,
               segment=s['segment_id'], writes=s.get('writes'))
    receipt, token = submit(call, s, prev, lead, goals, SECONDS, out)
    written, paused = monitor(call, receipt, token, lead, goals, out)
    need(not paused and written == count, '过渡暂停或跟随未确认。检查 --state，不续播')
    end = call('get_state')
    need(end.get('segment_id') == receipt['segment_id'], '过渡后驱动段已变化')
    check_alignment_end(end, goal)
    print('000 实测到位，驱动继续保持。尚未发送 001，首批须另行预览和确认。')


def session(call, table, groups, seconds, out, *, hold_wrist=False):
    hold = None
    previous_segment = None
    if hold_wrist:
        need(table == rows(), '固定腕模式只使用内置抬臂轨迹')
        print('固定腕空载验证。手掌的空间朝向仍会变化，请检查扫过区域和桌面净空。')
    print('左臂绝对角度顺序  肩俯仰  肩侧摆  肩偏航  肘  腕偏航  腕俯仰  腕侧摆')
    print('仅限开发者模式、可靠支撑、空载、全程监护。检查净空、腕部、控制独占和急停。')
    print('回车请求停在下一点，断连会暂停后续插值。驱动继续保持，均不代替急停。')
    for first,end in groups:
        if hold_wrist:
            need(1 <= first <= end <= LIFT_END, '固定腕抬臂只含 001–066')
        s = call('get_state')
        need(s.get('path_api') == 1, '请使用批量回放镜像，无单步回退')
        if s['state'] == 'idle' and not s['worker_running']:
            if input('输入 start 仅启动反馈线程，回车退出 > ').strip() != 'start':
                return
            call('start')
            time.sleep(.5)
            s = call('get_state')
        show(s)
        if hold_wrist:
            reference = wrist_reference(s)
            if hold is None:
                hold = reference
            else:
                need(s['state'] == 'active' and s['segment_id'] == previous_segment
                     and reference == hold, '批间控制权、驱动段或腕部目标变化，不续播')
            print('腕部保持目标（度）', hold)
        prev = held_pose(table[first-1][1], hold)
        goals = [held_pose(q, hold) for _,q in table[first:end+1]]
        anchor(s, prev)
        if s.get('path') and s['state'] == 'active':
            next_row = s['path']['first'] + s['path']['written']
            if s['path']['first'] in (ALIGN_FIRST, HOLD_ALIGN_FIRST):
                need(hold_wrist == (s['path']['first'] == HOLD_ALIGN_FIRST),
                     '过渡和正式播放的 --hold-wrist 选项必须一致')
                # anchor() verified all events and the measured pose at 000.
                need(first == 1 and table == rows(), '过渡后仅能从内置 001 开始')
                next_row = 1
            # An explicit second replay is allowed after a complete closed path.
            need(next_row == first or (first == 1 and next_row == len(table)
                 and table[0][1] == table[-1][1]), f'续播请从 {next_row:03} 开始')
        for q in [prev]+goals:
            for k,x in q.items():
                lim = s['joints'][k]['limits_deg']
                need(lim['minimum'] <= x <= lim['maximum'], f'{k} 超出范围')
        for attempt in range(2):
            preview(table, first,end,seconds, hold=hold)
            origin = measured(s) if s['state']=='idle' else prev
            path_timing(s, origin, goals, seconds)
            reviewed = stable_offsets(s)
            if reviewed:
                print('上批已结束。确认已核对各轴偏差、无接触或受阻、后续路径净空后才可继续。')
                for k in reviewed:
                    j = s['joints'][k]
                    print(f"{k} 目标 {j['target_deg']:.5f}° 实测 {j['measured_deg']:.5f}° "
                          f"偏差 {j['error_deg']:.5f}°")
                word = f"REVIEW {s['segment_id']} SEND {first:03}-{end:03}"
            else:
                word = ('TAKEOVER' if s['state']=='idle' else 'SEND') + f' {first:03}-{end:03}'
            print('首次接管全部 31 轴，其余关节保持。' if s['state']=='idle' else '延续原来的全身保持。')
            if input(f'确认本批请输入 {word}，回车退出 > ').strip()!=word:
                print('该批已取消。')
                return
            log_record(out,kind='plan',first=first,previous=prev,points=goals,seconds=seconds,wrist_hold=hold,
                       axes=AXES,initial=measured(s),segment=s['segment_id'],writes=s.get('writes'),
                   reviewed_offsets={k:s['joints'][k]['error_deg'] for k in reviewed})
            try:
                receipt, token = submit(call, s, prev, first, goals, seconds, out, reviewed=reviewed)
                break
            except Repreview as exc:
                print(exc)
                if hold_wrist:
                    print('固定腕接管被拒，未重发。请检查状态，重新预览时会读取新的保持目标。')
                    return
                if attempt:
                    print('再次接管被拒，已停止。请先解决原始提示的问题。')
                    return
                if input('已停止，未重发。排除异常后输入 preview 重新预览，回车退出 > ').strip()!='preview':
                    return
                fresh = call('get_state')
                anchor(fresh,prev)
                need(fresh['state']=='idle' and fresh['owner'] is None and not fresh.get('path')
                     and fresh['segment_id']==s['segment_id']+1 and fresh.get('writes')==s['writes']
                     and fresh['lowstate_tick']>s['lowstate_tick'],
                     '等待期间驱动状态已改变，停止本批')
                s = fresh
                show(s)
        print('已写入批次首帧，驱动段', receipt['segment_id'],
              '驱动计划时长',receipt['span_s'],'秒',flush=True)
        n,paused = monitor(call,receipt,token,first,goals,out)
        previous_segment = receipt['segment_id']
        if paused:
            if first+n < (LIFT_END+1 if hold_wrist else len(table)) and paused is True:
                print('继续时使用 --from', first+n)
            return


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--from',dest='first',type=int)
    parser.add_argument('--to',type=int)
    parser.add_argument('--batch',type=int)
    parser.add_argument('--seconds',type=float)
    parser.add_argument('--file')
    parser.add_argument('--hold-wrist', action='store_true',
                        help='固定腕部目标，保留肩三轴和肘，仅用于空载抬臂 001–066')
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--check', action='store_true')
    mode.add_argument('--state', action='store_true')
    mode.add_argument('--align-preview', action='store_true')
    mode.add_argument('--align', action='store_true')
    opt=parser.parse_args()
    if opt.hold_wrist:
        need(opt.file is None, '固定腕模式不与 --file 混用')
    if opt.align or opt.align_preview:
        need(all(x is None for x in (opt.first,opt.to,opt.batch,opt.seconds,opt.file)),
             '起点过渡是独立操作，不能与文件、区间、批量或时长参数混用')
    if opt.state or opt.align_preview:
        call=Link()
        try:
            if opt.align_preview:
                alignment(call, hold_wrist=opt.hold_wrist)
            else:
                show(call('get_state'))
        finally:
            call.close()
        return
    if opt.first is None:
        opt.first = 1
    if opt.batch is None:
        opt.batch = 10
    if opt.seconds is None:
        opt.seconds = SECONDS
    table,stops=read_table(opt.file)
    a=opt.first
    ceiling = LIFT_END if opt.hold_wrist else len(table)-1
    b=opt.to if opt.to is not None else min(a+opt.batch-1,ceiling)
    if opt.hold_wrist:
        need(1 <= a <= b <= LIFT_END, '固定腕空载抬臂范围为 001–066。后续抓取需重新规划。')
    need(1<=a<=b<len(table) and 1<=opt.batch<=10 and 0<opt.seconds<=60,
         '检查起止行、每批 1–10 点和每点请求时长须大于 0 且不超过 60 秒')
    groups=list(batches(a,b,opt.batch,stops))
    if opt.check:
        print('本地检查，未连接机器人。共',len(groups),'批')
        for first,end in groups:
            path_timing(None, table[first-1][1], [q for _,q in table[first:end+1]], opt.seconds)
            preview(table,first,end,opt.seconds,offline_hold=opt.hold_wrist)
        return
    need(sys.stdin.isatty() and sys.stdout.isatty(),'请使用交互终端')
    log=Path('adam_replay_'+time.strftime('%Y%m%d_%H%M%S')+'.jsonl')
    print('记录到',log.absolute())
    with log.open('x',encoding='utf8') as out:
        call=Link()
        try:
            if opt.align:
                alignment(call, out, hold_wrist=opt.hold_wrist)
            else:
                session(call,table,groups,opt.seconds,out,hold_wrist=opt.hold_wrist)
        finally:
            call.close()
            print('播放器退出不释放驱动。用 --state 查看，正常空载交接请在原终端使用 release。')


# Columns: index, phase and seven absolute joint angles in AXES order, degrees.
TABLE_SHA = '0d401c9c6cb6ffcba21df475509078a3282dc739396be43ab65ca8eef82b0824'
DATA = """000 仿真起点 -11.56049 -0.07571 0.08187 -9.14064 -0.24270 -0.00566 -0.15103
001 抬臂 -10.16434 0.12017 0.00852 -10.04538 -0.07051 -0.21486 -0.11372
002 抬臂 -8.74540 0.41636 -0.10239 -11.41341 0.18985 -0.53119 -0.05729
003 抬臂 -7.48452 0.72051 -0.21628 -12.81822 0.45720 -0.85603 0.00066
004 抬臂 -6.33131 1.02402 -0.32994 -14.22007 0.72400 -1.18018 0.05848
005 抬臂 -5.26257 1.32371 -0.44216 -15.60431 0.98744 -1.50025 0.11558
006 抬臂 -4.26076 1.61919 -0.55281 -16.96909 1.24718 -1.81583 0.17187
007 抬臂 -3.28026 1.92117 -0.66589 -18.36386 1.51263 -2.13834 0.22940
008 抬臂 -2.33683 2.22317 -0.77898 -19.75873 1.77810 -2.46088 0.28694
009 抬臂 -1.44345 2.51922 -0.88984 -21.12610 2.03833 -2.77705 0.34334
010 抬臂 -0.52634 2.83317 -1.00740 -22.57620 2.31430 -3.11236 0.40315
011 抬臂 0.32497 3.13367 -1.11993 -23.96415 2.57845 -3.43329 0.46040
012 抬臂 1.19016 3.44805 -1.23765 -25.41623 2.85481 -3.76906 0.52030
013 抬臂 1.97839 3.74244 -1.34789 -26.77593 3.11358 -4.08346 0.57638
014 抬臂 2.77353 4.04723 -1.46202 -28.18369 3.38150 -4.40898 0.63445
015 抬臂 3.57351 4.36196 -1.57988 -29.63740 3.65816 -4.74512 0.69441
016 抬臂 4.28699 4.64970 -1.68763 -30.96640 3.91109 -5.05242 0.74923
017 抬臂 5.00122 4.94456 -1.79804 -32.32830 4.17028 -5.36733 0.80540
018 抬臂 5.71475 5.24618 -1.91099 -33.72141 4.43541 -5.68946 0.86286
019 抬臂 6.42616 5.55416 -2.02631 -35.14390 4.70614 -6.01838 0.92154
020 抬臂 7.13405 5.86810 -2.14387 -36.59394 4.98210 -6.35367 0.98135
021 抬臂 7.83705 6.18758 -2.26351 -38.06958 5.26294 -6.69489 1.04222
022 抬臂 8.44709 6.47135 -2.36977 -39.38022 5.51238 -6.99794 1.09628
023 抬臂 9.05147 6.75873 -2.47738 -40.70758 5.76499 -7.30487 1.15103
024 抬臂 9.64932 7.04943 -2.58624 -42.05028 6.02053 -7.61534 1.20641
025 抬臂 10.23980 7.34315 -2.69623 -43.40691 6.27872 -7.92903 1.26237
026 抬臂 10.82209 7.63957 -2.80723 -44.77601 6.53928 -8.24561 1.31884
027 抬臂 11.39541 7.93838 -2.91912 -46.15615 6.80194 -8.56474 1.37577
028 抬臂 11.95900 8.23925 -3.03179 -47.54583 7.06642 -8.88607 1.43309
029 抬臂 12.51212 8.54187 -3.14511 -48.94356 7.33243 -9.20927 1.49074
030 抬臂 13.05407 8.84590 -3.25896 -50.34784 7.59969 -9.53398 1.54867
031 抬臂 13.58419 9.15103 -3.37322 -51.75715 7.86790 -9.85986 1.60680
032 抬臂 14.10184 9.45691 -3.48776 -53.16996 8.13678 -10.18654 1.66507
033 抬臂 14.60642 9.76322 -3.60246 -54.58475 8.40604 -10.51368 1.72343
034 抬臂 15.09736 10.06963 -3.71720 -55.99997 8.67538 -10.84092 1.78180
035 抬臂 15.57414 10.37579 -3.83185 -57.41410 8.94451 -11.16791 1.84013
036 抬臂 16.03626 10.68139 -3.94628 -58.82560 9.21314 -11.49429 1.89835
037 抬臂 16.48328 10.98609 -4.06038 -60.23294 9.48098 -11.81971 1.95640
038 抬臂 16.91479 11.28956 -4.17402 -61.63460 9.74774 -12.14381 2.01422
039 抬臂 17.33040 11.59147 -4.28707 -63.02906 10.01313 -12.46625 2.07174
040 抬臂 17.72979 11.89150 -4.39942 -64.41483 10.27686 -12.78669 2.12890
041 抬臂 18.11266 12.18932 -4.51095 -65.79042 10.53866 -13.10476 2.18564
042 抬臂 18.47875 12.48462 -4.62153 -67.15435 10.79824 -13.42014 2.24190
043 抬臂 18.82787 12.77708 -4.73105 -68.50519 11.05532 -13.73250 2.29761
044 抬臂 19.15982 13.06640 -4.83939 -69.84148 11.30964 -14.04149 2.35273
045 抬臂 19.47449 13.35227 -4.94643 -71.16185 11.56093 -14.34680 2.40720
046 抬臂 19.81284 13.67436 -5.06705 -72.64956 11.84406 -14.69080 2.46856
047 抬臂 20.12842 13.99113 -5.18566 -74.11264 12.12251 -15.02910 2.52891
048 抬臂 20.42124 14.30214 -5.30213 -75.54914 12.39590 -15.36127 2.58816
049 抬臂 20.69137 14.60699 -5.41628 -76.95717 12.66387 -15.68684 2.64624
050 抬臂 20.93893 14.90528 -5.52798 -78.33490 12.92607 -16.00542 2.70307
051 抬臂 21.16414 15.19662 -5.63708 -79.68056 13.18217 -16.31657 2.75857
052 抬臂 21.39110 15.51563 -5.75654 -81.15400 13.46259 -16.65728 2.81935
053 抬臂 21.59058 15.82490 -5.87235 -82.58245 13.73445 -16.98757 2.87827
054 抬臂 21.76314 16.12396 -5.98433 -83.96376 13.99733 -17.30697 2.93524
055 抬臂 21.90947 16.41238 -6.09234 -85.29592 14.25087 -17.61501 2.99019
056 抬臂 22.04221 16.71989 -6.20749 -86.71622 14.52117 -17.94342 3.04878
057 抬臂 22.14468 17.01326 -6.31735 -88.07128 14.77906 -18.25675 3.10467
058 抬臂 22.22401 17.31914 -6.43189 -89.48405 15.04793 -18.58343 3.16294
059 抬臂 22.27285 17.63213 -6.54909 -90.92970 15.32306 -18.91771 3.22257
060 抬臂 22.28448 17.94625 -6.66672 -92.38058 15.59919 -19.25319 3.28242
061 抬臂 22.25322 18.25499 -6.78233 -93.80655 15.87057 -19.58292 3.34124
062 抬臂 22.17504 18.55139 -6.89332 -95.17560 16.13113 -19.89948 3.39771
063 抬臂 22.02955 18.86012 -7.00893 -96.60154 16.40250 -20.22920 3.45652
064 抬臂 21.79259 19.16897 -7.12458 -98.02804 16.67399 -20.55905 3.51536
065 抬臂 21.40683 19.47459 -7.23903 -99.43968 16.94265 -20.88546 3.57359
066 抬臂 20.44318 19.77712 -7.35226 -100.83656 17.20865 -21.20849 3.63123
067 伸手 19.03931 19.68584 -7.22956 -99.65017 17.25034 -20.97816 3.61852
068 伸手 17.67813 19.59704 -7.11028 -98.49682 17.29079 -20.75423 3.60616
069 伸手 16.33255 19.50927 -6.99236 -97.35670 17.33078 -20.53287 3.59394
070 伸手 14.95117 19.41916 -6.87131 -96.18624 17.37183 -20.30562 3.58139
071 伸手 13.50887 19.32507 -6.74492 -94.96416 17.41469 -20.06834 3.56830
072 伸手 12.06175 19.23068 -6.61811 -93.73800 17.45769 -19.83028 3.55515
073 伸手 10.65829 19.13913 -6.49513 -92.54884 17.49940 -19.59940 3.54241
074 伸手 9.33849 19.05303 -6.37947 -91.43056 17.53862 -19.38228 3.53042
075 伸手 7.95854 18.96302 -6.25855 -90.26130 17.57963 -19.15526 3.51789
076 伸手 6.52663 18.86961 -6.13307 -89.04803 17.62218 -18.91970 3.50488
077 伸手 5.05149 18.77338 -6.00380 -87.79813 17.66602 -18.67702 3.49149
078 伸手 3.73248 18.68734 -5.88822 -86.68052 17.70522 -18.46003 3.47951
079 伸手 2.39373 18.60001 -5.77090 -85.54618 17.74500 -18.23980 3.46735
080 伸手 1.04175 18.51182 -5.65243 -84.40063 17.78518 -18.01738 3.45507
081 伸手 -0.31689 18.42320 -5.53337 -83.24944 17.82555 -17.79387 3.44273
082 伸手 -1.67552 18.33457 -5.41431 -82.09826 17.86593 -17.57036 3.43039
083 伸手 -3.02750 18.24638 -5.29584 -80.95270 17.90611 -17.34795 3.41811
084 伸手 -4.36625 18.15905 -5.17852 -79.81837 17.94589 -17.12771 3.40595
085 伸手 -5.68526 18.07301 -5.06294 -78.70076 17.98509 -16.91072 3.39397
086 伸手 -7.16040 17.97678 -4.93367 -77.45086 18.02893 -16.66805 3.38058
087 伸手 -8.59231 17.88337 -4.80819 -76.23758 18.07148 -16.43248 3.36757
088 伸手 -9.97226 17.79336 -4.68727 -75.06833 18.11249 -16.20547 3.35504
089 伸手 -11.29206 17.70726 -4.57161 -73.95005 18.15171 -15.98835 3.34305
090 伸手 -12.69552 17.61571 -4.44863 -72.76088 18.19341 -15.75746 3.33031
091 伸手 -14.14264 17.52132 -4.32182 -71.53473 18.23642 -15.51940 3.31716
092 伸手 -15.58494 17.42723 -4.19543 -70.31265 18.27928 -15.28213 3.30406
093 伸手 -16.96632 17.33712 -4.07438 -69.14218 18.32033 -15.05487 3.29152
094 伸手 -18.31190 17.24935 -3.95647 -68.00206 18.36032 -14.83351 3.27930
095 伸手 -19.67308 17.16055 -3.83718 -66.84871 18.40077 -14.60959 3.26694
096 伸手 -21.07327 17.06905 -3.71447 -65.66153 18.44226 -14.38000 3.25402
097 对齐 -21.45122 16.81164 -3.65497 -64.21459 18.28751 -15.39998 2.97252
098 对齐 -21.84236 16.56150 -3.58524 -62.76890 18.14217 -16.40638 2.69230
099 对齐 -22.24225 16.32153 -3.50673 -61.34162 18.00755 -17.38707 2.41668
100 对齐 -22.66521 16.08301 -3.41681 -59.88042 17.87849 -18.37837 2.13536
101 对齐 -23.07548 15.86508 -3.32368 -58.50487 17.76482 -19.30030 1.87113
102 对齐 -23.48945 15.65729 -3.22452 -57.15390 17.66032 -20.19552 1.61203
103 对齐 -23.94465 15.44155 -3.11014 -55.70668 17.55597 -21.14365 1.33476
104 对齐 -24.38219 15.24570 -2.99547 -54.34959 17.46502 -22.02288 1.07486
105 对齐 -24.84837 15.04842 -2.86875 -52.93670 17.37723 -22.92847 0.80422
106 对齐 -25.34015 14.85208 -2.73049 -51.47973 17.29384 -23.85215 0.52492
107 对齐 -25.85357 14.65901 -2.58164 -49.99190 17.21594 -24.78511 0.23931
108 对齐 -26.31675 14.49456 -2.44377 -48.67629 17.15299 -25.60165 -0.01372
109 对齐 -26.78887 14.33581 -2.30004 -47.35914 17.09538 -26.41146 -0.26763
110 对齐 -27.33366 14.16311 -2.13052 -45.86692 17.03650 -27.31983 -0.55613
111 对齐 -27.87671 14.00146 -1.95794 -44.40661 16.98526 -28.19966 -0.83950
112 对齐 -28.40952 13.85245 -1.78542 -42.99817 16.94164 -29.03995 -1.11392
113 对齐 -28.98522 13.70151 -1.59573 -41.50140 16.90132 -29.92422 -1.40689
114 对齐 -29.52294 13.56955 -1.41566 -40.12532 16.86963 -30.72939 -1.67763
115 对齐 -30.10951 13.43514 -1.21625 -38.64698 16.84118 -31.58617 -1.97015
116 对齐 -30.71210 13.30689 -1.00837 -37.15119 16.81809 -32.44461 -2.26800
117 对齐 -31.31147 13.18856 -0.79879 -35.68458 16.80077 -33.27834 -2.56196
118 对齐 -31.48822 13.28094 -1.18869 -35.27105 17.13575 -33.55507 -2.46240
119 靠近 -31.44278 13.24809 -1.70108 -35.44177 17.30099 -33.52843 -2.04892
120 靠近 -31.09993 12.48935 -2.23756 -36.53614 16.52508 -33.04585 -0.73306
121 靠近 -30.81349 11.69549 -2.77359 -37.53289 15.71859 -32.58728 0.59019
122 靠近 -30.57559 10.82800 -3.33235 -38.46649 14.84500 -32.13460 1.98033
123 靠近 -30.40018 9.90815 -3.89629 -39.29564 13.92882 -31.70453 3.39743
124 靠近 -30.29728 8.99890 -4.42654 -39.96654 13.03457 -31.32577 4.74668
125 靠近 -30.25827 8.04004 -4.95781 -40.52640 12.10474 -30.97273 6.12001
126 靠近 -30.28662 7.06135 -5.47151 -40.95241 11.17053 -30.65868 7.47492
127 靠近 -30.37804 6.09439 -5.95133 -41.23785 10.26295 -30.39224 8.77222
128 靠近 -30.53964 5.07231 -6.42883 -41.40087 9.32096 -30.15642 10.10376
129 靠近 -30.78478 3.97403 -6.90790 -41.42423 8.32931 -29.95437 11.49442
130 靠近 -31.10039 2.88092 -7.34922 -41.29669 7.36419 -29.80567 12.84240
131 靠近 -31.51872 1.70681 -7.78246 -40.99490 6.35287 -29.70495 14.25539
132 提起 -31.02064 1.88354 -8.17649 -42.31885 6.50858 -28.88800 14.44985
133 提起 -30.50227 2.01035 -8.39245 -43.69031 6.53398 -28.02796 14.55951
134 提起 -30.00714 2.13700 -8.59894 -45.02483 6.56190 -27.18344 14.66685
135 提起 -29.48692 2.27634 -8.81612 -46.45543 6.59543 -26.26944 14.78271
136 提起 -28.97461 2.42026 -9.03019 -47.89537 6.63299 -25.34013 14.90026
137 提起 -28.49416 2.56166 -9.23109 -49.27636 6.67264 -24.43988 15.01399
138 提起 -27.99894 2.71436 -9.43827 -50.73373 6.71838 -23.48006 15.13517
139 提起 -27.56010 2.85605 -9.62192 -52.05702 6.76345 -22.59957 15.24633
140 提起 -27.12160 3.00411 -9.80543 -53.41234 6.81318 -21.68862 15.36138
141 提起 -26.68826 3.15736 -9.98675 -54.78789 6.86743 -20.75429 15.47948
142 提起 -26.26430 3.31456 -10.16405 -56.17249 6.92597 -19.80355 15.59982
143 提起 -25.85344 3.47445 -10.33572 -57.55559 6.98847 -18.84318 15.72159
144 提起 -25.45883 3.63576 -10.50040 -58.92734 7.05455 -17.87981 15.84399
145 提起 -25.08305 3.79724 -10.65696 -60.27859 7.12373 -16.91983 15.96627
146 提起 -24.72815 3.95765 -10.80452 -61.60096 7.19547 -15.96939 16.08765
147 提起 -24.35003 4.13815 -10.96129 -63.06710 7.27984 -14.90243 16.22435
148 提起 -24.00263 4.31400 -11.10482 -64.47530 7.36582 -13.86402 16.35787
149 提起 -23.68666 4.48364 -11.23482 -65.81654 7.45238 -12.86205 16.48718
150 提起 -23.36880 4.66529 -11.36491 -67.23567 7.54910 -11.78753 16.62641
151 提起 -23.08994 4.83547 -11.47833 -68.55073 7.64364 -10.77802 16.75777
152 提起 -22.82391 5.00926 -11.58574 -69.88071 7.74425 -9.74296 16.89303
153 提起 -22.56136 5.19432 -11.69074 -71.28401 7.85609 -8.63471 17.03855
154 提起 -22.32521 5.37541 -11.78406 -72.64580 7.97046 -7.54262 17.18266
155 提起 -22.10681 5.55910 -11.86907 -74.01723 8.09174 -6.42534 17.33086
156 提起 -21.90812 5.74475 -11.94489 -75.39460 8.22005 -5.28454 17.48301
157 放低 -22.10681 5.55910 -11.86907 -74.01723 8.09174 -6.42534 17.33086
158 放低 -22.32521 5.37541 -11.78406 -72.64580 7.97046 -7.54262 17.18266
159 放低 -22.56136 5.19432 -11.69074 -71.28401 7.85609 -8.63471 17.03855
160 放低 -22.82391 5.00926 -11.58574 -69.88071 7.74425 -9.74296 16.89303
161 放低 -23.08994 4.83547 -11.47833 -68.55073 7.64364 -10.77802 16.75777
162 放低 -23.36880 4.66529 -11.36491 -67.23567 7.54910 -11.78753 16.62641
163 放低 -23.68666 4.48364 -11.23482 -65.81654 7.45238 -12.86205 16.48718
164 放低 -24.00263 4.31400 -11.10482 -64.47530 7.36582 -13.86402 16.35787
165 放低 -24.35003 4.13815 -10.96129 -63.06710 7.27984 -14.90243 16.22435
166 放低 -24.72815 3.95765 -10.80452 -61.60096 7.19547 -15.96939 16.08765
167 放低 -25.08305 3.79724 -10.65696 -60.27859 7.12373 -16.91983 15.96627
168 放低 -25.45883 3.63576 -10.50040 -58.92734 7.05455 -17.87981 15.84399
169 放低 -25.85344 3.47445 -10.33572 -57.55559 6.98847 -18.84318 15.72159
170 放低 -26.26430 3.31456 -10.16405 -56.17249 6.92597 -19.80355 15.59982
171 放低 -26.68826 3.15736 -9.98675 -54.78789 6.86743 -20.75429 15.47948
172 放低 -27.12160 3.00411 -9.80543 -53.41234 6.81318 -21.68862 15.36138
173 放低 -27.56010 2.85605 -9.62192 -52.05702 6.76345 -22.59957 15.24633
174 放低 -27.99894 2.71436 -9.43827 -50.73373 6.71838 -23.48006 15.13517
175 放低 -28.49416 2.56166 -9.23109 -49.27636 6.67264 -24.43988 15.01399
176 放低 -28.97461 2.42026 -9.03019 -47.89537 6.63299 -25.34013 14.90026
177 放低 -29.48692 2.27634 -8.81612 -46.45543 6.59543 -26.26944 14.78271
178 放低 -30.00714 2.13700 -8.59894 -45.02483 6.56190 -27.18344 14.66685
179 放低 -30.50227 2.01035 -8.39245 -43.69031 6.53398 -28.02796 14.55951
180 放低 -31.02064 1.88354 -8.17649 -42.31885 6.50858 -28.88800 14.44985
181 放低 -31.53759 1.76255 -7.96138 -40.97515 6.48684 -29.72318 14.34297
182 移开 -31.13882 2.76256 -7.39485 -41.27401 7.26102 -29.79272 12.98640
183 移开 -30.80636 3.89063 -6.94283 -41.41975 8.25489 -29.94119 11.59848
184 移开 -30.55847 4.97468 -6.47286 -41.40923 9.23193 -30.13631 10.22900
185 移开 -30.39166 5.98907 -6.00195 -41.26112 10.16504 -30.36578 8.91125
186 移开 -30.29382 6.95275 -5.52677 -40.99104 11.06782 -30.62661 7.62259
187 移开 -30.25810 7.93171 -5.01608 -40.58061 12.00058 -30.93571 6.27221
188 移开 -30.28965 8.89429 -4.48588 -40.03478 12.93245 -31.28499 4.89888
189 移开 -30.38588 9.81043 -3.95454 -39.37460 13.83215 -31.66168 3.54479
190 移开 -30.55577 10.74117 -3.38682 -38.55160 14.75805 -32.09188 2.11651
191 移开 -30.79094 11.62368 -2.82089 -37.61613 15.64595 -32.54796 0.70740
192 移开 -31.07916 12.43775 -2.27316 -36.60536 16.47247 -33.01466 -0.64545
193 移开 -31.43420 13.23090 -1.71348 -35.46822 17.28335 -33.51698 -2.01853
194 移开 -31.48901 13.28260 -1.20086 -35.26996 17.14315 -33.55709 -2.45592
195 避让 -31.42941 13.16749 -0.76143 -35.39849 16.80115 -33.44047 -2.61785
196 避让 -30.85061 13.27875 -0.96018 -36.81044 16.81361 -32.63901 -2.33613
197 避让 -30.29950 13.39366 -1.15103 -38.17296 16.83326 -31.85912 -2.06433
198 避让 -29.74629 13.51722 -1.34009 -39.55969 16.85807 -31.05820 -1.78934
199 避让 -29.22968 13.64045 -1.51420 -40.87324 16.88623 -30.29269 -1.53031
200 避让 -28.66922 13.78309 -1.70025 -42.31986 16.92261 -29.44179 -1.24651
201 避让 -28.14496 13.92529 -1.87146 -43.69462 16.96251 -28.62545 -0.97808
202 避让 -27.60591 14.08080 -2.04442 -45.13155 17.00992 -27.76399 -0.69869
203 避让 -27.12914 14.22667 -2.19460 -46.42379 17.05770 -26.98195 -0.44835
204 避让 -26.65332 14.38051 -2.34162 -47.73496 17.11127 -26.18117 -0.19512
205 避让 -26.18332 14.54103 -2.48382 -49.05283 17.17045 -25.36875 0.05875
206 避让 -25.72344 14.70685 -2.61978 -50.36597 17.23485 -24.55150 0.31117
207 避让 -25.27740 14.87649 -2.74838 -51.66382 17.30398 -23.73600 0.56023
208 避让 -24.78863 15.07308 -2.88523 -53.11597 17.38799 -22.81410 0.83857
209 避让 -24.32587 15.27031 -3.01047 -54.52251 17.47625 -21.91137 1.10797
210 避让 -23.89209 15.46582 -3.12361 -55.87186 17.56749 -21.03599 1.36639
211 避让 -23.44138 15.68083 -3.23628 -57.30897 17.67196 -20.09326 1.64176
212 避让 -23.03208 15.88755 -3.33379 -58.64856 17.77635 -19.20449 1.89871
213 避让 -22.62708 16.10391 -3.42518 -60.01027 17.88961 -18.29078 2.16033
214 避让 -22.21039 16.34011 -3.51323 -61.45364 18.01780 -17.31055 2.43828
215 避让 -21.81754 16.57690 -3.58989 -62.85912 18.15097 -16.34397 2.70975
216 避让 -21.43515 16.82228 -3.65767 -64.27516 18.29380 -15.35753 2.98428
217 避让 -21.07417 17.06885 -3.71438 -65.66009 18.44218 -14.38050 3.25385
218 收臂 -19.67308 17.16055 -3.83718 -66.84871 18.40077 -14.60959 3.26694
219 收臂 -18.31190 17.24935 -3.95647 -68.00206 18.36032 -14.83351 3.27930
220 收臂 -16.96632 17.33712 -4.07438 -69.14218 18.32033 -15.05487 3.29152
221 收臂 -15.58494 17.42723 -4.19543 -70.31265 18.27928 -15.28213 3.30406
222 收臂 -14.14264 17.52132 -4.32182 -71.53473 18.23642 -15.51940 3.31716
223 收臂 -12.69552 17.61571 -4.44863 -72.76088 18.19341 -15.75746 3.33031
224 收臂 -11.29206 17.70726 -4.57161 -73.95005 18.15171 -15.98835 3.34305
225 收臂 -9.97226 17.79336 -4.68727 -75.06833 18.11249 -16.20547 3.35504
226 收臂 -8.59231 17.88337 -4.80819 -76.23758 18.07148 -16.43248 3.36757
227 收臂 -7.16040 17.97678 -4.93367 -77.45086 18.02893 -16.66805 3.38058
228 收臂 -5.68526 18.07301 -5.06294 -78.70076 17.98509 -16.91072 3.39397
229 收臂 -4.36625 18.15905 -5.17852 -79.81837 17.94589 -17.12771 3.40595
230 收臂 -3.02750 18.24638 -5.29584 -80.95270 17.90611 -17.34795 3.41811
231 收臂 -1.67552 18.33457 -5.41431 -82.09826 17.86593 -17.57036 3.43039
232 收臂 -0.31689 18.42320 -5.53337 -83.24944 17.82555 -17.79387 3.44273
233 收臂 1.04175 18.51182 -5.65243 -84.40063 17.78518 -18.01738 3.45507
234 收臂 2.39373 18.60001 -5.77090 -85.54618 17.74500 -18.23980 3.46735
235 收臂 3.73248 18.68734 -5.88822 -86.68052 17.70522 -18.46003 3.47951
236 收臂 5.05149 18.77338 -6.00380 -87.79813 17.66602 -18.67702 3.49149
237 收臂 6.52663 18.86961 -6.13307 -89.04803 17.62218 -18.91970 3.50488
238 收臂 7.95854 18.96302 -6.25855 -90.26130 17.57963 -19.15526 3.51789
239 收臂 9.33849 19.05303 -6.37947 -91.43056 17.53862 -19.38228 3.53042
240 收臂 10.65829 19.13913 -6.49513 -92.54884 17.49940 -19.59940 3.54241
241 收臂 12.06175 19.23068 -6.61811 -93.73800 17.45769 -19.83028 3.55515
242 收臂 13.50887 19.32507 -6.74492 -94.96416 17.41469 -20.06834 3.56830
243 收臂 14.95117 19.41916 -6.87131 -96.18624 17.37183 -20.30562 3.58139
244 收臂 16.33255 19.50927 -6.99236 -97.35670 17.33078 -20.53287 3.59394
245 收臂 17.67813 19.59704 -7.11028 -98.49682 17.29079 -20.75423 3.60616
246 收臂 19.03931 19.68584 -7.22956 -99.65017 17.25034 -20.97816 3.61852
247 收臂 20.44118 19.77711 -7.35222 -100.83615 17.20870 -21.20842 3.63123
248 回位 21.40683 19.47459 -7.23903 -99.43968 16.94265 -20.88546 3.57359
249 回位 21.79259 19.16897 -7.12458 -98.02804 16.67399 -20.55905 3.51536
250 回位 22.02955 18.86012 -7.00893 -96.60154 16.40250 -20.22920 3.45652
251 回位 22.17504 18.55139 -6.89332 -95.17560 16.13113 -19.89948 3.39771
252 回位 22.25322 18.25499 -6.78233 -93.80655 15.87057 -19.58292 3.34124
253 回位 22.28448 17.94625 -6.66672 -92.38058 15.59919 -19.25319 3.28242
254 回位 22.27285 17.63213 -6.54909 -90.92970 15.32306 -18.91771 3.22257
255 回位 22.22401 17.31914 -6.43189 -89.48405 15.04793 -18.58343 3.16294
256 回位 22.14468 17.01326 -6.31735 -88.07128 14.77906 -18.25675 3.10467
257 回位 22.04221 16.71989 -6.20749 -86.71622 14.52117 -17.94342 3.04878
258 回位 21.90947 16.41238 -6.09234 -85.29592 14.25087 -17.61501 2.99019
259 回位 21.76314 16.12396 -5.98433 -83.96376 13.99733 -17.30697 2.93524
260 回位 21.59058 15.82490 -5.87235 -82.58245 13.73445 -16.98757 2.87827
261 回位 21.39110 15.51563 -5.75654 -81.15400 13.46259 -16.65728 2.81935
262 回位 21.16414 15.19662 -5.63708 -79.68056 13.18217 -16.31657 2.75857
263 回位 20.93893 14.90528 -5.52798 -78.33490 12.92607 -16.00542 2.70307
264 回位 20.69137 14.60699 -5.41628 -76.95717 12.66387 -15.68684 2.64624
265 回位 20.42124 14.30214 -5.30213 -75.54914 12.39590 -15.36127 2.58816
266 回位 20.12842 13.99113 -5.18566 -74.11264 12.12251 -15.02910 2.52891
267 回位 19.81284 13.67436 -5.06705 -72.64956 11.84406 -14.69080 2.46856
268 回位 19.47449 13.35227 -4.94643 -71.16185 11.56093 -14.34680 2.40720
269 回位 19.15982 13.06640 -4.83939 -69.84148 11.30964 -14.04149 2.35273
270 回位 18.82787 12.77708 -4.73105 -68.50519 11.05532 -13.73250 2.29761
271 回位 18.47875 12.48462 -4.62153 -67.15435 10.79824 -13.42014 2.24190
272 回位 18.11266 12.18932 -4.51095 -65.79042 10.53866 -13.10476 2.18564
273 回位 17.72979 11.89150 -4.39942 -64.41483 10.27686 -12.78669 2.12890
274 回位 17.33040 11.59147 -4.28707 -63.02906 10.01313 -12.46625 2.07174
275 回位 16.91479 11.28956 -4.17402 -61.63460 9.74774 -12.14381 2.01422
276 回位 16.48328 10.98609 -4.06038 -60.23294 9.48098 -11.81971 1.95640
277 回位 16.03626 10.68139 -3.94628 -58.82560 9.21314 -11.49429 1.89835
278 回位 15.57414 10.37579 -3.83185 -57.41410 8.94451 -11.16791 1.84013
279 回位 15.09736 10.06963 -3.71720 -55.99997 8.67538 -10.84092 1.78180
280 回位 14.60642 9.76322 -3.60246 -54.58475 8.40604 -10.51368 1.72343
281 回位 14.10184 9.45691 -3.48776 -53.16996 8.13678 -10.18654 1.66507
282 回位 13.58419 9.15103 -3.37322 -51.75715 7.86790 -9.85986 1.60680
283 回位 13.05407 8.84590 -3.25896 -50.34784 7.59969 -9.53398 1.54867
284 回位 12.51212 8.54187 -3.14511 -48.94356 7.33243 -9.20927 1.49074
285 回位 11.95900 8.23925 -3.03179 -47.54583 7.06642 -8.88607 1.43309
286 回位 11.39541 7.93838 -2.91912 -46.15615 6.80194 -8.56474 1.37577
287 回位 10.82209 7.63957 -2.80723 -44.77601 6.53928 -8.24561 1.31884
288 回位 10.23980 7.34315 -2.69623 -43.40691 6.27872 -7.92903 1.26237
289 回位 9.64932 7.04943 -2.58624 -42.05028 6.02053 -7.61534 1.20641
290 回位 9.05147 6.75873 -2.47738 -40.70758 5.76499 -7.30487 1.15103
291 回位 8.44709 6.47135 -2.36977 -39.38022 5.51238 -6.99794 1.09628
292 回位 7.83705 6.18758 -2.26351 -38.06958 5.26294 -6.69489 1.04222
293 回位 7.13405 5.86810 -2.14387 -36.59394 4.98210 -6.35367 0.98135
294 回位 6.42616 5.55416 -2.02631 -35.14390 4.70614 -6.01838 0.92154
295 回位 5.71475 5.24618 -1.91099 -33.72141 4.43541 -5.68946 0.86286
296 回位 5.00122 4.94456 -1.79804 -32.32830 4.17028 -5.36733 0.80540
297 回位 4.28699 4.64970 -1.68763 -30.96640 3.91109 -5.05242 0.74923
298 回位 3.57351 4.36196 -1.57988 -29.63740 3.65816 -4.74512 0.69441
299 回位 2.77353 4.04723 -1.46202 -28.18369 3.38150 -4.40898 0.63445
300 回位 1.97839 3.74244 -1.34789 -26.77593 3.11358 -4.08346 0.57638
301 回位 1.19016 3.44805 -1.23765 -25.41623 2.85481 -3.76906 0.52030
302 回位 0.32497 3.13367 -1.11993 -23.96415 2.57845 -3.43329 0.46040
303 回位 -0.52634 2.83317 -1.00740 -22.57620 2.31430 -3.11236 0.40315
304 回位 -1.44345 2.51922 -0.88984 -21.12610 2.03833 -2.77705 0.34334
305 回位 -2.33683 2.22317 -0.77898 -19.75873 1.77810 -2.46088 0.28694
306 回位 -3.28026 1.92117 -0.66589 -18.36386 1.51263 -2.13834 0.22940
307 回位 -4.26076 1.61919 -0.55281 -16.96909 1.24718 -1.81583 0.17187
308 回位 -5.26257 1.32371 -0.44216 -15.60431 0.98744 -1.50025 0.11558
309 回位 -6.33131 1.02402 -0.32994 -14.22007 0.72400 -1.18018 0.05848
310 回位 -7.48452 0.72051 -0.21628 -12.81822 0.45720 -0.85603 0.00066
311 回位 -8.74540 0.41636 -0.10239 -11.41341 0.18985 -0.53119 -0.05729
312 回位 -10.16434 0.12017 0.00852 -10.04538 -0.07051 -0.21486 -0.11372
313 回位 -11.56049 -0.07571 0.08187 -9.14064 -0.24270 -0.00566 -0.15103"""

if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        sys.exit('\n已中断本地排段。请核实当前动作和控制权。')
    except Exception as exc:
        sys.exit(f'\n停止排段，{exc}。如有写入请求未确认，请先执行 python3 adam_player_v3.py --state，不要重发。')
