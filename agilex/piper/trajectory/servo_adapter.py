"""Offline PiPER 2d2b249 frame preparation. No publisher or hardware access."""
import json
import math
from uuid import uuid4

from common.control import parse_descriptor, SCHEMA

NAMES = tuple(f'joint{i}' for i in range(1, 7))
PERIOD = 50
STEP = math.radians(.1)
TTL = 150  # shorter than the 250 ms receiver watchdog
TOPIC = '/piper_ik_trajectory/right/command'


def contract(info):
    raw = info.get('control_interface')
    if not isinstance(raw, dict):
        raise ValueError('missing_servo_descriptor')
    d = parse_descriptor(raw)
    if (raw.get('control_interface')!=SCHEMA or d.mode != 'joint_position' or d.dof != 6 or d.joint_names != NAMES
            or d.units != {'angle':'rad','linear':'m','time':'s'} or 'groups' in raw
            or d.max_command_ttl_ms is not None or d.max_velocity is not None
            or (d.max_hz,d.expected_hz,d.watchdog_ms,d.max_obs_age_ms) != (20,20,250,300)
            or not d.max_delta_per_step or any(abs(x-STEP)>1e-12 for x in d.max_delta_per_step)):
        raise ValueError('unsupported_servo_descriptor')
    return d


def six(values):
    if not isinstance(values,(list,tuple)) or len(values)!=6 or not all(
            type(v) in (float,int) and math.isfinite(v) for v in values):
        raise ValueError('invalid_six_axis_vector')
    return tuple(values)


def delta(a,b):
    return max(abs(x-y) for x,y in zip(a,b))


def schedule(path):
    """Retain each IK knot. Allocate whole 50 ms slots per segment."""
    if len(path)<2 or any(type(p['ms']) is not int or p['ms']!=40*i for i,p in enumerate(path)):
        raise ValueError('expected_40ms_ik_path')
    q = [tuple(map(math.radians,six(p['joints_deg']))) for p in path]
    duration = path[-1]['ms']
    changes = [delta(a,b) for a,b in zip(q,q[1:])]
    # Leave 20% of each nominal step for feedback error. This is a timing
    # proposal only, not an acceleration- or jerk-qualified motion plan.
    slots = [max(1,math.ceil(change/(.8*STEP))) for change in changes]
    count = sum(slots)
    if count > 12000:
        raise ValueError('servo_plan_too_long')
    frames = [q[0]]
    for start,end,n in zip(q,q[1:],slots):
        for i in range(1,n):
            frames.append(tuple(a+(b-a)*i/n for a,b in zip(start,end)))
        frames.append(end)
    return frames, dict(profile='2d2b249',period_ms=PERIOD,frames=len(frames),
                        requested_ms=duration,proposed_ms=count*PERIOD,
                        minimum_ms_at_step_limit=math.ceil(sum(changes)*PERIOD/STEP),
                        requested_peak_joint_deg_s=round(math.degrees(max(changes))/.04,3),
                        requested_peak_step_deg_at_20hz=round(math.degrees(max(changes))*PERIOD/40,3),
                        step_limit_deg=round(math.degrees(STEP),3),
                        retimed=count*PERIOD!=duration,
                        peak_step_deg=round(math.degrees(max(delta(a,b) for a,b in zip(frames,frames[1:]))),6))


class Session:
    """One-way serializer. Caller supplies live info and feedback for each frame.
    No transport. A failed session cannot resume or catch up with a burst.
    """
    def __init__(self,path,info,accepted_ms,*,input_topic=TOPIC):
        self.input_topic = input_topic
        self.d = contract(info)
        frames,report = schedule(path)
        self.frames = tuple(frames)
        if type(accepted_ms) is not int or accepted_ms != report['proposed_ms']:
            raise ValueError('duration_not_accepted')
        for row in self.frames:
            self.check_bounds(row)
        self.source = 'piper_ik_'+uuid4().hex
        self.index = 0
        self.last = self.observed = None
        self.closed = False

    def check_bounds(self,values):
        if any(not lo<=v<=hi for lo,v,hi in zip(self.d.lower,values,self.d.upper)):
            raise ValueError('servo_limit')

    def cancel(self):
        self.closed = True

    def encode(self,info,state,now_ms):
        if self.closed:
            raise ValueError('session_closed')
        self.closed = True
        if (contract(info)!=self.d or info.get('input')!=self.input_topic
                or info.get('state')!=('armed' if self.index==0 else 'streaming')
                or type(info.get('applied_frames')) is not int or info['applied_frames']!=self.index
                or any(info.get(k) for k in ('last_rejection','last_drop','hold_error','previous_hold_error'))):
            raise ValueError('servo_not_ready')
        stamp = state.get('stamp_ms')
        if (state.get('schema')!=SCHEMA or state.get('kind')!='joint_state'
                or state.get('dof')!=6 or state.get('joint_names')!=list(NAMES)):
            raise ValueError('invalid_joint_state')
        if (type(now_ms) is not int or type(stamp) is not int or not 0<=now_ms-stamp<100
                or self.last is not None and (stamp<=self.observed or not PERIOD<=now_ms-self.last<TTL)):
            raise ValueError('feedback_or_timing_invalid')
        actual = six(state.get('values'))
        self.check_bounds(actual)
        target = self.frames[self.index]
        if (delta(actual,target)>STEP or self.index and
                (delta(actual,self.frames[self.index-1])>STEP or delta(target,self.frames[self.index-1])>STEP)):
            raise ValueError('tracking_or_step_limit')
        payload = json.dumps(dict(schema=SCHEMA,mode='joint_position',dof=6,
                                  values=target,source=self.source,seq=self.index+1,
                                  ttl_ms=TTL,stamp_ms=now_ms,obs_stamp_ms=stamp),
                             allow_nan=False,separators=(',',':'))
        self.last,self.observed = now_ms,stamp
        self.index += 1
        self.closed = self.index==len(self.frames)
        return payload
