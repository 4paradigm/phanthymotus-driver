"""Trajectory preview and supervised execution using the shared PiPER runtime."""
import json
import math
import time

from common.vendor_runtime import action_schema, tool
from . import arm, collision, servo_adapter
from .path import plan, FIELDS
from .executor import sampled_envelope

NAME = 'piper_trajectory'
CARD_DEFAULTS = {'width_mm': 100, 'height_mm': 150, 'duration_s': 10}


def numeric(x):
    return type(x) in (int, float) and math.isfinite(x)


def validate(s, binding):
    if s.get('connected') is not True:
        raise ValueError('driver_disconnected')
    if not binding or binding != s.get('can_interface'):
        raise ValueError('target_interface_unverified')
    stamp = s.get('feedback_time')
    if s.get('fresh') is not True or not numeric(stamp) or abs(time.time()-stamp) > .5:
        raise ValueError('stale_feedback')
    if s.get('busy') is not False or s.get('active_action') or s.get('active_card'):
        raise ValueError('driver_busy_or_unknown')
    f = s.get('faults') or {}
    if f.get('error_code') != 0 or f.get('motor_faults') != [] or not f.get('arm_status','').startswith('NORMAL'):
        raise ValueError('fault_or_unknown')
    q, limits = s.get('joints_deg'), s.get('joint_limits_deg')
    if not isinstance(q,list) or len(q)!=6 or not all(map(numeric,q)):
        raise ValueError('invalid_joints')
    if not isinstance(limits,list) or len(limits)!=6 or not all(
            isinstance(p,list) and len(p)==2 and all(map(numeric,p)) and p[0]<p[1] for p in limits):
        raise ValueError('invalid_limits')
    return tuple(map(math.radians,q)), limits


def solve_pose(goal, attitude, q):
    # Keep the measured orientation instead of the simulator's global home pose.
    for _ in range(10):
        frames = arm.fk(q)
        pos = arm.tip(frames[-1])
        rotation = frames[-1][1]
        delta = arm.sub(goal,pos)
        if math.dist(goal,pos)<.005 and max(map(math.dist,rotation,attitude))<1e-5:
            return q
        dr = [arm.cross(a,b) for a,b in zip(rotation,attitude)]
        error = delta + tuple(sum(row)/2 for row in zip(*dr))
        cols = [arm.cross(r[2],arm.sub(pos,p))+r[2] for p,r in frames[1:]]
        dq = arm.solve([list(row) for row in zip(*cols,error)])
        if max(map(abs,dq)) > .2:
            raise ValueError('ik_discontinuity')
        q = tuple(a+b for a,b in zip(q,dq))
    raise ValueError('ik_no_convergence')


def preview(q, bounds, **params):
    offsets = plan(**params)
    frame = arm.fk(q)[-1]
    center = arm.tip(frame)
    path = []
    minimum = math.inf
    previous = q
    for ms in range(0,len(offsets),40):
        goal = arm.add(center,offsets[ms])
        q = solve_pose(goal,frame[1],previous)
        angles = list(map(math.degrees,q))
        for i,(lo,hi,speed) in enumerate(arm.LIMITS):
            if not lo<=q[i]<=hi or not bounds[i][0]<=angles[i]<=bounds[i][1]:
                raise ValueError('joint_limit')
            if abs(q[i]-previous[i]) > .04*speed:
                raise ValueError('joint_velocity')
        bodies = collision.bodies(arm.fk(q),'arm')
        gap = collision.nearest((bodies[i],bodies[j]) for i,j in collision.SELF)
        if gap['blocked']:
            raise ValueError('possible_self_collision')
        minimum = min(minimum,gap['gap_mm'])
        path.append(dict(ms=ms, joints_deg=angles, xyz_mm=goal))
        previous = q
    return path, minimum


class Card:
    def __init__(self, binding, reader, executor=None, arm_side='right'):
        self.binding = binding
        self.reader = reader
        self.executor = executor
        self.arm_side = arm_side

    def start(self):
        pass

    def stop(self):
        if self.executor:
            self.executor.stop()

    def get_tool(self):
        actions = {'get_status':([], '读取驱动反馈和预览阻塞原因'),
                   'preview_current':([], '从当前姿态预览默认 8 字，返回简明结果'),
                   'preview':(list(FIELDS),'按已配置机械臂当前姿态预览 XZ 平面 8 字，禁止宣称已运动'),
                   'start':([], '初始化本卡，不启动驱动'), 'stop':([], '结束本卡调用，不控制机械臂'),
                   'info':([], '查看能力')}
        props = {k:dict(type='integer',default=CARD_DEFAULTS[k],minimum=l,maximum=h)
                 for k,(_,l,h) in FIELDS.items()}
        if self.executor:
            actions.update(execute=(list(FIELDS)+['accepted_ms','confirm_motion'],
                                    '执行经过现场确认的轨迹。先 preview，并核对建议时长。'),
                           execution_readiness=([], '只读查询执行许可、工作空间、连接和控制器状态'),
                           execution_status=([], '查询轨迹执行进度及反馈'),
                           cancel_execution=([], '请求停止轨迹任务，查询状态确认'))
            if (self.arm_side, self.binding) == ('left', 'can_b'):
                actions['draw_eight'] = (list(FIELDS), '真机画8字：从 CAN-B 左臂当前姿态开始；宽、高和规划时长可选，实际执行使用建议时长')
            props.update(accepted_ms={'type':'integer','minimum':1},
                         confirm_motion={'type':'boolean','default':False})
        schema = action_schema(actions,props)
        schema['properties']['action']['default']='get_status'
        return tool(NAME,'actuator',f'{self.arm_side} PiPER 8 字轨迹规划与控制。真机执行须由现场操作员授权并确认工作空间。',schema)

    def dispatch(self, action, args):
        result = dict(arm=self.arm_side, executed=False, motion_output=False,
                      collision_scope='sampled_self_only', tcp_calibrated=False)
        args = {k:v for k,v in args.items() if k not in ('instance_id','_tool_name','_trace_id')}
        try:
            if action in ('info','start','stop'):
                if action=='stop':
                    self.stop()
                enabled = bool(self.executor and self.executor.config.get('execution_enabled') is True)
                return dict(result,state='ready' if enabled else 'read_only', execution_enabled=enabled)
            if self.executor and action in ('execution_status','cancel_execution') and not args:
                state = self.executor.status() if action=='execution_status' else self.executor.stop()
                return dict(result,**state)
            if self.executor and action == 'draw_eight' and (self.arm_side, self.binding) == ('left', 'can_b'):
                if any(k not in FIELDS or type(v) != int or not FIELDS[k][1] <= v <= FIELDS[k][2]
                       for k, v in args.items()):
                    raise ValueError('invalid_parameters')
                return dict(result, **self.executor.launch_current(dict(CARD_DEFAULTS, **args)))
            if self.executor and action=='execute':
                accepted = args.pop('accepted_ms',None)
                confirm = args.pop('confirm_motion',None)
                if any(k not in FIELDS or type(v)!=int or not FIELDS[k][1]<=v<=FIELDS[k][2]
                       for k,v in args.items()):
                    raise ValueError('invalid_parameters')
                return dict(result,**self.executor.launch(dict(CARD_DEFAULTS,**args),accepted,confirm))
            if action not in ('get_status','preview','preview_current','execution_readiness') or (
                    action=='execution_readiness' and (not self.executor or args) or action=='preview_current' and args):
                raise ValueError('motion_or_unknown_action_denied')
            if any(k not in FIELDS or type(v)!=int or not FIELDS[k][1]<=v<=FIELDS[k][2]
                   for k,v in args.items()):
                raise ValueError('invalid_parameters')
            s = self.reader()
            try:
                json.dumps(s, allow_nan=False)
            except ValueError:
                raise ValueError('invalid_feedback') from None
            result.update({k:s.get(k) for k in ('connected','fresh','can_interface','feedback_time',
                                               'joints_deg','joint_limits_deg','busy','motion_enabled',
                                               'control_mode','enabled','faults')})
            if self.executor and action in ('get_status','preview','preview_current','execution_readiness'):
                readiness = self.executor.readiness(s)
                result.update(readiness)
                if action=='execution_readiness':
                    return dict(result,state='preflight_ready' if readiness['execution_ready'] else 'blocked')
            q, limits = validate(s,self.binding)
            if action == 'get_status':
                return dict(result,state='feedback_available',
                            modeled_xyz_mm=list(arm.tip(arm.fk(q)[-1])))
            path, gap = preview(q,limits,**dict(CARD_DEFAULTS,**args))
            frames, timing = servo_adapter.schedule(path)
            result['sampled_model_envelope'] = sampled_envelope(frames)
            if self.executor:
                try:
                    self.executor.check_path(frames)
                    result['workcell_preview']='passed'
                except ValueError as exc:
                    result['workcell_preview']='blocked'
                    blockers = result['execution_blockers']
                    if str(exc) not in blockers:
                        blockers.append(str(exc))
                    result['execution_ready']=False
            if action == 'preview_current':
                return dict(state='preview_only', arm=self.arm_side, can_interface=self.binding,
                            center_mm=[round(v, 1) for v in path[0]['xyz_mm']],
                            proposed_ms=timing['proposed_ms'], motion_output=False,
                            workcell_preview=result.get('workcell_preview', 'unchecked'),
                            execution_blockers=result.get('execution_blockers'), **CARD_DEFAULTS)
            return dict(result,state='preview_only',plane='base_XZ',samples=len(path),
                        offline_servo_timing=timing,
                        duration_ms=path[-1]['ms'], min_self_gap_mm=gap,
                        keyframes=path[::max(1,len(path)//16)][:16]+[path[-1]])
        except (OSError,RuntimeError):
            reason = 'driver_unavailable'
        except ValueError as e:
            reason = str(e)
        except (TypeError,AttributeError,KeyError,IndexError,OverflowError):
            reason = 'invalid_feedback'
        return dict(result,state='blocked',reason=reason)
