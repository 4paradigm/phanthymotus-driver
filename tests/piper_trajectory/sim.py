"""Local XYZ reference simulation. No robot transport."""
from bisect import bisect_left
from math import dist, sin, tau
from threading import Event, Lock, Thread
from time import monotonic
from uuid import uuid4
import json
from pathlib import Path
from agilex.piper.trajectory import arm
from agilex.piper.trajectory import collision as col

from common.vendor_runtime import DriverBundle, action_schema, make_handler, tool, start_registration
from http.server import ThreadingHTTPServer

ID = 'piper-eight-local-sim'
NAME = 'piper_trajectory_sim'
PORT = 15867
TOPIC = '/piper_eight_sim/trajectory'
# Synthetic keep-out boxes, already inflated for a simulated point.
BOXES = {'workspace_guard': ((50,-10,-100),(120,10,100)),
         'fixture': ((-120,-10,-100),(120,10,-75))}
from agilex.piper.trajectory.path import FIELDS, plan

def check(points, boxes=BOXES):
    for i, (a,b) in enumerate(zip(points,points[1:])):
        if any(abs(x)>100 for x in (*a,*b)):
            raise ValueError('workspace')
        if dist(a,b) > .120:
            raise ValueError('speed_over_120_mm_s')
        # Conservative swept AABB per 1 ms segment, including boundaries.
        for name,(lo,hi) in boxes.items():
            if all(max(x,y)>=l and min(x,y)<=h for x,y,l,h in zip(a,b,lo,hi)):
                raise ValueError(f'{name} at {i} ms')


class Simulation:
    def __init__(self):
        self.lock = Lock()
        self.cancel = Event()
        self.state = dict(state='idle',**col.status(arm.HOME,arm.HOME))
        self.view = self.state
        self.path = []
        self.trace = []

    def snapshot(self):
        with self.lock:
            return dict(self.view, path=self.path, trace=self.trace)

    def get_tools(self):
        actions = {k:(list(FIELDS),v) for k,v in [
            ('preview','预览 XZ 平面 8 字'), ('validate','检查虚拟禁区和速度'),
            ('execute','左臂画8，右臂待机'),
            ('execute_both','双臂镜像同步画8')]}
        for kind,label in [('self','自碰撞'),('dual','双臂干涉'),('obstacle','障碍物')]:
            actions['test_'+kind]=([],label+'风险预览，不执行运动')
        for k in ('get_status','stop','start','info'):
            actions[k] = ([],k)
        props = {k:dict(type='integer',default=d,minimum=l,maximum=h)
                 for k,(d,l,h) in FIELDS.items()}
        props['_trace_id'] = {'type':'string','x-ui-hidden':True}
        schema = action_schema(actions,props)
        schema['properties']['action']['default'] = 'preview'
        schema['additionalProperties'] = False
        card = tool(NAME,'actuator','仅仿真。帮我画一个8字时调用 execute，随后用 get_status 查询。禁止宣称真机运动。',schema)
        card['title'] = 'PiPER 双臂 IK · 仿真'
        card['topic_out'] = [{'topic':TOPIC, 'format':'image/jpeg'}]
        return [card]

    def dispatch(self, action, args):
        # Single-instance simulation: Core's canvas binding and trace are metadata.
        args = {k:v for k,v in args.items()
                if k not in ('_tool_name', '_trace_id', 'instance_id')}
        with self.lock:
            result = self.handle(action,args)
            if action in ('execute','execute_both'):
                result['task_id'] = uuid4().hex
                if self.state['state'] != 'running':
                    self.state = result
            if action in ('execute','execute_both','preview','validate','test_self','test_dual','test_obstacle') and result.get('reason') != 'busy':
                self.view = result
                if result['state']=='rejected' or result.get('diagnostic'):
                    self.path = []
                    self.trace = []
            return dict(result,simulation=True,hardware_connected=False)

    def handle(self, action, args):
        if action == 'stop':
            self.cancel.set()
            if self.state['state']=='running':
                self.state['state']='cancelled'
            return self.state
        if action in ('start','get_status','info'):
            return self.state
        if self.state['state']=='running':
            return dict(state='rejected',reason='busy')
        if action in ('test_self','test_dual','test_obstacle'):
            left=right=arm.HOME
            ball=col.BALL
            if action=='test_self':
                left=tuple(map(arm.radians,(28,100,0,0,65,0)))
            elif action=='test_dual':
                right=tuple(map(arm.radians,(19,95,-90,0,25,0)))
            else:
                return dict(col.preflight(arm.trajectory(plan()),False,col.BLOCK),
                            diagnostic=True)
            result=col.status(left,right,ball)
            return dict(result,state='rejected' if result['hits'] else 'validated',
                        diagnostic=True,reason=', '.join(result['hits'])+' risk')
        if action not in ('preview','validate','execute','execute_both'):
            return dict(state='rejected',reason='unsupported action')
        unknown = args.keys()-FIELDS.keys()
        if unknown:
            return dict(state='rejected',reason='unsupported parameters',fields=sorted(unknown))
        both=action=='execute_both'
        try:
            points = plan(**args)
            check(points)
            keys = arm.trajectory(points)
            risk=col.preflight(keys,both,col.BALL)
            if risk:
                return risk
        except ValueError as exc:
            return dict(state='rejected',reason=str(exc))
        n = len(points)-1
        self.path = [(round(x,2),round(z,2)) for x,y,z in points[::n//500]]
        self.trace = [tuple(round(v,3) for v in arm.sub(arm.tip(arm.fk(q)[-1]),arm.CENTER)[::2])
                      for q in keys]
        summary = dict(samples=n+1,interval_ms=1,duration_ms=n,plane='XZ',both=both,
                       **col.status(arm.HOME,arm.HOME))
        summary.update(arm.sample(keys,0,n))
        if action not in ('execute','execute_both'):
            return dict(summary,state='validated',xyz_mm=points[::n//20])
        self.cancel = Event()
        self.state = dict(summary,state='running',elapsed_ms=0,xyz_mm=points[0])
        Thread(target=self.play,args=(points,keys,self.cancel),daemon=True).start()
        return self.state

    def play(self, points, keys, cancel):
        start = monotonic()
        while not cancel.wait(.02):
            with self.lock:
                if cancel.is_set():
                    return
                i = min(len(points)-1,int((monotonic()-start)*1000))
                pose=arm.sample(keys,i,len(points)-1)
                q=tuple(map(arm.radians,pose['joints_deg']))
                safety=col.status(q,q if self.state['both'] else arm.HOME)
                if safety['hits']:
                    self.state.update(state='stopped',reason='collision guard',
                                      blocked_pose=safety)
                    return
                self.state.update(safety)
                self.state.update(elapsed_ms=i,xyz_mm=points[i],**pose)
                if i==len(points)-1:
                    self.state['state']='completed'
                    return
