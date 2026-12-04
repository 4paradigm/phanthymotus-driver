"""Navi motus.control/1 -> Y1 chassis, with an independent expiry watchdog."""
import copy
import json
import math
import re
import threading
import time
from common.control import ControlSink, parse_descriptor
from common.vendor_runtime import action_schema, tool

ZERO = (0.,)*6


def descriptor(config, drive):
    hz = float(config.get('expected_hz',10))
    vx = float(drive.get('max_linear_speed_mps',.1))
    wz = float(drive.get('max_angular_speed_rad_s',.2))
    if not all(math.isfinite(v) and v>0 for v in (hz,vx,wz)) or hz>20:
        raise ValueError('invalid_base_servo_rate_or_limits')
    result = {'control_interface':'motus.control/1','mode':'twist','dof':6,
              'joint_names':['vx','vy','vz','wx','wy','wz'], 'frame':'base_link',
              'units':{'linear':'m/s','angular':'rad/s','time':'s'}, 'force_torque':None,
              'limits':{'lower':[-vx,-vx,0,0,0,-wz], 'upper':[vx,vx,0,0,0,wz],
                        'max_delta_per_step':[.3/hz,.3/hz,1e-6,1e-6,1e-6,.6/hz], 'zero_immediate':True},
              'groups':[{'name':'base','offset':0,'count':6,'unit':'m/s','resource':'base'}],
              'rate':{'max_hz':20.,'expected_hz':hz,'watchdog_ms':300,'max_obs_age_ms':500}}
    parse_descriptor(result)
    return result


class BaseServoPlugin:
    def __init__(self, config, drive_config, namespace, ros2, worker, gate):
        self.worker,self.gate,self.ros2,self.namespace=worker,gate,ros2,namespace
        self.raw=descriptor(config,drive_config)
        self.lock,self.lifecycle=threading.RLock(),threading.RLock()
        self.node=self.subscription=self.thread=self.sink=None
        self.event=threading.Event()
        self.running=self.paused=False
        self.owner=None
        self.topic=''
        self.dry_run=config.get('dry_run',True)
        if type(self.dry_run) is not bool:raise ValueError('dry_run_must_be_boolean')
        self.output=ZERO
        self.deadline=0
        self.last_apply=0
        self.error=None
        self.last=None
        self.applied=self.received=self.rejected=0
        self.stop_confirmed=True
        self.hardware_active=False

    def get_tool(self):
        schema=action_schema({'start':(['input_topic','dry_run'],'订阅Navi速度流；实时模式需在画布显式start。'),
                              'stop':([],'停车并释放订阅和底盘资源。'), 'pause':([],'停车并暂停。'),
                              'resume':([],'仅接收恢复后生成的新指令。'), 'info':([],'读取动作空间和执行状态。'),
                              'config':(['dry_run'],'停止后配置是否空跑。')},
                             {'input_topic':{'type':'string','description':'绝对 ROS topic，以 / 开头，仅含字母、数字、下划线和单斜杠；默认 /actucore/navi/cmd，输入 motus.control/1。'},'dry_run':{'type':'boolean','description':'true/false；true 仅校验不驱动，false 实际控制底盘；默认 true。'}})
        schema.update({'x-resource':'base','x-is-dangerous':True,
                       'x-hooks':{'on_interrupt_motion':{'action':'pause'},'on_interrupt_all':{'action':'pause'}}})
        out=tool('base_servo','actuator','Y1底盘伺服，接Navi control/velocity；TTL/观测新鲜度/看门狗，默认空跑。',schema,
                 topic_in=[{'format':'control/velocity','default_topic':'/actucore/navi/cmd'}])
        out.update(control_interface=copy.deepcopy(self.raw),configSchema={'type':'object','properties':{
            'dry_run':{'type':'boolean','default':self.dry_run,'scope':'shared','description':'true/false；true 空跑，false 实际控制底盘，仅停止后可修改。'}}})
        return out

    def start(self):return {'state':'idle'}
    def stop(self):return self.dispatch('stop',{})

    def _new_sink(self):
        self.output=ZERO;self.deadline=0;self.last_submit=0
        if hasattr(self,'inbox_lock'):
            with self.inbox_lock:self.inbox=None
        self.barrier=time.time()*1000
        self.sink=ControlSink(self.raw,lambda values,gripper:None,on_watchdog=self._hold,on_abort=self._hold,
                              max_ttl_ms=500,future_tolerance_ms=50,require_observation=True,
                              min_stamp_ms=self.barrier,require_live_lease=True)
        self.sink.rebase(ZERO)

    def _hold(self):
        self.output=ZERO;self.deadline=0
        if self.owner and not self.dry_run and self.hardware_active:
            self.worker.call('chassis.stop',if_driver_owned=True)
            self.stop_confirmed=self.worker.call('chassis.status').get('moving') is False
            if not self.stop_confirmed:raise RuntimeError('base_servo_physical_stop_unconfirmed')
            self.hardware_active=False
        if self.sink:self.sink.rebase(ZERO)

    def _receive(self,message):
        if len(message.data)>65536:return
        try:raw=json.loads(message.data)
        except (ValueError,TypeError):return
        # Callback never performs hardware I/O or waits behind a slow RPC.
        with self.inbox_lock:self.inbox=(raw,time.monotonic())

    def _tick(self):
        with self.lock:
            if not self.running or self.paused:return
            item=None
            if time.monotonic()*1000-self.last_submit>=1000/self.raw['rate']['expected_hz']:
                with self.inbox_lock:item,self.inbox=self.inbox,None
            if item:
                self.last_submit=time.monotonic()*1000
                raw,_receipt=item;self.received+=1
                # TTL remains absolute in ControlSink; never renew a queued command.
                out=self.sink.submit(raw);self.last={'verdict':out.verdict.value,'reason':out.reason}
                if out.applied:
                    self.output=out.values
                    self.deadline=out.expires_at_ms
                    self.applied+=1
                else:self.rejected+=1
            self.sink.tick()
            now=time.monotonic()*1000
            if self.deadline and now>=self.deadline:self._hold()
            if self.deadline and now-self.last_apply>=1000/self.raw['rate']['max_hz']:
                if not self.dry_run:
                    if not any(self.output):self._hold()
                    else:
                        # A timed-out RPC may have reached hardware. Retain
                        # braking responsibility before sending it.
                        self.hardware_active=True
                        self.worker.call('chassis.drive',vx=self.output[0],vy=self.output[1],wz=self.output[5],watchdog_ms=100,
                                         expires_wall_ms=time.time()*1000+(self.deadline-now))
                        self.stop_confirmed=False
                self.last_apply=now

    def _run(self):
        try:
            while not self.event.wait(.02):self._tick()
        except Exception as exc:
            with self.lock:
                self.error=str(exc);self.paused=True
                try:self._hold()
                except Exception as stop_error:self.error+='; '+str(stop_error)

    def _halt(self,stop):
        with self.lock:
            self.paused=True
            if self.owner:self._hold()
            if self.owner:
                self.gate.release(self.owner);self.owner=None
            if stop:
                self.running=False;self.event.set()
                if self.subscription is not None:
                    self.node.destroy_subscription(self.subscription);self.subscription=None
        if stop and self.thread:
            self.thread.join(timeout=12)
            if self.thread.is_alive():raise RuntimeError('base_servo_thread_stop_unconfirmed')
            self.thread=None
        return {'state':'idle' if stop else 'paused','terminal_confirmed':self.stop_confirmed}

    def dispatch(self,action,args):
        with self.lifecycle:
            try:
                if action=='info':
                    with self.lock:return {'state':'error' if self.error else 'idle' if not self.running else 'paused' if self.paused else 'ready',
                        'error':self.error,'dry_run':self.dry_run,'input_topic':self.topic,
                        'received':self.received,'applied':self.applied,'rejected':self.rejected,
                        'last':self.last,'control_interface':self.raw,'stop_confirmed':self.stop_confirmed}
                if action=='config':
                    if self.running:raise ValueError('stop_before_servo_config')
                    if type(args.get('dry_run')) is not bool:raise ValueError('dry_run_must_be_boolean')
                    self.dry_run=args['dry_run'];return {'state':'idle','dry_run':self.dry_run}
                if action in ('stop','pause'):return self._halt(action=='stop')
                if action=='resume':
                    with self.lock:
                        if not self.running or not self.paused:raise RuntimeError('pause_active_servo_before_resume')
                        if not self.dry_run:
                            self.gate.claim('cruzr_servo');self.owner='cruzr_servo'
                        self._new_sink();self.paused=False;self.error=None
                    return {'state':'ready'}
                if action!='start':raise ValueError('unknown_base_servo_action')
                topic=args.get('input_topic','/actucore/navi/cmd')
                if not isinstance(topic,str) or not re.fullmatch(r'/[A-Za-z_][A-Za-z0-9_/]*',topic) or '//' in topic:
                    raise ValueError('absolute_input_topic_required')
                if self.running:self._halt(True)
                dry=args.get('dry_run',self.dry_run)
                if type(dry) is not bool:raise ValueError('dry_run_must_be_boolean')
                self.dry_run=dry
                with self.lock:
                    if not dry:
                        self.gate.claim('cruzr_servo');self.owner='cruzr_servo'
                    from rclpy.node import Node
                    from rclpy.qos import qos_profile_sensor_data
                    from std_msgs.msg import String
                    if self.node is None:
                        self.node=Node('cruzr_base_servo',namespace=self.namespace,context=self.ros2.ctx_core)
                        self.ros2.executor_core.add_node(self.node)
                    self.inbox_lock=threading.Lock();self.inbox=None
                    self._new_sink();self.topic=topic;self.error=None;self.paused=False;self.running=True
                    self.event=threading.Event()
                    self.subscription=self.node.create_subscription(String,topic,self._receive,qos_profile_sensor_data)
                    self.thread=threading.Thread(target=self._run,daemon=True);self.thread.start()
                return {'state':'ready','input_topic':topic,'dry_run':dry,'control_interface':self.raw}
            except Exception as exc:
                self.error=str(exc)
                if action=='start':
                    try:self._halt(True)
                    except Exception:pass
                return {'state':'error','error':str(exc)}
