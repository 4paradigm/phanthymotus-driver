"""Navi motus.control/1 -> Y1 chassis, with an independent expiry watchdog."""
import copy
import json
import math
import re
import threading
import time
from common.control import ControlSink, parse_descriptor
from common.vendor_runtime import action_schema, tool
from device import WorkerClient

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
        # Control paths must not inherit the general 50-second camera/skill
        # timeout. Custom transports in offline tests retain their fake worker.
        if isinstance(worker, WorkerClient):
            self.worker = WorkerClient(worker.base_url, timeout_s=1.)
        self.io_lock = threading.Lock()
        self.hold_pending = False
        self.raw=descriptor(config,drive_config)
        self.lock,self.lifecycle=threading.RLock(),threading.RLock()
        self.node=self.subscription=self.thread=self.sink=None
        self.event=threading.Event()
        self.running=self.paused=False
        self.owner=None
        self.topic=''
        self.dry_run=config.get('dry_run',True)
        if type(self.dry_run) is not bool:
            raise ValueError('dry_run_must_be_boolean')
        self.output=ZERO
        self.deadline=0
        self.last_apply=0
        self.error=None
        self.last=None
        self.applied=self.received=self.rejected=0
        self.stop_confirmed=True
        self.hardware_active=False

    def get_tool(self):
        schema=action_schema({'start':(['input_topic','dry_run','confirm_motion'],'订阅Navi速度流；实控需本次人工确认和原厂状态检查。'),
                              'stop':([],'停车并释放订阅和底盘资源。'), 'pause':([],'停车并暂停。'),
                              'resume':(['confirm_motion'],'实控恢复需重新确认并检查原厂状态；仅接收恢复后生成的新指令。'), 'info':([],'读取动作空间和执行状态。'),
                              'config':(['dry_run'],'停止后配置是否空跑。')},
                             {'confirm_motion':{'type':'boolean','description':'true/false；dry_run=false的start/resume必须明确填true，确认区域无障碍、操作者准备好急停；空跑无需确认。'},'input_topic':{'type':'string','description':'绝对 ROS topic，以 / 开头，仅含字母、数字、下划线和单斜杠；默认 /actucore/navi/cmd，输入 motus.control/1。'},'dry_run':{'type':'boolean','description':'true/false；true 仅校验不驱动，false 实际控制底盘；默认 true。'}})
        schema.update({'x-resource':'base','x-is-dangerous':True,
                       'x-hooks':{'on_interrupt_motion':{'action':'pause'},'on_interrupt_all':{'action':'pause'}}})
        out=tool('base_servo','actuator','Y1底盘伺服，接Navi control/velocity；TTL/观测新鲜度/看门狗，默认空跑。',schema,
                 topic_in=[{'format':'control/velocity','default_topic':'/actucore/navi/cmd'}])
        out.update(control_interface=copy.deepcopy(self.raw),configSchema={'type':'object','properties':{
            'dry_run':{'type':'boolean','default':self.dry_run,'scope':'shared','description':'true/false；true 空跑，false 实际控制底盘，仅停止后可修改。'}}})
        return out

    def start(self):
        return {'state':'idle'}
    def stop(self):
        return self.dispatch('stop',{})

    def _new_sink(self):
        self.output=ZERO
        self.deadline=0
        self.last_submit=0
        if hasattr(self,'inbox_lock'):
            with self.inbox_lock:
                self.inbox=None
        self.barrier=time.time()*1000
        self.sink=ControlSink(self.raw,lambda values,gripper:None,on_watchdog=self._hold,on_abort=self._hold,
                              max_ttl_ms=500,future_tolerance_ms=50,require_observation=True,
                              min_stamp_ms=self.barrier,require_live_lease=True)
        self.sink.rebase(ZERO)

    def _hold(self):
        # ControlSink invokes this under the control lock. Only mutate local
        # state here: no callback can block pause/stop behind a vendor RPC.
        self.output=ZERO
        self.deadline=0
        self.hold_pending = bool(self.owner and not self.dry_run and self.hardware_active)
        if self.sink:
            self.sink.rebase(ZERO)

    def _flush_hold(self):
        # One I/O lane prevents a late host drive call overtaking our brake.
        # A stalled in-flight call never holds the lifecycle/control lock.
        if not self.io_lock.acquire(timeout=.15):
            raise RuntimeError('base_servo_io_busy; stop_outcome_unconfirmed')
        try:
            with self.lock:
                needed = self.hold_pending or bool(self.owner and self.hardware_active and not self.dry_run)
            if not needed:
                return
            self.worker.call('chassis.stop',if_driver_owned=True)
            confirmed=self.worker.call('chassis.status').get('moving') is False
            with self.lock:
                self.stop_confirmed=confirmed
                if confirmed:
                    self.hardware_active=False
                    self.hold_pending=False
            if not confirmed:
                raise RuntimeError('base_servo_physical_stop_unconfirmed')
        finally:
            self.io_lock.release()

    def _admit(self,args):
        if args.get('confirm_motion') is not True:
            raise ValueError('confirm_motion=true required for real base_servo start/resume')
        result=self.worker.call('chassis.servo_admit',confirm_motion=True)
        if result.get('admitted') is not True:
            raise RuntimeError('base_servo_vendor_admission_denied')

    def _receive(self,message):
        if len(message.data)>65536:
            return
        try:raw=json.loads(message.data)
        except (ValueError,TypeError):return
        # Callback never performs hardware I/O or waits behind a slow RPC.
        with self.inbox_lock:
            self.inbox=(raw,time.monotonic())

    def _tick(self):
        command=None
        with self.lock:
            if not self.running or self.paused:
                return
            item=None
            if time.monotonic()*1000-self.last_submit>=1000/self.raw['rate']['expected_hz']:
                with self.inbox_lock:
                    item,self.inbox=self.inbox,None
            if item:
                self.last_submit=time.monotonic()*1000
                raw,_receipt=item
                self.received+=1
                out=self.sink.submit(raw)
                self.last={'verdict':out.verdict.value,'reason':out.reason}
                if out.applied:
                    self.output=out.values
                    self.deadline=out.expires_at_ms
                    self.applied+=1
                else:self.rejected+=1
            self.sink.tick()
            now=time.monotonic()*1000
            if self.deadline and now>=self.deadline:
                self._hold()
            if self.deadline and now-self.last_apply>=1000/self.raw['rate']['max_hz']:
                if not self.dry_run:
                    if not any(self.output):
                        self._hold()
                    else:command=(self.output,self.deadline)
                self.last_apply=now
            pending=self.hold_pending
        if pending:
            self._flush_hold()
        elif command and self.io_lock.acquire(blocking=False):
            try:
                with self.lock:
                    values,deadline=command
                    now=time.monotonic()*1000
                    if not self.running or self.paused or self.event.is_set() or now>=deadline:
                        return
                    self.hardware_active=True
                    self.stop_confirmed=False
                self.worker.call('chassis.drive',vx=values[0],vy=values[1],wz=values[5],watchdog_ms=100,
                                 expires_wall_ms=time.time()*1000+(deadline-now))
            finally:
                self.io_lock.release()

    def _run(self):
        try:
            while not self.event.wait(.02):
                self._tick()
        except Exception as exc:
            with self.lock:
                self.error=str(exc)
                self.paused=True
                self._hold()
            try:self._flush_hold()
            except Exception as stop_error:
                with self.lock:
                    self.error+='; '+str(stop_error)

    def _halt(self,stop):
        with self.lock:
            self.paused=True
            if stop:
                self.running=False
                self.event.set()
            self._hold()
            subscription=self.subscription if stop else None
            if stop:
                self.subscription=None
        if subscription is not None:
            self.node.destroy_subscription(subscription)
        self._flush_hold()
        if self.thread:
            self.thread.join(timeout=.2)
            if self.thread.is_alive() and stop:
                raise RuntimeError('base_servo_thread_stop_unconfirmed')
            if stop:
                self.thread=None
        with self.lock:
            if self.owner:
                self.gate.release(self.owner)
                self.owner=None
        return {'state':'idle' if stop else 'paused','terminal_confirmed':self.stop_confirmed}

    def dispatch(self,action,args):
        if action=='info':
            with self.lock:return {'state':'error' if self.error else 'idle' if not self.running else 'paused' if self.paused else 'ready',
                'error':self.error,'dry_run':self.dry_run,'input_topic':self.topic,
                'received':self.received,'applied':self.applied,'rejected':self.rejected,
                'last':self.last,'control_interface':self.raw,'stop_confirmed':self.stop_confirmed}
        with self.lifecycle:
            try:
                if action=='config':
                    if self.running or self.owner or self.hardware_active:
                        raise ValueError('stop_before_servo_config')
                    if type(args.get('dry_run')) is not bool:
                        raise ValueError('dry_run_must_be_boolean')
                    self.dry_run=args['dry_run']
                    return {'state':'idle','dry_run':self.dry_run}
                if action in ('stop','pause'):
                    return self._halt(action=='stop')
                if action=='resume':
                    with self.lock:
                        if not self.running or not self.paused:
                            raise RuntimeError('pause_active_servo_before_resume')
                        if self.owner or self.hardware_active:
                            raise RuntimeError('confirm_stop_before_servo_resume')
                    if not self.dry_run:
                        self.gate.claim('cruzr_servo')
                        self.owner='cruzr_servo'
                        try:self._admit(args)
                        except Exception:
                            self.gate.release(self.owner)
                            self.owner=None
                            raise
                    with self.lock:
                        self._new_sink()
                        self.paused=False
                        self.error=None
                        if not self.thread or not self.thread.is_alive():
                            self.thread=threading.Thread(target=self._run,daemon=True)
                            self.thread.start()
                    return {'state':'ready'}
                if action!='start':
                    raise ValueError('unknown_base_servo_action')
                topic=args.get('input_topic','/actucore/navi/cmd')
                if not isinstance(topic,str) or not re.fullmatch(r'/[A-Za-z_][A-Za-z0-9_/]*',topic) or '//' in topic:
                    raise ValueError('absolute_input_topic_required')
                if self.running or self.owner:
                    self._halt(True)
                dry=args.get('dry_run',self.dry_run)
                if type(dry) is not bool:
                    raise ValueError('dry_run_must_be_boolean')
                self.dry_run=dry
                if not dry:
                    self.gate.claim('cruzr_servo')
                    self.owner='cruzr_servo'
                    self._admit(args)
                with self.lock:
                    from rclpy.node import Node
                    from rclpy.qos import qos_profile_sensor_data
                    from std_msgs.msg import String
                    if self.node is None:
                        self.node=Node('cruzr_base_servo',namespace=self.namespace,context=self.ros2.ctx_core)
                        self.ros2.executor_core.add_node(self.node)
                    self.inbox_lock=threading.Lock()
                    self.inbox=None
                    self._new_sink()
                    self.topic=topic
                    self.error=None
                    self.paused=False
                    self.running=True
                    self.event=threading.Event()
                    self.subscription=self.node.create_subscription(String,topic,self._receive,qos_profile_sensor_data)
                    self.thread=threading.Thread(target=self._run,daemon=True)
                    self.thread.start()
                return {'state':'ready','input_topic':topic,'dry_run':dry,'control_interface':self.raw}
            except Exception as exc:
                self.error=str(exc)
                if action=='start':
                    try:self._halt(True)
                    except Exception:pass
                return {'state':'error','error':str(exc)}
