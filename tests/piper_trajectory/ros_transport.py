"""Local ROS 2 communication test. Endpoints are generated internally, never from MCP."""
from contextlib import ExitStack
from hashlib import sha256
import json
import math
import os
from pathlib import Path
from threading import Event, Lock, Thread
from time import monotonic, time_ns
from uuid import uuid4

from agilex.piper.trajectory import servo_adapter as sa

DOMAIN = 93
PROFILE = '/app/dds-local.xml'
BOUNDS = [(-150,150),(0,180),(-170,0),(-100,100),(-70,70),(-120,120)]


def verify_isolation():
    if (os.getenv('ROS_DOMAIN_ID') != str(DOMAIN)
            or os.getenv('RMW_IMPLEMENTATION') != 'rmw_fastrtps_cpp'
            or os.getenv('FASTRTPS_DEFAULT_PROFILES_FILE') != PROFILE
            or os.getenv('ROS_DISCOVERY_SERVER')
            or sha256(Path(PROFILE).read_bytes()).hexdigest() !=
            '7f0c0ad4875dd67e897b8735ebca058ad733f1b5e385c8bb5c0ffcda913d1b7a'):
        raise ValueError('local_dds_isolation_required')


def descriptor():
    return dict(control_interface=sa.SCHEMA, mode='joint_position', dof=6,
                joint_names=list(sa.NAMES), units=dict(angle='rad',linear='m',time='s'),
                limits=dict(lower=[math.radians(a) for a,b in BOUNDS],
                            upper=[math.radians(b) for a,b in BOUNDS],
                            max_delta_per_step=[sa.STEP]*6),
                rate=dict(max_hz=20,expected_hz=20,watchdog_ms=250,max_obs_age_ms=300),
                force_torque=None)


def millis():
    return time_ns()//1_000_000


def run(path, cancel, update):
    verify_isolation()
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String

    qos = QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT)
    prefix = '/ik_local_test/t'+uuid4().hex
    command, feedback = prefix+'/command',prefix+'/state'
    info = dict(control_interface=descriptor(),state='armed',applied_frames=0,input=command)
    _,timing = sa.schedule(path)
    session = sa.Session(path,info,timing['proposed_ms'],input_topic=command)
    update(phase='discovery',total=len(session.frames),nominal_ms=timing['proposed_ms'])
    with ExitStack() as stack:
        def endpoint(name):
            ctx = Context()
            ctx.init(args=[],domain_id=DOMAIN)
            stack.callback(ctx.shutdown)
            node = Node(name,context=ctx,enable_rosout=False,start_parameter_services=False)
            stack.callback(node.destroy_node)
            executor = SingleThreadedExecutor(context=ctx)
            executor.add_node(node)
            stack.callback(executor.shutdown)
            return node,executor

        tx,tx_exec = endpoint('ik_test_sender')
        rx,rx_exec = endpoint('ik_test_receiver')
        cmd_pub = tx.create_publisher(String,command,qos)
        state_pub = rx.create_publisher(String,feedback,qos)
        commands,states = [],[]
        rx.create_subscription(String,command,lambda msg:commands.append(msg.data),qos)
        tx.create_subscription(String,feedback,lambda msg:states.append(msg.data),qos)

        def peers():
            return (cmd_pub.get_subscription_count(),state_pub.get_subscription_count())

        def exchange(pub,packet,executor,inbox):
            if cancel.is_set():
                raise InterruptedError
            if peers()!=(1,1) or inbox:
                raise ValueError('unexpected_peer_or_duplicate')
            pub.publish(String(data=packet))
            deadline = monotonic()+.1
            while not inbox:
                executor.spin_once(timeout_sec=.01)
                if cancel.is_set():
                    raise InterruptedError
                if monotonic()>=deadline:
                    raise ValueError('ros_receive_timeout')
            received = inbox.pop()
            if received != packet:
                raise ValueError('payload_mismatch')
            return json.loads(received)

        deadline = monotonic()+8
        while peers()!=(1,1):
            if monotonic()>=deadline:
                raise ValueError('ros_discovery_timeout')
            if cancel.wait(.02):
                raise InterruptedError
        update(phase='streaming')
        actual = session.frames[0]
        start = monotonic()
        last = None
        gaps = []
        for i,target in enumerate(session.frames):
            if last is not None and cancel.wait(max(0,last+.050-monotonic())):
                raise InterruptedError
            state = dict(schema=sa.SCHEMA,kind='joint_state',dof=6,joint_names=list(sa.NAMES),
                         values=actual,stamp_ms=millis())
            observation = exchange(state_pub,json.dumps(state),tx_exec,states)
            payload = session.encode(info,observation,millis())
            now = monotonic()
            if last is not None:
                gaps.append((now-last)*1000)
            last = now
            decoded = exchange(cmd_pub,payload,rx_exec,commands)
            if (decoded['seq']!=i+1 or tuple(decoded['values'])!=target
                    or not 0<=millis()-decoded['stamp_ms']<decoded['ttl_ms']):
                raise ValueError('invalid_command')
            actual = tuple(decoded['values'])
            info.update(state='streaming',applied_frames=i+1)
            update(received=i+1,feedback_received=i+1)
        update(elapsed_ms=round((monotonic()-start)*1000),max_gap_ms=round(max(gaps),2),
               min_gap_ms=round(min(gaps),2),phase='cleanup')


class LocalTest:
    def __init__(self):
        self.lock = Lock()
        self.cancel = Event()
        self.data = dict(state='idle',test_only=True,domain=DOMAIN)

    def action(self,action,planner):
        with self.lock:
            active = self.data['state']=='running'
            if action=='ros_test' and not active:
                self.cancel = Event()
                self.data = dict(state='running',phase='planning',task_id=uuid4().hex,
                                 received=0,feedback_received=0,test_only=True,domain=DOMAIN,
                                 width_mm=10,height_mm=10)
                Thread(target=self.worker,args=(planner,),daemon=True).start()
            elif action in ('ros_cancel','stop') and active:
                self.cancel.set()
            return self.data.copy()

    def update(self,**fields):
        with self.lock:
            self.data.update(fields)

    def worker(self,planner):
        try:
            path,_ = planner(tuple(map(math.radians,[30,55,-65,18,50,-12])),BOUNDS,
                             width_mm=10,height_mm=10,duration_s=3)
            if self.cancel.is_set():
                raise InterruptedError
            run(path,self.cancel,self.update)
            self.update(state='cancelled' if self.cancel.is_set() else 'passed',phase='done')
        except InterruptedError:
            self.update(state='cancelled')
        except Exception as exc:
            self.update(state='failed',reason=f'{type(exc).__name__}: {exc}'[:180])
