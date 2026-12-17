"""Domain-42 teleop child: bus, session, coordinator, IK and executor.

Why a child process: the Q5 bundle owns the vendor graph on Domain 211 with
CycloneDDS, and the PICO device Driver publishes on Domain 42 with FastDDS.
RMW selection is process-wide, so the teleop stack cannot live in the bundle
process. Everything except the vendor-facing channel, the joint sample and the
FSM sample runs here; those three are small RPCs back to the host.
"""

from __future__ import annotations

import os
import sys
import threading
import time
from pathlib import Path


class RemoteChannel:
    """The host's BodyCommandRouter, seen through the RPC lane."""

    def __init__(self, rpc):
        self.rpc = rpc

    def acquire(self, owner):
        return self.rpc.call('acquire', {'owner': owner}, timeout=2.0) is True

    def release(self, owner):
        try:
            self.rpc.call('release', {'owner': owner}, timeout=2.0)
        except (TimeoutError, RuntimeError):
            pass

    def publish(self, positions):
        return self.rpc.call('publish', {'positions': positions}, timeout=0.2) is True


def _sample(rpc):
    value = rpc.pushed('sample')
    if value is None:
        value = rpc.call('sample', {}, timeout=1.0)
    if not value:
        raise ValueError('feedback_unavailable')
    return value


def _fsm(rpc):
    value = rpc.pushed('fsm')
    if value is None:
        value = rpc.call('fsm', {}, timeout=1.0)
    return value or {'available': False, 'fresh': False}


def run(down_q, up_q, push_q, conf, namespace):
    """Child entry point; runs until the host sends ``shutdown``."""
    from teleop_rpc import RpcEndpoint

    sys.path.insert(0, str(Path(__file__).resolve().parent))
    try:
        from common import logsafe
        logsafe.install(check_fd=False)
    except ImportError:
        pass
    os.environ['ROS_DOMAIN_ID'] = '42'
    os.environ['RMW_IMPLEMENTATION'] = 'rmw_fastrtps_cpp'
    os.environ['ROS_LOCALHOST_ONLY'] = '0'
    os.environ.pop('CYCLONEDDS_URI', None)
    from fastdds_transport import configure_bundled_fastdds_transport
    configure_bundled_fastdds_transport()

    import rclpy
    import rclpy.executors
    from arm_stream import ArmStreamExecutor
    from motion_control import MotionControl
    from teleop_bus import TeleopBus
    from teleop_control import TeleopControl

    rpc = RpcEndpoint(down_q, up_q, 'child', push_inbox=push_q)
    rclpy.init()
    ros_executor = rclpy.executors.MultiThreadedExecutor()

    cfg = dict(conf)
    cfg['servo_position'] = True
    stream = ArmStreamExecutor(cfg, namespace, channel=RemoteChannel(rpc),
                               sample=lambda: _sample(rpc), fsm=lambda: _fsm(rpc))
    motion = MotionControl(dict(cfg), stream)
    stream.motion_control = motion
    control = TeleopControl(dict(cfg), motion)
    bus = TeleopBus(ros_executor, control)

    stopped = threading.Event()

    def handle(op, args):
        if op == 'tool':
            return control.get_tool()
        if op == 'dispatch':
            return control.dispatch(args.get('action'), args.get('args') or {})
        if op == 'shutdown':
            stopped.set()
            return {'state': 'stopping'}
        raise ValueError(f'unknown_child_action:{op}')

    rpc.serve(handle)
    try:
        while not stopped.is_set() and rclpy.ok():
            ros_executor.spin_once(timeout_sec=0.05)
    finally:
        try:
            control.stop()
        except Exception:
            pass
        try:
            bus.close()
        except Exception:
            pass
        try:
            motion.stop()
        except Exception:
            pass
        try:
            stream.stop()
        except Exception:
            pass
        ros_executor.shutdown()
        rclpy.shutdown()
        rpc.close()
