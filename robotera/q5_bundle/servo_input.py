"""Q5 Navi input. The vendor process stays on CycloneDDS, one child owns Fast DDS."""
from __future__ import annotations

import os
import select
import socket
import subprocess
import sys
from pathlib import Path

MAX_PACKET = 65536


def _forward(channel, node, topic, msg):
    if node.count_publishers(topic) != 1:
        raise RuntimeError("Navi 速度话题来源冲突或不可用")
    if len(msg.data) > MAX_PACKET:
        raise ValueError("Navi 指令长度无效")
    data = msg.data.encode()
    if not 0 < len(data) <= MAX_PACKET:
        raise ValueError("Navi 指令长度无效")
    channel.sendall(data)


class _Forwarder:
    """Latch the first input failure and signal EOF before logging it."""

    def __init__(self, channel, node, topic):
        self.channel, self.node, self.topic = channel, node, topic
        self.failed = False

    def __call__(self, msg):
        if self.failed:
            return
        try:
            _forward(self.channel, self.node, self.topic, msg)
        except Exception as exc:
            self.failed = True
            try:
                self.channel.shutdown(socket.SHUT_WR)
            except OSError:
                pass
            self.node.get_logger().error(f"停止转发 Navi 速度，{exc}")


def _handshake(sock):
    sock.settimeout(4.)
    if sock.recv(16) != b"ready":
        raise RuntimeError("Navi 订阅进程未就绪")
    sock.settimeout(.02)


class Input:
    """One socket per subscription. An old callback cannot reach a new session."""

    def __init__(self, topic):
        self.sock, child = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        # Keep FASTRTPS_DEFAULT_PROFILES_FILE from deploy/service.yml's
        # read-only dds-local.xml mount for the Agent Core domain.
        env = dict(os.environ, RMW_IMPLEMENTATION="rmw_fastrtps_cpp",
                   ROS_DOMAIN_ID=os.environ.get("AGENT_CORE_ROS_DOMAIN_ID", "42"))
        env.pop("CYCLONEDDS_URI", None)
        self.proc = None
        try:
            with child:
                self.proc = subprocess.Popen(
                    [sys.executable, str(Path(__file__).resolve()), str(child.fileno()), topic],
                    pass_fds=(child.fileno(),), env=env)
            _handshake(self.sock)
        except Exception:
            self.close()
            raise

    def read(self):
        try:
            data = self.sock.recv(MAX_PACKET + 1)
        except socket.timeout:
            return None
        if not data or len(data) > MAX_PACKET:
            raise RuntimeError("Navi 接收中断或指令过大")
        return data

    def close(self):
        self.sock.close()
        if self.proc is not None and self.proc.poll() is None:
            # The worker checks EOF every 100 ms. Let it tear down its ROS
            # context itself before resorting to signals during spin_once.
            try:
                self.proc.wait(timeout=.5)
            except subprocess.TimeoutExpired:
                self.proc.terminate()
                try:
                    self.proc.wait(timeout=.5)
                except subprocess.TimeoutExpired:
                    self.proc.kill()
                    self.proc.wait(timeout=1)


def receive(fd, topic):
    from common import logsafe
    logsafe.install(check_fd=False)
    from fastdds_transport import configure_fastdds_transport
    configure_fastdds_transport()
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String

    with socket.socket(fileno=fd) as channel:
        rclpy.init(args=[])
        node = rclpy.create_node("q5_navi_input")
        try:
            forward = _Forwarder(channel, node, topic)
            node.create_subscription(String, topic, forward, QoSProfile(
                depth=10, reliability=ReliabilityPolicy.BEST_EFFORT))
            channel.settimeout(.1)
            channel.sendall(b"ready")
            # Parent never sends data. Readability means it closed its end,
            # including when it exited before the reader could reap us.
            while rclpy.ok() and not forward.failed and not select.select([channel], [], [], 0)[0]:
                rclpy.spin_once(node, timeout_sec=.1)
            return int(forward.failed)
        except ExternalShutdownException:
            # Parent closed this subscription after stopping the output.
            pass
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(receive(int(sys.argv[1]), sys.argv[2]))
