"""Exercise the real bridge entry setup with noisy ROS stubs, no ROS network."""
from pathlib import Path
import os
import socket
import sys
import threading
import types

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from agibot.A3.teleop_bridge import serve


def install_stubs():
    ros = types.ModuleType("rclpy")
    def init():
        from common import logsafe
        assert isinstance(sys.stdout, logsafe.LineAtomicStream)
        assert isinstance(sys.stderr, logsafe.LineAtomicStream)
        assert os.environ["RCUTILS_LOGGING_USE_STDOUT"] == "0"
        def noisy(index):
            print("\x1b[31mROS diagnostic\x1b[0m\x00", index, flush=True)
            print("\x1b[31mstderr diagnostic\x1b[0m\x00", index, file=sys.stderr, flush=True)
        threads = [threading.Thread(target=noisy, args=(i,)) for i in range(4)]
        for thread in threads:
            thread.start()
        for thread in threads:
            thread.join()
        # Even native fd1 diagnostics have no access to the protocol socket.
        os.write(1, b"native stdout diagnostic\n")
    ros.init, ros.shutdown, ros.ok = init, lambda: None, lambda: False
    class Node:
        def __init__(self, name):
            pass
        def create_subscription(self, kind, topic, callback, qos):
            if topic == "/teleop/command":
                callback(types.SimpleNamespace(data='{"payload":"'+"x"*20000+'"}'))
            return object()
        def create_publisher(self, *args):
            return types.SimpleNamespace(publish=lambda msg: None)
        def destroy_node(self):
            pass
    modules = {"rclpy": ros}
    for name, fields in {
        "rclpy.node": {"Node": Node},
        "rclpy.qos": {"QoSProfile": lambda **kw: kw,
                      "ReliabilityPolicy": types.SimpleNamespace(RELIABLE=1, BEST_EFFORT=2)},
        "std_msgs.msg": {"String": type("String", (), {})},
        "sensor_msgs.msg": {"JointState": type("JointState", (), {})}}.items():
        module = types.ModuleType(name)
        module.__dict__.update(fields)
        modules[name] = module
    sys.modules.update(modules)


if __name__ == "__main__":
    install_stubs()
    with socket.socket(fileno=int(sys.argv[2])) as protocol:
        serve(sys.argv[1], protocol)
