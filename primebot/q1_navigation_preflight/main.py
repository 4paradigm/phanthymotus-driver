"""Single-domain Q1 diagnostics using the shared driver MCP runtime."""

import json
import signal
import threading
from http.server import ThreadingHTTPServer

from common import logsafe
from common.vendor_runtime import DriverBundle, make_handler, start_registration
from primebot.q1_navigation_preflight.preflight import STATUS_TOPIC, NavigationPreflight

DRIVER_ID = "primebot-q1-navigation-preflight"
PORT = 15785


def main():
    logsafe.install()
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from rclpy.signals import SignalHandlerOptions
    from sensor_msgs.msg import CompressedImage
    from std_msgs.msg import String

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("q1_navigation_preflight")
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                     durability=DurabilityPolicy.VOLATILE)

    def subscribe(kind, topic, callback):
        message = String if kind == "odom" else CompressedImage
        return node.create_subscription(message, topic, callback, qos)

    card = NavigationPreflight(subscribe, node.destroy_subscription)
    publisher = node.create_publisher(String, STATUS_TOPIC, 1)

    def publish_status():
        publisher.publish(String(data=json.dumps(card.monitor_status(), ensure_ascii=False)))

    node.create_timer(1.0, publish_status)
    bundle = DriverBundle([card])
    with ThreadingHTTPServer(("127.0.0.1", PORT), make_handler(lambda: bundle, DRIVER_ID, DRIVER_ID)) as server:
        worker = threading.Thread(target=executor.spin, name="ros2", daemon=True)
        worker.start()
        start_registration(PORT, {"name": "PrimeBot Q1 Navigation Preflight"}, DRIVER_ID)

        def shutdown(_signal, _frame):
            threading.Thread(target=server.shutdown, daemon=True).start()

        signal.signal(signal.SIGTERM, shutdown)
        signal.signal(signal.SIGINT, shutdown)
        try:
            server.serve_forever()
        finally:
            executor.shutdown()
            worker.join()
            bundle.stop_all()
            node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    main()
