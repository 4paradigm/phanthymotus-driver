"""Run the Q1 navigation driver on the local Agent Core DDS domain."""

import signal
import threading
from http.server import ThreadingHTTPServer

from common import logsafe
from common.vendor_runtime import (
    DriverBundle, agent_core_ssl_context, make_handler, start_registration,
)

DRIVER_ID = "primebot-q1-navi"
DRIVER_NAME = "PrimeBot Q1 Navigation"
PORT = 15787


def register_navi():
    start_registration(PORT, {"name": DRIVER_NAME}, DRIVER_ID,
                       ssl_context=agent_core_ssl_context())


def main():
    logsafe.install()
    import rclpy
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.signals import SignalHandlerOptions

    from .navi import Q1Navi

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    executor = MultiThreadedExecutor(num_threads=2)
    bundle = DriverBundle([Q1Navi(executor)])
    try:
        handler = make_handler(lambda: bundle, DRIVER_ID, DRIVER_ID)
        with ThreadingHTTPServer(("127.0.0.1", PORT), handler) as server:
            worker = threading.Thread(target=executor.spin, name="ros2", daemon=True)

            def shutdown(_signal, _frame):
                threading.Thread(target=server.shutdown, daemon=True).start()

            signal.signal(signal.SIGTERM, shutdown)
            signal.signal(signal.SIGINT, shutdown)
            worker.start()
            try:
                register_navi()
                server.serve_forever()
            finally:
                executor.shutdown()
                worker.join()
                bundle.stop_all()
    finally:
        rclpy.shutdown()


if __name__ == "__main__":
    main()
