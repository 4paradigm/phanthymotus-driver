"""Standalone MCP server for the Helios home/auto-charge card."""

from common import logsafe

logsafe.install()

import os
import signal
import threading
from http.server import ThreadingHTTPServer

from common.vendor_runtime import DriverBundle, load_config, make_handler

from types import SimpleNamespace

from .card import HomeCard
from .charger import ChargerReader, ChargerSensor
from common.vendor_runtime import start_registration


def main():
    config = load_config(__file__)
    port = int(config["mcp_port"])
    reader = ChargerReader(config)
    reader.start()
    ros2 = None
    executor = None
    context = None
    try:
        import rclpy
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        context = Context()
        rclpy.init(context=context, domain_id=int(config.get("ros_domain_id", 42)))
        executor = SingleThreadedExecutor(context=context)
        ros2 = SimpleNamespace(ctx_core=context, executor_core=executor)
        threading.Thread(target=executor.spin, name="helios-home-ros", daemon=True).start()
    except Exception as exc:
        print(f"[home] ROS unavailable: {exc}", flush=True)
    bundle = DriverBundle([HomeCard(config, charger=reader),
                           ChargerSensor(config, reader, ros2)])
    server = ThreadingHTTPServer(("127.0.0.1", port),
                                 make_handler(lambda: bundle, "rokae-home", "rokae-helios-home-driver"))
    stopping = threading.Event()

    def shutdown(_signum, _frame):
        if not stopping.is_set():
            stopping.set()
            threading.Thread(target=server.shutdown, daemon=True).start()

    signal.signal(signal.SIGTERM, shutdown)
    signal.signal(signal.SIGINT, shutdown)
    try:
        bundle.start_all()
        # CA-pinned (fails closed without AGENT_CORE_CA_CERT or on http://).
        start_registration(port, config, "rokae-helios-home-driver",
                           ca_cert=os.environ.get("AGENT_CORE_CA_CERT") or "")
        print(f"[home] MCP listening on 127.0.0.1:{port}", flush=True)
        server.serve_forever()
    finally:
        bundle.stop_all()
        reader.stop()
        if executor is not None:
            executor.shutdown()
        if context is not None:
            try:
                import rclpy
                rclpy.shutdown(context=context)
            except Exception:
                pass
        server.server_close()


if __name__ == "__main__":
    main()
