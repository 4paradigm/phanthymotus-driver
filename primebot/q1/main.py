"""Motus MCP entry point for the PrimeBot Q1 Explorer."""
import signal
from http.server import ThreadingHTTPServer
from threading import Event, Thread

from common import logsafe
from common.vendor_runtime import (DriverBundle, DualDomainROS2, configure_cyclonedds,
                                   load_config, resolve_namespace, start_registration)
from acp import make_handler
from battery import BatteryCard
from loco import LocoCard
from loco_state import LocoStateCard


def build_plugins(config, namespace, ros):
    loco_state = LocoStateCard(namespace, ros)
    loco = LocoCard()
    battery = BatteryCard(namespace, ros, config["ros"]["robot_domain_id"], loco_state.samples, commands=loco.robot_end)
    return [loco_state, battery, loco]


def main():
    logsafe.install()
    config = load_config(__file__)
    namespace = resolve_namespace(config)
    interface = configure_cyclonedds(config)
    domains = config["ros"]
    ros = DualDomainROS2(domains["robot_domain_id"], domains["core_domain_id"])
    bundle = DriverBundle(build_plugins(config, namespace, ros))
    driver_id = "primebot-q1-driver"
    handler = make_handler(lambda: bundle, "primebot-q1-device-bundle", driver_id)
    port = config["mcp_port"]
    print(f"[bundle] {driver_id} namespace={namespace} interface={interface} port={port}", flush=True)
    stopping = Event()
    try:
        with ThreadingHTTPServer(("", port), handler) as server:
            def shutdown(signum, frame):
                if not stopping.is_set():
                    stopping.set()
                    Thread(target=server.shutdown, daemon=True).start()

            signal.signal(signal.SIGTERM, shutdown)
            signal.signal(signal.SIGINT, shutdown)
            ros.start_spin()
            bundle.start_all()
            start_registration(port, config, driver_id)
            server.serve_forever()
    finally:
        bundle.stop_all()
        ros.shutdown()


if __name__ == "__main__":
    main()
