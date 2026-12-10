"""Independent Q1 TTS Driver exposing the G1-compatible actuator."""
import signal
import os
import threading
from pathlib import Path
from http.server import ThreadingHTTPServer

from ament_index_python.packages import get_package_share_directory
from common.vendor_runtime import DualDomainROS2, DriverBundle, load_config, make_handler, start_registration
from tts import NativeTtsCard

DRIVER_ID = "primebot-q1-native-tts-driver"
SERVER_NAME = "primebot-q1-native-tts-bundle"
DEFAULT_PORT = 15795


def run():
    from common import logsafe
    logsafe.install()
    config = load_config(__file__)
    port = config.get("mcp_port", DEFAULT_PORT)
    if type(port) is not int or not 15700 <= port <= 15799:
        raise ValueError("MCP port must be an integer in 15700-15799")
    profile = str(Path(get_package_share_directory("aimdk_msgs")) / "config/fastdds_profiles.xml")
    os.environ.update(FASTRTPS_DEFAULT_PROFILES_FILE=profile, FASTDDS_DEFAULT_PROFILES_FILE=profile)
    if os.environ.get("Q1_ROBOT_IP"):
        os.environ["ROS_LOCALHOST_ONLY"] = "0"
    ros2 = DualDomainROS2(int(config.get("robot_domain_id", 0)), None)
    bundle = server = None

    def shutdown(*_):
        threading.Thread(target=server.shutdown, daemon=True).start()

    try:
        ros2.start_spin()
        bundle = DriverBundle([NativeTtsCard(ros2)])
        server = ThreadingHTTPServer(("127.0.0.1", port), make_handler(lambda: bundle, SERVER_NAME, DRIVER_ID))
        server.daemon_threads = True
        for sig in (signal.SIGTERM, signal.SIGINT):
            signal.signal(sig, shutdown)
        bundle.start_all()  # Starts the ROS client; vendor actions wait for explicit card calls.
        start_registration(server.server_port, config, DRIVER_ID, advertise_host="127.0.0.1")
        print("Q1_NATIVE_TTS_LISTENING=127.0.0.1:%d" % server.server_port, flush=True)
        server.serve_forever()
    finally:
        if bundle:
            bundle.stop_all()
        if server:
            server.server_close()
        ros2.shutdown()


if __name__ == "__main__":
    run()
