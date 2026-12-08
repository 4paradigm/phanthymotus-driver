"""Independent Q1 native TTS: HTTP only in the parent, ROS only in SDK workers."""
import argparse
import hashlib
import json
from pathlib import Path
import signal
import threading
import urllib.request
from http.server import ThreadingHTTPServer

from common.vendor_runtime import DriverBundle, load_config, make_handler, start_registration
from tts import NativeTtsCard

DRIVER_ID = "primebot-q1-native-tts-driver"
SERVER_NAME = "primebot-q1-native-tts-bundle"
DEFAULT_PORT = 15795


class NativeTtsService:
    def __init__(self, port, card=None, *, enable_notifications=True):
        self.card = card if card is not None else NativeTtsCard(
            0, enable_notifications=enable_notifications)
        self.bundle = DriverBundle([self.card])
        self.server = ThreadingHTTPServer(
            ("127.0.0.1", port), make_handler(lambda: self.bundle, SERVER_NAME, DRIVER_ID))
        self.server.daemon_threads = True

    @property
    def port(self):
        return self.server.server_address[1]

    def close(self):
        self.bundle.stop_all()
        self.server.server_close()


def offline_check():
    """Exercise the real MCP handler with vendor actions forbidden."""
    class NoHardwareTransport:
        closed = False
        calls = 0

        def resume(self):
            self.closed = False

        def close(self):
            self.closed = True

        def call(self, *args, **kwargs):
            self.calls += 1
            raise AssertionError("No physical request is allowed in an offline check")

    transport = NoHardwareTransport()
    service = NativeTtsService(0, NativeTtsCard(0, transport, enable_notifications=False))
    service.bundle.start_all()
    thread = threading.Thread(target=service.server.serve_forever, daemon=True)
    thread.start()
    opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))

    def rpc(method):
        request = urllib.request.Request(
            "http://127.0.0.1:%d/mcp" % service.port,
            data=json.dumps({"jsonrpc": "2.0", "id": 1, "method": method, "params": {}}).encode(),
            headers={"Content-Type": "application/json"})
        with opener.open(request, timeout=3) as response:
            return json.load(response)["result"]

    try:
        if rpc("initialize")["serverInfo"]["name"] != SERVER_NAME:
            raise RuntimeError("Unexpected server identity")
        tools = rpc("tools/list")["tools"]
        if [(t["name"], t["type"]) for t in tools] != [("tts", "actuator")]:
            raise RuntimeError("The independent service must expose only native TTS")
        if tools[0]["inputSchema"]["x-resource"] != "mouth":
            raise RuntimeError("Native TTS resource contract changed")
        if "x-hooks" in tools[0]["inputSchema"]:
            raise RuntimeError("Manual mode must not register automatic notifications")
        if transport.calls:
            raise RuntimeError("Unexpected physical request")
        print(json.dumps({"tools": ["tts"], "parent_ros_contexts_created": 0,
                          "telemetry_readers_started": 0, "vendor_requests_sent": 0,
                          "core_registration_attempts": 0, "automatic_notification_hooks": False}))
    finally:
        service.server.shutdown()
        thread.join(timeout=3)
        service.close()
    print("Q1_INDEPENDENT_TTS_OFFLINE_CHECK_PASSED")


def verify_sources():
    root = Path(__file__).parent
    expected = json.loads((root / "image_sources.json").read_text())
    for name, digest in expected.items():
        if Path(name).name != name or hashlib.sha256((root / name).read_bytes()).hexdigest() != digest:
            raise RuntimeError("Independent TTS source mismatch")


def run():
    from common import logsafe
    logsafe.install()
    config = load_config(__file__)
    port = config.get("mcp_port", DEFAULT_PORT)
    if type(port) is not int or not 15700 <= port <= 15799:
        raise ValueError("MCP port must be an integer in 15700-15799")
    enable_notifications = config.get("enable_notifications", True)
    if type(enable_notifications) is not bool:
        raise ValueError("enable_notifications must be a YAML boolean")
    service = NativeTtsService(port, enable_notifications=enable_notifications)
    stopping = threading.Event()

    def shutdown(_signum, _frame):
        if not stopping.is_set():
            stopping.set()
            service.bundle.stop_all()
            threading.Thread(target=service.server.shutdown, daemon=True).start()

    try:
        signal.signal(signal.SIGTERM, shutdown)
        signal.signal(signal.SIGINT, shutdown)
        service.bundle.start_all()  # Resumes admission only; no SDK request or ROS node.
        start_registration(service.port, config, DRIVER_ID, advertise_host="127.0.0.1")
        print("Q1_NATIVE_TTS_LISTENING=127.0.0.1:%d" % service.port, flush=True)
        service.server.serve_forever()
    finally:
        service.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--offline-check", action="store_true")
    args = parser.parse_args()
    if args.offline_check:
        verify_sources()
        offline_check()
    else:
        run()
