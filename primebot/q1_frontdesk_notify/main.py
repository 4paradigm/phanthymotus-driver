"""MCP service for the Q1 front desk notification card."""
import os
import signal
import threading
from http.server import ThreadingHTTPServer
from pathlib import Path

from common import logsafe
from common.vendor_runtime import DriverBundle, make_handler, start_registration
from .notify import FeishuConfig, FrontDeskNotify

DRIVER_ID = "primebot-q1-frontdesk-notify"
DISPLAY_NAME = "PrimeBot Q1 Front Desk Notify"
PORT = 15796


def main():
    logsafe.install()
    card = FrontDeskNotify(FeishuConfig.from_env(os.environ), Path("/state/notifications.db"))
    card.start()
    bundle = DriverBundle([card])
    handler = make_handler(lambda: bundle, DISPLAY_NAME, DRIVER_ID)
    with ThreadingHTTPServer(("127.0.0.1", PORT), handler) as server:
        def stop(_signum, _frame):
            threading.Thread(target=server.shutdown, daemon=True).start()

        signal.signal(signal.SIGTERM, stop)
        signal.signal(signal.SIGINT, stop)
        start_registration(PORT, {"name": DISPLAY_NAME}, DRIVER_ID)
        server.serve_forever()


if __name__ == "__main__":
    main()
