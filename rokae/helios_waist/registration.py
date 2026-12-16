"""CA-pinned registration loop scoped to the Helios waist driver."""

import json
import os
import ssl
import threading
import time
import urllib.parse
import urllib.request


def start_registration(port, config, driver_id, ca_cert=None,
                       advertise_host="localhost"):
    url = os.environ.get("AGENT_CORE_URL", "https://localhost:15678")
    parsed = urllib.parse.urlsplit(url)
    if parsed.scheme != "https":
        raise RuntimeError("AGENT_CORE_URL must use https for registration")
    if not ca_cert:
        raise RuntimeError(
            "AGENT_CORE_CA_CERT is required for authenticated Core registration")
    payload = json.dumps({
        "id": driver_id,
        "name": config.get("name", driver_id),
        "url": f"http://{advertise_host}:{port}/mcp",
        "transport": "http",
        "category": "driver",
    }).encode()
    context = ssl.create_default_context(cafile=ca_cert)
    context.check_hostname = False

    def loop():
        announced = False
        failures = 0
        while True:
            try:
                request = urllib.request.Request(
                    f"{url}/api/mcp", data=payload,
                    headers={"Content-Type": "application/json"}, method="POST")
                with urllib.request.urlopen(request, timeout=3, context=context):
                    pass
                if not announced:
                    print(f"[register] registered {config.get('name', driver_id)} "
                          f"at http://{advertise_host}:{port}/mcp", flush=True)
                    announced = True
                failures = 0
                time.sleep(30)
            except Exception as exc:
                failures += 1
                if failures == 1 or failures % 12 == 0:
                    kind = type(exc).__name__[:80]
                    print(f"[register] attempt {failures} failed ({kind}); retrying in 5s",
                          flush=True)
                time.sleep(5)

    threading.Thread(target=loop, daemon=True, name="register").start()
