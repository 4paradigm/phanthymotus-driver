"""Send the outcome of one Q1 SDK request to the Core on the same host."""
import http.client
import json
import os
import ssl
import time
from urllib.parse import urlsplit


def post_result(action_id, status, result):
    """Report request processing; the payload separately describes physical confirmation."""
    try:
        base = urlsplit(os.environ.get("AGENT_CORE_URL", "https://localhost:15678"))
        if (base.scheme not in {"http", "https"} or base.hostname not in {"localhost", "127.0.0.1", "::1"}
                or base.username is not None or base.password is not None or base.path not in {"", "/"}
                or base.query or base.fragment):
            raise ValueError("ACP requires a loopback Core URL")
        if not action_id or status not in {"completed", "cancelled", "error"}:
            raise ValueError("invalid ACP action ID or status")
        port = base.port
        body = json.dumps({"action_id": action_id, "tool": "preset_postures", "status": status,
                           "result": result, "ts": time.time()}, ensure_ascii=False).encode("utf-8")
    except (TypeError, ValueError) as exc:
        print(f"[q1] ACP report for {action_id} failed: {exc}", flush=True)
        return False

    # Host-network Core uses a self-signed certificate. Connect directly to
    # loopback without proxies or redirects; only repeat the notification.
    for attempt in range(3):
        if base.scheme == "https":
            conn = http.client.HTTPSConnection(base.hostname, port, timeout=2,
                                               context=ssl._create_unverified_context())
        else:
            conn = http.client.HTTPConnection(base.hostname, port, timeout=2)
        try:
            conn.request("POST", "/api/acp/complete", body, {"Content-Type": "application/json"})
            response = conn.getresponse()
            if response.status == 200:
                ack = json.loads(response.read(4096))
                if isinstance(ack, dict) and ack.get("ok") is True and ack.get("action_id") == action_id:
                    return True
                failure = "Core did not acknowledge this action ID"
                break
            failure = f"HTTP {response.status}"
            if response.status not in {408, 429} and response.status < 500:
                break
        except ValueError:
            failure = "invalid Core acknowledgement"
            break
        except (OSError, http.client.HTTPException) as exc:
            failure = type(exc).__name__
        finally:
            conn.close()
        if attempt < 2:
            time.sleep(0.25 * (attempt + 1))
    print(f"[q1] ACP report for {action_id} failed: {failure}", flush=True)
    return False
