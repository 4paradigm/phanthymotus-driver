"""Report a terminal Q1 action to the local Motus Core."""
import http.client
import json
import os
import ssl
import time
from urllib.parse import urlsplit


def post_terminal(request_id, status, result):
    """Return whether Core acknowledged this specific action's terminal report."""
    if not request_id or status not in {"completed", "error", "cancelled"}:
        print(f"[q1] invalid ACP terminal report for {request_id!r}", flush=True)
        return False
    if status == "completed" and result.get("execution_confirmed") is not True:
        print(f"[q1] refusing unconfirmed ACP completion for {request_id}", flush=True)
        return False
    try:
        base = urlsplit(os.environ.get("AGENT_CORE_URL", "https://localhost:15678"))
        if (base.scheme not in {"https", "http"} or base.hostname not in {"localhost", "127.0.0.1", "::1"}
                or base.username is not None or base.password is not None or base.path not in {"", "/"}
                or base.query or base.fragment):
            raise ValueError("expected a loopback Core URL")
        port = base.port
        payload = json.dumps({"action_id": request_id, "status": status, "result": result,
                              "tool": "preset_postures", "ts": time.time()}, ensure_ascii=False).encode("utf-8")
    except (ValueError, TypeError) as exc:
        print(f"[q1] invalid ACP configuration or payload for {request_id}: {exc}", flush=True)
        return False

    # The standard Core uses a self-signed local certificate. Connect directly
    # to loopback, without following redirects or using a proxy.
    context = None
    if base.scheme == "https":
        context = ssl.create_default_context()
        context.check_hostname = False
        context.verify_mode = ssl.CERT_NONE
    for attempt in range(3):
        if context is None:
            conn = http.client.HTTPConnection(base.hostname, port, timeout=2)
        else:
            conn = http.client.HTTPSConnection(base.hostname, port, timeout=2, context=context)
        try:
            conn.request("POST", "/api/acp/complete", payload, {"Content-Type": "application/json"})
            response = conn.getresponse()
            if response.status != 200:
                print(f"[q1] ACP report for {request_id} returned HTTP {response.status}", flush=True)
                return False
            reply = json.loads(response.read(4096))
            if isinstance(reply, dict) and reply.get("ok") is True and reply.get("action_id") == request_id:
                return True
            print(f"[q1] Core did not acknowledge ACP report for {request_id}", flush=True)
            return False
        except ValueError:
            print(f"[q1] invalid ACP response for {request_id}", flush=True)
            return False
        except (OSError, http.client.HTTPException) as exc:
            if attempt == 2:
                print(f"[q1] ACP report failed for {request_id}: {type(exc).__name__}", flush=True)
                return False
        finally:
            conn.close()
        time.sleep(0.25 * (attempt + 1))
