"""ACP completion delivery with response-sent barrier for async ArmCafe actions."""

from __future__ import annotations

import json
import os
import ssl
import threading
import time
from typing import Any, Callable
from urllib.request import Request, urlopen


class AdmittedAction(str):
    """An action_id marked so vendor_runtime notifies plugins after writing the HTTP reply."""

    __slots__ = ()
    response_mark = "armcafe_admitted"


class ResponseGate:
    """Per-action barrier ensuring ACP callbacks never overtake the MCP dispatch reply."""

    def __init__(self):
        self._lock = threading.Lock()
        self._events: dict[str, threading.Event] = {}

    def open(self, action_id: str) -> None:
        with self._lock:
            self._events[str(action_id)] = threading.Event()

    def release(self, action_id: str) -> None:
        with self._lock:
            event = self._events.get(str(action_id))
        if event is not None:
            event.set()

    def close(self, action_id: str) -> None:
        with self._lock:
            event = self._events.pop(str(action_id), None)
        if event is not None:
            event.set()

    def wait(self, action_id: str, timeout_s: float = 10.0) -> bool:
        with self._lock:
            event = self._events.get(str(action_id))
        if event is None:
            return True
        try:
            return event.wait(timeout=max(0.0, float(timeout_s)))
        finally:
            with self._lock:
                self._events.pop(str(action_id), None)


def build_acp_ssl_context() -> ssl.SSLContext:
    """Build verified TLS context for Agent Core ACP completion callback."""
    ca_cert = os.environ.get("AGENT_CORE_CA_CERT", "").strip()
    if not ca_cert:
        raise RuntimeError("AGENT_CORE_CA_CERT is required for HTTPS Agent Core ACP completion")
    if not os.path.isfile(ca_cert):
        raise RuntimeError(f"AGENT_CORE_CA_CERT file not found: {ca_cert}")
    context = ssl.create_default_context(cafile=ca_cert)
    # Agent Core uses a self-signed cert without SAN (see README_dev.md);
    # keep CA chain pinning (CERT_REQUIRED) while disabling hostname check.
    context.check_hostname = False
    context.verify_mode = ssl.CERT_REQUIRED
    return context


def post_acp_complete(
    action_id: str,
    status: str,
    result: dict[str, Any],
    tool_name: str,
    *,
    retries: int = 2,
    timeout_s: float = 5.0,
) -> bool:
    """POST terminal ACP completion event to Agent Core."""
    base_url = os.environ.get("AGENT_CORE_URL", "https://localhost:15678").rstrip("/")
    payload = json.dumps(
        {
            "action_id": str(action_id),
            "status": status,
            "result": result,
        },
        ensure_ascii=False,
    ).encode("utf-8")
    try:
        context = build_acp_ssl_context() if base_url.startswith("https://") else None
    except Exception as exc:
        print(
            f"[{tool_name}] ACP completion refused for {action_id} ({type(exc).__name__}): {exc}",
            flush=True,
        )
        return False
    attempts = max(1, int(retries) + 1)
    for attempt in range(attempts):
        try:
            req = Request(
                f"{base_url}/api/acp/complete",
                data=payload,
                headers={"Content-Type": "application/json"},
                method="POST",
            )
            with urlopen(req, timeout=timeout_s, context=context):
                return True
        except Exception as exc:
            if attempt + 1 >= attempts:
                print(
                    f"[{tool_name}] ACP completion failed for {action_id} ({type(exc).__name__}): {exc}",
                    flush=True,
                )
                return False
            time.sleep(0.3 * (attempt + 1))
    return False


class AcpNotifier:
    """Coordinates response_sent gating and ACP completion delivery for a plugin."""

    def __init__(
        self,
        tool_name: str,
        *,
        notify: Callable[[str, str, dict[str, Any]], None] | None = None,
        response_timeout_s: float = 10.0,
        retries: int = 2,
    ):
        self.tool_name = tool_name
        self._notify = notify
        self._response_timeout_s = float(response_timeout_s)
        self._retries = int(retries)
        self._gate = ResponseGate()

    def admit(self, action_id: str) -> AdmittedAction:
        self._gate.open(action_id)
        return AdmittedAction(action_id)

    def response_sent(self, action_id: Any) -> None:
        if isinstance(action_id, AdmittedAction):
            self._gate.release(str(action_id))

    def cancel_gate(self, action_id: str) -> None:
        self._gate.close(str(action_id))

    def emit(self, action_id: str, status: str, result: dict[str, Any]) -> None:
        if not self._gate.wait(action_id, self._response_timeout_s):
            print(
                f"[{self.tool_name}] dispatch response not confirmed after "
                f"{self._response_timeout_s:g}s; emitting ACP completion for {action_id} anyway",
                flush=True,
            )
        if self._notify is not None:
            self._notify(str(action_id), status, result)
        else:
            post_acp_complete(str(action_id), status, result, self.tool_name, retries=self._retries)
