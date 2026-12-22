"""FR3 driver maintainers own this adapter for joint_control and vision_capture.

Keep the original arm callback's strict JSON and mounted-CA checks. The shared
snapshot_archive.acp_notify cannot express both policies. Review changes to
that helper here until it supports these constraints across drivers.
"""

import json
import logging
import os
import ssl
import time
import urllib.request
from http.client import HTTPException
from ipaddress import ip_address
from urllib.parse import urlsplit

LOG = logging.getLogger(__name__)


def _core_tls_context(url):
    host = urlsplit(url)
    loopback = host.hostname == "localhost"
    if host.hostname and not loopback:
        try:
            loopback = ip_address(host.hostname).is_loopback
        except ValueError:
            pass
    if host.scheme == "http" and loopback:
        return ssl.create_default_context()
    if host.scheme != "https":
        raise ValueError("FR3 ACP requires HTTPS except on loopback")

    ca = os.environ.get("AGENT_CORE_CA_CERT")
    if not ca:
        if loopback:
            context = ssl.SSLContext(ssl.PROTOCOL_TLS_CLIENT)
            context.check_hostname = False
            context.verify_mode = ssl.CERT_NONE
            return context
        raise RuntimeError("AGENT_CORE_CA_CERT is required for remote Core callbacks")
    context = ssl.create_default_context(cafile=ca)
    legacy_host = os.environ.get("FRANKA_CORE_LEGACY_TLS_HOST")
    if loopback or (legacy_host and host.hostname == legacy_host):
        # The legacy Core certificate is trusted by its mounted CA and has no SAN.
        context.check_hostname = False
    return context


def post_completion(action_id, status, result, tool, *, retries=0):
    """Deliver a strict JSON terminal event directly to the configured FR3 Core."""
    url = (os.environ.get("AGENT_CORE_URL") or "https://127.0.0.1:15678").rstrip("/")
    body = {"action_id": action_id, "status": status, "result": result,
            "tool": tool, "ts": time.time()}
    try:
        payload = json.dumps(body, allow_nan=False).encode()
    except (TypeError, ValueError):
        LOG.error("ACP callback failed for %s: invalid JSON payload", action_id)
        return False

    context = _core_tls_context(url)
    opener = urllib.request.build_opener(
        urllib.request.ProxyHandler({}), urllib.request.HTTPSHandler(context=context))
    failure = "no delivery attempts"
    for attempt in range(retries + 1):
        if attempt:
            time.sleep(0.5 * 2 ** (attempt - 1))
        request = urllib.request.Request(url + "/api/acp/complete", data=payload,
                                         headers={"Content-Type": "application/json"})
        try:
            with opener.open(request, timeout=3) as response:
                ack = json.load(response)
            if (isinstance(ack, dict) and ack.get("ok") is True
                    and ack.get("action_id") == action_id):
                return True
            failure = "unexpected action acknowledgement"
        except (HTTPException, OSError, ValueError) as exc:
            failure = str(exc)
    LOG.error("ACP callback failed for %s: %s", action_id, failure)
    return False
