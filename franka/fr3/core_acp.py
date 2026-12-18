"""Agent Core completion transport shared by FR3 cards."""

import os
import ssl
from ipaddress import ip_address
from urllib.parse import urlsplit

from common.snapshot_archive import acp_notify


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
            return ssl._create_unverified_context()
        raise RuntimeError("AGENT_CORE_CA_CERT is required for remote Core callbacks")
    context = ssl.create_default_context(cafile=ca)
    if loopback or host.hostname == "phanthy-motus":
        # The legacy Core certificate is trusted by its mounted CA and has no SAN.
        context.check_hostname = False
    return context


def post_completion(action_id, status, result, tool, *, retries=0):
    url = os.environ.get("AGENT_CORE_URL") or "https://localhost:15678"
    return acp_notify(action_id, status, result, tool, retries=retries, verify_ack=True,
                      url=url, context=_core_tls_context(url), direct=True)
