"""Helios admission replies and Core certificate handling."""

from concurrent.futures import Future
import os
import ssl
from urllib.parse import urlsplit


class AdmittedAction(str):
    """Only the admitting tool's MCP reply may release its ACP completion."""

    response_mark = "helios_admitted"

    def __new__(cls, tool_name, action_id):
        action = super().__new__(cls, action_id)
        action.tool_name = tool_name
        action.written = Future()
        return action


def response_sent(tool_name, action_id):
    if isinstance(action_id, AdmittedAction) and action_id.tool_name == tool_name:
        if not action_id.written.done():
            action_id.written.set_result(None)


def core_tls_context(endpoint):
    core = urlsplit(endpoint)
    if core.scheme != "https" or not core.hostname:
        raise ValueError("AGENT_CORE_URL 必须是 HTTPS 地址")
    cert = os.environ.get("AGENT_CORE_CA_CERT", "/run/helios-core-ca/cert.pem")
    context = ssl.create_default_context(cafile=cert)
    # Core uses its mounted self-signed certificate across deployment aliases.
    # Keep CERT_REQUIRED with that trust file; its CN does not identify the URL host.
    context.check_hostname = False
    return context
