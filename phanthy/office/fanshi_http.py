"""JSON transport shared by the Office Fanshi+ cards."""
import json
import os
import re
import ssl
from urllib.error import HTTPError
from urllib.parse import urlsplit
from urllib.request import Request, HTTPRedirectHandler, HTTPSHandler, build_opener


def parse_group_id(value):
    if not re.fullmatch(r"[0-9]{1,20}", str(value)) or int(value) <= 0:
        raise ValueError("群 ID 必须是正整数。")
    return int(value)


class _NoRedirect(HTTPRedirectHandler):
    def redirect_request(self, req, fp, code, msg, headers, newurl):
        return None


def post_json(url, payload, timeout=15, context=None, *, headers=None):
    handlers = [_NoRedirect()]
    if context is not None:
        handlers.append(HTTPSHandler(context=context))
    opener = build_opener(*handlers)
    request = Request(url, data=json.dumps(payload, ensure_ascii=False).encode("utf-8"),
                      headers={"Content-Type": "application/json", **(headers or {})}, method="POST")
    try:
        with opener.open(request, timeout=timeout) as response:
            return response.status, response.read(65_537)
    except HTTPError as exc:
        with exc:
            return exc.code, exc.read(65_537)


def agent_core():
    """Return the loopback Agent Core endpoint and its TLS context.

    Only this local Core may be relaxed; Webhook TLS checks are never relaxed.
    """
    endpoint = os.environ.get("AGENT_CORE_URL", "https://localhost:15678").rstrip("/")
    parsed = urlsplit(endpoint)
    if parsed.scheme not in ("http", "https") or parsed.hostname not in ("localhost", "127.0.0.1", "::1"):
        raise ValueError("Expected a loopback Agent Core endpoint")
    context = None
    if parsed.scheme == "https":
        # The repository's loopback ACP endpoint uses a self-signed certificate.
        context = ssl.create_default_context()
        context.check_hostname = False
        context.verify_mode = ssl.CERT_NONE
    return endpoint, context
