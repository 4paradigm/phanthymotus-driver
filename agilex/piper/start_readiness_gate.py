"""Use immediately before enabling recording or the first model action."""

import json
import urllib.request


class NotReady(RuntimeError):
    """The shared PiPER start condition could not be verified."""


def require_ready(profile: str, port: int = 15741, *, timeout: float = 2.0) -> dict:
    """Return the live, profile-bound result or block the calling workflow."""
    if not isinstance(profile, str) or not profile:
        raise ValueError('A task start profile is required')
    if type(port) is not int or not 1 <= port <= 65535:
        raise ValueError('port must be a valid local PiPER MCP port')
    request = urllib.request.Request(
        f'http://127.0.0.1:{port}/mcp',
        data=json.dumps({
            'jsonrpc': '2.0', 'id': 1, 'method': 'tools/call',
            'params': {'name': 'piper_start_readiness', 'arguments': {'action': 'check', 'profile': profile}},
        }).encode('utf-8'),
        headers={'Content-Type': 'application/json'},
        method='POST',
    )
    try:
        with urllib.request.build_opener(urllib.request.ProxyHandler({})).open(request, timeout=timeout) as response:
            envelope = json.load(response)
        result = json.loads(envelope['result']['content'][0]['text'])
    except (OSError, KeyError, IndexError, TypeError, ValueError) as exc:
        raise NotReady('PiPER start readiness could not be verified over local MCP') from exc
    if not isinstance(result, dict):
        raise NotReady('PiPER start readiness returned an invalid result')
    if result.get('profile') != profile or result.get('ready') is not True or result.get('readiness') != 'ready':
        raise NotReady(f'PiPER task start blocked: {result.get("blockers") or result.get("readiness")}')
    return result
