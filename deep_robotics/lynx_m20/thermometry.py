"""Read configured thermal rules from a verified camera endpoint."""

from __future__ import annotations

import json
import math
import os
from urllib.parse import urlsplit
from urllib.request import HTTPDigestAuthHandler, HTTPPasswordMgrWithDefaultRealm
from urllib.request import HTTPRedirectHandler, build_opener

from common.vendor_runtime import action_schema, tool


class _NoRedirect(HTTPRedirectHandler):
    def redirect_request(self, *args, **kwargs):
        return None


def rule_temperatures(payload):
    try:
        rows = payload["ThermometryRulesTemperatureInfoList"]["ThermometryRulesTemperatureInfo"]
    except (TypeError, KeyError) as exc:
        raise ValueError("invalid temperature response") from exc
    if not isinstance(rows, list) or len(rows) > 128:
        raise ValueError("invalid rule list")
    output = []
    for row in rows:
        if not isinstance(row, dict) or type(row.get("id")) is not int:
            raise ValueError("invalid rule")
        if row.get("isFreezeData") is True:
            output.append({"rule_id": row["id"], "state": "frozen"})
            continue
        low, mean, high = (row.get(k) for k in ("minTemperature", "averageTemperature", "maxTemperature"))
        if not all(type(x) in (int, float) and math.isfinite(x) for x in (low, mean, high)):
            raise ValueError("invalid temperature")
        if not low <= mean <= high:
            raise ValueError("inverted temperature range")
        output.append({"rule_id": row["id"], "min_c": low, "mean_c": mean, "max_c": high})
    return output


class Thermometry:
    def __init__(self, config):
        self.config = config

    def get_tool(self):
        return tool("thermometry", "sensor", "读取已配置的红外测温规则",
                    action_schema({"query": ([], "读取摄氏温度")}, {}))

    def start(self): pass
    def stop(self): pass

    def dispatch(self, action, args):
        if action == "info":
            return {"state": "configured" if self._endpoint() else "unavailable"}
        if action not in ("thermometry", "query"):
            return {"state": "error", "error": "unsupported_action"}
        url = self._endpoint()
        if not url:
            return {"state": "unavailable", "reason": "source_or_units_unverified"}
        handlers = [_NoRedirect()]
        user = os.environ.get("M20_THERMOMETRY_USERNAME")
        password = os.environ.get("M20_THERMOMETRY_PASSWORD")
        if user is not None and password is not None:
            manager = HTTPPasswordMgrWithDefaultRealm()
            manager.add_password(None, url, user, password)
            handlers.append(HTTPDigestAuthHandler(manager))
        try:
            with build_opener(*handlers).open(url, timeout=3) as response:
                payload = response.read(256 * 1024 + 1)
            if len(payload) > 256 * 1024:
                raise ValueError("response too large")
            return {"state": "received", "unit": "C", "rules": rule_temperatures(json.loads(payload))}
        except (OSError, ValueError):
            return {"state": "unavailable", "reason": "request_or_payload_failed"}

    def _endpoint(self):
        url = self.config.get("endpoint")
        if self.config.get("celsius_verified") is not True or not isinstance(url, str):
            return None
        try:
            parts = urlsplit(url)
            if parts.scheme == "https" and parts.hostname and not parts.username and not parts.password:
                return url
        except ValueError:
            pass
        return None
