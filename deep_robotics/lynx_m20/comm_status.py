"""Pure ROS-free Lynx M20 robot-driver communication status aggregation."""

from __future__ import annotations

import math
from typing import Any

DEFAULT_STALE_AFTER_S = 3.0
DEFAULT_PUBLISH_INTERVAL_S = 1.0
MAX_PUBLISH_INTERVAL_S = 60.0


def validate_positive_float(raw: object, name: str, *, upper: float | None = None) -> float:
    if isinstance(raw, bool) or not isinstance(raw, (int, float)):
        bound = f"in (0, {upper:g}]" if upper is not None else "positive"
        raise ValueError(f"comm_status.{name} must be a {bound} number")
    value = float(raw)
    if not math.isfinite(value) or value <= 0.0 or (upper is not None and value > upper):
        bound = f"in (0, {upper:g}]" if upper is not None else "positive"
        raise ValueError(f"comm_status.{name} must be a {bound} number")
    return value


def _finite_number(value: object) -> float | None:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    numeric = float(value)
    return numeric if math.isfinite(numeric) else None


def summarize_dds_robot(
    streams: dict[str, dict[str, Any]],
    *,
    stale_after_s: float = DEFAULT_STALE_AFTER_S,
) -> dict[str, Any]:
    """Summarize robot-side Fast DDS (Domain 0) telemetry link liveness."""
    normalized: dict[str, dict[str, Any]] = {}
    fresh_streams = 0
    stale_streams = 0
    discovered_streams = 0
    min_age_s: float | None = None

    for name in sorted(streams):
        entry = streams[name] or {}
        robot_topic = entry.get("robot_topic")
        raw_pubs = entry.get("publisher_count")
        pub_count = raw_pubs if type(raw_pubs) is int and raw_pubs >= 0 else None
        age_s = _finite_number(entry.get("sample_age_s"))
        if age_s is not None and age_s < 0.0:
            age_s = 0.0

        fresh = age_s is not None and age_s <= stale_after_s
        if pub_count is not None and pub_count > 0:
            discovered_streams += 1
        if fresh:
            fresh_streams += 1
        elif age_s is not None:
            stale_streams += 1

        if age_s is not None and (min_age_s is None or age_s < min_age_s):
            min_age_s = age_s

        if fresh:
            stream_status = "fresh"
        elif age_s is not None:
            stream_status = "stale"
        elif pub_count is not None and pub_count > 0:
            stream_status = "waiting"
        elif pub_count == 0:
            stream_status = "no_publisher"
        else:
            stream_status = "unknown"

        normalized[name] = {
            "robot_topic": robot_topic,
            "status": stream_status,
            "publisher_count": pub_count,
            "sample_age_ms": None if age_s is None else round(age_s * 1_000, 1),
            "fresh": fresh,
        }

    total_streams = len(normalized)
    if total_streams == 0:
        status = "unavailable"
    elif fresh_streams > 0:
        status = "healthy"
    elif stale_streams > 0:
        status = "stale"
    elif discovered_streams > 0:
        status = "waiting"
    else:
        status = "no_publisher"

    return {
        "status": status,
        "total_streams": total_streams,
        "discovered_streams": discovered_streams,
        "fresh_streams": fresh_streams,
        "stale_streams": stale_streams,
        "last_rx_age_ms": None if min_age_s is None else round(min_age_s * 1_000, 1),
        "stale_after_s": stale_after_s,
        "streams": normalized,
    }


def summarize_core_bridge(
    core_errors: dict[str, str] | None,
    *,
    worker_alive: bool | None = None,
) -> dict[str, Any]:
    """Summarize Agent Core DDS Bridge (Domain 42) health."""
    if core_errors is None:
        return {
            "status": "worker_exited" if worker_alive is False else "unavailable",
            "error_count": 0,
            "errors": {},
        }
    clean_errors = {str(topic): str(reason) for topic, reason in sorted(core_errors.items())}
    if worker_alive is False or any(reason == "worker_exited" for reason in clean_errors.values()):
        status = "worker_exited"
    elif clean_errors:
        status = "degraded"
    else:
        status = "healthy"
    return {
        "status": status,
        "error_count": len(clean_errors),
        "errors": clean_errors,
    }


def summarize_comm_status(
    native_comm: dict[str, Any],
    dds_streams: dict[str, dict[str, Any]],
    core_errors: dict[str, str] | None,
    *,
    stale_after_s: float = DEFAULT_STALE_AFTER_S,
    core_worker_alive: bool | None = None,
) -> dict[str, Any]:
    """Aggregate native TCP/UDP, robot Fast DDS, and CoreBridge communication health."""
    tcp = dict(native_comm.get("tcp") or {})
    udp = dict(native_comm.get("udp") or {})
    dds_robot = summarize_dds_robot(dds_streams, stale_after_s=stale_after_s)
    core_bridge = summarize_core_bridge(core_errors, worker_alive=core_worker_alive)

    tcp_status = str(tcp.get("status", "unknown"))
    udp_status = str(udp.get("status", "unknown"))
    dds_status = dds_robot["status"]
    core_status = core_bridge["status"]

    degraded_links: list[str] = []
    if tcp_status in ("failed", "stale"):
        degraded_links.append("tcp")
    if udp_status == "error":
        degraded_links.append("udp")
    if dds_status in ("stale", "no_publisher"):
        degraded_links.append("dds_robot")
    if core_status in ("degraded", "worker_exited"):
        degraded_links.append("core_bridge")

    core_ok = core_status in ("healthy", "unavailable")
    udp_ok = udp_status != "error"

    if core_status == "worker_exited":
        overall = "failed"
    elif tcp_status == "stopped" and dds_status != "healthy":
        overall = "stopped"
    elif tcp_status == "disabled" and dds_status == "healthy" and core_ok and udp_ok:
        overall = "healthy"
    elif tcp_status == "healthy" and dds_status == "healthy" and core_ok and udp_ok:
        overall = "healthy"
    elif tcp_status == "healthy" or dds_status == "healthy":
        overall = "degraded"
    elif (
        tcp_status in ("waiting", "disabled")
        and dds_status in ("waiting", "no_publisher", "unavailable")
        and core_ok
        and udp_ok
    ):
        overall = "waiting"
    elif tcp_status == "stale" or dds_status == "stale":
        overall = "stale"
    else:
        overall = "failed"

    host = native_comm.get("host")
    tcp_port = native_comm.get("tcp_port")
    udp_port = native_comm.get("udp_port")

    return {
        "status": overall,
        "degraded_links": degraded_links,
        "scope": "driver_robot_links",
        "native_host": host,
        "tcp_port": tcp_port,
        "udp_port": udp_port,
        "tcp": tcp,
        "udp": udp,
        "dds_robot": dds_robot,
        "core_bridge": core_bridge,
    }


def format_canvas_payload(snapshot: dict[str, Any]) -> dict[str, Any]:
    """Flatten comm_status snapshot into scalar Canvas data/json fields (no topic_out)."""
    tcp = snapshot.get("tcp") or {}
    udp = snapshot.get("udp") or {}
    dds_robot = snapshot.get("dds_robot") or {}
    core_bridge = snapshot.get("core_bridge") or {}
    host = snapshot.get("native_host")
    tcp_port = snapshot.get("tcp_port")
    tcp_endpoint = f"{host}:{tcp_port}" if host and tcp_port is not None else host
    degraded = snapshot.get("degraded_links") or []

    return {
        "status": snapshot.get("status"),
        "degraded_links": ", ".join(degraded) if degraded else "none",
        "tcp_status": tcp.get("status"),
        "tcp_connected": bool(tcp.get("connected", False)),
        "tcp_endpoint": tcp_endpoint,
        "heartbeat_response_ms": _finite_number(tcp.get("last_response_ms")),
        "heartbeat_age_ms": _finite_number(tcp.get("last_success_age_ms")),
        "heartbeat_success_count": tcp.get("success_count", 0),
        "heartbeat_failure_count": tcp.get("failure_count", 0),
        "heartbeat_timeout_count": tcp.get("timeout_count", 0),
        "heartbeat_consecutive_failures": tcp.get("consecutive_failures", 0),
        "tcp_disconnect_count": tcp.get("disconnect_count", 0),
        "tcp_received_frame_count": tcp.get("received_frame_count", 0),
        "tcp_last_error": tcp.get("last_error"),
        "udp_status": udp.get("status"),
        "udp_send_count": udp.get("send_count", 0),
        "udp_error_count": udp.get("error_count", 0),
        "udp_last_error": udp.get("last_error"),
        "dds_robot_status": dds_robot.get("status"),
        "dds_robot_fresh_streams": dds_robot.get("fresh_streams", 0),
        "dds_robot_discovered_streams": dds_robot.get("discovered_streams", 0),
        "dds_robot_total_streams": dds_robot.get("total_streams", 0),
        "dds_robot_last_rx_age_ms": _finite_number(dds_robot.get("last_rx_age_ms")),
        "core_bridge_status": core_bridge.get("status"),
        "core_bridge_error_count": core_bridge.get("error_count", 0),
    }
