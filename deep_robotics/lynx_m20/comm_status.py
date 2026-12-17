"""Read-only Lynx M20 communication status card: Linux network, native TCP/UDP, and DDS links."""

from __future__ import annotations

import ipaddress
import json
import math
import socket
import struct
import threading
import time
from pathlib import Path
from typing import Any

from common.vendor_runtime import action_schema, tool

DEFAULT_STALE_AFTER_S = 3.0
DEFAULT_PUBLISH_INTERVAL_S = 1.0
MAX_PUBLISH_INTERVAL_S = 60.0
_DOWN_STATES = ("down", "lowerlayerdown", "notpresent")


def _positive_float(raw: object, name: str, *, upper: float | None = None) -> float:
    if isinstance(raw, bool) or not isinstance(raw, (int, float)):
        raise ValueError(f"comm_status.{name} must be a positive number")
    value = float(raw)
    if not math.isfinite(value) or value <= 0.0 or (upper is not None and value > upper):
        raise ValueError(f"comm_status.{name} out of range")
    return value


def _finite(value: object) -> float | None:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    num = float(value)
    return num if math.isfinite(num) else None


def _read_text(path: Path) -> str | None:
    try:
        return path.read_text(encoding="utf-8", errors="ignore").strip()
    except OSError:
        return None


def _read_int(path: Path) -> int | None:
    raw = _read_text(path)
    try:
        return int(raw) if raw is not None else None
    except ValueError:
        return None


def _ipv4_address(name: str) -> str | None:
    try:
        import fcntl

        encoded = name.encode("utf-8")
        if not encoded or len(encoded) > 15:
            return None
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            result = fcntl.ioctl(sock.fileno(), 0x8915, struct.pack("256s", encoded))
        return socket.inet_ntoa(result[20:24])
    except (ImportError, OSError, ValueError, TypeError):
        return None


def _ipv6_addresses(name: str, path: Path = Path("/proc/net/if_inet6")) -> list[str] | None:
    raw = _read_text(path)
    if raw is None:
        return None
    addrs: set[str] = set()
    for row in raw.splitlines():
        parts = row.split()
        if len(parts) != 6 or parts[-1] != name or len(parts[0]) != 32:
            continue
        try:
            prefix = int(parts[2], 16)
            if 0 <= prefix <= 128:
                addrs.add(f"{ipaddress.IPv6Address(int(parts[0], 16))}/{prefix}")
        except ValueError:
            continue
    return sorted(addrs)


def read_network_snapshot(
    sysfs: Path = Path("/sys/class/net"),
    route: Path = Path("/proc/net/route"),
    inet6: Path = Path("/proc/net/if_inet6"),
) -> dict[str, Any]:
    """Read Linux driver-namespace NIC counters, addresses, and default IPv4 routes."""
    interfaces: dict[str, dict[str, Any]] = {}
    try:
        entries = sorted(sysfs.iterdir())
    except OSError:
        entries = []
    for item in entries:
        if item.name == "lo":
            continue
        interfaces[item.name] = {
            "operstate": _read_text(item / "operstate"),
            "carrier": _read_int(item / "carrier"),
            "mtu": _read_int(item / "mtu"),
            "ifindex": _read_int(item / "ifindex"),
            "rx_bytes": _read_int(item / "statistics/rx_bytes"),
            "tx_bytes": _read_int(item / "statistics/tx_bytes"),
            "ipv4_address": _ipv4_address(item.name),
            "ipv6_addresses": _ipv6_addresses(item.name, inet6),
        }

    routes: list[dict[str, Any]] = []
    for line in (_read_text(route) or "").splitlines()[1:]:
        fields = line.split()
        if len(fields) < 8:
            continue
        try:
            if fields[1] == "00000000" and fields[7] == "00000000" and int(fields[3], 16) & 1 and int(fields[2], 16):
                gw = str(ipaddress.IPv4Address(struct.pack("<I", int(fields[2], 16))))
                routes.append({"interface": fields[0], "gateway": gw, "metric": int(fields[6])})
        except (ValueError, struct.error):
            continue
    routes.sort(key=lambda r: r["metric"])

    available = any(
        i["operstate"] is not None or i["rx_bytes"] is not None or i["tx_bytes"] is not None
        for i in interfaces.values()
    )
    return {
        "scope": "driver_network_namespace",
        "available": available,
        "interfaces": interfaces,
        "default_ipv4_routes": routes,
    }


def _select_primary_interface(net: dict[str, Any]) -> tuple[str | None, str | None, dict[str, Any], dict[str, Any]]:
    interfaces = net.get("interfaces") or {}
    routes = net.get("default_ipv4_routes") or []
    route = routes[0] if routes else {}
    primary = route.get("interface")
    selection = "default_route" if primary else None
    if not primary:
        primary = next(
            (n for n, i in sorted(interfaces.items()) if i.get("operstate") == "up" and i.get("carrier") != 0),
            None,
        )
        selection = "active_fallback" if primary else None
    return primary, selection, interfaces.get(primary, {}), route


def _nic_link_state(iface: dict[str, Any]) -> str | None:
    state, carrier = iface.get("operstate"), iface.get("carrier")
    if carrier == 0 or state in _DOWN_STATES:
        return "disconnected"
    if state == "up" and carrier == 1:
        return "connected"
    if state == "up":
        return "up (carrier unknown)"
    return None


def _format_bytes(value: int | None) -> str | None:
    if value is None:
        return None
    num = float(value)
    for unit in ("B", "KB", "MB", "GB", "TB"):
        if num < 1000.0 or unit == "TB":
            return f"{num:.2f} {unit}"
        num /= 1000.0
    return None


class NetworkRateTracker:
    """Computes per-interface rx/tx bps deltas across consecutive samples."""

    def __init__(self, reader=read_network_snapshot, monotonic=time.monotonic):
        self._reader = reader
        self._monotonic = monotonic
        self._lock = threading.Lock()
        self._previous: tuple[float, dict[str, dict[str, Any]]] | None = None

    def reset(self) -> None:
        with self._lock:
            self._previous = None

    def snapshot(self) -> dict[str, Any]:
        try:
            raw = self._reader()
        except Exception:
            self.reset()
            return {"scope": "driver_network_namespace", "available": False, "interfaces": {}, "default_ipv4_routes": []}
        now = self._monotonic()
        with self._lock:
            prev_ts, prev_ifaces = self._previous if self._previous else (None, {})
            interval = now - prev_ts if prev_ts is not None and now > prev_ts else None
            enriched: dict[str, dict[str, Any]] = {}
            current: dict[str, dict[str, Any]] = {}
            for name, iface in (raw.get("interfaces") or {}).items():
                item = dict(iface)
                current[name] = dict(item)
                old = prev_ifaces.get(name)
                comparable = (
                    old is not None and interval is not None
                    and old.get("ifindex") == item.get("ifindex")
                    and old.get("carrier") != 0 and item.get("carrier") != 0
                    and old.get("operstate") not in _DOWN_STATES
                    and item.get("operstate") not in _DOWN_STATES
                )
                for direction in ("rx", "tx"):
                    before = old.get(f"{direction}_bytes") if comparable else None
                    after = item.get(f"{direction}_bytes")
                    item[f"{direction}_rate_bps"] = (
                        8.0 * (after - before) / interval
                        if isinstance(before, int) and isinstance(after, int) and 0 <= before <= after
                        else None
                    )
                enriched[name] = item
            self._previous = (now, current) if raw.get("available") else None

        primary, selection, iface, route = _select_primary_interface({**raw, "interfaces": enriched})
        link = _nic_link_state(iface)
        net_status = (
            "unavailable" if not raw.get("available")
            else "healthy" if link in ("connected", "up (carrier unknown)")
            else "disconnected"
        )
        return {
            **raw,
            "status": net_status,
            "primary_interface": primary,
            "selection": selection,
            "link": link,
            "ipv4_address": iface.get("ipv4_address"),
            "ipv6_addresses": iface.get("ipv6_addresses"),
            "gateway": route.get("gateway"),
            "route_metric": route.get("metric"),
            "rx_mbps": None if iface.get("rx_rate_bps") is None else round(iface["rx_rate_bps"] / 1_000_000, 6),
            "tx_mbps": None if iface.get("tx_rate_bps") is None else round(iface["tx_rate_bps"] / 1_000_000, 6),
            "rx_total": _format_bytes(iface.get("rx_bytes")),
            "tx_total": _format_bytes(iface.get("tx_bytes")),
            "sample_interval_s": None if interval is None else round(interval, 3),
            "interfaces": enriched,
        }


def summarize_comm_status(
    network: dict[str, Any],
    native_comm: dict[str, Any],
    dds_streams: dict[str, dict[str, Any]],
    core_errors: dict[str, str] | None,
    *,
    stale_after_s: float = DEFAULT_STALE_AFTER_S,
    core_worker_alive: bool | None = None,
) -> dict[str, Any]:
    """Aggregate Linux network, native TCP/UDP, robot DDS, and CoreBridge health."""
    normalized_streams: dict[str, dict[str, Any]] = {}
    fresh = stale = discovered = 0
    min_age_s: float | None = None
    for name in sorted(dds_streams):
        entry = dds_streams[name] or {}
        pubs = entry.get("publisher_count")
        pub_count = pubs if type(pubs) is int and pubs >= 0 else None
        age_s = _finite(entry.get("sample_age_s"))
        if age_s is not None and age_s < 0.0:
            age_s = 0.0
        is_fresh = age_s is not None and age_s <= stale_after_s
        if pub_count:
            discovered += 1
        if is_fresh:
            fresh += 1
        elif age_s is not None:
            stale += 1
        if age_s is not None and (min_age_s is None or age_s < min_age_s):
            min_age_s = age_s
        normalized_streams[name] = {
            "robot_topic": entry.get("robot_topic"),
            "publisher_count": pub_count,
            "sample_age_ms": None if age_s is None else round(age_s * 1_000, 1),
            "fresh": is_fresh,
        }

    total = len(normalized_streams)
    dds_status = (
        "unavailable" if total == 0
        else "healthy" if fresh > 0
        else "stale" if stale > 0
        else "waiting" if discovered > 0
        else "no_publisher"
    )
    dds_robot = {
        "status": dds_status,
        "total_streams": total,
        "discovered_streams": discovered,
        "fresh_streams": fresh,
        "stale_streams": stale,
        "last_rx_age_ms": None if min_age_s is None else round(min_age_s * 1_000, 1),
        "streams": normalized_streams,
    }

    clean_core = {str(k): str(v) for k, v in sorted((core_errors or {}).items())}
    if core_errors is None:
        core_status = "worker_exited" if core_worker_alive is False else "unavailable"
    elif core_worker_alive is False or any(v == "worker_exited" for v in clean_core.values()):
        core_status = "worker_exited"
    elif clean_core:
        core_status = "degraded"
    else:
        core_status = "healthy"
    core_bridge = {"status": core_status, "error_count": len(clean_core), "errors": clean_core}

    tcp = dict(native_comm.get("tcp") or {})
    udp = dict(native_comm.get("udp") or {})
    tcp_status = str(tcp.get("status", "unknown"))
    udp_status = str(udp.get("status", "unknown"))
    net_status = str(network.get("status", "unavailable"))

    degraded = [
        name for name, bad in (
            ("network", net_status == "disconnected"),
            ("tcp", tcp_status in ("failed", "stale")),
            ("udp", udp_status == "error"),
            ("dds_robot", dds_status in ("stale", "no_publisher")),
            ("core_bridge", core_status in ("degraded", "worker_exited")),
        ) if bad
    ]

    aux_ok = net_status != "disconnected" and udp_status != "error" and core_status in ("healthy", "unavailable")
    if core_status == "worker_exited":
        overall = "failed"
    elif tcp_status == "stopped" and dds_status != "healthy":
        overall = "stopped"
    elif (tcp_status in ("healthy", "disabled")) and dds_status == "healthy" and aux_ok:
        overall = "healthy"
    elif tcp_status == "healthy" or dds_status == "healthy":
        overall = "degraded"
    elif tcp_status in ("waiting", "disabled") and dds_status in ("waiting", "no_publisher", "unavailable") and aux_ok:
        overall = "waiting"
    elif tcp_status == "stale" or dds_status == "stale":
        overall = "stale"
    else:
        overall = "failed"

    return {
        "status": overall,
        "degraded_links": degraded,
        "native_host": native_comm.get("host"),
        "tcp_port": native_comm.get("tcp_port"),
        "udp_port": native_comm.get("udp_port"),
        "network": network,
        "tcp": tcp,
        "udp": udp,
        "dds_robot": dds_robot,
        "core_bridge": core_bridge,
    }


def format_canvas_payload(snapshot: dict[str, Any]) -> dict[str, Any]:
    """Flatten comm_status snapshot into scalar Canvas data/json fields (no topic_out)."""
    net = snapshot.get("network") or {}
    tcp = snapshot.get("tcp") or {}
    udp = snapshot.get("udp") or {}
    dds = snapshot.get("dds_robot") or {}
    core = snapshot.get("core_bridge") or {}
    host, port = snapshot.get("native_host"), snapshot.get("tcp_port")
    degraded = snapshot.get("degraded_links") or []
    return {
        "status": snapshot.get("status"),
        "degraded_links": ", ".join(degraded) if degraded else "none",
        "network_status": net.get("status"),
        "interface": net.get("primary_interface"),
        "link": net.get("link"),
        "ipv4_address": net.get("ipv4_address"),
        "gateway": net.get("gateway"),
        "rx_mbps": _finite(net.get("rx_mbps")),
        "tx_mbps": _finite(net.get("tx_mbps")),
        "rx_total": net.get("rx_total"),
        "tx_total": net.get("tx_total"),
        "tcp_status": tcp.get("status"),
        "tcp_connected": bool(tcp.get("connected", False)),
        "tcp_endpoint": f"{host}:{port}" if host and port is not None else host,
        "heartbeat_response_ms": _finite(tcp.get("last_response_ms")),
        "heartbeat_age_ms": _finite(tcp.get("last_success_age_ms")),
        "heartbeat_success_count": tcp.get("success_count", 0),
        "heartbeat_failure_count": tcp.get("failure_count", 0),
        "heartbeat_timeout_count": tcp.get("timeout_count", 0),
        "heartbeat_consecutive_failures": tcp.get("consecutive_failures", 0),
        "tcp_disconnect_count": tcp.get("disconnect_count", 0),
        "tcp_last_error": tcp.get("last_error"),
        "udp_status": udp.get("status"),
        "udp_send_count": udp.get("send_count", 0),
        "udp_error_count": udp.get("error_count", 0),
        "dds_robot_status": dds.get("status"),
        "dds_robot_fresh_streams": dds.get("fresh_streams", 0),
        "dds_robot_discovered_streams": dds.get("discovered_streams", 0),
        "dds_robot_total_streams": dds.get("total_streams", 0),
        "dds_robot_last_rx_age_ms": _finite(dds.get("last_rx_age_ms")),
        "core_bridge_status": core.get("status"),
        "core_bridge_error_count": core.get("error_count", 0),
    }


class M20CommStatusPlugin:
    """Unified read-only sensor for M20 host network, native TCP/UDP, and DDS communication."""

    PREFIX = "comm_status"

    def __init__(
        self,
        nodes,
        config: dict[str, Any] | None,
        namespace: str,
        *,
        monotonic=time.monotonic,
        network_reader=read_network_snapshot,
    ):
        raw_cfg = (config or {}).get(self.PREFIX) if isinstance(config, dict) else None
        if raw_cfg is not None and not isinstance(raw_cfg, dict):
            raise ValueError("comm_status config must be a mapping")
        cfg = dict(raw_cfg or {})
        self._stale_after_s = _positive_float(cfg.get("stale_after_s", DEFAULT_STALE_AFTER_S), "stale_after_s")
        self._publish_interval_s = _positive_float(
            cfg.get("publish_interval_s", DEFAULT_PUBLISH_INTERVAL_S),
            "publish_interval_s",
            upper=MAX_PUBLISH_INTERVAL_S,
        )
        self._nodes = nodes
        self._robot = nodes.robot
        self._core = nodes.core
        self._native = nodes.native
        ns = namespace.strip("/") if isinstance(namespace, str) else ""
        self._output_topic = f"{f'/{ns}' if ns else ''}/lynx_m20/{self.PREFIX}"
        self._monotonic = monotonic
        self._query_net = NetworkRateTracker(network_reader, monotonic)
        self._stream_net = NetworkRateTracker(network_reader, monotonic)
        self._lock = threading.Lock()
        self._publisher = self._timer = None
        self._state = "idle"
        self._published_count = 0
        self._last_publish_error: str | None = None

    def _topic_out(self) -> list[dict[str, str]]:
        return [{"topic": self._output_topic, "format": "data/json"}]

    def get_tool(self) -> dict[str, Any]:
        return tool(
            self.PREFIX,
            "sensor",
            "Read-only Lynx M20 communication status: Linux NIC/rate/route, native TCP heartbeat, UDP link, robot DDS, and Core bridge",
            action_schema(
                {
                    "info": ([], "Read communication summary and stream state"),
                    "query": ([], "Read full network and protocol link diagnostics"),
                    "start": ([], "Start periodic Canvas communication status stream"),
                    "stop": ([], "Stop Canvas stream without stopping native heartbeat"),
                },
                {},
            ),
            topic_out=self._topic_out(),
        )

    def prepare_publisher(self) -> None:
        from std_msgs.msg import String

        self._publisher = self._core.create_publisher(String, self._output_topic, 10)

    def start(self) -> None:
        from rclpy.clock import Clock, ClockType

        with self._lock:
            if self._timer is not None or self._state == "closed":
                return
            self._timer = self._robot.create_timer(
                self._publish_interval_s,
                self._publish_tick,
                clock=Clock(clock_type=ClockType.STEADY_TIME),
            )

    def stop(self) -> None:
        with self._lock:
            self._state = "closed"
            timer = self._timer
            self._timer = None
        if timer is not None:
            self._robot.destroy_timer(timer)

    def _collect(self, tracker: NetworkRateTracker) -> dict[str, Any]:
        now = self._monotonic()
        raw_streams = getattr(self._nodes, "streams", None)
        topics = {
            str(k): v["robot_topic"]
            for k, v in (raw_streams.items() if isinstance(raw_streams, dict) else ())
            if isinstance(v, dict) and v.get("robot_topic")
        }
        nodes_lock = getattr(self._nodes, "lock", None)
        raw_rx = getattr(self._nodes, "_received_at", None)
        if isinstance(raw_rx, dict):
            if nodes_lock is not None:
                with nodes_lock:
                    received = dict(raw_rx)
            else:
                received = dict(raw_rx)
        else:
            received = {}

        get_pubs = getattr(self._robot, "get_publishers_info_by_topic", None)
        count_pubs = getattr(self._robot, "count_publishers", None)
        dds_streams: dict[str, dict[str, Any]] = {}
        for name, topic in topics.items():
            pub_count: int | None = None
            if callable(get_pubs):
                try:
                    pubs = get_pubs(topic)
                    if isinstance(pubs, (list, tuple, set)):
                        pub_count = len(pubs)
                except Exception:
                    pass
            if pub_count is None and callable(count_pubs):
                try:
                    raw_cnt = count_pubs(topic)
                    if type(raw_cnt) is int and raw_cnt >= 0:
                        pub_count = raw_cnt
                except Exception:
                    pass
            stamp = received.get(name)
            age_s = max(0.0, now - float(stamp)) if not isinstance(stamp, bool) and isinstance(stamp, (int, float)) else None
            dds_streams[name] = {"robot_topic": topic, "publisher_count": pub_count, "sample_age_s": age_s}

        core_errors: dict[str, str] | None = None
        if callable(getattr(self._core, "errors", None)):
            try:
                raw_err = self._core.errors()
                if isinstance(raw_err, dict):
                    core_errors = raw_err
            except Exception:
                pass
        worker = getattr(self._core, "_worker", None)
        worker_alive = None
        if worker is not None and callable(getattr(worker, "is_alive", None)):
            try:
                alive = worker.is_alive()
                if isinstance(alive, bool):
                    worker_alive = alive
            except Exception:
                pass

        comm_fn = getattr(self._native, "comm_snapshot", None)
        raw_native = comm_fn(now) if callable(comm_fn) else None
        native_comm = raw_native if isinstance(raw_native, dict) else {
            "host": getattr(self._native, "host", None),
            "tcp_port": getattr(self._native, "tcp_port", None),
            "udp_port": getattr(self._native, "udp_port", None),
            "tcp": {"status": "unknown", "connected": False},
            "udp": {"status": "unknown", "send_count": 0, "error_count": 0},
        }
        return summarize_comm_status(
            tracker.snapshot(),
            native_comm,
            dds_streams,
            core_errors,
            stale_after_s=self._stale_after_s,
            core_worker_alive=worker_alive,
        )

    def _publish_tick(self) -> None:
        with self._lock:
            if self._state != "running" or self._publisher is None:
                return
            publisher = self._publisher
        payload = format_canvas_payload(self._collect(self._stream_net))
        from std_msgs.msg import String

        msg = String()
        msg.data = json.dumps(payload, ensure_ascii=False, allow_nan=False)
        with self._lock:
            if self._state != "running":
                return
            try:
                publisher.publish(msg)
            except Exception as exc:
                self._last_publish_error = type(exc).__name__
                return
            self._published_count += 1
            self._last_publish_error = None

    def dispatch(self, action: str, args: dict[str, Any]) -> dict[str, Any]:
        if action == "query" or action == self.PREFIX:
            return self._collect(self._query_net)
        if action == "info":
            snap = self._collect(self._query_net)
            with self._lock:
                card_state = "ready" if self._state == "idle" else self._state
                published, err = self._published_count, self._last_publish_error
            return {
                "state": card_state,
                "comm_status": snap["status"],
                "degraded_links": snap["degraded_links"],
                "network_status": snap["network"].get("status"),
                "tcp_status": snap["tcp"].get("status"),
                "udp_status": snap["udp"].get("status"),
                "dds_robot_status": snap["dds_robot"].get("status"),
                "core_bridge_status": snap["core_bridge"].get("status"),
                "topic_out": self._topic_out(),
                "published_messages": published,
                "last_publish_error": err,
            }
        if action == "start":
            with self._lock:
                if self._state == "closed":
                    return {"state": "error", "error": "plugin closed"}
                if self._state == "idle":
                    self._stream_net.reset()
                    self._state = "running"
                return {"state": self._state, "topic_out": self._topic_out()}
        if action == "stop":
            with self._lock:
                if self._state == "running":
                    self._state = "idle"
                return {"state": self._state}
        raise ValueError(f"Unsupported comm_status action: {action}")
