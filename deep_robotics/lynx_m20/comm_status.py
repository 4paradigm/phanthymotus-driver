"""Unified read-only Lynx M20 comm_status card (Linux NIC/route, TCP/UDP, DDS/ROS graph, CoreBridge)."""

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
_DOWN = ("down", "lowerlayerdown", "notpresent")


def _pos_float(raw: object, name: str, upper: float | None = None) -> float:
    val = _finite(raw)
    if val is None:
        raise ValueError(f"comm_status.{name} must be a positive number")
    if val <= 0.0 or (upper is not None and val > upper):
        raise ValueError(f"comm_status.{name} out of range")
    return val


def _finite(val: object) -> float | None:
    return float(val) if not isinstance(val, bool) and isinstance(val, (int, float)) and math.isfinite(val) else None


def _text(path: Path) -> str | None:
    try:
        return path.read_text(encoding="utf-8", errors="ignore").strip()
    except OSError:
        return None


def _int(path: Path) -> int | None:
    raw = _text(path)
    try:
        return int(raw) if raw is not None else None
    except ValueError:
        return None


def _ipv4(name: str) -> str | None:
    try:
        import fcntl

        raw = name.encode("utf-8")
        if not raw or len(raw) > 15:
            return None
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            return socket.inet_ntoa(fcntl.ioctl(s.fileno(), 0x8915, struct.pack("256s", raw))[20:24])
    except (ImportError, OSError, ValueError, TypeError):
        return None


def _ipv6(name: str, path: Path) -> list[str] | None:
    raw = _text(path)
    if raw is None:
        return None
    out: set[str] = set()
    for line in raw.splitlines():
        p = line.split()
        if len(p) == 6 and p[5] == name and len(p[0]) == 32:
            try:
                pfx = int(p[2], 16)
                if 0 <= pfx <= 128:
                    out.add(f"{ipaddress.IPv6Address(int(p[0], 16))}/{pfx}")
            except ValueError:
                pass
    return sorted(out)


def read_network_snapshot(
    sysfs: Path = Path("/sys/class/net"),
    route: Path = Path("/proc/net/route"),
    inet6: Path = Path("/proc/net/if_inet6"),
) -> dict[str, Any]:
    """Read Linux driver-namespace NIC counters, addresses, and default IPv4 routes."""
    ifaces: dict[str, dict[str, Any]] = {}
    try:
        entries = sorted(sysfs.iterdir())
    except OSError:
        entries = []
    for p in entries:
        if p.name == "lo":
            continue
        ifaces[p.name] = {
            "operstate": _text(p / "operstate"), "carrier": _int(p / "carrier"),
            "mtu": _int(p / "mtu"), "ifindex": _int(p / "ifindex"),
            "rx_bytes": _int(p / "statistics/rx_bytes"), "tx_bytes": _int(p / "statistics/tx_bytes"),
            "ipv4_address": _ipv4(p.name), "ipv6_addresses": _ipv6(p.name, inet6),
        }
    routes: list[dict[str, Any]] = []
    for line in (_text(route) or "").splitlines()[1:]:
        f = line.split()
        if len(f) >= 8 and f[1] == "00000000" and f[7] == "00000000":
            try:
                if int(f[3], 16) & 1 and int(f[2], 16):
                    gw = str(ipaddress.IPv4Address(struct.pack("<I", int(f[2], 16))))
                    routes.append({"interface": f[0], "gateway": gw, "metric": int(f[6])})
            except (ValueError, struct.error):
                pass
    routes.sort(key=lambda r: r["metric"])
    avail = any(i["operstate"] is not None or i["rx_bytes"] is not None or i["tx_bytes"] is not None for i in ifaces.values())
    return {"scope": "driver_network_namespace", "available": avail, "interfaces": ifaces, "default_ipv4_routes": routes}


def _fmt_bytes(val: int | None) -> str | None:
    if val is None:
        return None
    n = float(val)
    for u in ("B", "KB", "MB", "GB", "TB"):
        if n < 1000.0 or u == "TB":
            return f"{n:.2f} {u}"
        n /= 1000.0
    return None


class NetworkRateTracker:
    """Per-interface rx/tx rate tracker with link-transition and counter-reset safety."""

    def __init__(self, reader=read_network_snapshot, monotonic=time.monotonic):
        self._reader, self._monotonic = reader, monotonic
        self._lock = threading.Lock()
        self._prev: tuple[float, dict[str, dict[str, Any]]] | None = None

    def reset(self) -> None:
        with self._lock:
            self._prev = None

    def snapshot(self, *, advance: bool = True) -> dict[str, Any]:
        try:
            raw = self._reader()
        except (OSError, ValueError, RuntimeError):
            if advance:
                self.reset()
            return {"scope": "driver_network_namespace", "available": False, "status": "unavailable", "interfaces": {}, "default_ipv4_routes": []}
        now = self._monotonic()
        with self._lock:
            prev_ts, prev = self._prev if self._prev else (None, {})
            dt = now - prev_ts if prev_ts is not None and now > prev_ts else None
            enriched, cur = {}, {}
            for name, iface in (raw.get("interfaces") or {}).items():
                item = dict(iface)
                cur[name] = dict(item)
                old = prev.get(name)
                ok = (old is not None and dt is not None and old.get("ifindex") == item.get("ifindex")
                      and old.get("carrier") != 0 and item.get("carrier") != 0
                      and old.get("operstate") not in _DOWN and item.get("operstate") not in _DOWN)
                for d in ("rx", "tx"):
                    b, a = (old.get(f"{d}_bytes") if ok else None), item.get(f"{d}_bytes")
                    item[f"{d}_rate_bps"] = 8.0 * (a - b) / dt if isinstance(b, int) and isinstance(a, int) and 0 <= b <= a else None
                enriched[name] = item
            if advance:
                self._prev = (now, cur) if raw.get("available") else None

        route = (raw.get("default_ipv4_routes") or [{}])[0]
        primary = route.get("interface") or next(
            (n for n, i in sorted(enriched.items()) if i.get("operstate") == "up" and i.get("carrier") != 0), None)
        iface = enriched.get(primary, {})
        st, car = iface.get("operstate"), iface.get("carrier")
        link = ("disconnected" if car == 0 or st in _DOWN
                else "connected" if st == "up" and car == 1
                else "up (carrier unknown)" if st == "up" else None)
        net_st = "unavailable" if not raw.get("available") else ("healthy" if link in ("connected", "up (carrier unknown)") else "disconnected")
        return {
            **raw, "status": net_st, "primary_interface": primary, "link": link,
            "ipv4_address": iface.get("ipv4_address"), "ipv6_addresses": iface.get("ipv6_addresses"),
            "gateway": route.get("gateway"), "route_metric": route.get("metric"),
            "rx_mbps": None if iface.get("rx_rate_bps") is None else round(iface["rx_rate_bps"] / 1_000_000, 6),
            "tx_mbps": None if iface.get("tx_rate_bps") is None else round(iface["tx_rate_bps"] / 1_000_000, 6),
            "rx_total": _fmt_bytes(iface.get("rx_bytes")), "tx_total": _fmt_bytes(iface.get("tx_bytes")),
            "interfaces": enriched,
        }


def _summarize_dds(
    dds_streams: dict[str, dict[str, Any]],
    ros_graph: dict[str, Any] | None,
    stale_after_s: float,
) -> dict[str, Any]:
    streams = {}
    stale_names, missing_names, waiting_names = [], [], []
    ages = []
    discovered = fresh = 0
    for name, sample in sorted(dds_streams.items()):
        sample = sample or {}
        pubs = sample.get("publisher_count")
        if type(pubs) is not int or pubs < 0:
            pubs = None
        if pubs:
            discovered += 1
        age = _finite(sample.get("sample_age_s"))
        if age is not None:
            age = max(0.0, age)
            ages.append(age)
            if age < stale_after_s:
                state = "fresh"
                fresh += 1
            elif sample.get("retain_last"):
                state = "last_known"
            else:
                state = "stale"
                stale_names.append(name)
        elif pubs == 0:
            state = "no_publisher"
            missing_names.append(name)
        elif pubs is None:
            state = "unknown"
        else:
            state = "waiting"
            waiting_names.append(name)
        streams[name] = {
            "robot_topic": sample.get("robot_topic"),
            "publisher_count": pubs,
            "sample_age_ms": None if age is None else round(age * 1_000, 1),
            "fresh": state == "fresh",
            "status": state,
        }

    # A missing optional sensor alone says nothing about the DDS connection.
    if fresh:
        dds_st = "degraded" if stale_names else "healthy"
    elif ages:
        dds_st = "stale"
    elif discovered:
        dds_st = "waiting"
    elif streams and len(missing_names) == len(streams):
        dds_st = "no_publisher"
    else:
        dds_st = "unavailable"
    graph = ros_graph or {}
    topics = graph.get("topics") if isinstance(graph.get("topics"), list) else None
    nodes_list = graph.get("nodes") if isinstance(graph.get("nodes"), list) else None
    return {
        "status": dds_st,
        "total_streams": len(streams),
        "discovered_streams": discovered,
        "fresh_streams": fresh,
        "stale_streams": len(stale_names),
        "stale_names": stale_names,
        "no_publisher_names": missing_names,
        "waiting_names": waiting_names,
        "last_rx_age_ms": round(min(ages) * 1_000, 1) if ages else None,
        "ros_topic_count": None if topics is None else len(topics),
        "ros_node_count": None if nodes_list is None else len(nodes_list),
        "topics": topics, "nodes": nodes_list, "streams": streams,
    }


def summarize_comm_status(
    network: dict[str, Any],
    native_comm: dict[str, Any],
    dds_streams: dict[str, dict[str, Any]],
    core_errors: dict[str, str] | None,
    *,
    ros_graph: dict[str, Any] | None = None,
    stale_after_s: float = DEFAULT_STALE_AFTER_S,
    core_worker_alive: bool | None = None,
) -> dict[str, Any]:
    """Aggregate Linux network, native TCP/UDP, robot DDS/ROS graph, and CoreBridge health."""
    dds_robot = _summarize_dds(dds_streams, ros_graph, stale_after_s)
    dds_st = dds_robot["status"]
    errs = {str(k): str(v) for k, v in sorted((core_errors or {}).items())}
    core_st = (
        ("worker_exited" if core_worker_alive is False else "unavailable") if core_errors is None
        else "worker_exited" if core_worker_alive is False or "worker_exited" in errs.values()
        else "degraded" if errs else "healthy"
    )
    tcp, udp = dict(native_comm.get("tcp") or {}), dict(native_comm.get("udp") or {})
    tcp_st, udp_st, net_st = str(tcp.get("status", "unknown")), str(udp.get("status", "unknown")), str(network.get("status", "unavailable"))
    degraded = [k for k, bad in (
        ("network", net_st == "disconnected"), ("tcp", tcp_st in ("failed", "stale")),
        ("udp", udp_st == "error"), ("dds_robot", dds_st in ("degraded", "stale", "no_publisher")),
        ("core_bridge", core_st in ("degraded", "worker_exited")),
    ) if bad]

    aux_ok = net_st != "disconnected" and udp_st != "error" and core_st in ("healthy", "unavailable")
    if core_st == "worker_exited":
        overall = "failed"
    elif tcp_st == "stopped":
        overall = "stopped"
    elif tcp_st in ("healthy", "disabled") and dds_st == "healthy" and aux_ok:
        overall = "healthy"
    elif tcp_st == "healthy" or dds_st in ("healthy", "degraded"):
        overall = "degraded"
    elif tcp_st in ("waiting", "disabled") and dds_st in ("waiting", "no_publisher", "unavailable") and aux_ok:
        overall = "waiting"
    elif tcp_st == "stale" or dds_st == "stale":
        overall = "stale"
    else:
        overall = "failed"

    return {
        "status": overall, "degraded_links": degraded,
        "native_host": native_comm.get("host"), "tcp_port": native_comm.get("tcp_port"), "udp_port": native_comm.get("udp_port"),
        "network": network, "tcp": tcp, "udp": udp, "dds_robot": dds_robot,
        "core_bridge": {"status": core_st, "error_count": len(errs), "errors": errs},
    }


def format_canvas_payload(snap: dict[str, Any]) -> dict[str, Any]:
    """Flatten comm_status snapshot into scalar Canvas data/json fields (no topic_out)."""
    net, tcp, udp = snap.get("network") or {}, snap.get("tcp") or {}, snap.get("udp") or {}
    dds, core = snap.get("dds_robot") or {}, snap.get("core_bridge") or {}
    host, port = snap.get("native_host"), snap.get("tcp_port")
    degraded = snap.get("degraded_links") or []
    return {
        "status": snap.get("status"), "degraded_links": ", ".join(degraded) if degraded else "none",
        "network_status": net.get("status"), "interface": net.get("primary_interface"), "link": net.get("link"),
        "ipv4_address": net.get("ipv4_address"), "gateway": net.get("gateway"),
        "rx_mbps": _finite(net.get("rx_mbps")), "tx_mbps": _finite(net.get("tx_mbps")),
        "rx_total": net.get("rx_total"), "tx_total": net.get("tx_total"),
        "tcp_status": tcp.get("status"), "tcp_connected": bool(tcp.get("connected", False)),
        "tcp_endpoint": f"{host}:{port}" if host and port is not None else host,
        "heartbeat_response_ms": _finite(tcp.get("last_response_ms")),
        "heartbeat_age_ms": _finite(tcp.get("last_success_age_ms")),
        "heartbeat_success_count": tcp.get("success_count", 0),
        "heartbeat_failure_count": tcp.get("failure_count", 0),
        "heartbeat_timeout_count": tcp.get("timeout_count", 0),
        "heartbeat_consecutive_failures": tcp.get("consecutive_failures", 0),
        "heartbeat_attempts_60s": tcp.get("attempts_60s"),
        "heartbeat_success_pct_60s": tcp.get("success_pct_60s"),
        "heartbeat_avg_response_ms_60s": tcp.get("avg_response_ms_60s"),
        "heartbeat_max_response_ms_60s": tcp.get("max_response_ms_60s"),
        "tcp_disconnect_count": tcp.get("disconnect_count", 0),
        "tcp_last_error": tcp.get("last_error"),
        "tcp_last_failure": tcp.get("last_failure"),
        "tcp_last_failure_unix_ms": tcp.get("last_failure_unix_ms"),
        "tcp_failure_age_ms": tcp.get("failure_age_ms"),
        "tcp_last_recovery_ms": tcp.get("last_recovery_ms"),
        "udp_last_send_age_ms": udp.get("last_send_age_ms"),
        "udp_status": udp.get("status"), "udp_send_count": udp.get("send_count", 0), "udp_error_count": udp.get("error_count", 0),
        "dds_robot_status": dds.get("status"), "dds_robot_fresh_streams": dds.get("fresh_streams", 0),
        "dds_robot_discovered_streams": dds.get("discovered_streams", 0), "dds_robot_total_streams": dds.get("total_streams", 0),
        "dds_robot_last_rx_age_ms": _finite(dds.get("last_rx_age_ms")),
        "dds_robot_stale_names": ", ".join(dds.get("stale_names", [])) or "none",
        "dds_robot_no_publisher_names": ", ".join(dds.get("no_publisher_names", [])) or "none",
        "dds_robot_waiting_names": ", ".join(dds.get("waiting_names", [])) or "none",
        "ros_topic_count": dds.get("ros_topic_count"), "ros_node_count": dds.get("ros_node_count"),
        "core_bridge_status": core.get("status"), "core_bridge_error_count": core.get("error_count", 0),
    }


def _safe_call(obj: object, attr: str, *args):
    fn = getattr(obj, attr, None)
    if not callable(fn):
        return None
    try:
        return fn(*args)
    except (OSError, RuntimeError, ValueError, TypeError, AssertionError):
        return None


class M20CommStatusPlugin:
    """Unified read-only sensor for Linux NIC/route, native TCP/UDP, robot DDS/ROS graph, and CoreBridge."""

    PREFIX = "comm_status"

    def __init__(self, nodes, config: dict[str, Any] | None, namespace: str, *,
                 monotonic=time.monotonic, network_reader=read_network_snapshot):
        raw_cfg = (config or {}).get(self.PREFIX) if isinstance(config, dict) else None
        if raw_cfg is not None and not isinstance(raw_cfg, dict):
            raise ValueError("comm_status config must be a mapping")
        cfg = dict(raw_cfg or {})
        self._stale_s = _pos_float(cfg.get("stale_after_s", DEFAULT_STALE_AFTER_S), "stale_after_s")
        self._interval_s = _pos_float(cfg.get("publish_interval_s", DEFAULT_PUBLISH_INTERVAL_S), "publish_interval_s", 60.0)
        self._nodes, self._robot, self._core, self._native = nodes, nodes.robot, nodes.core, nodes.native
        ns = namespace.strip("/") if isinstance(namespace, str) else ""
        self._topic = f"{f'/{ns}' if ns else ''}/lynx_m20/{self.PREFIX}"
        self._monotonic = monotonic
        self._query_net = NetworkRateTracker(network_reader, monotonic)
        self._stream_net = NetworkRateTracker(network_reader, monotonic)
        self._lock = threading.Lock()
        self._publisher = self._timer = None
        self._state = "idle"
        self._published = 0
        self._last_err: str | None = None

    def _topic_out(self) -> list[dict[str, str]]:
        return [{"topic": self._topic, "format": "data/json"}]

    def get_tool(self) -> dict[str, Any]:
        return tool(
            self.PREFIX, "sensor",
            "山猫 M20 通信诊断，查看 TCP 心跳、断线恢复、UDP 发送、网卡、DDS 数据流和 Core 桥接状态",
            action_schema({
                "info": ([], "查看通信摘要和卡片运行状态"),
                "query": ([], "查看最近一分钟心跳统计、故障记录、各话题状态和网络详情"),
                "start": ([], "定期向画布推送通信状态"),
                "stop": ([], "停止画布推送，驱动继续发送心跳"),
            }, {}),
            topic_out=self._topic_out(),
        )

    def prepare_publisher(self) -> None:
        from std_msgs.msg import String

        self._publisher = self._core.create_publisher(String, self._topic, 10)

    def start(self) -> None:
        from rclpy.clock import Clock, ClockType

        with self._lock:
            if self._timer is not None or self._state == "closed":
                return
            self._timer = self._robot.create_timer(self._interval_s, self._publish_tick,
                                                   clock=Clock(clock_type=ClockType.STEADY_TIME))

    def stop(self) -> None:
        with self._lock:
            self._state = "closed"
            timer, self._timer = self._timer, None
        if timer is not None:
            self._robot.destroy_timer(timer)

    def _collect(self, tracker: NetworkRateTracker, *, advance: bool = True) -> dict[str, Any]:
        raw_streams = getattr(self._nodes, "streams", None)
        topics = {str(k): v["robot_topic"] for k, v in (raw_streams.items() if isinstance(raw_streams, dict) else ())
                  if isinstance(v, dict) and v.get("robot_topic")}
        raw_rx, nlock = getattr(self._nodes, "_received_at", None), getattr(self._nodes, "lock", None)
        if isinstance(raw_rx, dict):
            if nlock is not None:
                with nlock:
                    rx = dict(raw_rx)
            else:
                rx = dict(raw_rx)
        else:
            rx = {}

        now = self._monotonic()
        dds_streams = {}
        retained = getattr(self._nodes, "LAST_KNOWN_STREAMS", ())
        for name, topic in topics.items():
            pubs = _safe_call(self._robot, "get_publishers_info_by_topic", topic)
            cnt = len(pubs) if isinstance(pubs, (list, tuple, set)) else None
            if cnt is None:
                raw_cnt = _safe_call(self._robot, "count_publishers", topic)
                cnt = raw_cnt if type(raw_cnt) is int and raw_cnt >= 0 else None
            stamp = rx.get(name)
            age = max(0.0, now - float(stamp)) if not isinstance(stamp, bool) and isinstance(stamp, (int, float)) else None
            dds_streams[name] = {
                "robot_topic": topic,
                "publisher_count": cnt,
                "sample_age_s": age,
                "retain_last": name in retained,
            }

        raw_topics = _safe_call(self._robot, "get_topic_names_and_types")
        raw_nodes = _safe_call(self._robot, "get_node_names_and_namespaces")
        ros_graph = {
            "topics": [[str(t), list(ts)] for t, ts in raw_topics]
            if isinstance(raw_topics, list) and all(isinstance(x, (list, tuple)) and len(x) == 2 for x in raw_topics) else None,
            "nodes": [[str(n), str(ns)] for n, ns in raw_nodes]
            if isinstance(raw_nodes, list) and all(isinstance(x, (list, tuple)) and len(x) == 2 for x in raw_nodes) else None,
        }
        raw_errs = _safe_call(self._core, "errors")
        core_errors = raw_errs if isinstance(raw_errs, dict) else None
        alive = _safe_call(getattr(self._core, "_worker", None), "is_alive")
        raw_nat = _safe_call(self._native, "comm_snapshot", self._monotonic())
        native_comm = raw_nat if isinstance(raw_nat, dict) else {
            "host": getattr(self._native, "host", None), "tcp_port": getattr(self._native, "tcp_port", None),
            "udp_port": getattr(self._native, "udp_port", None),
            "tcp": {"status": "unknown", "connected": False}, "udp": {"status": "unknown", "send_count": 0, "error_count": 0},
        }
        return summarize_comm_status(
            tracker.snapshot(advance=advance), native_comm, dds_streams, core_errors,
            ros_graph=ros_graph, stale_after_s=self._stale_s,
            core_worker_alive=alive if isinstance(alive, bool) else None,
        )

    def _publish_tick(self) -> None:
        with self._lock:
            if self._state != "running" or self._publisher is None:
                return
            pub = self._publisher
        payload = format_canvas_payload(self._collect(self._stream_net))
        from std_msgs.msg import String

        msg = String()
        msg.data = json.dumps(payload, ensure_ascii=False, allow_nan=False)
        with self._lock:
            if self._state != "running":
                return
            try:
                pub.publish(msg)
            except (OSError, RuntimeError, ValueError, TypeError) as exc:
                self._last_err = type(exc).__name__
                return
            self._published += 1
            self._last_err = None

    def dispatch(self, action: str, args: dict[str, Any]) -> dict[str, Any]:
        if action in ("query", self.PREFIX):
            return self._collect(self._query_net)
        if action == "info":
            snap = self._collect(self._query_net, advance=False)
            with self._lock:
                st, pub, err = ("ready" if self._state == "idle" else self._state), self._published, self._last_err
            return {
                "state": st, "comm_status": snap["status"], "degraded_links": snap["degraded_links"],
                "network_status": snap["network"].get("status"), "tcp_status": snap["tcp"].get("status"),
                "udp_status": snap["udp"].get("status"), "dds_robot_status": snap["dds_robot"].get("status"),
                "core_bridge_status": snap["core_bridge"].get("status"),
                "heartbeat_success_pct_60s": snap["tcp"].get("success_pct_60s"),
                "tcp_last_failure": snap["tcp"].get("last_failure"),
                "dds_robot_stale_names": snap["dds_robot"]["stale_names"],
                "ros_topic_count": snap["dds_robot"].get("ros_topic_count"),
                "ros_node_count": snap["dds_robot"].get("ros_node_count"),
                "topic_out": self._topic_out(), "published_messages": pub, "last_publish_error": err,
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
