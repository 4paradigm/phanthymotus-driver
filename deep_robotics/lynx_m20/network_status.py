"""Read network state for the driver network namespace, not assumed cellular state."""
import ipaddress,socket,struct,subprocess,time
from pathlib import Path
from optional_query import QueryCard

def text(path):
    try:return path.read_text().strip()
    except OSError:return None
def number(path):
    v=text(path)
    try:return int(v)
    except (TypeError,ValueError):return None

def ipv4_address(name):
    """Read the kernel's primary IPv4 address; send no packet or configuration."""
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


def ipv6_addresses(name, path=Path("/proc/net/if_inet6")):
    raw = text(path)
    if raw is None:
        return None
    addresses = set()
    for row in raw.splitlines():
        fields = row.split()
        if len(fields) != 6 or fields[-1] != name or len(fields[0]) != 32:
            continue
        try:
            prefix = int(fields[2], 16)
            if not 0 <= prefix <= 128:
                continue
            addresses.add(f"{ipaddress.IPv6Address(int(fields[0], 16))}/{prefix}")
        except ValueError:
            continue
    return sorted(addresses)


def snapshot(sysfs=Path("/sys/class/net"),route=Path("/proc/net/route")):
    interfaces={}
    for p in sorted(sysfs.iterdir()):
        if p.name=="lo":continue
        interfaces[p.name]={"operstate":text(p/"operstate"),"carrier":number(p/"carrier"),"mtu":number(p/"mtu"),"ifindex":number(p/"ifindex"),
            "rx_bytes":number(p/"statistics/rx_bytes"),"tx_bytes":number(p/"statistics/tx_bytes"),
            "ipv4_address":ipv4_address(p.name),"ipv6_addresses":ipv6_addresses(p.name)}
    routes=[]
    for line in (text(route) or "").splitlines()[1:]:
        f=line.split()
        if len(f)<8:continue
        try:
            if f[1]=="00000000" and f[7]=="00000000" and int(f[3],16)&1 and int(f[2],16):
                routes.append({"interface":f[0],"gateway":str(ipaddress.IPv4Address(struct.pack("<I",int(f[2],16)))),"metric":int(f[6])})
        except (ValueError,struct.error):continue
    routes.sort(key=lambda item:item["metric"])
    return {"scope":"driver_network_namespace","interfaces":interfaces,"default_ipv4_routes":routes,
            "cellular_registered":None,"rsrp_dbm":None,"gateway_reachable":None,"gateway_rtt_ms":None}
class NetworkMetrics:
    """Rate calculation with separate baselines for query and stream."""
    def __init__(self):
        self.previous = None

    def reset(self):
        self.previous = None

    def snapshot(self):
        try:
            out = snapshot()
        except Exception:
            self.reset()
            raise
        now = time.monotonic()
        interfaces = out.get("interfaces", {})
        interval = now - self.previous[0] if self.previous else None
        previous = self.previous[1] if self.previous else {}
        current = {}
        enriched = {}
        for name, iface in interfaces.items():
            iface = dict(iface)
            old = previous.get(name)
            current[name] = dict(iface)
            comparable = (old is not None and interval is not None and interval > 0
                          and old.get("ifindex") == iface.get("ifindex")
                          and old.get("carrier") != 0 and iface.get("carrier") != 0
                          and old.get("operstate") not in ("down", "lowerlayerdown", "notpresent")
                          and iface.get("operstate") not in ("down", "lowerlayerdown", "notpresent"))
            for direction in ("rx", "tx"):
                field = direction + "_bytes"
                before = old.get(field) if comparable else None
                after = iface.get(field)
                iface[direction + "_rate_bps"] = (
                    8 * (after - before) / interval
                    if isinstance(before, int) and isinstance(after, int)
                    and 0 <= before <= after else None)
            enriched[name] = iface
        self.previous = (now, current)
        return {**out, "interfaces": enriched, "sample_interval_s": interval,
                "available": any(i.get("operstate") is not None
                                 or i.get("rx_bytes") is not None
                                 or i.get("tx_bytes") is not None for i in interfaces.values())}


def display_sample(sample):
    """Compact scalar DDS view. MCP query/info retain every raw interface."""
    ready = sample.get("state") == "ready" and sample.get("available") is True
    raw = sample if ready else {}
    interfaces = raw.get("interfaces") or {}
    routes = raw.get("default_ipv4_routes") or []
    route = routes[0] if routes else {}
    primary = route.get("interface")
    selection = "default route" if primary else None
    if not primary:
        primary = next((name for name, iface in sorted(interfaces.items())
                        if iface.get("operstate") == "up" and iface.get("carrier") != 0), None)
        selection = "active fallback" if primary else None
    iface = interfaces.get(primary, {})
    state, carrier = iface.get("operstate"), iface.get("carrier")
    if carrier == 0 or state in ("down", "lowerlayerdown", "notpresent"):
        link = "disconnected"
    elif state == "up" and carrier == 1:
        link = "connected"
    elif state == "up":
        link = "up (carrier unknown)"
    else:
        link = None

    def scale(value, divisor, digits):
        return round(value / divisor, digits) if value is not None else None

    def traffic(value):
        if value is None:
            return None
        for unit in ("B", "KB", "MB", "GB", "TB"):
            if value < 1000 or unit == "TB":
                return f"{value:.2f} {unit}"
            value /= 1000

    return {
        "state": sample.get("state"),
        "received_at": sample.get("received_at"),
        "error": sample.get("error"),
        "interface": primary,
        "selection": selection,
        "ipv4_address": iface.get("ipv4_address"),
        "ipv6_addresses": ", ".join(iface.get("ipv6_addresses") or []) or None,
        "link": link,
        "rx_mbps": scale(iface.get("rx_rate_bps"), 1000000, 6),
        "tx_mbps": scale(iface.get("tx_rate_bps"), 1000000, 6),
        "rx_total": traffic(iface.get("rx_bytes")),
        "tx_total": traffic(iface.get("tx_bytes")),
        "gateway": route.get("gateway"),
        "route_metric": route.get("metric"),
        "gateway_rtt_ms": raw.get("gateway_rtt_ms"),
        "gateway_reachable": raw.get("gateway_reachable"),
        "sample_interval_s": scale(raw.get("sample_interval_s"), 1, 3),
        "scope": "Driver network namespace",
        "available": ready,
    }


class NetworkStatusCard(QueryCard):
    PREFIX = "network_status"

def build(nodes,namespace,cfg):
    metrics = NetworkMetrics()
    stream_metrics = NetworkMetrics()
    def query():
        out=metrics.snapshot()
        if cfg.get("probe_default_gateway") is True and out["default_ipv4_routes"]:
            gateway=out["default_ipv4_routes"][0]["gateway"]
            try:
                p=subprocess.run(["ping","-n","-c","1","-W","1",gateway],capture_output=True,text=True,timeout=2)
                import re
                m=re.search(r"time[=<]([0-9.]+)\s*ms",p.stdout)
                out["gateway_reachable"]=True if p.returncode==0 else None
                out["gateway_rtt_ms"]=float(m.group(1)) if p.returncode==0 and m else None
            except (OSError,subprocess.TimeoutExpired):pass
        return out
    return NetworkStatusCard("network_status","Driver namespace network link/counter/default gateway queries; cellular state unknown",cfg, query, namespace=namespace, nodes=nodes,
                             stream_query=stream_metrics.snapshot, reset_stream=stream_metrics.reset,
                             stream_format=display_sample)
