"""Read network state for the driver network namespace, not assumed cellular state."""
import ipaddress,struct,subprocess,time
from pathlib import Path
from optional_query import QueryCard

def text(path):
    try:return path.read_text().strip()
    except OSError:return None
def number(path):
    v=text(path)
    try:return int(v)
    except (TypeError,ValueError):return None

def snapshot(sysfs=Path("/sys/class/net"),route=Path("/proc/net/route")):
    interfaces={}
    for p in sorted(sysfs.iterdir()):
        if p.name=="lo":continue
        interfaces[p.name]={"operstate":text(p/"operstate"),"carrier":number(p/"carrier"),"mtu":number(p/"mtu"),"ifindex":number(p/"ifindex"),
            "rx_bytes":number(p/"statistics/rx_bytes"),"tx_bytes":number(p/"statistics/tx_bytes")}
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
                             stream_query=stream_metrics.snapshot, reset_stream=stream_metrics.reset)
