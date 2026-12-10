"""Read network state for the driver network namespace, not assumed cellular state."""
import ipaddress,struct,subprocess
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
        interfaces[p.name]={"operstate":text(p/"operstate"),"carrier":number(p/"carrier"),"mtu":number(p/"mtu"),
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
class NetworkStatusCard(QueryCard):
    PREFIX = "network_status"

def build(nodes,namespace,cfg):
    def query():
        out=snapshot()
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
    return NetworkStatusCard("network_status","Driver namespace network link/counter/default gateway queries; cellular state unknown",cfg,query)
