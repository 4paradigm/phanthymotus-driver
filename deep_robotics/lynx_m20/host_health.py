"""Read-only host health for the current Linux driver namespace.

Remote CPU104/106 types are optional; never relabel local stats as AOS/NOS.
"""
import shutil
from pathlib import Path
from optional_query import QueryCard

def read_int(p):
    try:return int(p.read_text().strip())
    except (OSError,ValueError):return None

def temperatures(root):
    out=[]
    for p in sorted(root.glob("thermal_zone*"))[:64]:
        try:
            name=(p/"type").read_text().strip()
            value=read_int(p/"temp")
            if value is not None:
                out.append({"zone":p.name,"type":name,"temperature_c":value/1000})
        except OSError:continue
    return out

def memory(path):
    try:
        fields={}
        for line in path.read_text().splitlines():
            k,sep,rest=line.partition(":")
            if sep and k in ("MemTotal","MemAvailable"):
                tokens=rest.split()
                if len(tokens)==2 and tokens[1]=="kB":
                    fields[k]=int(tokens[0])*1024
        total,available=fields["MemTotal"],fields["MemAvailable"]
        if not 0<=available<=total or total<=0:raise ValueError()
        return {"total_bytes":total,"available_bytes":available,
                "used_pct":100*(total-available)/total}
    except (OSError,ValueError,KeyError):return None

def cpu_ticks(path):
    try:
        row=path.read_text().splitlines()[0].split()
        if row[0]!="cpu":return None
        ticks=[int(v) for v in row[1:9]]
        if len(ticks)!=8 or min(ticks)<0:return None
        return tuple(ticks)
    except (OSError,ValueError,IndexError):return None

def fan_pwm(root):
    """Read only the verified platform cooling driver, not arbitrary hwmon chips."""
    matches = []
    for dev in sorted(root.glob("hwmon*")):
        try:
            if (dev / "name").read_text().strip() == "pwmfan":
                matches.append(dev)
        except OSError:
            continue
    if len(matches) != 1:
        return None
    value = read_int(matches[0] / "pwm1")
    return value if value is not None and 0 <= value <= 255 else None


DEFAULT_PWM_ROOT = Path("/sys/class/hwmon")


class HostMetrics:
    def __init__(self,proc=Path("/proc"),thermal=Path("/sys/class/thermal"),storage=Path("/"),
                 *,hwmon=DEFAULT_PWM_ROOT):
        self.proc,self.thermal,self.storage=proc,thermal,storage
        self.hwmon=hwmon
        self.previous=None
    def snapshot(self):
        current=cpu_ticks(self.proc/"stat")
        cpu=None
        if current and self.previous:
            delta = [now - before for now, before in zip(current, self.previous)]
            total = sum(delta)
            idle = delta[3] + delta[4]
            if total > 0 and min(delta) >= 0:
                cpu = 100 * (total - idle) / total
        self.previous=current
        try:
            d=shutil.disk_usage(self.storage)
            disk={"total_bytes":d.total,"free_bytes":d.free,"used_bytes":d.used,
                  "used_pct":100*d.used/d.total if d.total>0 and 0<=d.used<=d.total else None}
        except OSError:disk=None
        temps=temperatures(self.thermal)
        mem=memory(self.proc/"meminfo")
        pwm=fan_pwm(self.hwmon)
        return {"scope":"driver_visible_linux_proc_sysfs_and_root_filesystem",
                "host_identity_verified":False,"cpu_usage_pct":cpu,
                "memory":mem,"storage":disk,"temperatures":temps,"pwm_raw":pwm,
                "remote_hosts":{"AOS":None,"NOS":None},
                "remote_reason":"CpuData interface absent from pinned vendor package",
                "available":bool(temps or mem or current or pwm is not None)}

def display_sample(sample):
    """Compact scalar DDS view. MCP query/info retain the unmodified raw sample."""
    ready = sample.get("state") == "ready" and sample.get("available") is True
    raw = sample if ready else {}
    mem = raw.get("memory") or {}
    disk = raw.get("storage") or {}
    temps = raw.get("temperatures") or []

    def rounded(value):
        return round(value, 2) if value is not None else None

    def gib(value):
        return rounded(value / (1024 ** 3)) if value is not None else None

    def zone(name):
        return next((item["temperature_c"] for item in temps
                     if item["type"] == name), None)

    total, available = mem.get("total_bytes"), mem.get("available_bytes")
    used = total - available if total is not None and available is not None else None
    return {
        "state": sample.get("state"),
        "received_at": sample.get("received_at"),
        "error": sample.get("error"),
        "cpu_usage_pct": rounded(raw.get("cpu_usage_pct")),
        "mem_used_pct": rounded(mem.get("used_pct")),
        "mem_used_gib": gib(used),
        "mem_total_gib": gib(total),
        "disk_used_pct": rounded(disk.get("used_pct")),
        "disk_used_gib": gib(disk.get("used_bytes")),
        "disk_total_gib": gib(disk.get("total_bytes")),
        "max_temp_c": rounded(max((item["temperature_c"] for item in temps), default=None)),
        "soc_temp_c": rounded(zone("soc-thermal")),
        "gpu_temp_c": rounded(zone("gpu-thermal")),
        "npu_temp_c": rounded(zone("npu-thermal")),
        "pwm_raw": raw.get("pwm_raw"),
        "scope": "Driver-visible Linux",
        "remote_status": "AOS/NOS unknown",
        "available": ready,
    }


class HostHealthCard(QueryCard):
    PREFIX = "host_health"

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        publish = self._publish
        self._publish = lambda sample: publish(display_sample(sample))


def build(nodes,namespace,cfg):
    metrics = HostMetrics()
    stream_metrics = HostMetrics()
    return HostHealthCard("host_health", "Driver-visible CPU, memory, disk, thermal and fan PWM metrics; remote hosts unknown",
                          cfg, metrics.snapshot, namespace=namespace, nodes=nodes,
                          stream_query=stream_metrics.snapshot,
                          reset_stream=lambda: setattr(stream_metrics, "previous", None))

