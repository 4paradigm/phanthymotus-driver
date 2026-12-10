"""Read local hwmon fan measurements; do not set undocumented vendor controls."""
from pathlib import Path
from optional_query import QueryCard
def val(p):
    try:
        value = int(p.read_text().strip())
        return value if value >= 0 else None
    except (OSError,ValueError):return None
def snapshot(root=Path("/sys/class/hwmon")):
    results=[]
    for dev in sorted(root.glob("hwmon*")):
        try:name=(dev/"name").read_text().strip()
        except OSError:continue
        rpm={p.name:val(p) for p in sorted(dev.glob("fan[0-9]*_input"))}
        pwm={p.name:val(p) for p in sorted(dev.glob("pwm[0-9]*")) if p.name[3:].isdigit()}
        if rpm or pwm:results.append({"hwmon":dev.name,"name":name,"rpm":rpm,"pwm_raw":pwm})
    available = any(value is not None for dev in results
                    for key in ("rpm", "pwm_raw") for value in dev[key].values())
    return {"scope":"driver_host_hwmon","available":available,"devices":results,"control_supported":False}

class FanCard(QueryCard):
    PREFIX = "fan"

def build(nodes,namespace,cfg):
    return FanCard("fan","Local fan RPM and raw PWM where exposed; no speed control",cfg,snapshot)
