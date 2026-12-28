"""Read-only accounting of the existing preview Driver's two raw subscriptions.

Independent of the live SourceWatch decision. Never admit motion from this data.
"""
import threading
import time
import uuid


def label(pack, field):
    enum = pack.DESCRIPTOR.fields_by_name[field].enum_type
    value = int(getattr(pack, field))
    entry = enum.values_by_number.get(value)
    return entry.name if entry else "UNMAPPED " + str(value)


class Ledger:
    def __init__(self):
        self.lock = threading.Lock()
        self.identity = uuid.uuid4().hex
        self.frames = dict(estop=0, battery=0)
        self.last = {}
        self.faults = 0
        self.reason = ""
        self.packs = []
        self.counts = {}
        self.node = None

    def invalidate(self, key):
        with self.lock:
            self.faults += 1
            self.reason = key + " decode"
            self.last.pop(key, None)

    def record(self, key, msg):
        rx = time.monotonic_ns()
        wall = time.time_ns()
        stamp = msg.header.timestamp
        src = stamp.seconds * 10**9 + stamp.nanos
        issue = ""
        if not (src > 0 and 0 <= stamp.nanos < 10**9 and -50_000_000 <= wall-src < 200_000_000):
            issue = "source time"
        if key == "estop":
            e = msg.data
            if not msg.HasField("data") or any((e.active, e.wired_emergency_stop,
                    e.wireless_emergency_stop, e.software_emergency_stop, e.reason)):
                issue = "emergency or no data"
        elif key == "battery":
            packs = list(msg.bms_datas)
            if len(packs) != 2 or any(
                    label(p, "bms_state") != "BatteryStatus_Connected" or
                    p.charger_state or p.abnormal_state or not 0 < p.charge <= 100 or
                    label(p, "power_supply_status") not in ("PowerSupplyStatus_IDEL", "PowerSupplyStatus_FULL")
                    for p in packs):
                issue = "battery state"
            fields = ("charger_output_state","battery_slow_start_recharge_state","power_supply_health")
            details = [{f:label(p,f) for f in fields} for p in packs]
        else:
            raise ValueError("unexpected source")
        with self.lock:
            previous = self.last.get(key)
            if previous and not (0 <= rx-previous[0] < 200_000_000 and 0 < src-previous[1] < 200_000_000):
                issue = issue or "timestamp gap or reversal"
            if issue:
                self.faults += 1
                self.reason = key + " " + issue
            if key == "battery":
                self.packs = details
                for i, pack in enumerate(details):
                    for field, value in pack.items():
                        k = f"{i} {field}={value}"
                        self.counts[k] = self.counts.get(k,0)+1
            self.frames[key] += 1
            self.last[key] = (rx,src,not issue)

    def snapshot(self):
        pubs = {k:self.node.count_publishers(t) for k,t in self.topics.items()}
        with self.lock:
            now, wall = time.monotonic_ns(), time.time_ns()
            fresh = all(k in self.last and self.last[k][2] and
                        0 <= now-self.last[k][0] < 200_000_000 and
                        -50_000_000 <= wall-self.last[k][1] < 200_000_000 for k in self.frames)
            return dict(instance=self.identity, at=now, fresh=fresh, faults=self.faults,
                        reason=self.reason, frames=self.frames.copy(), publishers=pubs,
                        packs=self.packs, notes=self.counts.copy())
