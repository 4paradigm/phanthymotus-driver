"""Staged 016 checks, evaluated on decoded source messages only."""
import math
import threading
import time


"""Unplugged A3-016 battery policy for the separate offline Driver candidate."""


def enum_label(pack, field):
    enum = pack.DESCRIPTOR.fields_by_name[field].enum_type
    entry = enum.values_by_number.get(int(getattr(pack, field)))
    return entry.name if entry is not None else None


def battery_issue(packs):
    if len(packs) != 2:
        return "expected two batteries"
    for i, pack in enumerate(packs):
        prefix = "pack %d " % i
        try:
            if enum_label(pack, "bms_state") != "BatteryStatus_Connected":
                return prefix + "not connected"
            if pack.charger_state != 0:
                return prefix + "charger connected or unknown"
            if enum_label(pack, "power_supply_status") not in ("PowerSupplyStatus_IDEL", "PowerSupplyStatus_FULL"):
                return prefix + "charging or unknown supply status"
            if pack.abnormal_state != 0:
                return prefix + "BMS abnormal"
            if not 0 < pack.charge <= 100:
                return prefix + "invalid charge"
            # Unplugged: do not require output NORMAL or last recharge SUCCESS.
            # Keep explicit emergency or conflicting startup indications fail-closed.
            if pack.battery_slow_start_recharge_state not in (0, 1, 3):
                return prefix + "recharge starting, emergency or unrecognized"
        except (AttributeError, KeyError, TypeError, ValueError, OverflowError):
            return prefix + "malformed battery data"
    return ""


class SourceWatch:
    # Candidate bound for continuous state streams observed on 016.
    # Never used to claim that physical emergency stop was tested.
    def __init__(self, clock=time.monotonic, wall=time.time_ns):
        self._clock=clock
        self._wall=wall
        self._lock=threading.Lock()
        self._entries={}
        self._fault=0

    def accept(self,key,channel):
        now=self._clock()
        header=channel.header.timestamp
        stamp=header.seconds*1_000_000_000+header.nanos
        reason=""
        if not 0<=header.nanos<1_000_000_000 or stamp<=0 or not -50_000_000<=self._wall()-stamp<200_000_000:
            reason="source time unverified"
        elif key=="estop":
            d=channel.data
            if not channel.HasField("data") or any((d.active,d.wired_emergency_stop,
                    d.wireless_emergency_stop,d.software_emergency_stop,d.reason)):
                reason="emergency active or unavailable"
        elif key=="battery":
            reason=battery_issue(channel.bms_datas)
        else:
            raise ValueError(key)
        with self._lock:
            prior=self._entries.get(key)
            if prior and stamp<=prior[0]:
                if stamp==prior[0] and not reason:
                    return
                reason=reason or "state timestamp reversed"
            if reason or (prior and now-prior[1]>=.2):
                self._fault+=1
            count=1 if (not prior or reason or prior[2] or now-prior[1]>=.2) else prior[3]+1
            self._entries[key]=(stamp,now,reason,count)

    def invalidate(self,key):
        with self._lock:
            self._entries.pop(key,None)
            self._fault+=1

    def check(self, generation=None):
        with self._lock:
            if generation is not None and generation!=self._fault:
                raise RuntimeError("state fault since session start")
            for key in ("estop","battery"):
                entry=self._entries.get(key)
                if entry and entry[2]:
                    raise RuntimeError(key+" "+entry[2])
                if (not entry or entry[2] or entry[3]<2 or
                        not 0<=self._clock()-entry[1]<.2 or
                        not -50_000_000<=self._wall()-entry[0]<200_000_000):
                    raise RuntimeError(key+" not verified or stale")
            return self._fault
