"""Guarded vendor OOA-enable candidate; never commands motion or disables avoidance."""
import math
import threading
import time
from common.vendor_runtime import action_schema, tool


def int32(value):
    return type(value) is int and -(2**31)<=value<2**31


class OOAControl:
    def __init__(self,cfg,read_state,maintenance_lease,client,request_factory,
                 clock=time.monotonic,sleep=time.sleep):
        self.cfg,self.read_state,self.maintenance_lease=cfg,read_state,maintenance_lease
        self.client,self.request_factory=client,request_factory
        self.clock,self.sleep=clock,sleep
        self.lock=threading.RLock()
        self.uncertain=False

    def get_tool(self):
        schema=action_schema({"enable":(["confirm"],"Enable verified vendor OOA mode only"),
                              "status":([],"Read shared OOA feedback")},
                             {"confirm":{"type":"boolean"}})
        schema["x-resource"]=["base"]
        schema["x-is-dangerous"]=True
        return tool("obstacle_avoidance","actuator",
                    "Opt-in enable-only obstacle avoidance mode; no motion or disable command",schema)

    def start(self):
        pass

    def stop(self):
        # Stop is a lifecycle operation, not a vendor mode change.
        return {"state":"idle","disable_sent":False}

    def _configured(self):
        c=self.cfg
        return (all(c.get(k) is True for k in ("enabled","allow_control","service_semantics_verified",
                                               "exclusive_control_verified"))
                and all(int32(c.get(k)) for k in ("enable_command","success_result",
                                                "enabled_state","disabled_state"))
                and c["enabled_state"]!=c["disabled_state"]
                and type(c.get("clear_error_code")) is int and 0<=c["clear_error_code"]<2**32)

    def _status(self):
        sample=None
        receipt_lower=None
        try:
            before=self.clock()
            if self.read_state is not None:
                lane=self.read_state().get("channels",{}).get("avoidance_status",{})
                age=lane.get("age_s")
                raw=lane.get("sample")
                if (lane.get("fresh") is True and type(age) in (int,float) and math.isfinite(age)
                        and 0<=age<=.5 and isinstance(raw,dict) and int32(raw.get("state_raw"))
                        and type(raw.get("error_code_raw")) is int and 0<=raw["error_code_raw"]<2**32):
                    sample=dict(raw)
                    # #776 reports age rounded to milliseconds. Conservative
                    # lower bound, not a vendor source timestamp.
                    receipt_lower=before-age-.002
        except Exception:
            sample=None
            receipt_lower=None
        enabled=None
        if self._configured() and sample is not None and sample["error_code_raw"]==self.cfg["clear_error_code"]:
            if sample["state_raw"]==self.cfg["enabled_state"]:
                enabled=True
            elif sample["state_raw"]==self.cfg["disabled_state"]:
                enabled=False
        return {"sample":sample,"avoidance_enabled":enabled,"receipt_lower_s":receipt_lower,
                "semantics_verified":self._configured(),"outcome_uncertain":self.uncertain,
                "maintenance_available":callable(self.maintenance_lease),"motion_allowed":False}

    def _error(self,reason):
        return {"state":"error","reason":reason,"outcome_uncertain":self.uncertain,"motion_allowed":False}

    def _enable(self):
        # The shared arbiter must provide a verified stationary maintenance lease
        # that excludes other motion producers, never blocks a physical emergency
        # stop, and quarantines uncertain mode changes until reconciliation.
        # The current main and #748 do not provide this contract yet.
        with self.maintenance_lease() as granted:
            if granted is not True:
                return self._error("stationary maintenance lease not granted")
            before=self._status()
            if before["avoidance_enabled"] is True:
                return {"state":"ready","already_enabled":True,**before}
            if before["avoidance_enabled"] is not False or not self.client.service_is_ready():
                return self._error("fresh verified OOA feedback and service required")
            request=self.request_factory()
            request.command=self.cfg["enable_command"]
            self.uncertain=True
            future=self.client.call_async(request)
            deadline=self.clock()+1.
            while not future.done() and self.clock()<deadline:
                self.sleep(.02)
            if not future.done():
                # An outstanding DDS request cannot be revoked reliably.
                return self._error("service timeout; reconcile onsite, no retry")
            reply=future.result()
            if reply is None or type(reply.result) is not int or reply.result!=self.cfg["success_result"]:
                return self._error("unverified service result; reconcile onsite")
            ack_at=self.clock()
            deadline=ack_at+2.
            while self.clock()<deadline:
                after=self._status()
                if (after["avoidance_enabled"] is True and after["receipt_lower_s"] is not None
                        and after["receipt_lower_s"]>ack_at):
                    self.uncertain=False
                    return {"state":"ready","feedback_confirmed":True,**after,"outcome_uncertain":False}
                self.sleep(.05)
            return self._error("no distinct post-reply enabled-state feedback; reconcile onsite")

    def dispatch(self,action,args):
        if action=="stop":
            return self.stop()
        if action in ("info","start","status"):
            with self.lock:
                available=self._configured() and callable(self.read_state) and callable(self.maintenance_lease)
                return {"state":"ready" if available and not self.uncertain else "waiting",**self._status()}
        if action!="enable":
            return None
        with self.lock:
            if (not self._configured() or self.uncertain or args.get("confirm") is not True
                    or not callable(self.read_state) or not callable(self.maintenance_lease)):
                return self._error("verified protocol, shared feedback, maintenance lease and explicit approval required")
            try:
                return self._enable()
            except Exception:
                return self._error("maintenance or service outcome unavailable; reconcile onsite")


def build(nodes,namespace,cfg,plugins=()):
    from drdds.srv import StdSrvInt32
    # Reuse #776's public information contract. No second OOA subscriber.
    state=next((p for p in plugins if getattr(p,"name",None)=="obstacle_state"),None)
    reader=(lambda:state.dispatch("info",{})) if state is not None else None
    lease=getattr(nodes,"ooa_maintenance_lease",None)
    client=nodes.robot.create_client(StdSrvInt32,"/OOA_ENABLE")
    return OOAControl(cfg,reader,lease,client,StdSrvInt32.Request)
