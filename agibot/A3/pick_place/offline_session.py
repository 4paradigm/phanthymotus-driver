"""Bounded card entry for the existing checked offline pipeline; no hardware."""
from pathlib import Path
import re

from .pipeline import prepare_sample
from .executor import VirtualClock, LoopbackTransport, OfflineExecutor


class OfflineSession:
    def __init__(self, sample_root):
        self.root = Path(sample_root).resolve() if sample_root else None
        self.runner = None
        self.plan = None
        self.clock = None
        self.started = False
        self.cancelled = False

    @property
    def active(self):
        return self.runner is not None and self.runner.active

    def operate(self, args):
        operation = args.get("operation")
        if operation == "prepare":
            if self.active:
                return {"ok": False, "code": "BUSY"}
            if self.root is None:
                return {"ok": False, "code": "SAMPLE_ROOT_NOT_CONFIGURED"}
            name = args.get("sample_id", "")
            if not isinstance(name, str) or not re.fullmatch(r"[A-Za-z0-9_-]{1,80}", name):
                raise ValueError("sample_id must be a simple directory name")
            sample = (self.root / name).resolve()
            if not sample.is_relative_to(self.root):
                raise ValueError("sample escapes configured root")
            side = args.get("side", "right")
            if side not in ("left", "right"):
                raise ValueError("side must be left or right")
            self.runner, self.plan = None, None
            self.started, self.cancelled = False, False
            label = args.get("target_label")
            target_id = args.get("target_id") if label is not None else args.get("target_id", "0")
            prepared = prepare_sample(sample, side=side, target_id=target_id, target_label=label)
            if not prepared.get("ok", True):
                return prepared
            self.plan = prepared["trajectory"]
            self.clock = VirtualClock()
            transport = LoopbackTransport(self.clock, self.plan["start"])
            self.runner = OfflineExecutor(prepared["model"], prepared["checker"], transport, self.clock)
        elif operation == "step":
            ticks = args.get("ticks", 1)
            if type(ticks) is not int or not 1 <= ticks <= 100:
                raise ValueError("ticks must be in 1..100")
            if self.runner is None or self.cancelled and not self.started:
                return {"ok": False, "code": "PREPARE_REQUIRED"}
            if not self.started:
                self.runner.start(self.plan)
                self.started = True
            for _ in range(ticks):
                self.clock.advance(self.plan["period_s"])
                self.runner.tick()
                if not self.runner.active:
                    break
        elif operation == "cancel":
            self.cancelled = True
            if self.runner and self.started:
                self.runner.cancel()
                self.runner.tick()
        elif operation == "reset":
            if self.runner and self.started:
                self.runner.reset_simulation()
            self.runner, self.plan = None, None
            self.started, self.cancelled = False, False
        elif operation != "status":
            raise ValueError("unknown offline operation")
        result = self.runner.snapshot() if self.runner and self.started else {
            "result": "simulation_cancelled" if self.cancelled else "prepared" if self.plan else "idle",
            "control_state": "released", "hardware_commands_sent": 0}
        return {"ok": True, "state": result["result"], **result,
                "trajectory_id": self.plan["trajectory_id"] if self.plan else None,
                "side": self.runner.model.side if self.runner else None,
                "clock": "virtual", "motion_ready": False, "physical_stop_confirmed": None}
