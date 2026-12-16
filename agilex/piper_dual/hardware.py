"""One shared PiPER runtime per physical arm. No independent motion tools."""

from concurrent.futures import ThreadPoolExecutor, wait
from threading import Event

from agilex.piper.intent_motion import checked_state
from agilex.piper.path_capability import adapter_serial
from agilex.piper.runtime import PiperRuntime
from agilex.piper.user_motion import execute_target, require_controller_idle


STOP_TIMEOUT = 2.0


class StopUnconfirmed(RuntimeError):
    pass


class StationArm(PiperRuntime):
    interface_language = "en"

    def snapshot(self):
        state = self.read_monitor_snapshot()
        state["serial"] = adapter_serial(self.config["can_interface"])
        return state

    def verify_idle(self):
        require_controller_idle(self.driver)

    def interrupt(self):
        if self.gate.locked() and self.driver is not None:
            # A stalled SDK call may still hold the send lock. Signal the same
            # cancellation event now and verify completion separately.
            self.driver.cancelled.set()

    def move(self, target, watch):
        """The SDK worker owns the arm until it exits, even after a stop timeout."""
        aborted = Event()

        def submit():
            with self.operation("dual_arm_joints", "auto_calibrate"):
                self.verify_idle()
                watch()
                if aborted.is_set():
                    raise RuntimeError("Calibration cancelled")
                execute_target(
                    self.driver, target, 1, "joints", require_permission=self.require_motion_permission
                )

        executor = ThreadPoolExecutor(max_workers=1)
        motion = executor.submit(submit)
        executor.shutdown(wait=False)
        try:
            while not wait([motion], timeout=0.1).done:
                watch()
            motion.result()
        except Exception:
            aborted.set()
            self.interrupt()
            if not wait([motion], timeout=STOP_TIMEOUT).done:
                raise StopUnconfirmed("Stop unconfirmed. SDK did not return. Check the controller on site.")
            try:
                checked_state(self.driver, ready=True)
                self.verify_idle()
            except Exception as exc:
                raise StopUnconfirmed("Stop unconfirmed. Check the controller on site.") from exc
            raise
