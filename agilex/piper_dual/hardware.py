"""One shared PiPER runtime per physical arm. No independent motion tools."""

from concurrent.futures import Future
from threading import Event, Thread

from agilex.piper_shared.intent_motion import checked_state
from agilex.piper_shared.connection import adapter_serial
from agilex.piper_shared.runtime import ArmRuntime
from agilex.piper_shared.user_motion import execute_target, require_controller_idle


STOP_TIMEOUT = 2.0


class StopUnconfirmed(RuntimeError):
    pass


class StationArm(ArmRuntime):
    interface_language = "en"
    _stopper = None

    def snapshot(self):
        state = self.read_monitor_snapshot()
        state["serial"] = adapter_serial(self.config["can_interface"])
        return state

    def verify_idle(self):
        if self._stopper is not None and self._stopper.is_alive():
            raise StopUnconfirmed("Stop unconfirmed. Check the controller on site.")
        require_controller_idle(self.driver)

    def _interrupt_locked(self):
        if self.cancel.is_set():
            return
        self.cancel.set()
        # The SDK may be stalled inside the submission lock. Serialize the
        # cancellation with JointCtrl without blocking the Core stop hook.
        self._stopper = Thread(target=self.driver.cancel_motion, name="piper-stop", daemon=True)
        self._stopper.start()

    def interrupt(self):
        with self.lifecycle:
            if self.active_card == "dual_arm_joints":
                self._interrupt_locked()

    def move(self, target, watch):
        """The SDK worker owns the arm until it exits, even after a stop timeout."""
        aborted = Event()
        motion = Future()

        def submit():
            try:
                with self.operation("dual_arm_joints", "auto_calibrate"):
                    self.verify_idle()
                    watch()
                    if aborted.is_set() or self.cancel.is_set():
                        raise RuntimeError("Calibration cancelled")
                    execute_target(
                        self.driver,
                        target,
                        1,
                        "joints",
                        require_permission=self.require_motion_permission,
                        cancel_event=self.cancel,
                    )
            except BaseException as exc:
                motion.set_exception(exc)
            else:
                motion.set_result(None)

        worker = Thread(target=submit, name="piper-calibration", daemon=True)
        worker.start()
        try:
            while worker.is_alive():
                worker.join(timeout=0.1)
                if worker.is_alive():
                    watch()
            motion.result()
        except Exception:
            aborted.set()
            self.interrupt()
            worker.join(timeout=STOP_TIMEOUT)
            if worker.is_alive():
                raise StopUnconfirmed("Stop unconfirmed. SDK did not return. Check the controller on site.")
            try:
                checked_state(self.driver, ready=True)
                self.verify_idle()
            except Exception as exc:
                raise StopUnconfirmed("Stop unconfirmed. Check the controller on site.") from exc
            raise
