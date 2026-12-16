"""One shared PiPER runtime per physical arm. No independent motion tools."""

from concurrent.futures import ThreadPoolExecutor, wait

from agilex.piper.intent_motion import checked_state
from agilex.piper.path_capability import adapter_serial
from agilex.piper.runtime import PiperRuntime
from agilex.piper.user_motion import execute_target, require_controller_idle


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
            self.driver.cancel_motion()

    def move(self, target, watch):
        """Keep the camera and peer checks active during the blocking SDK operation."""
        with self.operation("dual_arm_joints", "auto_calibrate"):
            driver = self.driver
            watch()
            self.verify_idle()
            with ThreadPoolExecutor(max_workers=1) as executor:
                motion = executor.submit(
                    execute_target,
                    driver,
                    target,
                    1,
                    "joints",
                    require_permission=self.require_motion_permission,
                )
                try:
                    while not motion.done():
                        watch()
                        wait([motion], timeout=0.1)
                    motion.result()
                except Exception:
                    driver.cancel_motion()
                    wait([motion])
                    try:
                        checked_state(driver, ready=True)
                        require_controller_idle(driver)
                    except Exception as exc:
                        raise StopUnconfirmed("Stop unconfirmed. Check the controller on site.") from exc
                    raise
