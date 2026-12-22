"""Bounded visual servo card composition; offline integration transport by default."""
from copy import deepcopy
import threading
import numpy as np
from .composed import ExistingCardExecutor, LEFT_ARM, RIGHT_ARM
from .visual_servo import VisualServo


class SimulatedCard:
    def __init__(self, kind, feedback):
        self.kind, self.feedback, self.calls = kind, feedback, []

    def dispatch(self, action, args):
        self.calls.append((action, deepcopy(args)))
        if self.kind == "mode":
            return {"current": "MOTION", "ready_for_motion": True}
        if self.kind == "arm":
            self.feedback["position"] = list(args["left"]) + list(args["right"])
        return {"state": "published"}


class ServoCardSession:
    """One bounded arm dispatch per step; measured feedback gates the next step.

    The public offline constructor supplies simulated cards only. The shared
    executor is the same arm_control/hand_control dispatch adapter as replay.
    """
    def __init__(self, model, checker, initial, clock, *, arm, hand, mode, feedback, config):
        if model.side != "right":
            raise ValueError("right arm only")
        if not all(isinstance(card, SimulatedCard) for card in (arm, hand, mode)):
            raise ValueError("offline session accepts simulated cards only")
        self.model, self.checker, self.clock = model, checker, clock
        self.controller = VisualServo(model, checker, initial, clock)
        self.adapter = ExistingCardExecutor(arm, hand, mode, feedback, config=config,
                                            clock=clock, wait=lambda cancel, seconds: cancel.is_set())
        self.cancel_event = threading.Event()
        self.status_data = {"arm_calls": 0, "hand_calls": 0, "hardware_commands_sent": 0}
        self.phase = "approach"
        self.state = "ready"
        self.code = None
        self.last_command = dict(initial)
        self.last_send = None
        self.last_valid = clock()
        self.baseline = None
        self.lift_goal = None
        self.lift_finished_at = None
        self.last_tracking_error = None
        self.verification = "not_checked"
        self.target_label = None
        self.last_observation = None
        self.opened = False
        self.started_at = clock()

    @classmethod
    def offline(cls, model, checker, initial, clock):
        feedback = {"name": list(LEFT_ARM + RIGHT_ARM), "position": [initial[n] for n in LEFT_ARM + RIGHT_ARM]}
        arm, hand, mode = (SimulatedCard(kind, feedback) for kind in ("arm", "hand", "mode"))
        config = {"right_hand_open_profile": [0] * 10, "right_hand_soft_close_profile": [500] * 10,
                  "settle_tolerance_rad": .01, "settle_timeout_s": 1.}
        session = cls(model, checker, initial, clock, arm=arm, hand=hand, mode=mode,
                      feedback=lambda key: deepcopy(feedback), config=config)
        return session

    def snapshot(self):
        return {"ok": self.state != "fault", "state": self.state, "code": self.code, "phase": self.phase,
                "simulated_arm_calls": self.status_data["arm_calls"], "simulated_hand_calls": self.status_data["hand_calls"],
                "hardware_commands_sent": 0, "physical_grasp_confirmed": False,
                "physical_stop_confirmed": None, "grasp_verification": self.verification,
                "last_tracking_error_rad": self.last_tracking_error,
                "controller": self.controller.status(), "motion_ready": False}

    def cancel(self):
        self.cancel_event.set()
        self.controller.cancel()
        self.state = "cancelled"
        return self.snapshot()

    def fault(self, code):
        self.state, self.code = "fault", code
        return self.snapshot()

    def _send(self, q):
        if self.cancel_event.is_set():
            raise InterruptedError("cancelled")
        self.adapter._arm_call(q, 200, self.status_data)
        self.last_send = self.clock()
        self.last_command = dict(q)

    def _feedback(self):
        actual = self.adapter._arm_feedback()
        self.last_tracking_error = max(abs(actual[n] - self.last_command[n]) for n in RIGHT_ARM)
        q = {**self.last_command, **actual}
        self.model.validate(q)
        return q

    def _new_phase(self, phase, q):
        self.phase = phase
        self.controller = VisualServo(self.model, self.checker, q, self.clock)

    def _valid(self, feedback):
        return bool(feedback and feedback.get("ok") and
                    0 <= self.clock() - min(feedback["image_stamp"], feedback["depth_stamp"]) <= .5)

    def step(self, feedback):
        if self.state in ("fault", "cancelled", "completed"):
            return self.snapshot()
        if self.cancel_event.is_set():
            return self.cancel()
        if self.last_send is not None and self.clock() - self.last_send < .2 - 1e-8:
            return self.snapshot()
        if self.clock() - self.started_at > 120.:
            return self.fault("SESSION_TIMEOUT")
        try:
            ready = self.adapter.mode.dispatch("get_state", {})
            if ready.get("current") != "MOTION" or not ready.get("ready_for_motion"):
                return self.fault("MODE_NOT_READY")
            q = self._feedback()
            if self.last_tracking_error > .03:
                return self.fault("TRACKING_ERROR")
            if not self._valid(feedback):
                if self.clock() - self.last_valid > 1.:
                    return self.fault("VISUAL_TIMEOUT")
                if not self.checker.path(q, q)["clear"]:
                    return self.fault("HOLD_COLLISION")
                self._send(q)
                self.state = "holding"
                return self.snapshot()
            stamp = feedback["image_stamp"]
            if self.last_observation is not None and stamp <= self.last_observation:
                if self.clock() - self.last_valid > 1.:
                    return self.fault("VISUAL_TIMEOUT")
                self._send(q)
                self.state = "holding"
                return self.snapshot()
            if self.target_label is not None and feedback["target_label"] != self.target_label:
                return self.fault("TARGET_CHANGED")
            self.target_label = feedback["target_label"]
            self.last_observation = stamp
            self.last_valid = self.clock()
            if not self.opened:
                self.adapter._hand_call_while_holding(q, self.adapter._profile("right_hand_open_profile"),
                    100, .1, self.cancel_event, self.status_data, 200)
                self.opened = True
            if self.phase == "verify":
                if feedback["image_stamp"] <= self.lift_finished_at:
                    return self.snapshot()
                old_surface, old_tip, label = self.baseline
                new_surface = np.asarray(feedback["preview"]["surface_point_base_m"])
                tip = self.model.forward(q)[0][self.model.tip][:3, 3]
                displacement, arm_displacement = new_surface - old_surface, tip - old_tip
                if feedback["target_label"] != label or arm_displacement[2] < .015:
                    self.verification = "inconclusive"
                elif displacement[2] >= .015 and np.linalg.norm(displacement - arm_displacement) <= .02:
                    self.verification = "simulated_visual_consistent"
                else:
                    self.verification = "not_confirmed"
                self.state = "completed"
                return self.snapshot()
            # Preserve the checked scene and use the latest measured arm state as IK seed.
            self.controller.q = q
            observation = deepcopy(feedback)
            points = observation["preview"]["waypoints_m"]
            if self.phase == "grasp":
                points["approach"] = points["grasp"]
            elif self.phase == "lift":
                points["approach"] = self.lift_goal
            previous_steps = len(self.controller.trace)
            result = self.controller.step(observation)
            if not result["ok"]:
                return self.fault(result["code"])
            if len(self.controller.trace) == previous_steps:
                return self.snapshot()
            self._send(self.controller.q)
            q = self._feedback()
            if self.last_tracking_error > .03:
                return self.fault("TRACKING_ERROR")
            self.state = "tracking"
            if result["state"] == "converged":
                if self.phase == "approach":
                    self._new_phase("grasp", q)
                elif self.phase == "grasp":
                    if self.cancel_event.is_set():
                        return self.cancel()
                    profile = self.adapter._profile("right_hand_soft_close_profile")
                    # Shared existing-card hold/hand interface, with simulated dependencies.
                    self.adapter._hand_call_while_holding(q, profile, 100, .1,
                        self.cancel_event, self.status_data, 200)
                    self.baseline = (np.asarray(feedback["preview"]["surface_point_base_m"]),
                        self.model.forward(q)[0][self.model.tip][:3, 3], feedback["target_label"])
                    self.lift_goal = (self.baseline[1] + np.array([0., 0., .025])).tolist()
                    self._new_phase("lift", q)
                else:
                    self.phase = "verify"
                    self.lift_finished_at = self.clock()
            return self.snapshot()
        except InterruptedError:
            return self.cancel()
        except (RuntimeError, ValueError, KeyError, TypeError):
            return self.fault("CONTROL_OR_FEEDBACK_ERROR")
