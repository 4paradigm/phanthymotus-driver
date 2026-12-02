"""Estimate PiPER grasp status from calibrated, passive gripper feedback."""

import logging
from math import inf
from threading import Lock
from time import monotonic, sleep, time

from agilex.piper.monitor import _RosPublisher
from agilex.piper.runtime import number
from common.vendor_runtime import action_schema, tool


MIN_SAMPLES = 3
MIN_WINDOW_S = 0.12
CHECK_TIMEOUT_S = 0.45
SAMPLE_INTERVAL_S = 0.03
MAX_WIDTH_DRIFT_MM = 0.5
FEEDBACK_PERIOD_S = 0.1
GRIPPER_FEEDBACK_FIELDS = ("width_mm", "effort_nm", "enabled", "error_code", "feedback_time")


GRASP_PARAMETERS = {
    "min_width_mm": {"type": "number", "minimum": 0, "title": "Held opening min (mm)",
                     "description": "Smallest stable width_mm while holding the part. Must exceed empty opening plus tolerance."},
    "max_width_mm": {"type": "number", "minimum": 0, "title": "Held opening max (mm)",
                     "description": "Largest stable width_mm while holding the part."},
    "empty_width_mm": {"type": "number", "minimum": 0, "title": "Empty opening (mm)",
                       "description": "Stable width_mm with the jaws closed on nothing; 0 if it reads slightly below 0."},
    "empty_tolerance_mm": {"type": "number", "exclusiveMinimum": 0, "title": "Empty tolerance (mm)",
                           "description": "Measured spread of empty readings around the empty opening; above 0."},
    "holding_effort_threshold_nm": {
        "type": "number", "title": "Holding torque threshold (N·m)",
        "description": "Non-zero effort_nm threshold measured while holding the part; keep its sign.",
    },
}


def _calibration_value(args, key, low):
    try:
        return number(args, key, None, low, inf)
    except ValueError as exc:
        label = GRASP_PARAMETERS[key]["title"]
        requirement = "a number of at least 0" if low == 0 else "a finite number"
        raise ValueError(f"{label} must be {requirement}.") from exc


def grasp_status(samples, minimum, maximum, empty_width, empty_tolerance, effort_threshold):
    widths = [sample["width_mm"] for sample in samples]
    low, high = min(widths), max(widths)
    if high - low > MAX_WIDTH_DRIFT_MM:
        return "indeterminate", "opening_unstable"
    if empty_width - empty_tolerance <= low and high <= empty_width + empty_tolerance:
        return "empty", "within_calibrated_empty_band"
    if low < minimum or high > maximum:
        return "indeterminate", "outside_expected_opening"
    # Preserve the calibrated effort direction so opening torque does not
    # satisfy a closing threshold with the same magnitude.
    sign = 1 if effort_threshold > 0 else -1
    if any(sign * sample["effort_nm"] < abs(effort_threshold) for sample in samples):
        return "indeterminate", "holding_effort_not_confirmed"
    return "grasped", "stable_opening_and_holding_effort"


class PiperGraspCheck:
    name = "piper_grasp_check"

    def __init__(self, runtime, ros2=None, *, read_snapshot=None):
        self._read_snapshot = read_snapshot if read_snapshot is not None else runtime.read_monitor_snapshot
        self._ros2 = ros2
        self._namespace = None if ros2 is None or ros2.ctx_core is None else runtime.topic.rsplit("/", 1)[0].strip("/")
        self._stream_lock = Lock()
        self._publisher = None
        self._stream_failed = False
        self._generation = 0

    def _topics(self):
        if self._namespace is None:
            return []
        return [{"topic": f"/{self._namespace}/state/gripper", "format": "data/json"}]

    def get_tools(self):
        actions = {
            "read_feedback": ([], "Read gripper opening, signed torque, enable and fault state; no parameters."),
            "check_grasp": (list(GRASP_PARAMETERS), "Judge a steady grasp from the five calibrated values."),
        }
        schema = action_schema(actions, {key: dict(definition) for key, definition in GRASP_PARAMETERS.items()})
        schema.update({"additionalProperties": False, "x-manual-execution": True})
        schema["properties"]["action"].update(
            title="Action", default="read_feedback",
            oneOf=[{"const": "read_feedback", "title": "Read feedback"},
                   {"const": "check_grasp", "title": "Check grasp"}],
        )
        description = ("Read-only. Read feedback with the jaws closed empty and again holding the part; "
                       "use width_mm and effort_nm from those readings as the calibration for Check grasp.")
        return [{**tool(self.name, "sensor", description, schema, topic_out=self._topics()), "title": "Grasp check"}]

    def start(self):
        if self._namespace is None:
            return {"state": "running", "topic_out": []}
        with self._stream_lock:
            if self._publisher is None:
                self._generation += 1
                generation = self._generation
                self._publisher = _RosPublisher(self._ros2, f"{self._namespace}/grasp_check",
                                                self._topics(), FEEDBACK_PERIOD_S,
                                                lambda: self._publish_feedback(generation))
        return {"state": "running", "topic_out": self._topics()}

    def stop(self):
        with self._stream_lock:
            publisher, self._publisher = self._publisher, None
        if publisher is not None:
            publisher.close()
        return {"state": "idle"}

    def _publish_feedback(self, generation):
        with self._stream_lock:
            if self._publisher is None or generation != self._generation:
                return
            # A timer on the shared core executor: an exception here ends its spin
            # loop and stops every core topic of this driver.
            try:
                sample = self.read_feedback()
                gripper = sample["gripper"] or {}
                frame = {key: gripper.get(key) for key in GRIPPER_FEEDBACK_FIELDS}
                frame.update(state=sample["state"], feedback_age_ms=sample.get("feedback_age_ms"),
                             reason=sample.get("reason"))
                self._publisher.publish("data/json", frame)
            except Exception as exc:
                if not self._stream_failed:
                    logging.getLogger(__name__).warning("Gripper feedback stream failed: %s", exc)
                self._stream_failed = True
            else:
                self._stream_failed = False

    def read_feedback(self):
        snapshot = self._read_snapshot()
        feedback = snapshot["gripper"]
        if feedback is None:
            reasons = snapshot["reasons"]
            return {"state": "unavailable", "gripper": None,
                    "reason": reasons.get("gripper") or reasons.get("connection") or "No fresh gripper feedback."}
        summary = f"Opening {feedback['width_mm']:g} mm, torque {feedback['effort_nm']:+g} N·m"
        return {"state": "ok", "message": summary, "gripper": feedback,
                "feedback_age_ms": max(0, round((time() - feedback["feedback_time"]) * 1000))}

    def check_grasp(self, args):
        minimum = _calibration_value(args, "min_width_mm", 0)
        maximum = _calibration_value(args, "max_width_mm", 0)
        if maximum < minimum:
            raise ValueError("Held opening max must not be below held opening min.")
        empty_width = _calibration_value(args, "empty_width_mm", 0)
        empty_tolerance = _calibration_value(args, "empty_tolerance_mm", 0)
        if not empty_tolerance:
            raise ValueError("Empty tolerance must be above 0 mm; use the measured spread of empty readings.")
        effort_threshold = _calibration_value(args, "holding_effort_threshold_nm", -inf)
        if not effort_threshold:
            raise ValueError("Holding torque threshold must not be 0; use the measured holding torque with its sign.")
        if minimum <= empty_width + empty_tolerance:
            return {"state": "indeterminate", "is_grasped": None, "reason": "expected_opening_overlaps_empty_band",
                    "message": "Held opening min must exceed empty opening plus empty tolerance; check the calibration readings."}

        samples = []
        deadline = monotonic() + CHECK_TIMEOUT_S
        task_id = None
        first_snapshot = True
        feedback = None
        while monotonic() < deadline:
            snapshot = self._read_snapshot()
            feedback = snapshot["gripper"]
            current_task = (snapshot.get("task") or {}).get("task_id")
            if first_snapshot:
                task_id = current_task
                first_snapshot = False
            if snapshot["busy"] or current_task != task_id:
                reason = "arm_operation_in_progress"
                break
            if feedback is None:
                reason = "feedback_unavailable"
                break
            if feedback["error_code"] or not feedback["enabled"]:
                reason = "gripper_fault" if feedback["error_code"] else "gripper_disabled"
                break
            stamp = feedback["feedback_time"]
            if samples and stamp < samples[-1]["feedback_time"]:
                reason = "feedback_time_changed"
                break
            if not samples or stamp > samples[-1]["feedback_time"]:
                samples.append(feedback)
                span = stamp - samples[0]["feedback_time"]
                if len(samples) >= MIN_SAMPLES and span >= MIN_WINDOW_S:
                    state, reason = grasp_status(samples, minimum, maximum, empty_width, empty_tolerance, effort_threshold)
                    return {"state": state, "is_grasped": {"grasped": True, "empty": False}.get(state),
                            "reason": reason, "gripper": feedback, "sample_count": len(samples),
                            "sample_span_ms": round(span * 1000)}
            sleep(SAMPLE_INTERVAL_S)
        else:
            reason = "insufficient_distinct_feedback"
        return {"state": "indeterminate", "is_grasped": None, "reason": reason,
                "gripper": feedback, "sample_count": len(samples)}

    def dispatch(self, action, args):
        if action in {self.name, "read_feedback"}:
            return self.read_feedback()
        if action == "info":
            return {**self.read_feedback(), "topic_out": self._topics()}
        if action == "check_grasp":
            return self.check_grasp(args)
        if action == "start":
            return self.start()
        if action == "stop":
            return self.stop()
        raise ValueError("Grasp check only supports read-only queries and lifecycle actions.")
