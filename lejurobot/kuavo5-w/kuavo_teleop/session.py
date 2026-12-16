"""Kuavo-specific, preview-only operator session, independent of ROS.

The existing G1 card's public button workflow is the reference. This implementation
shares only common.teleop_contract; it does not import G1 or its motion executor.
The optional live executor supplies a measured baseline through a read-only callback.
"""
from __future__ import annotations

import copy
import math
from pathlib import Path
import threading
import time
import uuid

from common.teleop_contract import (
    COMMAND_FORMAT, FEEDBACK_FORMAT, FEEDBACK_SCHEMA, MAX_INPUT_AGE_NS,
    STATE_TOPIC, validate_input,
)
from .model import PreviewModel, SIDES, identity, multiply, norm, quaternion_matrix, rotate, rotation_error, transpose

INPUT_GRACE_NS = 750_000_000  # slow frames pause output but keep the mapping
IK_HOLD_FRAMES = 30          # 1 s of unreachable targets before dropping
TRANSIENT_INPUT_ERRORS = frozenset((
    'input_out_of_order', 'input_time_regressed', 'old_input_generation',
    'input_gap', 'input_stale'))
IK_SCALES = (.7, .5, .3, .15)  # shrink the operator's reach before giving up


def host_clock_id():
    try:
        return Path("/proc/sys/kernel/random/boot_id").read_text().strip()
    except OSError:
        return "offline-" + uuid.uuid4().hex


def validate_topic(topic):
    # Canvas owns routing; accept any valid absolute ROS topic, not just a literal
    # /teleop/command. Never allow this input to alias the feedback output.
    import re
    if (not isinstance(topic, str) or len(topic) > 256 or topic == STATE_TOPIC
            or not re.fullmatch(r"/(?:[A-Za-z_][A-Za-z0-9_]*)(?:/[A-Za-z_][A-Za-z0-9_]*)*", topic)):
        raise ValueError("input_topic_required_or_invalid")
    return topic


class PreviewSession:
    def __init__(self, *, clock=time.monotonic_ns, clock_id=None, model=None, require_chord=True):
        self.clock, self.clock_id = clock, clock_id or host_clock_id()
        self.model = model or PreviewModel()
        self.baseline_provider = None
        self.execution_status = None
        self.lock = threading.RLock()
        self.require_chord = bool(require_chord)
        self.server_epoch = uuid.uuid4().hex
        self.feedback_sequence = self.mapping_epoch = self.run_id = 0
        self.running = False
        self.instance_id = "teleop_control"
        self.input_topic = None
        self.accepted = self.rejected = 0
        self.last_error = None
        self._clear()

    def _clear(self):
        self.latest = self.source = self.epochs = None
        self._source_conflict = False
        self.anchor = self.preview = None
        self.last_sequence = -1
        self.engaged = self.release_seen = False
        self._button = self._button_since = None
        self._button_fired = False
        self._must_release_buttons = False
        self._processed = None
        self._ik_failures = 0
        self._seed = self.model.neutral()
        self._head_seed = [0., 0.]
        self.state, self.reason = "idle", None

    def start(self, topic, instance_id="teleop_control"):
        validate_topic(topic)
        if not isinstance(instance_id, str) or not instance_id or len(instance_id) > 256:
            raise ValueError("invalid_control_instance_id")
        with self.lock:
            if self.running and (topic, instance_id) == (self.input_topic, self.instance_id):
                return self.run_id
            self._clear()
            self.run_id += 1
            self.input_topic, self.instance_id = topic, instance_id
            self.running = True
            self.state, self.reason = "ready", "waiting_input"
            return self.run_id

    def stop(self):
        with self.lock:
            self.run_id += 1
            self.running = False
            self.input_topic = None
            self._clear()

    def _hold(self, reason, *, invalidate=False, keep_release=False):
        self.engaged = False
        if not keep_release:
            self.release_seen = False
        self.preview = None
        self.state, self.reason = "hold", reason
        self._button = self._button_since = None
        self._button_fired = False
        if invalidate:
            self.anchor = None
            self._seed = self.model.neutral()
        self._processed = None

    def reject(self, error, run_id=None):
        with self.lock:
            if not self.running or (run_id is not None and run_id != self.run_id):
                return
            self.rejected += 1
            self.last_error = str(error)[:256]
            # No input condition ends the operator session: the frame is simply
            # dropped and the next good one continues.
            return

    @staticmethod
    def _button_pressed(frame, side, name):
        state = frame[side].get("controls", {}).get("buttons", {}).get(name, {})
        return state.get("available") is True and state.get("pressed") is True

    def receive(self, value, run_id=None):
        with self.lock:
            if not self.running or (run_id is not None and run_id != self.run_id):
                return False
            try:
                if self._source_conflict:
                    raise ValueError("input_source_conflict_restart_required")
                frame = validate_input(value, clock_id=self.clock_id, now_ns=self.clock())
                source = (frame["device_id"], frame["instance_id"])
                epochs = (frame["connection_epoch"], frame["space_epoch"])
                if self.source is not None and source != self.source:
                    self._source_conflict = True
                    raise ValueError("input_source_conflict_restart_required")
                if self.epochs is not None:
                    if epochs[0] < self.epochs[0] or (epochs[0] == self.epochs[0] and epochs[1] < self.epochs[1]):
                        raise ValueError("old_input_generation")
                    if epochs == self.epochs:
                        if frame["sequence"] <= self.last_sequence:
                            raise ValueError("input_out_of_order")
                        if frame["received_monotonic_ns"] < self.latest["received_monotonic_ns"]:
                            raise ValueError("input_time_regressed")
                        if (frame["received_monotonic_ns"] - self.latest["received_monotonic_ns"]
                                > MAX_INPUT_AGE_NS and self._button is not None):
                            # A gap invalidates an in-progress chord press, but a
                            # slow frame rate must not drop an established mapping.
                            self._hold("input_gap", keep_release=True)
                    else:
                        # A new tracking space or connection is normal (the headset
                        # re-localised). Re-anchor silently instead of stopping.
                        self.anchor = None
                        self.preview = None
                        self._processed = None
                        self._seed = self.model.neutral()
                self.source, self.epochs = source, epochs
                self.latest, self.last_sequence = frame, frame["sequence"]
                self.accepted += 1
                self.last_error = None
                if not all(frame[k]["tracked"] for k in ("head_reference", "left", "right")):
                    self._hold("tracking_lost")
                    return True
                self._buttons(frame)
                both = all(frame[s]["grip"] >= .5 for s in SIDES)
                released = all(frame[s]["grip"] < .5 for s in SIDES)
                if not both:
                    # Latch even a one-frame release before newer frames replace it.
                    if self.engaged:
                        self._hold("operator_pause")
                    if released and self._button is None and not self._must_release_buttons:
                        self.release_seen = True
                if self.anchor is None and self._button is None:
                    self.state, self.reason = "ready", "waiting_baseline_confirmation"
                return True
            except (ValueError, TypeError, KeyError, OverflowError, RecursionError) as exc:
                self.reject(exc)
                return False

    def _buttons(self, frame):
        released = all(frame[s]["grip"] < .5 for s in SIDES)
        confirm = self._button_pressed(frame, "left", "x") and self._button_pressed(frame, "right", "a")
        reset = self._button_pressed(frame, "left", "y") and self._button_pressed(frame, "right", "b")
        if confirm or reset:
            # Stop showing the previous target immediately, including conflicting
            # chords and attempts made with the grips held.
            self.engaged = self.release_seen = False
            self.preview = self._processed = None
            self._must_release_buttons = True
        button = ("confirm" if confirm else "reset") if released and confirm != reset else None
        if button is None:
            self._button = self._button_since = None
            self._button_fired = False
            if not confirm and not reset:
                self._must_release_buttons = False
            return
        self.engaged = self.release_seen = False
        if button != self._button:
            self._button, self._button_since, self._button_fired = button, frame["received_monotonic_ns"], False
        if frame["received_monotonic_ns"] - self._button_since < 1_000_000_000 or self._button_fired:
            return
        self._button_fired = True
        self._must_release_buttons = True
        self.preview = None
        self._processed = None
        self._ik_failures = 0
        self._seed = self.model.neutral()
        if button == "reset":
            self.anchor = None
            self.state, self.reason = "ready", "waiting_baseline_confirmation"
            return
        self._confirm(frame)

    def _confirm(self, frame):
        # Clear an old mapping before a failed replacement can leave it active.
        self.anchor = self.preview = None
        if self.baseline_provider is not None:
            try:
                baseline = self.baseline_provider()
            except Exception as exc:
                self._hold('baseline_capture_failed:' + str(exc), invalidate=True)
                raise ValueError(self.reason) from exc
            self.model = baseline['model']
            self._seed = copy.deepcopy(baseline['arms'])
            self._head_seed = list(baseline['head'])
        else:
            self._seed = self.model.neutral()
            self._head_seed = [0., 0.]
        head = quaternion_matrix(frame["head_reference"]["orientation_xyzw"])
        yaw = math.atan2(head[1][0], head[0][0])
        from .model import axis_rotation
        self.anchor = {"frame": copy.deepcopy(frame), "alignment": axis_rotation([0, 0, 1], -yaw),
                       "poses": {s: self.model.forward(s, self._seed[s])[0] for s in SIDES}}
        self.mapping_epoch += 1
        self.state, self.reason = "ready", "release_buttons_then_regrip"

    def reset_mapping(self):
        """Drop the anchor without inventing one: the next double grip re-anchors."""
        with self.lock:
            self.engaged = self.release_seen = False
            self.anchor = self.preview = self._processed = None
            self._button = self._button_since = None
            self._button_fired = False
            self._must_release_buttons = False
            self.state, self.reason = "ready", "waiting_baseline_confirmation"

    def calibrate(self):
        """Capture a baseline without moving motors; same operation as X+A."""
        with self.lock:
            if not self.running or not self._fresh():
                raise ValueError('calibrate_requires_running_and_fresh_pico_input')
            if any(self.latest[s]['grip'] >= .5 for s in SIDES):
                raise ValueError('release_both_grips_before_calibrate')
            self.engaged = self.release_seen = False
            self._processed = None
            self._must_release_buttons = True
            self._confirm(self.latest)

    def _fresh(self):
        if self.latest is None:
            return False
        age = self.clock() - self.latest["received_monotonic_ns"]
        return 0 <= age <= MAX_INPUT_AGE_NS and all(
            self.latest[k]["tracked"] for k in ("head_reference", "left", "right"))

    def step(self, run_id=None):
        with self.lock:
            if not self.running or (run_id is not None and run_id != self.run_id):
                return
            if not self._fresh():
                if self.latest is not None:
                    lost = not all(self.latest[k]["tracked"] for k in
                                   ("head_reference", "left", "right"))
                    if lost:
                        self._hold("tracking_lost")
                        return
                    # Slow or paused headset: drop the target so nothing keeps
                    # driving, but stay connected and never surface an error.
                    self.preview = None
                    self._processed = None
                    self.state = "ready"
                    return
                return
            if (not self.require_chord and self.anchor is None and self.baseline_provider is not None
                    and all(self.latest[s]["grip"] >= .5 for s in SIDES)):
                # Live with no baseline yet: a double grip is the operator's
                # explicit request to connect, so capture and anchor here. This
                # is what makes the card usable by one person wearing a headset.
                try:
                    self._confirm(self.latest)
                except (ValueError, RuntimeError) as exc:
                    self._hold("baseline_capture_failed:" + str(exc))
                    return
            if self.anchor is None or self._button is not None:
                return
            if self._must_release_buttons and self.require_chord:
                return
            frame = self.latest
            if all(frame[s]["grip"] >= .5 for s in SIDES) and (self.release_seen or not self.require_chord):
                self.engaged = True
                self.release_seen = False
            if not self.engaged:
                self.state, self.reason = "ready", "regrip_required"
                return
            key = (self.mapping_epoch, self.last_sequence)
            if key == self._processed:
                return
            self._processed = key
            try:
                self._solve_and_preview(frame)
            except (ValueError, TypeError, ZeroDivisionError) as exc:
                # A solver edge case must never kill the session or the
                # transport: hold the measured pose and keep connected.
                self.last_error = str(exc)[:256]
                self._hold_measured(frame, str(exc))
            return

    def _solve_and_preview(self, frame):
        with self.lock:
            origin, alignment = self.anchor["frame"], self.anchor["alignment"]
            results, targets = {}, {}
            fell_back = False
            for side in SIDES:
                delta = rotate(alignment, [a-b for a, b in zip(frame[side]["position"], origin[side]["position"])])
                initial = self.anchor["poses"][side]
                relative = multiply(quaternion_matrix(frame[side]["orientation_xyzw"]),
                                    transpose(quaternion_matrix(origin[side]["orientation_xyzw"])))
                target_r = multiply(multiply(multiply(alignment, relative), transpose(alignment)),
                                    quaternion_matrix(initial[3:]))
                from .model import matrix_quaternion
                target = [a+.5*b for a, b in zip(initial[:3], delta)] + matrix_quaternion(target_r)
                targets[side] = target
                results[side] = self.model.solve(side, target, self._seed[side])
            if not all(r["converged"] for r in results.values()):
                # Wrist limits rarely reproduce a human palm rotation. Keep the
                # operator's position and hold the measured end-effector
                # orientation instead of dropping the whole mapping.
                for side in SIDES:
                    if results[side]["converged"]:
                        continue
                    held = self.model.forward(side, self._seed[side])[0][3:]
                    relaxed = list(targets[side][:3]) + list(held)
                    targets[side] = relaxed
                    results[side] = self.model.solve(side, relaxed, self._seed[side])
                if all(r["converged"] for r in results.values()):
                    fell_back = True
            bounded_live = bool(getattr(self.model, 'solve_budget_s', None))
            if bounded_live and not all(r['converged'] for r in results.values()):
                # Continue towards the reachable part of the request across
                # frames. Repeated full solves used to stall feedback long enough
                # for PICO to expire it. The executor still slews and validates
                # every joint and bounds the partial solution's real residuals.
                for side in SIDES:
                    result = results[side]
                    if result['converged']:
                        continue
                    pose, points = self.model.forward(side, result['joints'])
                    result['requested_position_error_m'] = result['position_error_m']
                    result['requested_orientation_error_rad'] = result['orientation_error_rad']
                    # Keep the solver's actual result and residuals. The live
                    # executor separately authorizes a bounded partial target.
                    result.update(points=points, target_limited=True)
                    targets[side] = pose
            if not bounded_live and not all(r["converged"] for r in results.values()):
                # Reach past the workspace: shrink the operator's displacement and
                # retry, so the arm keeps following as far as it can instead of
                # stopping dead at the edge.
                for scale in IK_SCALES:
                    retried, shrunk_targets = {}, {}
                    for side in SIDES:
                        delta = rotate(alignment, [a - b for a, b in zip(
                            frame[side]["position"], origin[side]["position"])])
                        initial = self.anchor["poses"][side]
                        shrunk = [a + scale * .5 * b for a, b in zip(initial[:3], delta)]
                        shrunk_targets[side] = shrunk + list(targets[side][3:])
                        retried[side] = self.model.solve(
                            side, shrunk_targets[side], self._seed[side])
                    if all(r["converged"] for r in retried.values()):
                        results, targets = retried, shrunk_targets
                        break
            if not bounded_live and not all(r["converged"] for r in results.values()):
                worst = max(results.values(), key=lambda r: r["position_error_m"])
                side = max(SIDES, key=lambda s: results[s]["position_error_m"])
                detail = (f"ik_unreachable:{side}:p={worst['position_error_m']:.3f}m,"
                          f"o={worst['orientation_error_rad']:.2f}rad,fallback={fell_back}")
                self._ik_failures += 1
                # Last resort: command the measured pose, so the arm simply holds
                # where it is. No error, no regrip; following resumes as soon as
                # the operator steers back into the workspace.
                for side in SIDES:
                    held_pose = self.model.forward(side, self._seed[side])[0]
                    targets[side] = held_pose
                    results[side] = self.model.solve(side, held_pose, self._seed[side])
                if self.preview is not None:
                    self.preview["ik_unreachable"] = detail
                else:
                    self.preview = {"arms": results, "targets": targets,
                                    "head": self.model.head(identity(), self._head_seed),
                                    "mapping_epoch": self.mapping_epoch,
                                    "source_sequence": self.last_sequence,
                                    "received_monotonic_ns": frame["received_monotonic_ns"],
                                    "orientation_fallback": fell_back,
                                    "ik_unreachable": detail}
                self.state, self.reason = "ready", "preview_only_no_motion"
                return
            self._ik_failures = 0
            relative_head = multiply(quaternion_matrix(frame["head_reference"]["orientation_xyzw"]),
                                     transpose(quaternion_matrix(origin["head_reference"]["orientation_xyzw"])))
            head_r = multiply(multiply(alignment, relative_head), transpose(alignment))
            self._seed = {s: results[s]["joints"] for s in SIDES}
            self.preview = {"arms": results, "targets": targets, "head": self.model.head(head_r, self._head_seed),
                            "mapping_epoch": self.mapping_epoch,
                            "source_sequence": self.last_sequence,
                            "received_monotonic_ns": frame["received_monotonic_ns"]}
            self.state, self.reason = "ready", "preview_only_no_motion"
            self.preview["orientation_fallback"] = fell_back


    def _hold_measured(self, frame, detail):
        with self.lock:
            results, targets = {}, {}
            for side in SIDES:
                held_pose = self.model.forward(side, self._seed[side])[0]
                targets[side] = held_pose
                results[side] = self.model.solve(side, held_pose, self._seed[side])
            self.preview = {"arms": results, "targets": targets,
                            "head": self.model.head(identity(), self._head_seed),
                            "mapping_epoch": self.mapping_epoch,
                            "source_sequence": self.last_sequence,
                            "received_monotonic_ns": frame["received_monotonic_ns"],
                            "orientation_fallback": False,
                            "ik_unreachable": detail}
            self.state, self.reason = "ready", "preview_only_no_motion"

    def output(self):
        """Latest preview for an output stage; caller must not mutate it."""
        with self.lock:
            if self.running and not self._fresh() and self.latest is not None:
                if not all(self.latest[k]["tracked"] for k in
                           ("head_reference", "left", "right")):
                    self._hold('tracking_lost')
                else:
                    # Paused input: stop driving, stay connected, no error.
                    self.preview = None
                    self._processed = None
            return copy.deepcopy(self.preview), self.engaged

    def set_execution(self, status):
        with self.lock:
            self.execution_status = copy.deepcopy(status)

    def operator_grips(self):
        """Only fresh, tracked input can acknowledge a fault pause."""
        with self.lock:
            if not self.running or not self._fresh():
                return None
            return tuple(self.latest[side]['grip'] for side in SIDES)

    def info(self):
        with self.lock:
            if self.running and self.latest is not None and not self._fresh():
                if not all(self.latest[k]["tracked"] for k in
                           ("head_reference", "left", "right")):
                    self._hold("tracking_lost")
                else:
                    self.preview = None
                    self._processed = None
            return {"state": self.state, "reason": self.reason, "mode": "preview",
                    "actuation_enabled": False, "input_topic": self.input_topic,
                    "input_fresh": self.running and self._fresh(), "mapped": self.anchor is not None,
                    "release_seen": self.release_seen, "must_release_buttons": self._must_release_buttons,
                    "require_chord": self.require_chord,
                    "grips": ({s: round(self.latest[s]["grip"], 3) for s in SIDES}
                              if self.latest is not None else None),
                    "preview_engaged": self.engaged, "mapping_epoch": self.mapping_epoch,
                    "accepted_inputs": self.accepted, "rejected_inputs": self.rejected,
                    "last_error": self.last_error, "model": self.model.description(),
                    "preview": copy.deepcopy(self.preview),
                    "topic_in": [{"format": COMMAND_FORMAT, **({"topic": self.input_topic} if self.input_topic else {})}],
                    "topic_out": [{"topic": STATE_TOPIC, "format": FEEDBACK_FORMAT}]}

    def feedback(self, run_id=None):
        with self.lock:
            if run_id is not None and run_id != self.run_id:
                return None
            info = self.info()
            if not self.running or self.latest is None:
                return None
            self.feedback_sequence += 1
            frame = self.latest
            preview = info["preview"]
            fresh = preview is not None and info["input_fresh"]
            execution = self.execution_status
            streaming = bool(execution and execution['streaming'] and self.engaged and fresh)
            measured_fresh = bool(execution and execution.get('measured_monotonic_ns') is not None
                                  and len(execution.get('measured', [])) == 2
                                  and 0 <= self.clock()-execution['measured_monotonic_ns'] <= 750_000_000)
            reason = 'live_streaming' if streaming else info['reason']
            state = 'active' if streaming else info['state']
            if execution and execution.get('error') and not streaming:
                reason = execution['error']
                if execution.get('resume_required'):
                    reason += '; ' + execution['resume_hint']
                state = 'hold'
            alignment = {'state': 'unavailable', 'ready': False}
            poses = execution.get('measured_poses', {}) if execution else {}
            if fresh and measured_fresh and all(s in poses for s in SIDES):
                for side in SIDES:
                    target = preview['targets'][side]
                    measured = poses[side]
                    alignment[side] = {
                        'position_error_m': norm([a-b for a,b in zip(target[:3], measured[:3])]),
                        'orientation_error_rad': norm(rotation_error(quaternion_matrix(target[3:]),
                                                                    quaternion_matrix(measured[3:]))),
                        'position_tolerance_m': .08, 'orientation_tolerance_rad': .5}
                aligned = all(alignment[s]['position_error_m'] <= .08
                              and alignment[s]['orientation_error_rad'] <= .5 for s in SIDES)
                alignment['state'] = 'active' if streaming else 'ready' if aligned else 'unaligned'
                alignment['ready'] = alignment['state'] == 'ready'
            return {"schema": FEEDBACK_SCHEMA, "instance_id": frame["instance_id"],
                    "control_instance_id": self.instance_id, "server_epoch": self.server_epoch,
                    "sequence": self.feedback_sequence, "emitted_monotonic_ns": self.clock(),
                    "clock_id": self.clock_id, "source_sequence": frame["sequence"],
                    "connection_epoch": frame["connection_epoch"], "space_epoch": frame["space_epoch"],
                    "operator_session_id": None, "mapping_epoch": self.mapping_epoch,
                    "state": state, "reason": reason,
                    "mode": "live" if execution else "shadow",
                    "capabilities": ["dual_arm"],
                    "execution": {"mode": "live" if execution else "shadow",
                                  "armed": bool(execution and execution['calibrated'] and not execution['faulted']),
                                  "started": streaming, "actuation_enabled": streaming}, "receipts": [],
                    "visualization": {"available": preview is not None or measured_fresh,
                                      "stale": not fresh and not measured_fresh,
                                      "feedback_fresh": measured_fresh if execution else fresh,
                                      "feedback_age_ms": (max(0, (self.clock()-execution['measured_monotonic_ns'])/1e6)
                                                          if measured_fresh else 0.),
                                      "measured": execution['measured'] if measured_fresh else [],
                                      "intent_age_ms": max(0, (self.clock()-frame["received_monotonic_ns"])/1e6),
                                      "shoulder_height": sum(preview["arms"][s]["points"][0][2] for s in SIDES)/2 if preview else 0.,
                                      "targets": [preview["targets"][s][:3] for s in SIDES] if preview else [],
                                      "ik": [preview["arms"][s]["points"] for s in SIDES] if preview else []},
                    "alignment": alignment}
