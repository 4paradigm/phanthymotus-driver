"""NUC-only SPPRO session. No vendor mode writes and no LowCmd publisher."""
import argparse
import math
import os
import secrets
import time
from collections import deque
from contextlib import ExitStack, redirect_stdout
from pathlib import Path

from .transport import (Sensors, LocalRos, Session, JOINTS, IY, IP, PERIOD,
                           OBSERVE_SEC, aligned, emit, preflight)
from .transition import Pair, Transition, crossing, MAX_AGE
from .hand_feedback import add_readers, read_hands, require_hand_data
from .motion import Neck
from .link import ZERO, serve

EXIT = ("post handle", "stop", "end", "session cleared")
NECK = ("dof_pos/neckPitch", "dof_pos/neckYaw")


class Feedback(Sensors):
    def __init__(self):
        super().__init__()
        self.hands = {}
        self.hand_readers = add_readers(self)

    def read(self):
        state, cmd, pac = super().read()
        read_hands(self.hand_readers, self.hands, emit)
        return (dict(state, hand=self.hands.get("lowstate")) if state else None,
                dict(cmd, hand=self.hands.get("existing_cmd")) if cmd else None, pac)


def angles(pair):
    return dict(zip(("pitch", "yaw"), map(math.degrees, pair)))


def classify(reason, marker):
    # Only an actual endpoint-loss race may be explained by a late exit event.
    if reason == "receiver_lost" and marker in EXIT:
        return "vendor_exit"
    return reason


class Stopped(Exception):
    pass


def require_session(session):
    marker = session.status()
    if marker in EXIT:
        raise Stopped("vendor_exit")
    if marker != "start":
        raise ValueError(f"unexpected retarget session event: {marker}")


def command(inbox):
    msg = inbox.current()
    if msg and msg["op"] in ("stop", "finish"):
        raise Stopped("user_stop")
    return msg


def observe(sensors, ros, event):
    ros.observe()
    state, cmd, pac = sensors.read()
    emit(event, lowstate=state, existing_cmd=cmd, power=pac)
    return Pair(state, cmd), pac


def ready_session(inbox, sensors, ros, session):
    # The three-second discovery period and the passive settle gate come from
    # the measured arm-settle program, not the older pre-switch hold prototype.
    end = time.monotonic() + OBSERVE_SEC
    while time.monotonic() < end:
        command(inbox)
        pair, pac = observe(sensors, ros, "discovery")
        time.sleep(PERIOD)
    preflight(pair.state, pair.cmd, pac, time.monotonic(), entering=True)
    require_hand_data(pair)
    graph = ros.graph()
    if graph["writers"] or graph["subscribers"] or session.status() is not None:
        raise ValueError("SPPRO already active; wait for a fresh vendor session")
    history = deque([pair], maxlen=2 + math.ceil(MAX_AGE/PERIOD))
    session.arm()
    inbox.status = dict(phase="waiting_retarget")
    while session.status() is None:
        command(inbox)
        pair, pac = observe(sensors, ros, "before_entry")
        preflight(pair.state, pair.cmd, pac, time.monotonic())
        require_hand_data(pair, history[0])
        history.append(pair)
        time.sleep(PERIOD)
    require_session(session)
    anchor, delayed = crossing(history, session.start_at)
    preflight(anchor.state, anchor.cmd, pac, time.monotonic(), entering=True)
    gate = Transition(anchor, session.start_at, JOINTS)
    for pair in delayed:
        gate.observe(pair)
    inbox.status = dict(phase="settling")
    grant = None
    deadline = time.monotonic() + OBSERVE_SEC
    while True:
        msg = command(inbox)
        require_session(session)
        pair, pac = observe(sensors, ros, "entry")
        now = time.monotonic()
        preflight(pair.state, pair.cmd, pac, now, entering=bool(grant))
        require_hand_data(pair, anchor)
        report = gate.observe(pair)
        if gate.failure:
            raise ValueError(f"retarget entry speed outside settle envelope: {gate.failure}")
        if grant:
            if report["stage"] != "candidate":
                raise ValueError(f"pose changed while waiting for follow: {report}")
            ros.receiver()
            if msg and msg["op"] == "follow" and msg["grant"] == grant:
                return gate
        elif (report["stage"] == "candidate" and now-(pac["poll_age_ms"]+1)/1000 > session.start_at
              and all(s["hand"]["received"] >= session.start_at for _, s in pair.streams())
              and ros.graph()["subscribers"]):
            ros.peer = ros.receiver()
            gate.lock()
            grant = secrets.token_hex(16)
            emit("capture", lowstate=pair.state, existing_cmd=pair.cmd, power=pac)
            inbox.status = dict(phase="ready", grant=grant,
                                actual_deg=angles([pair.state["q"][IP], pair.state["q"][IY]]))
        elif now >= deadline:
            raise ValueError(f"SPPRO entry did not settle in {OBSERVE_SEC}s: {report}")
        time.sleep(PERIOD)


def track(inbox, sensors, ros, session, gate, pitch):
    def stable(pair, pac):
        preflight(pair.state, pair.cmd, pac, time.monotonic(), entering=True)
        require_hand_data(pair, gate.anchor)
        if gate.observe(pair)["stage"] != "candidate":
            raise ValueError("upper body changed while matching the receiver")

    def connecting():
        command(inbox)
        stable(*observe(sensors, ros, "connecting"))

    inbox.status = dict(phase="aligning")
    ros.connect(session, connecting)
    connected = time.time_ns()
    last = due = time.monotonic()
    neck = None
    writes = 0
    while True:
        time.sleep(max(0., due-time.monotonic()))
        msg = command(inbox)
        require_session(session)
        ros.observe()
        state, cmd, pac = sensors.read()
        now = time.monotonic()
        dt = now-last
        if dt > MAX_AGE:
            raise ValueError(f"servo gap {dt:.3f}s exceeds {MAX_AGE}s")
        due = max(due + PERIOD, now + PERIOD/2)
        pair = Pair(state, cmd)
        require_hand_data(pair, gate.anchor)
        preflight(state, cmd, pac, now)
        actual = state["q"][IP], state["q"][IY]
        if neck is None:
            stable(pair, pac)
            if min(state["source_ns"], cmd["source_ns"]) <= connected:
                continue
            base = aligned(state["q"])
            neck = Neck(actual, pitch)
            emit("baseline", names=JOINTS, state=state, existing_cmd=cmd)
            preflight(state, cmd, pac, time.monotonic(), entering=True)
        last = now
        paused = msg["op"] != "follow"
        rates = msg["rate"] if writes and not paused and time.monotonic_ns() < msg["until"] else ZERO
        previous = neck.target
        values = base.copy()
        values.update(zip(NECK, neck.step(actual, rates, dt)))
        require_session(session)
        latest = command(inbox)
        if latest["op"] != msg["op"] or (rates != ZERO and (
                time.monotonic_ns() >= msg["until"] or latest["rate"] != msg["rate"])):
            # Pause or resume raced this tick. Do not leak an unissued step.
            neck.target, neck.speed = previous, [0., 0.]
            continue
        publish_ns = ros.send(values)
        writes += 1
        phase = "paused" if paused else "tracking"
        inbox.status = dict(phase=phase, writes=writes, actual_deg=angles(actual),
                            target_deg=angles(neck.target), pitch_enabled=pitch,
                            feedback_age_ms=(now-state["received"])*1000,
                            emergency_stop=pac["emergency_stop"], input_seq=msg["seq"])
        emit("sample", stage=phase, lowstate=state, existing_cmd=cmd, power=pac, reference=values,
             sent=True, publish_ns=publish_ns, input_seq=msg["seq"], rates=rates)


def run(inbox, sensors, ros, session, pitch=False):
    reason, fault = "control_fault", ""
    try:
        gate = ready_session(inbox, sensors, ros, session)
        track(inbox, sensors, ros, session, gate, pitch)
    except Stopped as exc:
        reason = str(exc)
    except ConnectionError as exc:
        reason, fault = "link_lost", str(exc)
    except Exception as exc:
        fault = str(exc)
        if fault in ("exclusive SPPRO receiver unavailable", "lost SPPRO subscription",
                     "MPC left reception during discovery"):
            reason = "receiver_lost"
    finally:
        ros.disconnect()  # stop immediately, before waiting for any journal evidence
    inbox.status = {k: v for k, v in inbox.status.items() if k != "grant"}
    emit("output_stopped", reason=reason, detail=fault, release_confirmed=None)
    marker = None
    end = time.monotonic() + OBSERVE_SEC
    while True:
        try:
            marker = session.status()
        except ValueError as exc:
            fault = str(exc)
        outcome = classify(reason, marker)
        inbox.status = dict(inbox.status, phase="finished", outcome=outcome,
                            fault="" if outcome == "vendor_exit" else fault,
                            vendor_event=marker, release_confirmed=None)
        if time.monotonic() >= end or marker == "end" or session.end_seen is True:
            break
        try:
            observe(sensors, ros, "post")
        except ValueError as exc:
            # A failed feedback channel cannot provide post-stop observations.
            emit("post_unavailable", detail=str(exc))
            break
        time.sleep(PERIOD)
    emit("result", **inbox.status)
    # Keep the result visible until canvas stop, never re-arm a consumed grant.
    while not inbox.closed.is_set() and inbox.latest and inbox.latest["op"] != "stop":
        if session.end_seen and inbox.status["vendor_event"] != "end":
            inbox.status = dict(inbox.status, vendor_event="end")
            emit("late_end", release_confirmed=None)
        time.sleep(.1)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--tls", required=True)
    parser.add_argument("--logs", type=Path, default=Path.home()/"adam-standing-logs")
    parser.add_argument("--enable-pitch", action="store_true", help="only after separate pitch validation")
    args = parser.parse_args()
    if os.getenv("ROS_LOCALHOST_ONLY") != "1" or os.getenv("ROS_DOMAIN_ID", "0") != "0":
        parser.error("requires NUC ROS_LOCALHOST_ONLY=1 and ROS_DOMAIN_ID=0")
    os.umask(0o077)
    args.logs.mkdir(parents=True, exist_ok=True)
    sensors = Feedback()

    def handle(inbox, sid):
        path = args.logs / f"standing-{time.time_ns()}.jsonl"
        with ExitStack() as close:
            close.enter_context(redirect_stdout(close.enter_context(path.open("x", buffering=1))))
            emit("begin", sid=sid, pitch=args.enable_pitch)
            sensors.latest.clear()
            sensors.hands.clear()
            session = Session()
            close.callback(session.close)
            ros = LocalRos()
            close.callback(ros.close)
            run(inbox, sensors, ros, session, args.enable_pitch)

    try:
        serve(args.tls, handle)
    finally:
        sensors.close()
