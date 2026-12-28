"""NUC-only SPPRO session. No vendor mode writes and no LowCmd publisher."""
import argparse
import math
import os
import secrets
import time
from collections import deque
from contextlib import ExitStack, redirect_stdout
from pathlib import Path

from .hand_feedback import add_readers, read_hands, require_hand_data
from .link import ARM_PROTOCOL, HEAD_PROTOCOL, ZERO, serve
from .arm import ArmMotion, arm_angles
from .motion import AXES, PROFILES, Neck, profile
from .transition import MAX_AGE, Pair, Transition, crossing
from .transport import (
    IP,
    IY,
    JOINTS,
    OBSERVE_SEC,
    PERIOD,
    LocalRos,
    Sensors,
    Session,
    aligned,
    emit,
    preflight,
)

# journalctl can deliver start after many healthy ticks. Retain one observation
# window for crossing only, independent of the live feedback/hand age limit.
ENTRY_HISTORY = 2 + math.ceil(OBSERVE_SEC / PERIOD)
HAND_WINDOW = 2 + math.ceil(MAX_AGE / PERIOD)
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


def feedback(state, cmd, pac, now, config=None):
    if config == "arm":
        return dict(actual_deg=arm_angles(state["q"], JOINTS), mpc_deg=arm_angles(cmd["q"], JOINTS),
                    feedback_age_ms=(now-state["received"])*1000, emergency_stop=pac["emergency_stop"])
    return dict(actual_deg=angles([state["q"][IP], state["q"][IY]]),
                mpc_deg=angles([cmd["q"][IP], cmd["q"][IY]]),
                feedback_age_ms=(now-state["received"])*1000,
                emergency_stop=pac["emergency_stop"])


def ready_session(inbox, sensors, ros, session, config=None):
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
    emit("inspection", graph=graph)
    if graph["writers"] or graph["subscribers"] or session.status() is not None:
        raise ValueError("SPPRO already active; wait for a fresh vendor session")
    history = deque([pair], maxlen=ENTRY_HISTORY)
    session.arm()
    inbox.status = dict(phase="waiting_retarget")
    while session.status() is None:
        command(inbox)
        pair, pac = observe(sensors, ros, "before_entry")
        preflight(pair.state, pair.cmd, pac, time.monotonic())
        require_hand_data(pair, history[max(0, len(history) - HAND_WINDOW)])
        history.append(pair)
        time.sleep(PERIOD)
    require_session(session)
    anchor, delayed = crossing(history, session.start_at)
    # Both anchor streams must have been fresh at the actual journal event.
    # Live reads on either side still use the current clocks, never this snapshot.
    preflight(anchor.state, anchor.cmd, pac, session.start_at, entering=True,
              event_utc_ns=session.start_utc_ns)
    emit("entry_anchor", tick=anchor.state["tick"], replay_frames=len(delayed),
         age_ms=[(session.start_at-s["received"])*1000 for _, s in anchor.streams()])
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
            inbox.status = dict(inbox.status, **feedback(pair.state, pair.cmd, pac, now, config))
            if msg and msg["op"] == "follow" and msg["grant"] == grant:
                return gate
        elif now >= deadline:
            if report["stage"] == "candidate" and ros.discovery is not None:
                raise ValueError(f"SPPRO discovery timeout after {OBSERVE_SEC}s: {ros.discovery}")
            raise ValueError(f"SPPRO entry did not settle in {OBSERVE_SEC}s: {report}")
        elif (report["stage"] == "candidate" and now-(pac["poll_age_ms"]+1)/1000 > session.start_at
              and all(s["hand"]["received"] >= session.start_at for _, s in pair.streams())):
            # Poll once per tick so feedback, stop and PAC checks keep running.
            peer = ros.receiver(discovering=True)
            if peer is not None:
                ros.peer = peer
                gate.lock()
                grant = secrets.token_hex(16)
                emit("capture", lowstate=pair.state, existing_cmd=pair.cmd, power=pac)
                preview = (dict(profile="arm") if config == "arm" else
                           Neck((pair.state["q"][IP], pair.state["q"][IY]), config=config).settings())
                inbox.status = dict(phase="ready", grant=grant, writes=0, publishing=False, vendor_event="start",
                                    **preview, **feedback(pair.state, pair.cmd, pac, now, config))
        time.sleep(PERIOD)


def track(inbox, sensors, ros, session, gate, config):
    def stable(pair, pac):
        preflight(pair.state, pair.cmd, pac, time.monotonic(), entering=True)
        require_hand_data(pair, gate.anchor)
        if gate.observe(pair)["stage"] != "candidate":
            raise ValueError("upper body changed while matching the receiver")

    def connecting():
        command(inbox)
        stable(*observe(sensors, ros, "connecting"))

    token = inbox.status["grant"] if config == "arm" else None
    inbox.status = dict(phase="aligning")
    ros.connect(session, connecting)
    connected = time.time_ns()
    last = due = time.monotonic()
    neck = arm = None
    writes = nonzero_ticks = 0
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
        if neck is None and arm is None:
            stable(pair, pac)
            if min(state["source_ns"], cmd["source_ns"]) <= connected:
                continue
            base = aligned(state["q"])
            if config == "arm":
                arm = ArmMotion(arm_angles(state["q"], JOINTS))
                settings = dict(profile="arm")
            else:
                neck = Neck(actual, config=config)
                settings = neck.settings()
            emit("baseline", names=JOINTS, state=state, existing_cmd=cmd, **settings)
            preflight(state, cmd, pac, time.monotonic(), entering=True)
        last = now
        if arm is not None:
            if msg["op"] != "follow" or msg.get("grant") != token:
                raise ValueError("invalid arm session grant")
            measured = arm_angles(state["q"], JOINTS)
            values = base.copy()
            # Send the aligned baseline once before consuming the first request.
            previous_arm = arm.reference, arm.goal
            if writes:
                arm.accept(msg["arm"], measured)
                values.update(arm.step(measured, now, dt))
            require_session(session)
            latest = command(inbox)
            if latest.get("grant") != token or latest["op"] != "follow":
                raise ValueError("arm session changed before publication")
            if latest["arm"]["id"] != msg["arm"]["id"]:
                # Nothing sent this tick. Retarget from the last issued sample.
                arm.reference, arm.goal = previous_arm
                continue
            publish_ns = ros.send(values)
            writes += 1
            info = feedback(state, cmd, pac, now, config)
            info.update(arm.report(measured, info["mpc_deg"]))
            inbox.status = dict(phase="tracking", profile="arm", writes=writes, publishing=True,
                                vendor_event="start", **info)
            emit("sample", stage="arm", lowstate=state, existing_cmd=cmd, power=pac,
                 reference=values, publish_ns=publish_ns, applied_id=arm.request)
            continue
        paused = msg["op"] != "follow"
        remaining = msg["until"] - time.monotonic_ns()
        if not writes:
            hold = "alignment"
        elif paused:
            hold = "pause"
        elif not msg["until"]:
            hold = "no_lease"
        elif remaining <= 0:
            hold = "expired"
        else:
            hold = "" if any(msg["rate"]) else "zero"
        rates = ZERO if hold else msg["rate"]
        previous = neck.target
        values = base.copy()
        values.update(zip(NECK, neck.step(actual, rates, dt)))
        require_session(session)
        latest = command(inbox)
        if latest["op"] != msg["op"] or (any(rates) and (
                time.monotonic_ns() >= min(msg["until"], latest["until"]) or latest["rate"] != msg["rate"])):
            # Pause or resume raced this tick. Do not leak an unissued step.
            neck.target, neck.speed = previous, [0., 0.]
            continue
        publish_ns = ros.send(values)
        writes += 1
        phase = "paused" if paused else "tracking"
        nonzero_ticks += int(any(rates))
        detail = dict(input_seq=msg["seq"], navi_seq=msg.get("navi_seq"),
                      lease_ms=round(remaining/1e6, 2) if msg["until"] else None,
                      hold=hold, limited=dict(zip(AXES, neck.limited)),
                      link_rate_rad_s=msg["rate"], output_deg_s=angles(neck.speed))
        inbox.status = dict(phase=phase, writes=writes, publishing=True, vendor_event="start",
                            target_deg=angles(neck.target), nonzero_ticks=nonzero_ticks,
                            **detail, **settings, **feedback(state, cmd, pac, now))
        emit("sample", stage=phase, lowstate=state, existing_cmd=cmd, power=pac, reference=values,
             sent=True, publish_ns=publish_ns, rates=rates, navi=msg.get("counts"), **detail)


def run(inbox, sensors, ros, session, config=None):
    reason, fault = "control_fault", ""
    try:
        gate = ready_session(inbox, sensors, ros, session, config)
        track(inbox, sensors, ros, session, gate, config)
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
        inbox.status = dict(inbox.status, phase="finished", outcome=outcome, publishing=False,
                            fault="" if outcome == "vendor_exit" else fault,
                            vendor_event=marker, release_confirmed=None)
        # end_follow keeps observing the vendor. Once the operator also
        # closes the canvas, retire the idle socket so a new TLS handshake
        # does not queue behind the post-stop window. Still report unknown
        # release and require fresh discovery. Keep fault observation intact.
        if reason == "user_stop" and inbox.latest and inbox.latest["op"] == "stop":
            break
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
    parser.add_argument("--arm", action="store_true", help="arm_control only, no head commands")
    parser.add_argument("--logs", type=Path, default=Path.home()/"adam-standing-logs")
    parser.add_argument("--enable-pitch", action="store_true", help="only after separate pitch validation")
    parser.add_argument("--profile", choices=PROFILES, default="legacy")
    parser.add_argument("--pitch-range", nargs=2, type=float, metavar=("MIN", "MAX"), help="dual absolute deg")
    parser.add_argument("--yaw-range", nargs=2, type=float, metavar=("MIN", "MAX"), help="dual absolute deg")
    parser.add_argument("--speed-deg-s", type=float)
    parser.add_argument("--accel-deg-s2", type=float)
    args = parser.parse_args()
    try:
        config = profile(args.profile, enable_pitch=args.enable_pitch, pitch_range=args.pitch_range,
                         yaw_range=args.yaw_range, speed_deg_s=args.speed_deg_s, accel_deg_s2=args.accel_deg_s2)
    except ValueError as exc:
        parser.error(str(exc))
    if os.getenv("ROS_LOCALHOST_ONLY") != "1" or os.getenv("ROS_DOMAIN_ID", "0") != "0":
        parser.error("requires NUC ROS_LOCALHOST_ONLY=1 and ROS_DOMAIN_ID=0")
    os.umask(0o077)
    args.logs.mkdir(parents=True, exist_ok=True)
    sensors = Feedback()

    def handle(inbox, sid):
        path = args.logs / f"standing-{time.time_ns()}.jsonl"
        with ExitStack() as close:
            close.enter_context(redirect_stdout(close.enter_context(path.open("x", buffering=1))))
            emit("begin", sid=sid, pitch=config.pitch, profile="arm" if args.arm else config.name)
            sensors.latest.clear()
            sensors.hands.clear()
            session = Session()
            close.callback(session.close)
            ros = LocalRos()
            close.callback(ros.close)
            run(inbox, sensors, ros, session, "arm" if args.arm else config)

    try:
        serve(args.tls, handle, protocol=ARM_PROTOCOL if args.arm else HEAD_PROTOCOL)
    finally:
        sensors.close()
