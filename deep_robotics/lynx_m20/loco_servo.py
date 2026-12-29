"""Lynx M20 Navi monitor. No navigation client or velocity publisher."""

import math
import multiprocessing
import os
import threading
import time

from common.control.navi_preview import NaviPreview


# Display comparison only, in m/s or rad/s per axis. No stop inference.
_STILL_DISPLAY_LIMIT = 0.01


def _listen(profile, topic, writer, stop):
    # Use the same isolated loopback profile as the sensor bridge. Do not
    # create a second participant in the parent's robot-facing domain.
    from domain_bridge import configure_core, CORE_DOMAIN
    configure_core(profile, CORE_DOMAIN)  # Installs logsafe in this spawned child before importing ROS.
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String

    rclpy.init(domain_id=CORE_DOMAIN)
    node = rclpy.create_node("lynx_m20_navi_preview")
    try:
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        node.create_subscription(String, topic,
                                 lambda m: writer.send(m.data if len(m.data) <= 65536 else ""), qos)
        writer.send(None)  # Ready only after the real subscription exists.
        while not stop.is_set():
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        writer.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def subscribe(topic, receive):
    ctx = multiprocessing.get_context("spawn")
    reader, writer = ctx.Pipe(duplex=False)
    stop = ctx.Event()
    profile = os.environ.get("M20_CORE_FASTDDS_PROFILE", "/opt/phanthy-motus/dds-local.xml")
    if not os.path.isfile(profile):
        raise RuntimeError("Core DDS profile unavailable")
    worker = ctx.Process(target=_listen, args=(profile, topic, writer, stop), daemon=True)

    def forward():
        try:
            while not stop.is_set():
                try:
                    raw = reader.recv()
                except (EOFError, OSError):
                    return
                if stop.is_set() or raw is None:
                    return
                receive(raw)
        finally:
            # Invalidate on pipe loss or a failed callback. Keep callback
            # exceptions visible to the thread's exception handler.
            if not stop.is_set():
                receive(None)

    thread = threading.Thread(target=forward, daemon=True, name="lynx-m20-navi")
    def close():
        stop.set()
        if worker.pid is not None:
            worker.join(timeout=1)
            if worker.is_alive():
                worker.kill()
                worker.join(timeout=1)
        if thread.ident is not None:
            thread.join(timeout=1)
        reader.close()
        writer.close()

    try:
        worker.start()
        writer.close()
        if not reader.poll(5) or reader.recv() is not None or not worker.is_alive():
            raise RuntimeError("Core subscription unavailable")
        thread.start()
    except BaseException:
        close()
        raise
    return close


def _source_age(sample, received_ns):
    header = sample.get("header", {})
    stamp = header.get("stamp") if isinstance(header, dict) else {}
    if stamp is None:
        return None, "missing"
    sec = stamp.get("sec") if isinstance(stamp, dict) else None
    ns = stamp.get("nanosec") if isinstance(stamp, dict) else None
    if (type(sec) is not int or not 0 <= sec < 2**31 or type(ns) is not int
            or not 0 <= ns < 10**9 or not (sec or ns)):
        return None, "invalid"
    stamp_ns = sec * 10**9 + ns
    age = (time.time_ns() - stamp_ns) / 10**6
    if received_ns is None:
        return age, "unknown_receipt"
    if stamp_ns > received_ns or age < 0:
        return age, "future"
    return age, "stale" if age >= 250 else "fresh"


def feedback(nodes):
    topic = nodes.streams["motion_info"]["robot_topic"]
    sample, at, received_ns = nodes.motion_info_snapshot()
    try:
        count = nodes.robot.count_publishers(topic)
    except Exception:
        count = None
    if type(count) is not int:
        count = None
    received = None if at is None else (time.monotonic() - at) * 1000
    sample = sample if isinstance(sample, dict) else {}
    data = sample.get("data")
    data = data if isinstance(data, dict) else {}
    source_age, source_status = _source_age(sample, received_ns)
    status = ("unknown_source" if count is None else "missing_source" if not count else
              "conflict" if count != 1 else "missing" if received is None else
              "invalid_time" if received < 0 else "stale" if received >= 250 else
              "received_only" if source_status == "missing" else source_status)
    axes = {}
    for key, unit in (("vel_x", "m/s"), ("vel_y", "m/s"), ("vel_yaw", "rad/s")):
        value = data.get(key)
        if type(value) not in (int, float) or not math.isfinite(value):
            value = None
        result = ("missing" if key not in data else "invalid" if value is None else
                  "above_still_limit" if abs(value) > _STILL_DISPLAY_LIMIT else "within_still_limit")
        axes[key] = {"value": value, "unit": unit, "still_limit": _STILL_DISPLAY_LIMIT,
                     "still_limit_source": "preview_policy", "comparison": result}
    if status in {"fresh", "received_only"} and any(a["value"] is None for a in axes.values()):
        status = "incomplete_velocity"
    motion = data.get("motion_state")
    gait = data.get("gait_state")
    return {"model_variant": nodes.variant, "topic": topic, "publishers": count,
            "status": status, "received_age_ms": received, "source_age_ms": source_age,
            "source_status": source_status, "max_age_ms": 250, "axes": axes,
            "motion_state": motion.get("state") if isinstance(motion, dict) else None,
            "gait": gait.get("gait") if isinstance(gait, dict) else None,
            "motion_authorized": False}


def build_preview(nodes):
    return NaviPreview("云深处山猫 M20", subscribe=subscribe,
                       feedback=lambda: feedback(nodes), lateral=True)
