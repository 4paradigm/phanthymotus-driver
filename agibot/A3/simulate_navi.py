"""Publish a repeatable A3 walk in Navi's wire format, and optionally drive the card.

The frames match what ActuCore's navi card publishes on ``/actucore/navi/cmd``:
``motus.control/1`` in a ``std_msgs/String``, source ``mcp__actucore__navi``,
priority 50, a 200 ms TTL, an observation 40 ms older than the command and the
control interface repeated on every 50th frame.

Run ``--publish`` where the driver's domain-42 bridge can discover the publisher:
inside the driver container, with the fleet DDS profile and domain 42. The
script drops the robot domain's discovery settings first, as the bridge's own
subscription process does.
"""

from __future__ import annotations

import argparse
import json
import os
import sys
import threading
import time
import urllib.request

TOPIC = "/actucore/navi/cmd"
RATE_HZ = 10
AXES = ["vx", "vy", "vz", "wx", "wy", "wz"]
SCHEMA = "motus.control/1"
SOURCE = "mcp__actucore__navi"
# Navi starts every run at seq 1 and the card drops a replayed seq; a time-based
# base lets this probe be rerun without restarting the card.
DEFAULT_SEQ_BASE = 1_000_000
PROFILES = {
    # name: (vx, vy, wz, seconds)
    "forward": (0.15, 0.0, 0.0, 2.0),
    "strafe": (0.0, 0.10, 0.0, 2.0),
    "turn": (0.0, 0.0, 0.20, 2.0),
    "arc": (0.15, 0.0, 0.20, 2.0),
    "creep": (0.05, 0.0, 0.0, 3.0),
    "hold": (0.0, 0.0, 0.0, 1.0),
}
MINIMAL_INTERFACE = {"control_interface": SCHEMA, "mode": "twist", "dof": 6,
                     "joint_names": list(AXES)}


def command_message(seq, values, stamp_ms, obs_stamp_ms, descriptor=None):
    """One NaviPlugin._command_message at the test rate of 10 Hz."""
    watchdog = (descriptor or {}).get("rate", {}).get("watchdog_ms", 0)
    ttl_ms = min(200, watchdog) if watchdog > 0 else 200
    command = {
        "schema": SCHEMA,
        "seq": int(seq),
        "stamp_ms": int(stamp_ms),
        "obs_stamp_ms": int(obs_stamp_ms),
        "ttl_ms": int(ttl_ms),
        "source": SOURCE,
        "priority": 50,
        "mode": "twist",
        "dof": 6,
        "values": [float(value) for value in values],
    }
    if seq % 50 == 1:
        command["control_interface"] = descriptor or dict(MINIMAL_INTERFACE)
    return command


def frame(seq, values, descriptor=None, now_ms=None, obs_lag_ms=40):
    now_ms = int(time.time() * 1000) if now_ms is None else now_ms
    return json.dumps(command_message(seq, values, now_ms, now_ms - obs_lag_ms, descriptor),
                      ensure_ascii=False)


def mcp(url, name, arguments):
    """One MCP tools/call against the driver; returns the card's JSON reply."""
    body = json.dumps({"jsonrpc": "2.0", "id": 1, "method": "tools/call",
                       "params": {"name": name, "arguments": arguments}}).encode()
    request = urllib.request.Request(url, data=body, headers={"Content-Type": "application/json"},
                                     method="POST")
    with urllib.request.urlopen(request, timeout=8) as response:
        payload = json.loads(response.read())
    if "error" in payload:
        raise RuntimeError(f"MCP error from {name}: {payload['error']}")
    return json.loads(payload["result"]["content"][0]["text"])


def summarize(info):
    counts = info.get("counts", {})
    return {"state": info.get("state"), "dry_run": info.get("dry_run"),
            "paused_reason": info.get("paused_reason"),
            "counts": {key: value for key, value in counts.items() if value},
            "output": [round(value, 3) for value in info.get("output", [])],
            "last": info.get("last"),
            "publisher_running": info.get("dispatch", {}).get("publisher_running"),
            "stream_fault": info.get("dispatch", {}).get("stream_fault")}


def stages_for(args):
    if args.profile:
        vx, vy, wz, seconds = PROFILES[args.profile]
        vx, vy, wz = (args.vx if args.vx is not None else vx,
                      args.vy if args.vy is not None else vy,
                      args.wz if args.wz is not None else wz)
        seconds = args.seconds if args.seconds is not None else seconds
        return [(f"{args.profile} vx={vx:g} vy={vy:g} wz={wz:g}", (vx, vy, 0.0, 0.0, 0.0, wz), seconds)]
    if args.silence:
        return [("forward", (0.15, 0.0, 0.0, 0.0, 0.0, 0.0), 2.0)]
    return [("forward", (0.15, 0.0, 0.0, 0.0, 0.0, 0.0), 2.0),
            ("turn", (0.0, 0.0, 0.0, 0.0, 0.0, 0.20), 2.0),
            ("stop", (0.0, 0.0, 0.0, 0.0, 0.0, 0.0), 1.0)]


def publish(args, stages, descriptor):
    try:
        import rclpy
        from std_msgs.msg import String
    except ImportError as exc:
        raise RuntimeError("ROS 2 and std_msgs are required for --publish; "
                           "run it inside the driver container") from exc
    # The bridge's subscription process joins domain 42 with the fleet profile
    # and without the robot domain's discovery servers; match it.
    for name in ("ROS_DISCOVERY_SERVER", "ROS_SUPER_CLIENT"):
        os.environ.pop(name, None)
    os.environ["ROS_DOMAIN_ID"] = str(args.domain)
    if os.path.isfile(args.profile_dds):
        os.environ["FASTRTPS_DEFAULT_PROFILES_FILE"] = args.profile_dds
    os.environ.setdefault("RMW_IMPLEMENTATION", "rmw_fastrtps_cpp")
    rclpy.init(args=[])
    node = rclpy.create_node("a3_navi_probe")
    try:
        publisher = node.create_publisher(String, args.topic, 10)
        deadline = time.monotonic() + 10
        while publisher.get_subscription_count() == 0:
            if time.monotonic() >= deadline:
                raise RuntimeError(f"没有订阅者匹配 {args.topic}；请先启动 loco_servo（input_topic 为该话题）")
            rclpy.spin_once(node, timeout_sec=0.1)
        seq = args.seq_base
        sent = []
        for name, values, seconds in stages:
            print(f"[probe] {name}: {seconds:g} s at {RATE_HZ} Hz", file=sys.stderr, flush=True)
            frames = int(round(seconds * RATE_HZ))
            next_tick = time.monotonic()
            for _ in range(frames):
                seq += 1
                publisher.publish(String(data=frame(seq, values, descriptor)))
                sent.append((name, seq))
                next_tick += 1 / RATE_HZ
                time.sleep(max(0.0, next_tick - time.monotonic()))
        print(f"[probe] published {seq - args.seq_base} frames to {args.topic}", file=sys.stderr, flush=True)
        return sent
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def run_with_card(args, stages, descriptor):
    if args.live and not args.confirm_live:
        raise RuntimeError("--live 让机器人真的行走：清空周围区域、手持急停，并加上 --confirm-live")
    card = None if args.no_card else args.mcp
    if card is None:
        # The card was started elsewhere (the canvas); only publish.
        publish(args, stages, descriptor)
        return
    print("[probe] stop ->", json.dumps(mcp(card, "loco_servo", {"action": "stop"}), ensure_ascii=False))
    started = mcp(card, "loco_servo", {"action": "start", "dry_run": not args.live})
    if started.get("state") != "running":
        raise RuntimeError(f"loco_servo 启动失败: {started}")
    print("[probe] limits:", json.dumps(started.get("limits"), ensure_ascii=False),
          "dry_run:", started.get("dry_run"), flush=True)
    peaks = [0.0] * 6
    publisher_seen, faults, verdicts = False, set(), {}
    stop_poll = threading.Event()

    def watch():
        nonlocal publisher_seen
        while not stop_poll.is_set():
            try:
                info = mcp(card, "loco_servo", {"action": "info"})
            except Exception as exc:  # the driver may be restarting; keep watching
                print(f"[probe] info failed: {exc}", file=sys.stderr, flush=True)
            else:
                for index, value in enumerate(info.get("output", [])):
                    peaks[index] = max(peaks[index], abs(value))
                publisher_seen |= bool(info.get("dispatch", {}).get("publisher_running"))
                fault = info.get("dispatch", {}).get("stream_fault")
                if fault:
                    faults.add(f"{fault.get('code')}: {fault.get('reason')}")
                last = info.get("last") or {}
                if last.get("verdict"):
                    verdicts[last["verdict"]] = last.get("reason")
            stop_poll.wait(0.2)

    watcher = threading.Thread(target=watch, daemon=True)
    watcher.start()
    try:
        publish(args, stages, descriptor)
        time.sleep(args.settle)
    finally:
        stop_poll.set()
        watcher.join(timeout=2)
    info = mcp(card, "loco_servo", {"action": "info"})
    report = summarize(info)
    report.update(peaks=[round(value, 3) for value in peaks], publisher_seen=publisher_seen,
                  faults=sorted(faults), verdicts=verdicts)
    print("[probe] summary:", json.dumps(report, ensure_ascii=False, indent=1))
    if args.stop_at_end:
        print("[probe] stop ->", json.dumps(mcp(card, "loco_servo", {"action": "stop"}), ensure_ascii=False))


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--publish", action="store_true",
                      help="publish to ROS 2 (default: print one frame)")
    mode.add_argument("--call", nargs=2, metavar=("TOOL", "JSON"),
                      help="one MCP tools/call, e.g. --call loco_servo '{\"action\":\"info\"}'")
    parser.add_argument("--topic", default=TOPIC, help="ROS 2 topic shared with loco_servo.")
    parser.add_argument("--domain", type=int, default=42, help="Agent Core ROS domain (42).")
    parser.add_argument("--dds-profile", default="/opt/phanthy-motus/dds-local.xml",
                        help="fleet loopback DDS profile the domain-42 bridge uses")
    parser.add_argument("--mcp", default="http://localhost:15719/mcp",
                        help="driver MCP endpoint; with --publish, drives the card and reports")
    parser.add_argument("--no-card", action="store_true",
                        help="only publish; the card was started elsewhere and is not touched")
    parser.add_argument("--live", action="store_true",
                        help="start the card with dry_run off, so the robot walks")
    parser.add_argument("--confirm-live", action="store_true",
                        help="acknowledge that the area is clear and an e-stop is at hand")
    parser.add_argument("--profile", choices=sorted(PROFILES), help="one named motion stage")
    parser.add_argument("--vx", type=float, help="override the stage's vx (m/s)")
    parser.add_argument("--vy", type=float, help="override the stage's vy (m/s)")
    parser.add_argument("--wz", type=float, help="override the stage's wz (rad/s)")
    parser.add_argument("--seconds", type=float, help="override the stage's duration")
    parser.add_argument("--silence", action="store_true",
                        help="send forward commands and stop without a zero frame")
    parser.add_argument("--settle", type=float, default=2.0,
                        help="seconds to keep watching after the last frame")
    parser.add_argument("--seq-base", type=int, default=DEFAULT_SEQ_BASE + int(time.time()) % 90_000_000,
                        help="first seq minus one; Navi restarts at 1, which the card drops as a replay")
    parser.add_argument("--descriptor", help="JSON file with the card's info()['control_interface']")
    parser.add_argument("--stop-at-end", action="store_true", help="stop the card after the run")
    args = parser.parse_args()
    try:
        descriptor = None
        if args.descriptor:
            with open(args.descriptor, encoding="utf-8") as handle:
                descriptor = json.load(handle)
        if args.call:
            tool, arguments = args.call
            print(json.dumps(mcp(args.mcp, tool, json.loads(arguments)), ensure_ascii=False, indent=1))
        elif args.publish:
            run_with_card(args, stages_for(args), descriptor)
        else:
            vx, vy, wz, _ = PROFILES["forward"]
            print(frame(args.seq_base + 1, (vx, vy, 0.0, 0.0, 0.0, wz), descriptor))
    except (OSError, ValueError, RuntimeError, KeyError) as exc:
        parser.exit(1, f"[probe] {exc}\n")
    except Exception as exc:  # rclpy raises its own types on a DDS mismatch
        parser.exit(1, f"[probe] {type(exc).__name__}: {exc}\n")


if __name__ == "__main__":
    main()
