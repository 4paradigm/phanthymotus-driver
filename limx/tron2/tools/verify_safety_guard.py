#!/usr/bin/env python3
"""Check TRON2 via MCP only. No commands, joint publishers, or local driver required."""

import argparse
import http.client
import json
import math
import statistics
import time
import uuid
from pathlib import Path
from urllib.parse import urlsplit


DEFAULT_URL = "http://127.0.0.1:15791/mcp"
SERVO = "loco_servo_arm"

# Fixed M0 regression poses (L7, R7, pitch, yaw; radians). These deliberately
# include unsafe configurations and must only be sent to check_safety.
TORSO = [-0.077, 0.426, -1.542, -2.268, 0, -0.129, -0.186] + [0.] * 9
HEAD = [-1.885, -0.236, -0.533, -2.048, 0, -0.047, 0.103] + [0.] * 9
CLASH = [-1.068, 0.051, -0.748, -1.811, 0, -0.002, 0.06] + [-1.068, -0.051, 0.748, -1.811, 0, -0.002, -0.06] + [0.] * 2
CROSS = [-1.197, -0.239, -1.373, -1.927, -0.628, -0.089, -0.644, -1.715, 0, 0, -0.5, 0, 0, 0] + [0.] * 2
TABLE = [-0.419, 0.318, -1.032, -0.91, 0, 0.174, -0.008] + [0.] * 9
LIP = [-0.936, 0.373, -0.804, -1.095, 0, 0.146, 0.044] + [0.] * 9
APPROACH = [0.5431, 0.20812, -0.08526, -1.84554, 0.12576, -0.28274, 0.1911] + [0.] * 9
PICK = [0.25065, 0.19357, -0.10215, -1.71596, 0.15948, -0.12444, 0.15014] + [0.] * 9
LIFT = [0.24865, 0.21065, -0.07316, -2.00076, 0.18507, 0.16055, 0.17574] + [0.] * 9
CARRY = [0.29259, 0.42658, 0.10904, -1.89747, 0.43611, 0.0503, 0.06396] + [0.] * 9
PLACE = [0.26757, 0.38282, 0.04057, -1.61874, 0.38535, -0.20691, 0.00359] + [0.] * 9
RETREAT = [0.57765, 0.39414, 0.09167, -1.74662, 0.39502, -0.37797, 0.03595] + [0.] * 9
BELOW = [-0.24898, 0.13295, -0.13865, -1.22026, 0.16037, -0.11833, 0.06266] + [0.] * 9
ABOVE = [-1.02291, 0.52254, -0.63336, -2.04018, 1.32165, 0.7854, 1.10741] + [0.] * 9
CLIP = [-0.26803, 0.1537, -0.11459, -1.58753, 0.18107, 0.26455, 0.09606] + [0.] * 9
SIDE = [-0.31605, 0.39389, -0.01372, -0.97869, 0.38545, -0.24047, -0.21728] + [0.] * 9
CLASH_START = CLASH.copy()
CLASH_START[1], CLASH_START[8] = .8, -.8
CROSS_START = CROSS.copy()
CROSS_START[2] -= .2
CAMERA = [-1.532, .075, -.574, -2.045, .542, .294, .515] + [0.] * 8 + [-1.5]
HELD = {"arm": "left", "offset_in_tcp": [0., 0., -.030], "half_length": .065, "radius": .03}


def water(x, y, z):
    return {"objects": [{"name": "water", "center": [x, y, z],
                          "half_extents_or_radius_height": [.03, .19]}]}


# Each expected pair is the first collision on the prescribed sweep.
CASES = [
    ("arm_torso", [APPROACH, TORSO], {}, "self_collision", ("wrist_roll_L_Link", "base_2_Link")),
    ("arm_head", [HEAD], {}, "self_collision", ("wrist_roll_L_Link", "head_pitch_Link")),
    ("arm_arm", [CLASH_START, CLASH], {}, "self_collision", ("finger_R_a_tip", "finger_L_b_tip")),
    ("wrist_upper_arm", [CROSS_START, CROSS], {}, "self_collision",
     ("proximal_yaw_R_Link", "wrist_roll_L_Link")),
    ("low_table", [PICK, TABLE], {}, "external_collision", ("finger_L_b_tip", "low_table")),
    ("marble_lip", [ABOVE, LIP], {}, "external_collision", ("wrist_roll_L_Link", "marble_overhang_13")),
    ("wrist_water", [SIDE, BELOW], water(.34, .24, -.34), "external_collision",
     ("wrist_pitch_L_Link", "water")),
    ("swept_marble", [BELOW, ABOVE], {}, "external_collision", ("d405_L_Link", "marble_overhang_14")),
    ("held_marble", [BELOW, CLIP], {"holding": HELD}, "held_object_collision",
     ("held_object", "marble_overhang_13")),
    ("camera_head", [CAMERA, CAMERA[:-1] + [0.]], {}, "self_collision", ("d405_L_Link", "head_pitch_Link")),
]


def require(condition, message):
    if not condition:
        raise ValueError(message)


class MCP:
    def __init__(self, url):
        target = urlsplit(url)
        require(target.scheme in ("http", "https") and target.hostname, "Invalid MCP URL")
        client = http.client.HTTPSConnection if target.scheme == "https" else http.client.HTTPConnection
        self.conn = client(target.hostname, target.port, timeout=5)
        self.path = target.path or "/"
        if target.query:
            self.path += "?" + target.query
        self.seq = 0

    def __call__(self, action, *, tool="safety_guard", **args):
        self.seq += 1
        body = {"jsonrpc": "2.0", "id": self.seq, "method": "tools/call",
                "params": {"name": tool, "arguments": {"action": action, **args}}}
        try:
            self.conn.request("POST", self.path, json.dumps(body), {"Content-Type": "application/json"})
            with self.conn.getresponse() as response:
                require(response.status == 200, f"HTTP {response.status}")
                reply = json.load(response)
        except Exception:
            self.conn.close()  # Cleanup requests may still need a fresh connection.
            raise
        require(reply.get("id") == self.seq and "result" in reply, f"Unexpected MCP reply: {reply.get('error')}")
        result = reply["result"]
        text = result["content"][0]["text"]
        require(result.get("isError", False) is False, f"{tool}.{action}: {text}")
        return json.loads(text)

    def check(self, path, **overlay):
        return self("check_safety", q_waypoints=path, **overlay)


def safe(result):
    return result.get("safe") is True and result.get("kind") == "safe"


def readonly(rpc, report):
    status = rpc("status")
    expected = {"low_table", "table_skirt", "table_wing_left", "table_wing_right"}
    expected.update(f"{prefix}_{i}" for prefix in ("front_wall", "marble_overhang") for i in range(24))
    missing = expected.difference(status["static_obstacles"])
    require(not missing, f"Missing Shanghai obstacles: {sorted(missing)}")
    report["static_obstacles"] = status["static_obstacles"]
    samples = []
    for _ in range(500):
        start = time.perf_counter_ns()
        result = rpc.check([APPROACH])
        samples.append((time.perf_counter_ns() - start) / 1e6)
        require(safe(result), f"Expected clear approach: {result}")
    cuts = statistics.quantiles(samples, n=100, method="inclusive")
    report["latency_ms"] = dict(count=len(samples), mean=statistics.fmean(samples),
                                p50=cuts[49], p95=cuts[94], p99=cuts[98])

    for name, path, overlay, kind, pair in CASES:
        result = rpc.check(path, **overlay)
        clearance = result["min_clearance_m"]
        ok = (result["safe"] is False and result["kind"] == kind
              and sorted(result["closest_pair"]) == sorted(pair)
              and math.isfinite(clearance) and clearance <= 0)
        if name == "swept_marble":
            ok = ok and result["violating_step"] > 0 and all(safe(rpc.check([q])) for q in path)
        if overlay:
            ok = ok and safe(rpc.check(path))
        report["cases"].append({**result, "name": name, "ok": ok})

    # M0 water fixture: 20 mm above the low table, not a resting release.
    approach = rpc.check([APPROACH, PICK], **water(.4, .2, -.32))
    carry = rpc.check([PICK, LIFT, CARRY, PLACE], holding=HELD)
    retreat = rpc.check([PLACE, RETREAT], **water(.4, .3, -.32))
    report["nominal_ok"] = (all(map(safe, (approach, carry, retreat)))
                            and approach["in_contactable_approach"] is True
                            and approach["recommended_speed_scale"] == .35
                            and approach["max_gripper_force"] == 40)
    require(report["nominal_ok"], "Nominal M0 bottle sweep failed")
    failed = [case["name"] for case in report["cases"] if not case["ok"]]
    require(not failed, f"Unexpected collision decisions: {failed}")


def idle(status):
    require(status["busy"] is False and status["recovery"] == "idle"
            and status["motion_uncertain"] is False and status["manual_unload_required"] is False
            and status["holding"] is None and status["intrusion"]["intruded"] is False,
            "Verification requires idle safety with no payload, latch or intrusion")


def dry_run(rpc):
    idle(rpc("status"))
    before = rpc("info", tool=SERVO)
    require(before["state"] == "idle" and before["output_active"] is False, "Servo not idle")
    key = uuid.uuid4().hex
    topic = f"/verify_safety_guard/v{key}"
    source = f"verify_safety_guard:{key}"
    session = dict(tool=SERVO, verify_only=True, input_topic=topic)
    alert = dict(source=source, verify_only=True, min_distance_m=.08, ttl_s=5.)

    def owned(info):
        return (info.get("input") == topic and info.get("state") == "ready"
                and info.get("dry_run") is True and info.get("verify_only") is True)

    try:
        require(owned(rpc("start", dry_run=True, **session)), "Dry-run start not confirmed")
        require(owned(rpc("info", tool=SERVO)), "Dry-run session lost")
        try:
            rpc("report_intrusion", intruded=True, **alert)
            blocked = rpc.check([APPROACH])
            require(blocked["safe"] is False and blocked["kind"] == "dynamic_intrusion"
                    and source in blocked["closest_pair"], "Own intrusion did not pause admission")
        finally:
            rpc("report_intrusion", intruded=False, **alert)
        require(safe(rpc.check([APPROACH])), "Admission did not resume after synthetic clear")
        require(owned(rpc("info", tool=SERVO)), "Dry-run session lost")
    finally:
        # A start reply can be lost. Also require the server to compare the
        # topic at stop time: a stale info snapshot is not ownership.
        try:
            current = rpc("info", tool=SERVO)
        except (OSError, http.client.HTTPException):
            current = rpc("info", tool=SERVO)  # Retry the ownership read, never the mutation.
        if owned(current):
            rpc("stop", **session)
    after = rpc("info", tool=SERVO)
    require(after["state"] == "idle" and after["output_active"] is False
            and after["dry_run"] is before["dry_run"], "Servo did not restore idle configuration")
    for counter in ("commands_submitted", "targets_applied", "gripper_commands_acknowledged"):
        require(after[counter] == before[counter], f"Servo activity during verification: {counter}")
    idle(rpc("status"))
    idle(rpc("clear_latch", verify_only=True, confirm_scene_safe=True))


def run(mcp_url, mode="readonly"):
    report = dict(ok=False, mode=mode, latency_ms={}, cases=[], nominal_ok=False, dry_run_ok=None, error=None)
    try:
        require(mode in ("readonly", "dry-run-servo"), "Invalid mode")
        rpc = MCP(mcp_url)
        try:
            readonly(rpc, report)
            if mode == "dry-run-servo":
                report["dry_run_ok"] = False
                dry_run(rpc)
                report["dry_run_ok"] = True
            report["ok"] = True
        finally:
            rpc.conn.close()
    except (ValueError, TypeError, KeyError, IndexError, AttributeError, OSError, http.client.HTTPException) as exc:
        report["error"] = f"{type(exc).__name__}: {exc}"
    return report


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mcp-url", default=DEFAULT_URL)
    parser.add_argument("--mode", choices=("readonly", "dry-run-servo"), default="readonly",
                        help="Opt-in servo mode starts an isolated dry-run session and tests synthetic intrusion.")
    parser.add_argument("--report-out", type=Path, help="Write JSON diagnostics to this file")
    args = parser.parse_args(argv)
    report = run(args.mcp_url, args.mode)
    if args.report_out:
        args.report_out.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    state = "PASS" if report["ok"] else "FAIL"
    print(f"{state} {args.mode}: {sum(c['ok'] for c in report['cases'])}/10 collisions, "
          f"nominal={report['nominal_ok']}, dry_run={report['dry_run_ok']}")
    if report["latency_ms"]:
        print("check_safety RTT (ms): n={count} mean={mean:.3f} p50={p50:.3f} "
              "p95={p95:.3f} p99={p99:.3f}".format(**report["latency_ms"]))
    if report["error"]:
        print(report["error"])
    return 0 if report["ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
