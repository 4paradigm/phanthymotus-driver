"""Supervised chassis response probe for the V-slot dock controller.

The dock controller assumes a speed command takes effect at once.  On the
robot the base kept reversing ~0.12 m after the command switched to the
stationary alignment, and strafe/yaw commands showed little or no effect.
This script measures, per axis, what the chassis really does with the same
VMR third-party speed interface the dock uses:

  - latency from command to first motion and from zero to standstill,
  - executed speed vs commanded speed and its SIGN in the base frame,
  - coasting distance after a zero command,
  - the reverse -> strafe/rotate transition the alignment depends on.

It MOVES THE BASE (a few cm per step, net displacement ~0).  Run it only with
a person next to the robot and the e-stop in reach, with the base 0.5-0.8 m in
front of the dock (rear facing it) and no go_home/dock_here running:

  sudo docker exec -i embodied-rokae-helios sh -c \
    'PYTHONPATH=/driver:/opt/vmr-runtime/vmr-sdk/lib \
     LD_LIBRARY_PATH=/opt/vmr-runtime/vmr-sdk/lib \
     /opt/vmr-runtime/sdk-python/bin/python3.12 - --confirm' \
    < scripts/rokae_helios_chassis_probe.py

It is a development tool and is NOT part of the driver image.

Results: printed table + /var/lib/helios-home/traces/probe-<time>.json
(raw 20 Hz commands, poses and dock-vision features).  Ctrl-C stops the base.
"""

from __future__ import annotations

import argparse
import asyncio
import json
import math
import os
import sys
import threading
import time

# Hard limits: the probe never commands more than this.
MAX_X = 0.10      # m/s
MAX_Y = 0.06      # m/s
MAX_Z = 0.20      # rad/s
MAX_SHIFT_M = 0.25
MAX_YAW_DEG = 25.0
TICK = 0.05

# (label, [(x, y, z, seconds), ...]).  Each step returns the base to where it
# started.  +x = forward (away from the dock), +y = left, +z = CCW.
SEQUENCE = [
    ("idle", [(0, 0, 0, 1.0)]),
    # 3 s per direction: separate "slow to start" from "not executed".
    ("y_left", [(0, 0.04, 0, 3.0), (0, 0, 0, 3.0)]),
    ("y_right", [(0, -0.04, 0, 3.0), (0, 0, 0, 3.0)]),
    ("z_ccw", [(0, 0, 0.10, 3.0), (0, 0, 0, 3.0)]),
    ("z_cw", [(0, 0, -0.10, 3.0), (0, 0, 0, 3.0)]),
    ("x_back", [(-0.05, 0, 0, 2.0), (0, 0, 0, 3.0)]),
    ("x_fwd", [(0.05, 0, 0, 2.0), (0, 0, 0, 3.0)]),
]

# VMR closed-loop steps used by the step alignment: (label, kind, value).
# rotate: degrees (+ = left/CCW); move: (metres, direction deg, +90 = left?).
NAV_STEPS = [
    ("rot_left_5", "rotate", 5.0),
    ("rot_right_5", "rotate", -5.0),
    ("move_dir_+90", "move", (0.04, 90.0)),
    ("move_dir_-90", "move", (0.04, -90.0)),
]


def _wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def _task_error(result, label):
    """SDK task result -> error string or None (standalone: no driver import)."""
    if result is None or result is True:
        return None
    if result is False:
        return f"{label} rejected"
    get = result.get if isinstance(result, dict) else (lambda k: getattr(result, k, None))
    try:
        code = int(get("err_code") or 0)
    except (TypeError, ValueError):
        code = -1
    if code != 0:
        return f"{label} failed: err_code={code} {get('err_message') or ''}".strip()
    data = get("data")
    plain = get("result") if data is None else (
        data.get("result") if isinstance(data, dict) else getattr(data, "result", None))
    try:
        return None if plain is None or int(plain) == 0 else f"{label} failed: result={plain}"
    except (TypeError, ValueError):
        return f"{label} failed: result={plain!r}"


class Poses:
    def __init__(self):
        self.lock = threading.Lock()
        self.hist = []      # (mono, x, y, yaw, sdk_ns)

    def cb(self, info):
        try:
            rec = (time.monotonic(), float(info.x), float(info.y), float(info.theta),
                   int(getattr(info, "timestamp_ns", 0) or 0))
        except Exception:
            return
        with self.lock:
            self.hist.append(rec)
            if len(self.hist) > 20000:
                del self.hist[:10000]

    def latest(self):
        with self.lock:
            return self.hist[-1] if self.hist else None


def _vision(path):
    try:
        with open(path) as fh:
            d = json.load(fh)
        return {k: d.get(k) for k in ("apex_x", "apex_y", "bis", "stable", "lag_s")}
    except (OSError, ValueError):
        return None


def _active_job():
    """Ask the Helios driver whether the home card has a motion job.

    Fails closed: if the card cannot be queried this returns an error string,
    so the probe never binds base speed control next to a running dock.
    """
    url = os.environ.get("HELIOS_MCP_URL", "http://127.0.0.1:15747/mcp")
    try:
        import urllib.request
        body = json.dumps({"jsonrpc": "2.0", "id": 1, "method": "tools/call",
                           "params": {"name": "home",
                                      "arguments": {"action": "status"}}}).encode()
        req = urllib.request.Request(url, body, {"Content-Type": "application/json"})
        with urllib.request.urlopen(req, timeout=8) as resp:
            out = json.load(resp)
        status = json.loads(out["result"]["content"][0]["text"])
    except Exception as exc:
        return f"cannot query the home card at {url}: {exc}"
    return "the home card has an active job" if status.get("active_job") else None


def _in_frame(p0, p):
    """Displacement of p in the base frame of p0: (forward, left, dyaw_deg)."""
    dx, dy = p[1] - p0[1], p[2] - p0[2]
    c, s = math.cos(p0[3]), math.sin(p0[3])
    return c * dx + s * dy, -s * dx + c * dy, math.degrees(_wrap(p[3] - p0[3]))


def analyse(samples, segments):
    """Per commanded segment: latency, executed speed, coast after zero."""
    out = []
    for seg in segments:
        t0, t1, cmd = seg["t0"], seg["t1"], seg["cmd"]
        win = [s for s in samples if t0 <= s["t"] <= t1 and s["pose"]]
        if len(win) < 3:
            continue
        p0 = win[0]["pose"]
        disp = [(s["t"] - t0, *_in_frame((0, *p0), (0, *s["pose"]))) for s in win]
        moved = next((d[0] for d in disp
                      if math.hypot(d[1], d[2]) > 0.003 or abs(d[3]) > 0.3), None)
        # Executed velocity over the last 0.6 s of the segment.
        tail = [d for d in disp if d[0] >= (t1 - t0) - 0.6]
        vel = None
        if len(tail) >= 2 and tail[-1][0] - tail[0][0] > 0.2:
            dt = tail[-1][0] - tail[0][0]
            vel = [round((tail[-1][1] - tail[0][1]) / dt, 4),
                   round((tail[-1][2] - tail[0][2]) / dt, 4),
                   round(math.radians(tail[-1][3] - tail[0][3]) / dt, 4)]
        end = disp[-1]
        # When the pose stopped changing (coasting after a zero command).
        settled = 0.0
        for d in disp:
            if (math.hypot(end[1] - d[1], end[2] - d[2]) > 0.003
                    or abs(end[3] - d[3]) > 0.3):
                settled = d[0]
        out.append({"label": seg["label"], "cmd": cmd, "dur_s": round(t1 - t0, 2),
                    "first_motion_s": None if moved is None else round(moved, 2),
                    "end_vel_xyz": vel,
                    "disp_fwd_m": round(end[1], 4), "disp_left_m": round(end[2], 4),
                    "dyaw_deg": round(end[3], 2), "still_after_s": round(settled, 2)})
    return out


async def run(args):
    import py_client_common as rpc
    cfg = rpc.ClientConfig()
    cfg.ip, cfg.port = args.host, args.port
    cfg.connect_timeout_ms = cfg.call_timeout_ms = 3000
    if not rpc.init_client(cfg):
        raise SystemExit("VMR client init failed")
    import localization
    import nav

    poses = Poses()
    localization.loc_state(poses.cb)
    t_wait = time.monotonic() + 5
    while poses.latest() is None:
        if time.monotonic() > t_wait:
            raise SystemExit("no localization pose")
        await asyncio.sleep(0.05)
    start = poses.latest()

    err = _task_error(await nav.async_set_third_speed_ctrl(), "speed-control bind")
    if err:
        raise SystemExit(err)

    samples, segments, nav_results = [], [], []
    t_origin = time.monotonic()
    abort = None

    async def send(x, y, z):
        tw = nav.Twist()
        tw.linear.x = max(-MAX_X, min(MAX_X, float(x)))
        tw.linear.y = max(-MAX_Y, min(MAX_Y, float(y)))
        tw.angular.z = max(-MAX_Z, min(MAX_Z, float(z)))
        return _task_error(await nav.async_send_third_expected_speed(tw), "speed")

    async def nav_step(kind, value):
        await nav.async_close_third_speed_ctrl()
        try:
            if kind == "rotate":
                handle = nav.async_RotateInPlace(float(value))
            else:
                mv = nav.MoveRelativeInfo()
                mv.move_dist, mv.move_angle = float(value[0]), float(value[1])
                handle = nav.async_moveRelative(mv)
            try:
                res = await asyncio.wait_for(handle.future, 15)
            except asyncio.TimeoutError:
                handle.cancel()
                return "timeout"
            return _task_error(res, kind)
        finally:
            await nav.async_set_third_speed_ctrl()

    try:
        for label, kind, value in ([] if args.skip_nav else NAV_STEPS):
            print(f"[probe] {label}", flush=True)
            before = poses.latest()
            t_a = time.monotonic()
            e = await nav_step(kind, value)
            await asyncio.sleep(1.5)
            after = poses.latest()
            if before and after:
                f, l, y = _in_frame(before, after)
                nav_results.append({"label": label, "kind": kind, "value": value,
                                    "err": e, "took_s": round(time.monotonic() - t_a, 2),
                                    "disp_fwd_m": round(f, 4), "disp_left_m": round(l, 4),
                                    "dyaw_deg": round(y, 2)})
            if after is not None and (
                    math.hypot(after[1] - start[1], after[2] - start[2]) > MAX_SHIFT_M):
                abort = "safety: nav step moved too far"
                break
        for label, steps in ([] if abort else SEQUENCE):
            print(f"[probe] {label}", flush=True)
            for x, y, z, dur in steps:
                seg = {"label": label, "cmd": [x, y, z],
                       "t0": round(time.monotonic() - t_origin, 3)}
                end = time.monotonic() + dur
                while time.monotonic() < end:
                    e = await send(x, y, z)
                    p = poses.latest()
                    samples.append({
                        "t": round(time.monotonic() - t_origin, 3), "cmd": [x, y, z],
                        "ok": e is None,
                        "pose": None if p is None else [p[1], p[2], p[3]],
                        "pose_age": None if p is None else round(time.monotonic() - p[0], 3),
                        "pose_ns": None if p is None else p[4],
                        "vision": _vision(args.vision)})
                    if e:
                        abort = f"speed command rejected: {e}"
                    if p is not None:
                        shift = math.hypot(p[1] - start[1], p[2] - start[2])
                        dyaw = abs(math.degrees(_wrap(p[3] - start[3])))
                        if shift > MAX_SHIFT_M or dyaw > MAX_YAW_DEG:
                            abort = f"safety: moved {shift:.2f} m / {dyaw:.1f} deg from start"
                    if abort:
                        break
                    await asyncio.sleep(TICK)
                seg["t1"] = round(time.monotonic() - t_origin, 3)
                segments.append(seg)
                if abort:
                    break
            if abort:
                print(f"[probe] ABORT: {abort}", flush=True)
                break
    finally:
        for _ in range(5):
            try:
                if not await send(0, 0, 0):
                    break
            except Exception:
                pass
            await asyncio.sleep(0.05)
        try:
            await nav.async_close_third_speed_ctrl()
        except Exception:
            pass

    # Analyse each step plus the zero step after it (coasting).
    result = {"start_pose": list(start[1:4]), "abort": abort, "nav_steps": nav_results,
              "segments": analyse(samples, segments), "samples": samples}
    os.makedirs(args.out_dir, exist_ok=True)
    path = os.path.join(args.out_dir, time.strftime("probe-%Y%m%d-%H%M%S.json"))
    with open(path, "w") as fh:
        json.dump(result, fh)
    print(f"{'step':16s} {'cmd x,y,z':>20s} {'1st move s':>10s} "
          f"{'end vel fwd,left,yaw':>26s} {'fwd m':>7s} {'left m':>7s} {'yaw deg':>7s} "
          f"{'still s':>7s}")
    for s in result["segments"]:
        print(f"{s['label']:16s} {str(s['cmd']):>20s} {str(s['first_motion_s']):>10s} "
              f"{str(s['end_vel_xyz']):>26s} {s['disp_fwd_m']:7.3f} "
              f"{s['disp_left_m']:7.3f} {s['dyaw_deg']:7.2f} {s['still_after_s']:7.2f}")
    for r in nav_results:
        print(f"{r['label']:16s} {r['kind']:6s} {str(r['value']):14s} err={r['err']} "
              f"took={r['took_s']}s fwd={r['disp_fwd_m']:+.3f} left={r['disp_left_m']:+.3f} "
              f"yaw={r['dyaw_deg']:+.2f}")
    print(f"[probe] saved {path}", flush=True)
    return 0 if not abort else 2


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--confirm", action="store_true",
                    help="required: the base WILL move a few cm on every axis")
    ap.add_argument("--host", default=os.environ.get("VMR_HOST", "192.168.0.100"))
    ap.add_argument("--port", type=int, default=int(os.environ.get("VMR_PORT", "9003")))
    ap.add_argument("--vision", default=os.environ.get(
        "HELIOS_DOCK_VISION_PATH", "/tmp/helios-dock-vision.json"))
    ap.add_argument("--out-dir", default=os.environ.get(
        "HELIOS_DOCK_TRACE_DIR", "/var/lib/helios-home/traces"))
    ap.add_argument("--skip-nav", action="store_true",
                    help="skip the VMR RotateInPlace/moveRelative steps")
    args = ap.parse_args()
    if not args.confirm:
        print("Refusing to move the base without --confirm (see module docstring).")
        return 1
    busy = _active_job()
    if busy:
        print(f"Refusing to move the base: {busy}. Cancel the job or set HELIOS_MCP_URL.")
        return 1
    try:
        return asyncio.run(run(args))
    except KeyboardInterrupt:
        print("[probe] interrupted; base stopped", flush=True)
        return 130


if __name__ == "__main__":
    sys.exit(main())
