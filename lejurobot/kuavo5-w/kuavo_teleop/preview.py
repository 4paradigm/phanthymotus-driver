"""Listen to the existing PICO Driver without starting the Kuavo robot bundle.

Use on the same Linux host as the PICO Driver (ROS Humble, domain 42).
The normal Canvas card still lives in the Kuavo bundle; this CLI is for
device-only integration and publishes the same preview feedback to the headset.
"""
from __future__ import annotations

from common import logsafe
logsafe.install()

import argparse
import json
import math
import os
from pathlib import Path
import signal
import sys
import threading
import time
from types import SimpleNamespace

from . import KuavoTeleopPlugin
from .session import validate_topic


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input-topic", default="/teleop/command")
    parser.add_argument("--status-period", type=float, default=1., help="JSON status interval, seconds")
    parser.add_argument("--duration", type=float, help="Optional integration-check duration, seconds")
    parser.add_argument("--dds-profile", type=Path,
                        default=os.environ.get('FASTRTPS_DEFAULT_PROFILES_FILE', '/opt/phanthy-motus/dds-local.xml'),
                        help="Fleet loopback-only FastDDS profile (or FASTRTPS_DEFAULT_PROFILES_FILE)")
    args = parser.parse_args(argv)
    try:
        validate_topic(args.input_topic)
    except ValueError as exc:
        parser.error(str(exc))
    if not math.isfinite(args.status_period) or args.status_period <= 0:
        parser.error("--status-period must be finite and positive")
    if args.duration is not None and (not math.isfinite(args.duration) or args.duration <= 0):
        parser.error("--duration must be finite and positive")

    # Match the existing device Driver's loopback-only FastDDS profile. There is
    # no domain-0 context or body controller in this process.
    profile = args.dds_profile
    if not profile.is_file():
        raise RuntimeError("missing_fleet_dds_profile:" + str(profile))
    os.environ["FASTRTPS_DEFAULT_PROFILES_FILE"] = str(profile)
    os.environ["RMW_IMPLEMENTATION"] = "rmw_fastrtps_cpp"

    import rclpy
    from rclpy.context import Context
    from rclpy.signals import SignalHandlerOptions

    stopping = threading.Event()
    previous = {signum: signal.getsignal(signum) for signum in (signal.SIGINT, signal.SIGTERM)}
    context = Context()
    plugin = None
    try:
        rclpy.init(context=context, domain_id=42, signal_handler_options=SignalHandlerOptions.NO)
        for signum in previous:
            signal.signal(signum, lambda *_: stopping.set())
        plugin = KuavoTeleopPlugin({}, "kuavo_preview", SimpleNamespace(context=context))
        result = plugin.dispatch("start", {"input_topic": args.input_topic})
        if result["state"] == "error":
            raise RuntimeError(result["error"])
        started = time.monotonic()
        while not stopping.is_set():
            info = plugin.dispatch("info", {})
            print(json.dumps(info, ensure_ascii=False, allow_nan=False), flush=True)
            if info["transport"]["state"] == "error":
                raise RuntimeError(info["transport"]["error"])
            if info["transport"]["state"] != "running":
                raise RuntimeError("teleop_transport_stopped")
            remaining = args.duration - (time.monotonic()-started) if args.duration is not None else None
            if remaining is not None and remaining <= 0:
                break
            stopping.wait(min(args.status_period, remaining) if remaining is not None else args.status_period)
    finally:
        try:
            if plugin is not None:
                plugin.stop()
        finally:
            if context.ok():
                rclpy.shutdown(context=context)
            for signum, handler in previous.items():
                signal.signal(signum, handler)
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (ImportError, OSError, RuntimeError, ValueError) as exc:
        print(f"PREVIEW FAILED: {exc}", file=sys.stderr)
        raise SystemExit(1)
