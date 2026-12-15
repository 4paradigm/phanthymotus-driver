#!/usr/bin/env python3
"""Drive the Kuavo 5-W grasp card over MCP.

Examples (run on the robot host):
  # one-time station teach, then pick
  python3 grasp_flow.py --teach --grasp
  # pick -> move forward 0.3 m/s for 2 s -> put
  python3 grasp_flow.py --grasp --vx 0.3 --duration 2 --put
  # manual box pose (skip vision)
  python3 grasp_flow.py --grasp --source manual \
      --box-center 0.35 0.0 0.80 --box-size 0.12 0.10 0.10

The grasp card runs asynchronously and reports completion through {status},
so this script polls it instead of assuming the tool call is synchronous.
"""
import argparse
import json
import sys
import time
import urllib.error
import urllib.request


def rpc(url, method, params):
    body = json.dumps({"jsonrpc": "2.0", "id": 1, "method": method, "params": params}).encode()
    request = urllib.request.Request(url, data=body, method="POST", headers={
        "Content-Type": "application/json",
        "Accept": "application/json, text/event-stream"})
    with urllib.request.urlopen(request, timeout=15) as response:
        payload = json.loads(response.read().decode())
    if "error" in payload:
        raise RuntimeError(payload["error"])
    return payload["result"]


def call(url, tool, arguments):
    result = rpc(url, "tools/call", {"name": tool, "arguments": arguments})
    content = (result.get("content") or [{}])[0]
    text = content.get("text", "")
    try:
        return json.loads(text)
    except (TypeError, ValueError):
        return {"raw": text}


def grasp_status(url):
    return call(url, "grasp", {"action": "status"})


def wait_idle(url, timeout, expect_action=None):
    deadline = time.time() + timeout
    while time.time() < deadline:
        state = grasp_status(url)
        if not state.get("busy"):
            last = state.get("last") or {}
            if expect_action and last.get("action") != expect_action:
                raise RuntimeError("unexpected last action: %r" % (last,))
            return state
        time.sleep(0.2)
    raise TimeoutError("grasp still busy after %ss" % timeout)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=15749)
    parser.add_argument("--timeout", type=float, default=90.0)
    parser.add_argument("--teach", action="store_true", help="record the current base pose as the station")
    parser.add_argument("--grasp", action="store_true")
    parser.add_argument("--put", action="store_true")
    parser.add_argument("--source", choices=("depth", "manual"), default="depth")
    parser.add_argument("--box-center", nargs=3, type=float, metavar=("X", "Y", "Z"))
    parser.add_argument("--box-size", nargs=3, type=float, metavar=("L", "W", "H"))
    parser.add_argument("--vx", type=float, default=0.0, help="base_drive linear x (m/s)")
    parser.add_argument("--duration", type=float, default=0.0, help="base_drive duration (s); 0 skips")
    parser.add_argument("--place-depth", type=float)
    parser.add_argument("--release-open", type=float)
    args = parser.parse_args()

    url = "http://%s:%s/mcp" % (args.host, args.port)

    if args.teach:
        print(json.dumps(call(url, "grasp", {"action": "station", "op": "teach"}),
                        ensure_ascii=False, indent=2))

    if args.grasp:
        request = {"action": "grasp", "source": args.source}
        if args.box_center:
            request["box_center_base"] = args.box_center
        if args.box_size:
            request["box_size"] = args.box_size
        print("grasp:", json.dumps(call(url, "grasp", request), ensure_ascii=False))
        state = wait_idle(url, args.timeout, "grasp")
        last = state.get("last") or {}
        print("grasp result:", json.dumps(last, ensure_ascii=False, indent=2))
        if not state.get("holding"):
            raise RuntimeError("grasp did not end holding: %r" % (last,))

    if args.duration and args.duration > 0:
        print("base_drive:", json.dumps(call(url, "base_drive", {
            "action": "move", "vx": args.vx, "vy": 0.0, "vyaw": 0.0,
            "duration": args.duration}), ensure_ascii=False))
        time.sleep(args.duration + 1.0)

    if args.put:
        request = {"action": "put"}
        if args.place_depth is not None:
            request["place_depth_m"] = args.place_depth
        if args.release_open is not None:
            request["release_open_m"] = args.release_open
        print("put:", json.dumps(call(url, "grasp", request), ensure_ascii=False))
        state = wait_idle(url, args.timeout, "put")
        print("put result:", json.dumps(state.get("last"), ensure_ascii=False, indent=2))


if __name__ == "__main__":
    try:
        main()
    except (urllib.error.URLError, RuntimeError, TimeoutError) as exc:
        print("error:", exc, file=sys.stderr)
        sys.exit(1)
