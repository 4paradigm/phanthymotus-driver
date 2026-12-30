#!/usr/bin/env python3
"""Interactive Panther Pro right-arm grasp CLI.

The CLI is a thin loopback MCP client.  It never opens ROS or publishes motion
itself: every command goes to the ``grasp`` task card running in the Panther
driver, which owns ArmServo controller arbitration and the real gripper
actuator.  Start it inside the driver container, for example:

    docker exec -it embodied-unixai-panther python3 /work/grasp_cli.py --dry-run
    docker exec -it embodied-unixai-panther python3 /work/grasp_cli.py --live

Default mode is dry-run.  ``--live`` asks for one explicit ``LIVE`` confirmation
for the entire session; no per-waypoint or per-joint confirmation is requested.
"""

from __future__ import annotations

import argparse
import json
import sys
import threading
import time
import urllib.error
import urllib.request


class MCPClient:
    """Minimal JSON-RPC MCP client for the loopback driver handler."""

    def __init__(self, url: str, timeout_s: float = 300.0):
        self.url = str(url)
        self.timeout_s = float(timeout_s)
        self._lock = threading.Lock()
        self._request_id = 0

    def _next_id(self) -> int:
        with self._lock:
            self._request_id += 1
            return self._request_id

    def call(self, action: str, args: dict | None = None, *, timeout_s: float | None = None, tool: str = "grasp") -> dict:
        payload = {
            "jsonrpc": "2.0",
            "id": self._next_id(),
            "method": "tools/call",
            "params": {
                "name": tool,
                "arguments": {"action": action, **(args or {})},
            },
        }
        body = json.dumps(payload, ensure_ascii=False, allow_nan=False).encode("utf-8")
        request = urllib.request.Request(
            self.url,
            data=body,
            headers={"Content-Type": "application/json", "Accept": "application/json"},
            method="POST",
        )
        timeout = self.timeout_s if timeout_s is None else float(timeout_s)
        try:
            with urllib.request.urlopen(request, timeout=timeout) as response:
                text = response.read().decode("utf-8")
        except urllib.error.HTTPError as exc:
            raise RuntimeError(f"driver MCP HTTP {exc.code}: {exc.reason}") from exc
        except urllib.error.URLError as exc:
            raise RuntimeError(
                f"cannot reach Panther driver at {self.url}: {exc.reason}. "
                "Run this CLI inside the driver container or forward MCP port 15792."
            ) from exc
        except OSError as exc:
            raise RuntimeError(f"driver MCP request failed: {exc}") from exc
        try:
            rpc = json.loads(text)
        except ValueError as exc:
            raise RuntimeError(f"driver MCP returned non-JSON: {text[:300]!r}") from exc
        if isinstance(rpc, dict) and rpc.get("error"):
            error = rpc["error"]
            raise RuntimeError(str(error.get("message") if isinstance(error, dict) else error))
        result = rpc.get("result") if isinstance(rpc, dict) else None
        content = result.get("content") if isinstance(result, dict) else None
        if isinstance(content, list) and content:
            text_value = content[0].get("text")
            if isinstance(text_value, str):
                try:
                    decoded = json.loads(text_value)
                except ValueError:
                    return {"state": "ok", "text": text_value}
                return decoded if isinstance(decoded, dict) else {"state": "ok", "value": decoded}
        if isinstance(result, dict):
            return result
        raise RuntimeError("driver MCP response has no tool result")


HELP_TEXT = """Commands (targets default to millimetres in base_link):
  status                          controller, joints, TCP, gripper and holding state
  target X Y Z                    set calibrated grasp TCP target
  target X Y Z QX QY QZ QW        set target and explicit TCP orientation (xyzw)
  width W                         object width in millimetres
  force gentle|medium|firm        squeeze-depth level
  preview                         IK / timed-trajectory / gripper plan (no motion)
  pregrasp                        move to pre-grasp pose
  open                            width-based pre-open and commit grasp plan
  approach                        move along TCP +Z to the target
  grasp                           close and check real finger feedback
  hold                            alias of grasp using the committed plan
  check                           read-only holding recheck
  lift [MM]                       lift along +Z base_link (default 100 mm)
  place                           lower along the recorded lift path
  release                         explicitly open and clear holding state
  undo                            reverse the latest recorded arm motion
  home                            reverse recorded arm paths to the initial pose
  stop                            request interruption of a running action
  recover                         re-read feedback/readiness, preserve holding
  pick X Y Z W                    pregrasp -> pre-open -> approach -> grasp -> lift -> recheck
  help                            this help
  exit                            leave without moving/opening the gripper
Live mode asks for one confirmation at startup. stop is processed while pick is running."""


def parse_command(line: str) -> tuple[str, dict, bool]:
    """Return ``(action, arguments, immediate)`` for one CLI input line."""
    tokens = line.strip().split()
    if not tokens:
        raise ValueError("empty command")
    command = tokens[0].lower()
    rest = tokens[1:]

    def numbers(counts, usage):
        try:
            values = [float(v) for v in rest]
        except ValueError:
            raise ValueError(usage)
        if len(values) not in counts:
            raise ValueError(usage)
        return values

    if command == "help":
        if rest:
            raise ValueError("usage: help")
        return "help", {}, True
    if command == "exit":
        if rest:
            raise ValueError("usage: exit")
        return "exit", {}, True
    if command in ("status", "preview", "pregrasp", "open", "approach", "grasp", "hold",
                   "place", "release", "undo", "home", "recover", "stop"):
        if rest:
            raise ValueError(f"usage: {command}")
        action = "status" if command == "status" else command
        return action, {}, command in ("status", "stop")
    if command == "check":
        if rest:
            raise ValueError("usage: check")
        return "check_grasp", {}, False
    if command == "force":
        if len(rest) != 1 or rest[0].lower() not in ("gentle", "medium", "firm"):
            raise ValueError("usage: force gentle|medium|firm")
        return "set_force", {"force_level": rest[0].lower()}, False
    if command == "width":
        values = numbers({1}, "usage: width W   (millimetres)")
        return "set_width", {"width_mm": values[0]}, False
    if command == "target":
        values = numbers({3, 7}, "usage: target X Y Z [QX QY QZ QW]   (mm; quaternion xyzw)")
        args = {"x": values[0], "y": values[1], "z": values[2], "unit": "mm"}
        if len(values) == 7:
            args["orientation_xyzw"] = values[3:7]
        return "set_target", args, False
    if command == "lift":
        values = numbers({0, 1}, "usage: lift [MM]")
        return "lift", {"distance_mm": values[0] if values else 100.0}, False
    if command == "pick":
        if not 4 <= len(rest) <= 5:
            raise ValueError("usage: pick X Y Z W [gentle|medium|firm]   (mm)")
        try:
            values = [float(v) for v in rest[:4]]
        except ValueError:
            raise ValueError("usage: pick X Y Z W [gentle|medium|firm]   (mm)")
        args = {
            "x": values[0], "y": values[1], "z": values[2], "width_mm": values[3], "unit": "mm"
        }
        if len(rest) == 5:
            if rest[4].lower() not in ("gentle", "medium", "firm"):
                raise ValueError("pick force level must be gentle, medium or firm")
            args["force_level"] = rest[4].lower()
        return "pick", args, False
    raise ValueError(f"unknown command {command!r}; type help")


def _format_status(result: dict) -> str:
    lines = []
    lines.append(
        f"mode={'DRY-RUN' if result.get('dry_run') else 'LIVE'} frame={result.get('frame', 'base_link')} "
        f"moving={result.get('moving')} action={result.get('current_action')}"
    )
    target = result.get("target")
    if target:
        lines.append(
            f"target_mm=({target.get('x_mm')}, {target.get('y_mm')}, {target.get('z_mm')}) "
            f"orientation={target.get('orientation_xyzw')}"
        )
    lines.append(f"width_mm={result.get('width_mm')} force={result.get('force_level')}")
    if result.get("joints_right_deg") is not None:
        lines.append(f"right_joints_deg={result.get('joints_right_deg')} source={result.get('joint_state_source')}")
    if result.get("tcp_pose_xyzw_m"):
        pose = result["tcp_pose_xyzw_m"]
        lines.append(
            f"tcp_m=({pose[0]:.4f}, {pose[1]:.4f}, {pose[2]:.4f}) "
            f"quat_xyzw=({pose[3]:.4f}, {pose[4]:.4f}, {pose[5]:.4f}, {pose[6]:.4f})"
        )
    gripper = result.get("gripper") or {}
    right = gripper.get("right") or {}
    lines.append(
        f"gripper_right_fresh={right.get('fresh')} position={right.get('position')} "
        f"effort={right.get('effort')} latched={'right' in (gripper.get('held_sides') or [])}"
    )
    lines.append(
        f"history_records={result.get('history_records')} undoable={result.get('undoable')} "
        f"workspace_verified={result.get('workspace_verified')}"
    )
    arm = result.get("arm_servo") or {}
    lines.append(f"arm_servo={arm.get('state')} dry_run={arm.get('dry_run')} local={arm.get('local_mode')}")
    if result.get("last_error"):
        lines.append(f"last_error[{result.get('last_error_code')}]={result.get('last_error')}")
    warnings = []
    if result.get("model", {}).get("body_lift_source"):
        lines.append(
            f"model: urdf={result.get('model', {}).get('urdf_source')} "
            f"body_lift_m={result.get('model', {}).get('body_lift_m')} "
            f"lift_source={result.get('model', {}).get('body_lift_source')}"
        )
    if warnings:
        lines.extend(f"warning: {w}" for w in warnings)
    return "\n".join(lines)


def _format_result(action: str, result: dict) -> str:
    if action == "status":
        return _format_status(result)
    if action == "help":
        return HELP_TEXT
    if not isinstance(result, dict):
        return repr(result)
    if result.get("state") == "error":
        lines = [f"ERROR code={result.get('code')}: {result.get('error') or result.get('message')}"]
        diagnostic = result.get("diagnostic")
        if isinstance(diagnostic, dict):
            lines.append(
                "diagnostic: reason={} measured={} threshold={} duration_s={} owner={} held={} suggestion={}".format(
                    diagnostic.get("reason"), diagnostic.get("measured"), diagnostic.get("threshold"),
                    diagnostic.get("duration_s"), diagnostic.get("control_owner"),
                    diagnostic.get("held"), diagnostic.get("suggested_command"),
                )
            )
        if result.get("motion"):
            motion = result["motion"]
            lines.append(
                f"motion: state={motion.get('state')} pos_error_m={motion.get('pos_error_m')} "
                f"rot_error_rad={motion.get('rot_error_rad')} executed={motion.get('executed_setpoints')}"
            )
        if result.get("steps"):
            lines.append("steps: " + ", ".join(
                f"{item.get('stage')}={(item.get('result') or {}).get('state')}" for item in result["steps"]
            ))
        return "\n".join(lines)
    if action == "mode":
        return f"{result.get('state')}: {result.get('message')}"
    if action == "preview":
        result_pose = result.get("target_pose_xyzw_m") or []
        lines = [
            f"preview target_mm={result.get('target_mm')} frame={result.get('frame')} "
            f"width_mm={result.get('width_mm')} force={result.get('force_level')}",
            f"orientation_source={result.get('orientation_source')} approach_dir={result.get('approach_dir_base')}",
            f"pregrasp_pose_m={result.get('pregrasp_pose_xyzw_m')[:3] if result.get('pregrasp_pose_xyzw_m') else None}",
            f"grasp_pose_m={result_pose[:3] if result_pose else None}",
            f"gripper plan={json.dumps(result.get('selected_plan'), ensure_ascii=False)}",
            "trajectories: " + json.dumps(result.get("trajectories"), ensure_ascii=False),
            f"hardware_command_sent={result.get('hardware_command_sent')}",
        ]
        for warning in result.get("warnings") or []:
            lines.append(f"warning: {warning}")
        return "\n".join(lines)
    if action in ("pick",):
        lines = [
            f"pick state={result.get('state')} completed={result.get('completed')} "
            f"confirmed_held={result.get('confirmed_held')} held={result.get('held')} "
            f"hardware_command_sent={result.get('hardware_command_sent')}",
        ]
        if result.get("error"):
            lines.append(f"error[{result.get('code')}]: {result.get('error')}")
        for item in result.get("steps") or []:
            step_result = item.get("result") or {}
            lines.append(
                f"  {item.get('stage')}: state={step_result.get('state')} "
                f"pos_error_m={step_result.get('pos_error_m')} "
                f"confirmed_held={step_result.get('confirmed_held')} "
                f"error={step_result.get('error') or ''}"
            )
        if result.get("post_lift_check"):
            lines.append(f"post_lift_check: {json.dumps(result.get('post_lift_check'), ensure_ascii=False)}")
        if result.get("next_commands"):
            lines.append(f"next: {result.get('next_commands')}")
        if result.get("note"):
            lines.append(f"note: {result.get('note')}")
        if result.get("recovery"):
            lines.append(f"recovery: {result.get('recovery')}")
        return "\n".join(lines)
    if action in ("lift", "place", "undo", "home", "pregrasp", "approach", "grasp", "hold"):
        lines = [
            f"{action} state={result.get('state')} classification={result.get('classification')} "
            f"pos_error_m={result.get('pos_error_m')} rot_error_rad={result.get('rot_error_rad')}",
        ]
        if result.get("error"):
            lines.append(f"error[{result.get('code')}]: {result.get('error')}")
        if result.get("confirmed_held") is not None:
            lines.append(
                f"confirmed_held={result.get('confirmed_held')} held={result.get('held')} "
                f"outcome={result.get('outcome')} method={result.get('method')}"
            )
        if result.get("post_lift_check"):
            lines.append(f"post_lift_check={json.dumps(result.get('post_lift_check'), ensure_ascii=False)}")
        if result.get("diagnostic"):
            lines.append(f"diagnostic={json.dumps(result.get('diagnostic'), ensure_ascii=False)}")
        lines.append(
            f"executed_setpoints={result.get('executed_setpoints')} "
            f"history_records={result.get('history_records', 'n/a')} "
            f"hardware_command_sent={result.get('hardware_command_sent')}"
        )
        if result.get("note"):
            lines.append(f"note: {result.get('note')}")
        return "\n".join(lines)
    if action in ("open", "release", "check_grasp", "recover", "stop"):
        return json.dumps(result, ensure_ascii=False, indent=2)
    return json.dumps(result, ensure_ascii=False, indent=2)


class GraspCLI:
    def __init__(
        self,
        client: MCPClient,
        *,
        live: bool = False,
        confirm_live: bool = False,
        raw_json: bool = False,
        stdin=None,
        stdout=None,
    ):
        self.client = client
        self.live = bool(live)
        self.confirm_live = bool(confirm_live)
        self.raw_json = bool(raw_json)
        self.stdin = stdin if stdin is not None else sys.stdin
        self.stdout = stdout if stdout is not None else sys.stdout
        self._print_lock = threading.Lock()
        self._busy = threading.Event()
        self._worker: threading.Thread | None = None
        self._worker_started = time.monotonic()
        self._pending: str | None = None
        self._last_result: dict | None = None

    def _print(self, text: str = "", *, end: str = "\n") -> None:
        with self._print_lock:
            print(text, end=end, file=self.stdout, flush=True)

    def _render(self, action: str, result: dict) -> None:
        if self.raw_json:
            self._print(json.dumps(result, ensure_ascii=False, indent=2))
        else:
            self._print(_format_result(action, result))

    def _worker_call(self, action: str, args: dict) -> None:
        try:
            result = self.client.call(action, args)
            self._last_result = result
            self._render(action, result)
        except Exception as exc:
            self._last_result = {"state": "error", "error": str(exc)}
            self._print(f"CLI ERROR: {type(exc).__name__}: {exc}")
        finally:
            self._pending = None
            self._busy.clear()
            self._print("panther> ", end="")

    def _start_worker(self, action: str, args: dict) -> None:
        if self._busy.is_set():
            self._print("busy: another action is running; type stop to interrupt it or status to inspect")
            return
        self._pending = action
        self._busy.set()
        self._worker_started = time.monotonic()
        thread = threading.Thread(
            target=self._worker_call, args=(action, args), daemon=True, name="panther_grasp_cli_request"
        )
        self._worker = thread
        thread.start()

    def _direct_call(self, action: str, args: dict, *, timeout_s: float | None = None) -> dict:
        result = self.client.call(action, args, timeout_s=timeout_s)
        self._last_result = result
        self._render(action, result)
        return result

    def _connect_and_mode(self) -> bool:
        try:
            status = self.client.call("status", {})
        except Exception as exc:
            self._print(f"ERROR: {exc}")
            return False
        if self.live:
            self._print(
                "LIVE MODE requested: this can move the real right arm and close/open the real right gripper.\n"
                "Ensure the workspace is clear, a hardware emergency stop is available, and a human is supervising."
            )
            self._print(_format_status(status))
            if not self.confirm_live:
                try:
                    answer = input("Type LIVE once to enable real control: ")
                except EOFError:
                    self._print("live mode confirmation unavailable (no TTY input); exiting without enabling live.")
                    return False
                if answer.strip().upper() != "LIVE":
                    self._print("live confirmation declined; exiting with no hardware mode change.")
                    return False
            mode_args = {"dry_run": False, "confirm": "LIVE"}
        else:
            mode_args = {"dry_run": True}
        try:
            result = self.client.call("mode", mode_args)
        except Exception as exc:
            self._print(f"ERROR entering {'live' if self.live else 'dry-run'} mode: {exc}")
            return False
        self._render("mode", result)
        return result.get("state") == "ok"

    def _stop_now(self, *, timeout_s: float = 10.0) -> dict | None:
        try:
            return self.client.call("stop", {}, timeout_s=timeout_s)
        except Exception as exc:
            self._print(f"stop request failed: {exc}")
            return None

    def _wait_worker(self, timeout_s: float) -> bool:
        worker = self._worker
        if worker is not None and worker.is_alive():
            worker.join(timeout=timeout_s)
        return not self._busy.is_set()

    def _return_to_dry_run_on_exit(self) -> None:
        """Best-effort mode reset; never opens a gripper or changes a latch.

        If an object is held/uncertain or a grasp plan is committed the live
        state is deliberately preserved so that a later dry-run start cannot
        hide the latched gripper.  Release must remain an explicit action.
        """
        try:
            status = self.client.call("status", {})
        except Exception as exc:
            self._print(f"could not verify safe exit mode: {exc}")
            return
        gripper = status.get("gripper") or {}
        committed = (status.get("eef_grasp") or {}).get("committed_grasps") or {}
        if gripper.get("held_sides") or committed:
            self._print(
                "live task state preserved because the gripper is holding/uncertain or a grasp plan "
                "is committed; use an explicit release before returning to dry-run."
            )
            return
        if status.get("dry_run"):
            return
        try:
            result = self.client.call("mode", {"dry_run": True})
        except Exception as exc:
            self._print(f"could not return the task to dry-run: {exc}")
            return
        if result.get("state") == "ok":
            self._print("task returned to dry-run mode before exit.")
        else:
            self._print(f"could not return the task to dry-run: {result.get('error') or result.get('code')}")

    def run(self) -> int:
        self._print("Panther Pro right-arm grasp CLI. Target frame: base_link; distances in millimetres. Type help.")
        if not self._connect_and_mode():
            return 2
        try:
            while True:
                try:
                    line = input("panther> ")
                except EOFError:
                    if self._busy.is_set():
                        self._print("\nEOF while an action is running; requesting stop")
                        self._direct_call("stop", {}, timeout_s=10.0)
                        self._wait_worker(self.client.timeout_s + 5.0)
                        self._return_to_dry_run_on_exit()
                    else:
                        self._print("\nleaving CLI; no release/home motion is sent by exit")
                        self._return_to_dry_run_on_exit()
                    return 0
                except KeyboardInterrupt:
                    if self._busy.is_set():
                        self._print("\ninterrupt received; requesting stop")
                        try:
                            self._direct_call("stop", {}, timeout_s=10.0)
                        except Exception as exc:
                            self._print(f"stop request failed: {exc}")
                        continue
                    self._print("\nleaving CLI; no release/home motion is sent by exit")
                    self._return_to_dry_run_on_exit()
                    return 130
                line = line.strip()
                if not line:
                    continue
                try:
                    action, args, immediate = parse_command(line)
                except ValueError as exc:
                    self._print(f"ERROR: {exc}")
                    continue
                if action == "help":
                    self._print(HELP_TEXT)
                    continue
                if action == "exit":
                    if self._busy.is_set():
                        self._print("an action is still running; wait for it or use stop before exit")
                        continue
                    self._print(
                        "leaving CLI. No home/release motion command was sent. "
                        "If the right gripper is holding an object it remains latched/closed."
                    )
                    self._return_to_dry_run_on_exit()
                    return 0
                if action == "status":
                    try:
                        self._direct_call("status", {})
                    except Exception as exc:
                        self._print(f"ERROR: {exc}")
                    continue
                if action == "stop":
                    if self._busy.is_set():
                        try:
                            self._direct_call("stop", {}, timeout_s=10.0)
                        except Exception as exc:
                            self._print(f"stop request failed: {exc}")
                    else:
                        try:
                            self._direct_call("stop", {}, timeout_s=10.0)
                        except Exception as exc:
                            self._print(f"ERROR: {exc}")
                    continue
                if self._busy.is_set():
                    self._print(
                        f"busy running {self._pending!r}; type stop to interrupt, status to inspect, "
                        "or wait for the current action to finish"
                    )
                    continue
                self._start_worker(action, args)
        finally:
            # Deliberately do not send release/home or alter the holding latch.
            pass


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Interactive Panther Pro right-arm grasp CLI")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--dry-run", action="store_true", help="plan only; do not drive motors (default)")
    mode.add_argument("--live", action="store_true", help="enable real arm/gripper control after one confirmation")
    parser.add_argument(
        "--confirm-live", action="store_true",
        help="explicitly pre-confirm the single LIVE prompt for supervised scripts",
    )
    parser.add_argument("--json", action="store_true", dest="raw_json", help="print raw JSON results")
    parser.add_argument(
        "--url", default="http://127.0.0.1:15792/mcp",
        help="driver MCP URL (default: %(default)s)",
    )
    parser.add_argument("--timeout", type=float, default=300.0, help="request timeout in seconds")
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_arg_parser().parse_args(argv)
    if args.confirm_live and not args.live:
        print("--confirm-live is only valid with --live", file=sys.stderr)
        return 2
    client = MCPClient(args.url, args.timeout)
    cli = GraspCLI(
        client,
        live=args.live,
        confirm_live=args.confirm_live,
        raw_json=args.raw_json,
    )
    return cli.run()


if __name__ == "__main__":
    raise SystemExit(main())
