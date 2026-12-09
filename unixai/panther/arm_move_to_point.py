"""Panther staged single-arm move and return with asynchronous ACP completion."""

from contextlib import contextmanager
import json
import math
from pathlib import Path
import select
import subprocess
import threading
import time
from uuid import uuid4

from contracts import LEFT_ARM_JOINTS, RIGHT_ARM_JOINTS, fresh, intersect_joint_limits
from device import _notify_completion


SIDE_JOINTS = {"left": LEFT_ARM_JOINTS, "right": RIGHT_ARM_JOINTS}
ALL_JOINTS = LEFT_ARM_JOINTS + RIGHT_ARM_JOINTS
DESTINATIONS = ("回到上一位置", "回到开机初始位置")


class StoppedUnconfirmed(RuntimeError):
    """Keep motion resources reserved until the hardware state is verified."""


def _finite(value, name):
    if type(value) not in (int, float) or not math.isfinite(value):
        raise ValueError(f"{name} must be a finite number")
    return float(value)


class ArmMovePointPlugin:
    name = "arm_point"

    def __init__(self, device, config):
        self.device = device
        self.cfg = dict(config)
        self._lock = threading.RLock()
        self._worker = None
        self._cancel = threading.Event()
        self._previous = {}
        self._active = None
        self._last_result = None
        self._fault = None
        self._restore = ([], [])

    def get_tool(self):
        lower, upper = self.cfg["workspace_min_m"], self.cfg["workspace_max_m"]
        xyz = {axis: {"type": "number", "minimum": lo, "maximum": hi,
                      "description": f"{axis.upper()}：[{lo:g}, {hi:g}] m，base_link 绝对坐标。"}
               for axis, lo, hi in zip("xyz", lower, upper)}
        return {
            "name": self.name, "type": "actuator", "multiInstance": False,
            "description": "单臂俯抓定位与复位。",
            "inputSchema": {
                "type": "object", "required": ["action"], "additionalProperties": False,
                "properties": {
                    "action": {"type": "string", "enum": ["move", "return", "info"]},
                    "side": {"type": "string", "enum": ["left", "right"], "default": "left"},
                    **xyz,
                    "confirm_motion": {"type": "boolean", "const": True},
                    "return_to": {"type": "string", "enum": list(DESTINATIONS), "default": DESTINATIONS[0]},
                },
                "x-action-params": {
                    "move": {"params": ["side", "x", "y", "z", "confirm_motion"],
                             "description": "后台规划；沿 −Z 俯抓，两指闭合方向沿 X。XYZ 必须在输入范围内，并使某个可行升降高度 h 下存在限位内、净空合格的路径。"},
                    "return": {"params": ["side", "return_to", "confirm_motion"],
                               "description": "恢复上次运动前的手臂及升降，或回到 X 向下垂预设和配置的升降高度。"},
                    "info": {"params": []},
                },
                "x-resource": ["arm_l", "arm_r", "waist"],
                "x-is-dangerous": True,
                "x-completion": {"actions": ["move", "return"], "timeout": 240},
                "x-hooks": {"on_interrupt_motion": {"action": "stop"},
                            "on_interrupt_all": {"action": "stop"}},
            },
        }

    def start(self):
        return None

    def stop(self):
        with self._lock:
            self._cancel.set()
            worker = self._worker
        if worker is not None and worker is not threading.current_thread():
            worker.join(timeout=15)
        return self.info()

    def info(self):
        with self._lock:
            return {
                "state": "stop_unconfirmed" if self._fault else "running" if self._worker else "idle",
                "action_id": self._active,
                "previous_available": {side: side in self._previous for side in SIDE_JOINTS},
                "last_result": self._last_result,
                "fault": self._fault,
                "allow_motion": self.cfg.get("allow_motion") is True,
            }

    def dispatch(self, action, args):
        if action in ("info", "start"):
            return self.info()
        if action in ("stop", "cancel"):
            with self._lock:
                self._cancel.set()
                return {"state": "stopping"} if self._worker else self.info()
        if action not in ("move", "return"):
            raise ValueError(f"unsupported arm_point action: {action}")
        side = args.get("side", "left")
        if side not in SIDE_JOINTS:
            raise ValueError("side must be left or right")
        if args.get("confirm_motion") is not True:
            return {"state": "error", "code": "CONFIRMATION_REQUIRED"}
        if self.cfg.get("allow_motion") is not True:
            raise RuntimeError("staged motion is not enabled")
        if self.cfg["collision"].get("enabled", True) is not True:
            raise RuntimeError("live motion requires collision.enabled: true")
        if action == "move":
            target = [_finite(args.get(axis), axis) for axis in "xyz"]
            if any(not lo <= value <= hi for lo, value, hi in zip(
                    self.cfg["workspace_min_m"], target, self.cfg["workspace_max_m"])):
                raise ValueError("target outside configured XYZ workspace")
        else:
            target = args.get("return_to", DESTINATIONS[0])
            if target not in DESTINATIONS:
                raise ValueError("unknown return destination")
        with self._lock:
            if self._worker or self._fault:
                raise RuntimeError("arm_point resources are busy or stop is unconfirmed")
            if action == "return" and target == DESTINATIONS[0] and side not in self._previous:
                raise RuntimeError("该手臂没有上一位置记录")
            self.device.reserve_arm(self)
            self._cancel.clear()
            self._active = str(args.get("action_id") or f"panther_point_{uuid4().hex}")
            action_id = self._active
            self._worker = threading.Thread(target=self._run, args=(action_id, action, side, target),
                                            daemon=True, name="panther_arm_point")
            try:
                self._worker.start()
            except Exception:
                self.device.release_arm(self)
                self._active = self._worker = None
                raise
            return {"state": "running", "action_id": action_id}

    def _snapshot(self):
        arm, received = self.device._get("joints")
        if arm is None or not fresh(received, .5):
            raise RuntimeError("fresh dual-arm feedback is required")
        all_positions = dict(zip(arm.name, arm.position))
        joints = {name: _finite(all_positions.get(name), name) for name in ALL_JOINTS}
        lifting, stamp = self.device._get("lifting")
        if lifting is None or not fresh(stamp, .5) or not lifting.position:
            raise RuntimeError("fresh lifting feedback is required")
        return joints, _finite(lifting.position[0], "lifting"), stamp

    def _request(self, action, side, target, joints, height):
        names = SIDE_JOINTS[side]
        limits = intersect_joint_limits(names, self.device._model_joint_limits, self.device._joint_limits)
        request = dict(mode=action, side=side, urdf=self.device._model_urdf,
                       measured=joints, collision_joints_rad=joints, lifting_m=height, limits=limits,
                       lifting_limits_m=self.device.coordinated_lifting_limits(),
                       collision=self.cfg["collision"], box_min=self.cfg["workspace_min_m"],
                       box_max=self.cfg["workspace_max_m"], max_step_deg=self.cfg["max_joint_step_deg"],
                       approach_m=self.cfg["approach_m"])
        if action == "move":
            return dict(request, target_position=target)
        if target == DESTINATIONS[0]:
            previous, goal_height = self._previous[side]
            values = [previous[name] for name in names]
            # Treat encoder noise on the recorded pose as feedback, not as a
            # license to submit a target outside the verified joint interval.
            for i, name in enumerate(names):
                lo, hi = limits[name]
                if lo - .001 <= values[i] <= hi + .001:
                    values[i] = min(hi, max(lo, values[i]))
        else:
            lo, hi = request["lifting_limits_m"]
            goal_height = min(hi, max(lo, _finite(self.cfg["home_lifting_m"], "home_lifting_m")))
            values = [math.radians(value) for value in self.cfg["home_joints_deg"][side]]
        return dict(request, target_lifting_m=goal_height, target_joints_rad=values)

    def _command(self):
        return [self.cfg["planner_python"], str(Path(__file__).with_name("arm_staged.py"))]

    def _plan(self, request):
        payload = (json.dumps(request, allow_nan=False) + "\n").encode()
        with subprocess.Popen(self._command(), stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                              stderr=subprocess.PIPE) as proc:
            deadline = time.monotonic() + 35
            try:
                while not self._cancel.is_set() and time.monotonic() < deadline:
                    try:
                        out, err = proc.communicate(payload, timeout=.2)
                        break
                    except subprocess.TimeoutExpired:
                        payload = None
                else:
                    raise RuntimeError("planning cancelled or timed out")
            finally:
                if proc.poll() is None:
                    proc.kill()
            if proc.returncode:
                raise RuntimeError(f"planner failed: {err.decode(errors='replace').strip()}")
        result = json.loads(out)
        if "error" in result:
            raise ValueError(result["error"])
        return result

    @contextmanager
    def _monitor(self, request):
        with subprocess.Popen(self._command(), stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                              stderr=subprocess.DEVNULL) as proc:
            def send(payload):
                proc.stdin.write((json.dumps(payload, allow_nan=False) + "\n").encode())
                proc.stdin.flush()

            def check(joints, lifting):
                send(dict(joints_rad=joints, lifting_m=lifting))
                timeout = 3.0 if not check.ready else .3
                if not select.select([proc.stdout], [], [], timeout)[0]:
                    raise RuntimeError("collision monitor timed out")
                reply = json.loads(proc.stdout.readline())
                if not reply.get("clear"):
                    raise RuntimeError(reply.get("error", "collision check failed"))
                check.ready = True

            check.ready = False
            try:
                send(dict(mode="monitor", urdf=request["urdf"], collision=request["collision"]))
                yield check
            finally:
                if proc.poll() is None:
                    proc.kill()

    def _require_start(self, expected, height, check):
        if self._cancel.is_set():
            raise RuntimeError("motion interrupted")
        self.device._ensure_motion_ready()
        actual, lift, _ = self._snapshot()
        if abs(lift - height) > .003 or any(abs(actual[n] - expected[n]) > .01 for n in ALL_JOINTS):
            raise RuntimeError("hardware no longer matches the planned stage start")
        check(actual, lift)
        return actual

    def _observe(self, check, expected, allowed=(), height=None):
        if self._cancel.is_set():
            raise RuntimeError("motion interrupted")
        joints, lift, stamp = self._snapshot()
        if height is not None and abs(lift - height) > .004:
            raise RuntimeError("lifting moved during an arm stage")
        if any(abs(joints[n] - expected[n]) > .02 for n in ALL_JOINTS if n not in allowed):
            raise RuntimeError("a stationary arm drifted during a staged move")
        check(joints, lift)
        return lift, stamp

    def _wait_lift(self, target, observe, timeout, monitor_speed=False, check_cancel=True):
        deadline = time.monotonic() + timeout
        stable = None
        last_stamp = None
        last_position = None
        while time.monotonic() < deadline:
            if check_cancel and self._cancel.is_set():
                raise RuntimeError("motion interrupted")
            position, stamp = observe()
            if stamp != last_stamp:
                if (monitor_speed and last_stamp is not None and stamp > last_stamp
                        and abs(position - last_position) > .05 * (stamp - last_stamp) + .002):
                    raise RuntimeError("lifting feedback exceeded the SDK rate envelope")
                last_stamp = stamp
                last_position = position
                if abs(position - target) > .003:
                    stable = None
                elif stable is None:
                    stable = stamp
                elif stamp - stable >= .35:
                    return
            time.sleep(.04)
        raise TimeoutError("lifting did not settle at its commanded position")

    def _lift(self, goal, expected, initial, check, record):
        self._require_start(expected, initial, check)
        try:
            self.device.command_reserved_lifting(self, goal)
        except Exception as exc:
            raise StoppedUnconfirmed("lifting command delivery could not be verified") from exc
        record()
        try:
            self._wait_lift(goal, lambda: self._observe(check, expected),
                            abs(goal - initial) / .025 + 10, monitor_speed=True)
        except Exception:
            try:
                _, position, _ = self._snapshot()
                self.device.command_reserved_lifting(self, position)
                self._wait_lift(position, lambda: self._snapshot()[1:], 4, check_cancel=False)
            except Exception as exc:
                raise StoppedUnconfirmed("lifting stop/hold could not be verified") from exc
            raise

    def _arm(self, side, points, expected, height, check, record):
        from action_msgs.msg import GoalStatus
        from builtin_interfaces.msg import Duration
        from control_msgs.action import FollowJointTrajectory
        from trajectory_msgs.msg import JointTrajectoryPoint

        names = SIDE_JOINTS[side]
        self._require_start(expected, height, check)
        controller = f"{side}_arm_joint_trajectory_position_controller"
        forward = "dual_arm_forward_position_controller"
        states = self.device.controller_states(max_cache_age_s=0.0)
        activate = [controller] if states.get(controller) != "active" else []
        deactivate = [forward] if states.get(forward) == "active" else []
        if activate or deactivate:
            # Always hand control back to the forward-position controller,
            # even if it was unexpectedly inactive before this stage.
            self._restore = ([forward], [controller])
            self.device._switch_controllers_exact(activate, deactivate)
        client = self.device._arm_actions[side]
        if not client.wait_for_server(timeout_sec=3):
            raise RuntimeError("arm trajectory action server not available")
        current = self._require_start(expected, height, check)
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(names)
        elapsed = 0.0
        last = [current[n] for n in names]
        for i, point in enumerate([last, *points]):
            # Smooth timing by actual joint travel, at or below 15 deg/s.
            if i:
                elapsed += max(.20, max(abs(a - b) for a, b in zip(last, point)) / math.radians(15))
            ns = round(elapsed * 1e9)
            goal.trajectory.points.append(JointTrajectoryPoint(
                positions=list(point), time_from_start=Duration(sec=ns // 10**9, nanosec=ns % 10**9)))
            last = point
        if self._cancel.is_set():
            raise RuntimeError("motion interrupted")
        try:
            handle = self.device._wait_future(client.send_goal_async(goal), 5)
        except Exception as exc:
            raise StoppedUnconfirmed("arm goal acceptance could not be verified") from exc
        if not handle.accepted:
            raise RuntimeError("arm trajectory rejected")
        record()
        result = handle.get_result_async()
        deadline = time.monotonic() + elapsed + 12
        try:
            while not result.done():
                self._observe(check, expected, names, height)
                if time.monotonic() >= deadline:
                    raise TimeoutError("arm trajectory timed out")
                self._cancel.wait(.04)
            reply = self.device._wait_future(result, 1.)
            if reply.status != GoalStatus.STATUS_SUCCEEDED or reply.result.error_code != 0:
                if reply.status not in (GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_CANCELED, GoalStatus.STATUS_ABORTED):
                    raise StoppedUnconfirmed("arm result was not terminal")
                raise RuntimeError(f"arm trajectory failed: {reply.result.error_string}")
            self._observe(check, expected, names, height)
        except Exception:
            try:
                if not result.done():
                    handle.cancel_goal_async()
                reply = self.device._wait_future(result, 5.)
                if reply.status not in (GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_CANCELED, GoalStatus.STATUS_ABORTED):
                    raise RuntimeError("non-terminal arm action")
            except Exception as exc:
                raise StoppedUnconfirmed("arm stop could not be verified") from exc
            raise

    def _restore_arm(self):
        activate, deactivate = self._restore
        if activate or deactivate:
            states = self.device.controller_states(max_cache_age_s=0.0)
            self.device._switch_controllers_exact(
                [name for name in activate if states.get(name) != "active"],
                [name for name in deactivate if states.get(name) == "active"])
            states = self.device.controller_states(max_cache_age_s=0.0)
            if any(states.get(name) != "active" for name in activate) or any(
                    states.get(name) != "inactive" for name in deactivate):
                raise RuntimeError("original arm controllers were not restored")
            self._restore = ([], [])

    def _run(self, action_id, action, side, target):
        result = {"ok": False, "side": side, "target": target}
        status = "error"
        fault = None
        try:
            self.device._ensure_motion_ready()
            start, height, _ = self._snapshot()
            self._wait_lift(height, lambda: self._snapshot()[1:], 2)
            request = self._request(action, side, target, start, height)
            plan = self._plan(request)
            remembered = False

            def record():
                nonlocal remembered
                if action == "move" and not remembered:
                    with self._lock:
                        self._previous[side] = (start, height)
                    remembered = True

            expected, lift = start.copy(), height
            with self._monitor(request) as check:
                for stage in plan["stages"]:
                    if stage["type"] == "lift":
                        self._lift(stage["lifting_m"], expected, lift, check, record)
                        lift = stage["lifting_m"]
                    else:
                        points = stage["positions_rad"]
                        self._arm(side, points, expected, lift, check, record)
                        expected.update(zip(SIDE_JOINTS[side], points[-1]))
                self._require_start(expected, lift, check)
            result.update(ok=True, stages=[s["type"] for s in plan["stages"]], lifting_m=lift)
            status = "completed"
        except StoppedUnconfirmed as exc:
            fault = str(exc)
        except Exception as exc:
            result["error"] = str(exc)
            status = "cancelled" if self._cancel.is_set() else "error"
        finally:
            if fault is None:
                try:
                    self._restore_arm()
                except Exception as exc:
                    fault = f"controller handoff unconfirmed: {exc}"
            if fault:
                result.update(ok=False, error=fault, stop_confirmed=False)
                status = "error"
            with self._lock:
                if fault is None:
                    self.device.release_arm(self)
                self._fault = fault
                self._worker = self._active = None
                self._last_result = result
            _notify_completion(action_id, status, result, self.name)
