"""Q1 SDK walking mode and velocity commands, on the vendor DDS participant."""
import json
import math
import os
import ssl
import sys
import time
import urllib.request
from threading import Event, Lock, Thread
from uuid import uuid4

import rclpy
from aimdk_msgs.msg import CommonState, McActionStatus, McInputAction, McLocomotionVelocity
from aimdk_msgs.srv import GetMcAction, SetMcAction, SetMcInputSource
from mc_action_switcher import McActionSwitcher

SOURCE = "phanthymotus_q1"
WALK = "BIPED_WALK_RUN"
ZERO = (0.0, 0.0, 0.0)


def notify_completion(action_id, status, result):
    endpoint = os.environ.get("AGENT_CORE_URL", "https://localhost:15678").rstrip("/")
    payload = {"action_id": action_id, "tool": "loco", "ts": time.time(),
               "status": status, "result": result}
    req = urllib.request.Request(endpoint + "/api/acp/complete", data=json.dumps(payload).encode(),
                                 headers={"Content-Type": "application/json"})
    # Same-host Core uses a self-signed certificate on its HTTPS listener.
    context = ssl._create_unverified_context() if endpoint.startswith("https://") else None
    try:
        with urllib.request.urlopen(req, timeout=3, context=context):
            pass
    except OSError as exc:
        print(f"[loco] ACP {action_id}: {exc}", file=sys.stderr, flush=True)


class MotionCancelled(Exception):
    """The driver stopped dispatching an active mode transition."""


class MotionController:
    def __init__(self):
        self.node = rclpy.create_node("primebot_q1_loco", start_parameter_services=False)
        self.routes = McActionSwitcher(None)
        self.set_mode = self.node.create_client(SetMcAction, "/aimdk_5Fmsgs/srv/SetMcAction")
        self.mode = self.node.create_client(GetMcAction, "/aimdk_5Fmsgs/srv/GetMcAction")
        self.source = self.node.create_client(SetMcInputSource, "/aimdk_5Fmsgs/srv/SetMcInputSource")
        self.publisher = self.node.create_publisher(McLocomotionVelocity, "/aima/mc/locomotion/velocity", 10)
        self.lock = Lock()
        self.cancel = Event()
        self.worker = None
        self.enabled = True
        self.cleanup_source = True
        self.state = {"state": "idle", "busy": False}

    def handle(self, action, args):
        with self.lock:
            if action == "info":
                return dict(self.state)
            if action == "start":
                self.enabled = True
                return {"state": "ready"}
            if action == "stop":
                self.enabled = False
                if self.state["busy"]:
                    self.cancel.set()
                    self.state = {"state": "stopping", "busy": True}
                return {"state": "idle"}
            if action == "stop_move":
                if self.state["state"] in ("preparing", "publishing"):
                    self.cancel.set()
                    self.state = {"state": "stopping", "busy": True}
                return dict(self.state)
            if not self.enabled:
                return {"error": "移动卡已停用", "state": "idle"}
            if self.state["busy"]:
                return {"error": "上一条指令仍在执行", **self.state}
            self.cancel.clear()
            self.state = {"state": "switching" if action == "enter_walk" else "preparing", "busy": True}
            action_id = f"q1_{action}_{uuid4().hex}"
            self.worker = Thread(target=self.run, args=(action_id, action, args), daemon=True)
            try:
                self.worker.start()
            except RuntimeError as exc:
                self.worker = None
                self.state = {"state": "failed", "busy": False, "message": str(exc)}
                return {"error": str(exc), **self.state}
            return {**self.state, "action_id": action_id}

    def run(self, action_id, action, args):
        try:
            if action == "enter_walk":
                self.enter_walk()
                state = "ready"
            else:
                self.move(args)
                state = "completed"
            outcome = {"state": state, "busy": False}
        except MotionCancelled:
            outcome = {"state": "stopped", "busy": False}
        except Exception as exc:
            outcome = {"state": "failed", "busy": False, "message": str(exc)}
        with self.lock:
            if self.cancel.is_set() and outcome["state"] != "failed":
                outcome["state"] = "stopped"
            self.state = outcome
        status = {"stopped": "cancelled", "failed": "error"}.get(outcome["state"], "completed")
        notify_completion(action_id, status, {"action": action, **outcome})

    def call(self, client, request):
        if not client.wait_for_service(timeout_sec=1):
            raise RuntimeError(f"服务不可用：{client.srv_name}")
        header = request.header if isinstance(request, SetMcAction.Request) else request.request.header
        header.stamp = self.node.get_clock().now().to_msg()
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=2)
        if not future.done():
            client.remove_pending_request(future)
            raise RuntimeError(f"服务超时：{client.srv_name}")
        return future.result()

    def read_mode(self):
        response = self.call(self.mode, GetMcAction.Request())
        if response.header.code:
            raise RuntimeError(f"GetMcAction 返回 {response.header.code}")
        return response.info

    def wait_for_mode(self, expected, deadline):
        # The Q1 may advance itself from the ground transition directly to WALK.
        while not self.cancel.is_set():
            info = self.read_mode()
            if info.status.value == McActionStatus.RUNNING and info.action_desc in (expected, WALK):
                return info
            if time.monotonic() >= deadline:
                raise RuntimeError(f"等待 {expected} 超时（当前 {info.action_desc}，状态 {info.status.value}）")
            self.cancel.wait(0.2)
        raise MotionCancelled()

    def enter_walk(self):
        deadline = time.monotonic() + 30
        initial = self.read_mode()
        current = self.wait_for_mode(initial.action_desc, deadline)
        if current.action_desc == WALK:
            return
        route = self.routes._plan_path(current.action_desc, WALK)
        if not route:
            raise RuntimeError(f"启元 SDK 未提供从 {current.action_desc} 进入 {WALK} 的路径")
        for step in route:
            if self.cancel.is_set():
                raise MotionCancelled()
            if time.monotonic() >= deadline:
                raise RuntimeError("行走模式切换超时")
            req = SetMcAction.Request()
            req.source = SOURCE
            req.command.action_desc = step.command
            response = self.call(self.set_mode, req).response
            if response.header.code or response.state.value != CommonState.SUCCESS:
                # A native transition can reach the goal while this RPC is in flight.
                try:
                    self.wait_for_mode(WALK, min(deadline, time.monotonic() + 2))
                except RuntimeError as exc:
                    raise RuntimeError(f"SetMcAction({step.command}) 返回 code={response.header.code}, "
                                       f"state={response.state.value}, reason={response.state.reason}；{exc}") from exc
                return
            current = self.wait_for_mode(step.expected_action, deadline)
            if current.action_desc == WALK:
                return

    def require_walking(self):
        info = self.read_mode()
        if info.action_desc != WALK or info.status.value != McActionStatus.RUNNING:
            raise RuntimeError(f"请先进入行走模式（当前 {info.action_desc}，状态 {info.status.value}）")

    def input_source(self, action, missing_ok=False):
        req = SetMcInputSource.Request()
        req.action.value = action
        req.input_source.name = SOURCE
        if action == McInputAction.INPUTACTION_ADD:
            req.input_source.priority = 60
            req.input_source.timeout = 1000
        response = self.call(self.source, req).response
        if not missing_ok and (response.header.code or response.state.value not in (CommonState.UNKNOWN, CommonState.SUCCESS)):
            raise RuntimeError(f"SetMcInputSource({action}) 返回 code={response.header.code}, state={response.state.value}")

    def publish(self, velocity):
        msg = McLocomotionVelocity()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.source = SOURCE
        msg.forward_velocity, msg.lateral_velocity, msg.angular_velocity = velocity
        self.publisher.publish(msg)

    def move(self, args):
        self.require_walking()
        if self.cancel.is_set():
            return
        if not self.publisher.get_subscription_count():
            raise RuntimeError("行走速度话题没有订阅者")
        # A stopped driver may have left its source registered on the controller.
        if self.cleanup_source:
            self.input_source(McInputAction.INPUTACTION_DELETE, missing_ok=True)
        if self.cancel.is_set():
            return
        self.cleanup_source = True
        self.input_source(McInputAction.INPUTACTION_ADD)
        try:
            velocity = (args["vx"], args["vy"], math.radians(args["vyaw"]))
            deadline = time.monotonic() + args["duration"]
            while time.monotonic() < deadline:
                with self.lock:
                    if self.cancel.is_set():
                        break
                    self.publish(velocity)
                    self.state = {"state": "publishing", "busy": True}
                self.cancel.wait(min(0.02, max(0, deadline - time.monotonic())))
        finally:
            try:
                self.publish(ZERO)
            finally:
                self.input_source(McInputAction.INPUTACTION_DELETE)
                self.cleanup_source = False

    def close(self):
        self.cancel.set()
        if self.worker:
            self.worker.join()
        self.node.destroy_node()
