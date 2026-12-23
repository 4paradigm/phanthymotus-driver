"""A3 offline pick/place card. No ROS, SDK or motor publisher is imported here."""
from copy import deepcopy
import hashlib
import json
import threading
import time
import zlib
from uuid import uuid4

from common.vendor_runtime import action_schema, tool
from .planning import build_preview, select_target

PHASES = ("approaching", "closing", "lifting", "verifying_grasp", "transferring",
          "placing", "releasing", "verifying_place", "retreating")


class ReplayBackend:
    """Cancellable timing surrogate, NOT a controller or physical verifier."""
    def step(self, phase, plan, cancel):
        if cancel.wait(.05):
            return False
        return True


class PickPlacePlugin:
    PREFIX = "vision_pick_and_drop"

    def __init__(self, config=None, *, nodes=None, clock=time.time, backend=None,
                 arm_control=None, hand_control=None, mode_control=None):
        self.nodes = nodes  # Reuse bundle context; offline actions never invoke publishers.
        self.config = dict(config or {})
        self.clock = clock
        self.backend = backend or ReplayBackend()
        self.arm_control = arm_control
        self.hand_control = hand_control
        self.mode_control = mode_control
        self.lock = threading.RLock()
        self.startup_id = uuid4().hex
        self.plan = None
        self.task = None
        self.requests = {}
        self.cancel_event = threading.Event()
        self.worker = None
        self.closed = False
        self.offline_session = None
        self.observation_history = None
        self.visual_servo = None
        self.joint_history = None
        self.servo_composed = None
        self.live_arm_servo = None
        self.arm_test = None
        self.target_config = None
        self.vision_config = {}
        from .canvas_vision import CanvasVision
        self.canvas_vision = CanvasVision(self)

    def get_tool(self):
        actions = {
            "start": ([], "Subscribe to the connected RGB, depth and VOP streams"),
            "stop": ([], "Stop observation subscriptions and owned execution"),
            "info": ([], "Report actual connected visual streams and target configuration"),
            "config": ([], "Apply webpage target and visual input configuration"),
            "offline": (["operation"], "Recommended checked offline flow: prepare/step/status/cancel/reset; virtual time only"),
            "arm_test_preview": ([], "Read-only current pose or optional arm-joint delta preview; no commands"),
            "arm_test_hold": (["confirm"], "Supervised 200 ms current-pose send; physical motion interface"),
            "arm_test_move": (["confirm", "test_joint", "delta_rad"], "Supervised bounded arm joint increment, max 0.1 rad"),
            "arm_test_smooth": (["confirm", "test_joint", "delta_rad"], "Single joint target through arm_control with feedback check; hardware action"),
            "arm_test_status": ([], "Read empty-hand test receipt; not physical completion"),
            "arm_test_stop": ([], "Stop the stream owned by this card"),
            "arm_test_reset": ([], "Reset stopped test state without motion"),
            "servo_live_prepare": (["confirm"], "Prepare config-gated supervised right-arm approach"),
            "servo_live_step": (["confirm"], "Send one bounded checked arm target; physical motion"),
            "servo_live_status": ([], "Read real arm adapter status"),
            "servo_live_cancel": ([], "Stop the owned arm_control stream"),
            "configure_target": (["target_label"], "Configure the target category and optional target identifier"),
            "target_info": ([], "Read the configured target category and visual dependencies"),
            "inspect": ([], "Offline capability and startup identifier; no motion"),
            "stream_frame": (["frame"], "Store a timestamped chest RGB or depth frame; no motion"),
            "stream_observe": (["vop", "provenance", "profile", "place_id"],
                               "Match VOP image_stamp to buffered RGB-D and return visual feedback"),
            "stream_status": ([], "Read current visual feedback and buffer sizes"),
            "stream_reset": ([], "Clear visual feedback and historical frames"),
            "stream_joint": (["joint_group"], "Store raw timestamped joint group for observation association"),
            "stream_joint_match": ([], "Associate joint states to latest visual feedback; no motion"),
            "servo_composed_prepare": ([], "Prepare offline card integration using simulated controls"),
            "servo_composed_step": ([], "Advance offline approach, grasp, lift and verification"),
            "servo_composed_status": ([], "Read offline composed execution state"),
            "servo_composed_cancel": ([], "Cancel offline composed execution"),
            "servo_prepare": ([], "Initialize offline servo from checked replay scene"),
            "servo_step": ([], "Consume fresh visual feedback at up to 5 Hz; virtual approach only"),
            "servo_status": ([], "Read virtual servo state"),
            "servo_cancel": ([], "Cancel virtual servo"),
            "preview": (["observation", "profile", "place_id"],
                        "Replay registered RGB-D geometry; no IK or collision guarantee"),
            "preview_cached": (["vop", "provenance", "profile", "place_id"],
                               "Read existing A3 camera cache using recorded capture provenance; no camera start"),
            "check_motion": (["plan_id", "joint_state", "scene", "side", "root_frame", "tip_link"],
                             "Offline A3 IK and sampled proxy checks; hardware remains unavailable"),
            "normalize_joints": (["joint_snapshot"], "Normalize recorded raw A3 JointState groups to merged O10 URDF radians"),
            "simulate": (["plan_id", "request_id", "startup_id"],
                         "Explicit offline lifecycle simulation; poll status; no ACP physical completion"),
            "execute": (["trajectory_id", "confirm"],
                        "Supervised soft-object execution composed from existing A3 cards"),
            "status": ([], "Latest simulation or supervised execution result"),
            "cancel": ([], "Cancel simulation or stop subsequent composed card calls"),
            "reset_simulation": ([], "Clear a finished simulated holding state; no physical release"),
        }
        properties = {k: {"type": "string", "minLength": 1}
                      for k in ("target_id", "target_label", "place_id", "plan_id", "request_id", "startup_id", "trajectory_id")}
        properties["target_label"].update(title="待抓取目标类别", description="输入 VOP 输出中的类别名称，例如 cup")
        properties["target_id"].update(title="目标标识（可选）", description="用于同类目标消歧；没有稳定标识时留空")
        properties["input_topic"] = {"type": "string"}
        properties["input_topics"] = {"type": "array", "items": {"type": "string"}}
        properties["profile_json"] = {"type": "string", "title": "抓取标定与场景配置 JSON"}
        properties["provenance_json"] = {"type": "string", "title": "RGB-D 配准来源 JSON"}
        for key, title in (("vop_topic", "VOP 结果话题"), ("chest_front_d457_rgb_topic", "RGB 话题"), ("chest_front_d457_depth_topic", "深度话题")):
            properties[key] = {"type": "string", "title": title}
        properties["test_duration_ms"] = {"type": "integer", "minimum": 100, "maximum": 1000, "default": 200}
        properties["test_joint"] = {"type": "string", "enum": [side + "_" + name + "_joint" for side in ("left", "right") for name in (
            "shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow", "wrist_roll", "wrist_pitch", "wrist_yaw")]}
        properties["delta_rad"] = {"type": "number", "minimum": -.1, "maximum": .1}
        properties["confirm"] = {"type": "string", "enum": ["SOFT_OBJECT_SUPERVISED"],
                                 "description": "现场监护、软轻物体、急停可用的显式确认"}
        properties.update(operation={"type": "string", "enum": ["prepare", "step", "status", "cancel", "reset"]}, sample_id={"type": "string"}, ticks={"type": "integer", "minimum": 1, "maximum": 100, "default": 1})
        properties.update(observation={"type": "object"}, profile={"type": "object"})
        properties["joint_group"] = {"type": "object", "description": "name and group (raw JointState with explicit units)"}
        properties["frame"] = {"type": "object", "description": "stream, captured_at_s (Unix seconds), data_base64"}
        properties.update(vop={"type": "object"}, provenance={"type": "object"},
                          joint_snapshot={"type": "object"},
                          joint_state={"type": "object"}, scene={"type": "object"},
                          side={"type": "string", "enum": ["left", "right"],
                                "description": "Arm for planning; offline prepare defaults to right"},
                          root_frame={"type": "string"}, tip_link={"type": "string"},
                          backend={"type": "string", "enum": ["numpy_reference", "common"], "default": "numpy_reference"})
        schema = action_schema(actions, properties)
        for action in ("arm_test_hold", "arm_test_move", "arm_test_smooth"):
            schema["x-action-params"][action]["params"].append("test_duration_ms")
        schema["x-action-params"]["arm_test_preview"]["params"] += ["test_joint", "delta_rad", "test_duration_ms"]
        schema["x-action-params"]["configure_target"]["params"].append("target_id")
        schema["x-action-params"]["stream_observe"]["params"] += ["target_label", "target_id"]
        for preview_action in ("preview", "preview_cached"):
            schema["x-action-params"][preview_action]["params"] += ["target_id", "target_label"]
        schema["x-action-params"]["offline"].update(
            params=["operation", "sample_id", "side", "ticks", "target_label", "target_id"], required=["operation"],
        )
        config_fields = ["target_label", "target_id", "place_id", "profile_json", "provenance_json",
                         "vop_topic", "chest_front_d457_rgb_topic", "chest_front_d457_depth_topic"]
        schema["x-action-params"]["config"]["params"] = config_fields
        schema["x-action-params"]["start"]["params"] = ["input_topic", "input_topics"]
        schema["x-resource"] = ["arm_l", "arm_r", "hand_l", "hand_r"]
        schema["allOf"] = [{"if": {"properties": {"action": {"const": action}},
                                    "required": ["action"]}, "then": {"required": fields}}
                           for action, (fields, _) in actions.items() if fields]
        definition = tool(self.PREFIX, "actuator",
                    "A3 抓取。视觉依赖 RGB、配准深度及 VOP 识别结果；执行时调用 arm_control 与 hand_control。使用 configure_target 设置类别，通过 target_info 读取。",
                    schema, topic_in=[
                        {"format": "data/json", "desc": "VOP 目标检测结果", "port_id": "vop"},
                        {"format": "image/jpeg", "desc": "RGB 源图像", "port_id": "rgb"},
                        {"format": "image/depth-zlib", "desc": "深度源图像", "port_id": "depth"}])
        definition["configSchema"] = {"type": "object", "properties": {
            key: {**deepcopy(properties[key]), "scope": "instance"} for key in config_fields}}
        return definition

    def start(self):
        with self.lock:
            if not self.closed:
                return
            self.closed = False
            self.live_arm_servo = None
            self.startup_id = uuid4().hex
            self.plan = self.task = self.worker = self.offline_session = None
            self.observation_history = None
            self.visual_servo = None
            self.joint_history = None
            self.servo_composed = None
            self.requests.clear()
            self.cancel_event = threading.Event()

    def stop(self):
        with self.lock:
            self.closed = True
            self.canvas_vision.close()
            if self.arm_test is not None:
                self.arm_test.stop()
            if self.live_arm_servo is not None:
                self.live_arm_servo.cancel()
            if self.servo_composed is not None:
                self.servo_composed.cancel()
            if self.visual_servo is not None:
                self.visual_servo.cancel()
            self.cancel_event.set()
            if self.observation_history is not None:
                self.observation_history.clear()
            if self.joint_history is not None:
                self.joint_history.clear()
            if self.task and self.task["state"] in ("simulating", "executing"):
                self.task["control_state"] = "stopping"
            if self.offline_session:
                self.offline_session.operate({"operation": "cancel"})

    def _status(self):
        return deepcopy(self.task or {"state": "idle", "verification_level": "offline_only"})

    def dispatch(self, action, args):
        # Mark cancellation before waiting for the bundle lock / in-flight RPC.
        if action in ("stop", "cancel", "arm_test_stop", "servo_live_cancel"):
            if self.arm_test is not None:
                self.arm_test.request_stop()
            if self.live_arm_servo is not None:
                self.live_arm_servo.cancel_event.set()
        try:
            return self._dispatch(action, args)
        except (ValueError, KeyError, TypeError, OverflowError, zlib.error) as error:
            return {"ok": False, "code": "INVALID_INPUT", "error": str(error)}

    def _dispatch(self, action, args):
        with self.lock:
            if action == "config":
                if self.task and self.task.get("state") in ("executing", "simulating"):
                    return {"ok": False, "code": "BUSY"}
                candidate = deepcopy(self.vision_config)
                for key in ("place_id", "vop_topic", "chest_front_d457_rgb_topic", "chest_front_d457_depth_topic"):
                    if key in args:
                        if not isinstance(args[key], str):
                            raise ValueError(key + " must be a string")
                        candidate[key] = args[key].strip()
                for key in ("profile", "provenance"):
                    if key + "_json" in args:
                        value = json.loads(args[key + "_json"])
                        if not isinstance(value, dict):
                            raise ValueError(key + " must be a JSON object")
                        candidate[key] = value
                if "target_label" in args:
                    result = self._dispatch("configure_target", {
                        "target_label": args["target_label"], "target_id": args.get("target_id") or None})
                    if not result.get("ok"):
                        return result
                self.vision_config = candidate
                if self.observation_history:
                    self.observation_history.clear()
                return {"ok": True, **self.canvas_vision.status()}
            if action == "start":
                self.start()
                return self.canvas_vision.start(args)
            if action == "info":
                return {**self._dispatch("inspect", {}), **self.canvas_vision.status(),
                        "state": "stopped" if self.closed else self.canvas_vision.status()["state"]}
            if action == "stop":
                self.stop()
                return {"state": "idle"}
            if action.startswith("arm_test_"):
                if self.closed:
                    return {"ok": False, "code": "PLUGIN_STOPPED"}
                if self.arm_test is None:
                    from .arm_test import ArmCardProbe
                    self.arm_test = ArmCardProbe(self.arm_control, lambda: self._joint_feedback("arm_state"),
                                                 self.config, self.clock)
                if action == "arm_test_preview":
                    return self.arm_test.preview(args.get("test_joint"), args.get("delta_rad", 0.), args.get("test_duration_ms", 200))
                if action == "arm_test_stop":
                    return self.arm_test.stop()
                if action == "arm_test_status":
                    return self.arm_test.status()
                if action == "arm_test_reset":
                    if self.arm_test.owned:
                        return {"ok": False, "code": "STOP_REQUIRED"}
                    self.arm_test.cancelled.clear()
                    self.arm_test.smooth_output = None
                    self.arm_test.result.update(ok=True, state="idle", code=None)
                    return self.arm_test.status()
                if action not in ("arm_test_hold", "arm_test_move", "arm_test_smooth"):
                    raise ValueError("unknown arm test action")
                if (self.live_arm_servo is not None and self.live_arm_servo.state in ("ready", "tracking")) or (self.task and self.task["state"] in ("executing", "simulating")):
                    return {"ok": False, "code": "BUSY"}
                transport = None
                if action == "arm_test_smooth":
                    if self.arm_control is None:
                        return {"ok": False, "code": "HARDWARE_DEPENDENCIES_UNAVAILABLE"}
                    from .smooth_arm import StagedArmOutput
                    self.arm_test.smooth_output = StagedArmOutput(
                        self.arm_control, self.arm_test.current,
                        cancelled=self.arm_test.cancelled)
                    transport = self.arm_test.smooth_output
                    action = "arm_test_move"
                return self.arm_test.run(action, args.get("confirm"), args.get("test_joint"), args.get("delta_rad", 0.), args.get("test_duration_ms", 200), transport=transport)
            if self.arm_test is not None and self.arm_test.owned and action not in (
                    "cancel", "inspect", "info", "status", "stream_frame", "stream_observe", "stream_status", "stream_joint"):
                return {"ok": False, "code": "ARM_TEST_STOP_REQUIRED"}
            if (self.live_arm_servo is not None and self.live_arm_servo.state in ("ready", "tracking")
                    and action not in ("servo_live_step", "servo_live_status", "servo_live_cancel", "cancel",
                                       "inspect", "info", "status", "stream_frame", "stream_observe", "stream_status",
                                       "stream_joint", "stream_joint_match")):
                return {"ok": False, "code": "LIVE_SESSION_ACTIVE"}
            if action in ("servo_live_prepare", "servo_live_step", "servo_live_status", "servo_live_cancel"):
                if self.closed:
                    return {"ok": False, "code": "PLUGIN_STOPPED"}
                if action in ("servo_live_prepare", "servo_live_step"):
                    if self.config.get("hardware_execution_enabled") is not True or self.config.get("visual_servo_execution_enabled") is not True:
                        return {"ok": False, "code": "HARDWARE_EXECUTION_DISABLED"}
                    if args.get("confirm") != "SOFT_OBJECT_SUPERVISED":
                        return {"ok": False, "code": "SUPERVISION_CONFIRMATION_REQUIRED"}
                    if (self.task and self.task["state"] in ("executing", "simulating")) or (self.offline_session and self.offline_session.active):
                        return {"ok": False, "code": "BUSY"}
                if action == "servo_live_prepare":
                    if self.live_arm_servo is not None:
                        return {"ok": False, "code": "LIVE_SESSION_EXISTS"}
                    if self.offline_session is None or self.offline_session.plan is None or self.joint_history is None:
                        return {"ok": False, "code": "PLAN_AND_JOINT_HISTORY_REQUIRED"}
                    from .live_arm_servo import LiveArmServo
                    session = self.offline_session
                    measured = self.joint_history.latest(session.runner.model)
                    if measured is None or self.clock() - measured["captured_at_s"] > .2:
                        return {"ok": False, "code": "JOINT_FEEDBACK_STALE"}
                    if session.runner.checker.check(measured["joint_state"]):
                        return {"ok": False, "code": "INITIAL_COLLISION"}
                    self.live_arm_servo = LiveArmServo(session.runner.model, session.runner.checker,
                        measured["joint_state"], self.arm_control, self.mode_control,
                        lambda: self.joint_history.latest(session.runner.model), self.clock, self.config)
                if self.live_arm_servo is None:
                    return {"ok": False, "code": "SERVO_PREPARE_REQUIRED"}
                if action == "servo_live_cancel":
                    return self.live_arm_servo.cancel()
                if action == "servo_live_step":
                    feedback = self.observation_history.status()["latest_feedback"] if self.observation_history else None
                    if feedback and self.joint_history.match(feedback["image_stamp"], self.live_arm_servo.model) is None:
                        feedback = None
                    return self.live_arm_servo.step(feedback)
                return self.live_arm_servo.status()
            if action in ("servo_composed_prepare", "servo_composed_step", "servo_composed_status", "servo_composed_cancel"):
                if self.closed:
                    return {"ok": False, "code": "PLUGIN_STOPPED"}
                if action == "servo_composed_prepare":
                    if self.offline_session is None or self.offline_session.plan is None:
                        return {"ok": False, "code": "OFFLINE_PREPARE_REQUIRED"}
                    from .servo_composed import ServoCardSession
                    session = self.offline_session
                    self.servo_composed = ServoCardSession.offline(session.runner.model, session.runner.checker,
                                                                  session.plan["start"], self.clock)
                if self.servo_composed is None:
                    return {"ok": False, "code": "SERVO_PREPARE_REQUIRED"}
                if action == "servo_composed_cancel":
                    return self.servo_composed.cancel()
                if action == "servo_composed_step":
                    feedback = self.observation_history.status()["latest_feedback"] if self.observation_history else None
                    if feedback and self.joint_history is not None and self.joint_history.match(
                            feedback["image_stamp"], self.servo_composed.model) is None:
                        feedback = None
                    return self.servo_composed.step(feedback)
                return self.servo_composed.snapshot()
            if action in ("stream_joint", "stream_joint_match"):
                if self.closed:
                    return {"ok": False, "code": "PLUGIN_STOPPED"}
                if self.joint_history is None:
                    from .joint_history import JointHistory
                    self.joint_history = JointHistory(self.clock)
                if action == "stream_joint":
                    packet = args["joint_group"]
                    self.joint_history.push(packet["name"], packet["group"])
                    return {"ok": True, "hardware_commands_sent": 0}
                feedback = self.observation_history.status()["latest_feedback"] if self.observation_history else None
                if not feedback:
                    return {"ok": False, "code": "VISUAL_FEEDBACK_MISSING", "hardware_commands_sent": 0}
                from .model import A3Model
                model = self.visual_servo.model if self.visual_servo else A3Model()
                match = self.joint_history.match(feedback["image_stamp"], model)
                if match is None:
                    return {"ok": False, "code": "JOINT_FRAME_NOT_FOUND", "hardware_commands_sent": 0}
                return {"ok": True, **match, "hardware_commands_sent": 0}
            if action in ("servo_prepare", "servo_step", "servo_status", "servo_cancel"):
                if self.closed:
                    return {"ok": False, "code": "PLUGIN_STOPPED"}
                if action == "servo_prepare":
                    if (self.task and self.task["state"] in ("executing", "simulating")) or (self.offline_session and self.offline_session.active):
                        return {"ok": False, "code": "BUSY"}
                    if self.offline_session is None or self.offline_session.plan is None:
                        return {"ok": False, "code": "OFFLINE_PREPARE_REQUIRED"}
                    from .visual_servo import VisualServo
                    session = self.offline_session
                    self.visual_servo = VisualServo(session.runner.model, session.runner.checker,
                                                     session.plan["start"], self.clock)
                if self.visual_servo is None:
                    return {"ok": False, "code": "SERVO_PREPARE_REQUIRED"}
                if action == "servo_cancel":
                    return self.visual_servo.cancel()
                if action == "servo_step":
                    if (self.task and self.task["state"] in ("executing", "simulating")) or (self.offline_session and self.offline_session.active):
                        return {"ok": False, "code": "BUSY"}
                    feedback = self.observation_history.status()["latest_feedback"] if self.observation_history else None
                    # When measured data is supplied, require association before advancing.
                    # It is diagnostic only: the virtual plant owns its simulated joints.
                    matched = None
                    if feedback and self.joint_history is not None:
                        matched = self.joint_history.match(feedback["image_stamp"], self.visual_servo.model)
                        if matched is None:
                            result = self.visual_servo.step(None)
                            return {**result, "joint_association": "missing", "code": "JOINT_FRAME_NOT_FOUND"}
                    result = self.visual_servo.step(feedback)
                    if matched:
                        result["joint_association"] = {"image_stamp": matched["image_stamp"],
                                                       "max_image_skew_ms": matched["max_image_skew_ms"],
                                                       "group_capture_times": matched["group_capture_times"]}
                    return result
                return self.visual_servo.status()
            if action == "configure_target":
                label = args.get("target_label")
                target_id = args.get("target_id")
                if not isinstance(label, str) or not label.strip():
                    return {"ok": False, "code": "TARGET_LABEL_REQUIRED"}
                if target_id is not None and (not isinstance(target_id, str) or not target_id.strip()):
                    return {"ok": False, "code": "INVALID_TARGET_ID"}
                if (self.task and self.task.get("state") in ("executing", "simulating")) or (self.live_arm_servo and self.live_arm_servo.state in ("ready", "tracking")):
                    return {"ok": False, "code": "BUSY"}
                self.target_config = {"target_label": label.strip(), "target_id": target_id.strip() if target_id else None}
                if self.observation_history:
                    self.observation_history.clear()
                return {"ok": True, **self.target_config, "hardware_commands_sent": 0}
            if action == "target_info":
                return {"ok": True, "target": deepcopy(self.target_config),
                        "visual_inputs": ["RGB", "registered depth", "VOP detections"],
                        "camera_subscription": bool(self.canvas_vision.subscriptions), "hardware_commands_sent": 0}
            if action in ("stream_frame", "stream_observe", "stream_status", "stream_reset"):
                if self.closed:
                    return {"ok": False, "code": "PLUGIN_STOPPED"}
                if self.observation_history is None:
                    from .streaming import ObservationHistory
                    self.observation_history = ObservationHistory(self.clock)
                history = self.observation_history
                if action == "stream_frame":
                    return history.push_encoded(args["frame"])
                if action == "stream_observe":
                    target = self.target_config or {}
                    label = args.get("target_label") or target.get("target_label")
                    if not label:
                        return {"ok": False, "code": "TARGET_LABEL_REQUIRED", "hardware_commands_sent": 0}
                    target_id = args.get("target_id") if args.get("target_label") else args.get("target_id", target.get("target_id"))
                    return history.observe(args["vop"], args["provenance"], args["profile"],
                                           label, args["place_id"], target_id)
                if action == "stream_reset":
                    history.clear()
                    if self.joint_history is not None:
                        self.joint_history.clear()
                return history.status()
            if action == "offline":
                operation = args.get("operation")
                if operation == "prepare":
                    self.visual_servo = None
                    self.servo_composed = None
                if operation in ("prepare", "step"):
                    if self.closed:
                        return {"ok": False, "code": "PLUGIN_STOPPED"}
                    if self.task and (self.task["state"] in ("simulating", "executing")
                                      or self.task["control_state"] == "simulated_holding"):
                        return {"ok": False, "code": "BUSY"}
                try:
                    if self.offline_session is None:
                        from .offline_session import OfflineSession
                        self.offline_session = OfflineSession(self.config.get("sample_root"))
                    return self.offline_session.operate(args)
                except ImportError as error:
                    return {"ok": False, "code": "CHECK_BACKEND_UNAVAILABLE", "error": str(error)}
                except (OSError, RuntimeError) as error:
                    return {"ok": False, "code": "OFFLINE_INPUT_UNAVAILABLE", "error": str(error)}
            if action in ("inspect", "info"):
                dependencies = all((self.arm_control, self.hand_control, self.mode_control, self.nodes))
                profiles = all(isinstance(self.config.get(key), list) and len(self.config[key]) == 10
                               for key in ("right_hand_open_profile", "right_hand_soft_close_profile"))
                enabled = bool(self.config.get("hardware_execution_enabled", False))
                return {"ok": True, "state": "stopped" if self.closed else "ready", "startup_id": self.startup_id,
                        "hardware_execution_enabled": enabled, "hardware_dependencies_ready": dependencies,
                        "hand_profiles_configured": profiles, "camera_subscription": bool(self.canvas_vision.subscriptions),
                        "mode": "offline_and_supervised_composition", "recommended_entry": "offline",
                        "plan_ready": self.plan is not None,
                        "closed": self.closed}
            if action == "status":
                return self._status()
            if action == "cancel":
                if self.arm_test is not None:
                    self.arm_test.stop()
                if self.live_arm_servo is not None:
                    self.live_arm_servo.cancel()
                if self.servo_composed is not None:
                    self.servo_composed.cancel()
                if self.visual_servo is not None:
                    self.visual_servo.cancel()
                self.cancel_event.set()
                if self.task and self.task["state"] in ("simulating", "executing"):
                    self.task["control_state"] = "stopping"
                return self._status()
            if self.closed:
                return {"ok": False, "code": "PLUGIN_STOPPED"}
            busy = self.task and (self.task["state"] in ("simulating", "executing") or
                                  self.task["control_state"] == "simulated_holding")
            busy = busy or bool(self.offline_session and self.offline_session.active)
            if action == "execute":
                if busy:
                    return {"ok": False, "code": "BUSY"}
                if not self.config.get("hardware_execution_enabled", False):
                    return {"ok": False, "code": "HARDWARE_EXECUTION_DISABLED"}
                if args.get("confirm") != "SOFT_OBJECT_SUPERVISED":
                    return {"ok": False, "code": "SUPERVISION_CONFIRMATION_REQUIRED"}
                if not all((self.arm_control, self.hand_control, self.mode_control, self.nodes)):
                    return {"ok": False, "code": "HARDWARE_DEPENDENCIES_UNAVAILABLE"}
                if self.offline_session is None or self.offline_session.plan is None:
                    return {"ok": False, "code": "OFFLINE_PREPARE_REQUIRED"}
                if self.offline_session.runner.model.side != "right":
                    return {"ok": False, "code": "RIGHT_ARM_ONLY",
                            "reason": "本阶段真机编排仅验收右臂；请用 side=right 重新 prepare"}
                trajectory = deepcopy(self.offline_session.plan)
                if args.get("trajectory_id") != trajectory.get("trajectory_id"):
                    return {"ok": False, "code": "TRAJECTORY_MISMATCH"}
                from .trajectory import validate_trajectory
                validate_trajectory(trajectory, self.offline_session.runner.model,
                                    self.offline_session.runner.checker)
                from .composed import ExistingCardExecutor
                executor = ExistingCardExecutor(
                    self.arm_control, self.hand_control, self.mode_control,
                    self._joint_feedback, config=self.config,
                    checker=self.offline_session.runner.checker)
                self.cancel_event = threading.Event()
                self.task = {"ok": True, "state": "executing", "result": "accepted",
                             "control_state": "starting", "phase": "accepted",
                             "trajectory_id": trajectory["trajectory_id"],
                             "hardware_commands_sent": 0,
                             "verification_level": "existing_cards_with_joint_feedback",
                             "physical_grasp_confirmed": False,
                             "physical_stop_confirmed": None}
                self.worker = threading.Thread(
                    target=self._run_composed,
                    args=(executor, trajectory, self.task, self.cancel_event),
                    daemon=True, name="a3-vision-pick-compose")
                self.worker.start()
                return self._status()
            if action == "normalize_joints":
                try:
                    from .joints import normalize_joints
                    return {"ok": True, **normalize_joints(args["joint_snapshot"], now=self.clock())}
                except ImportError as error:
                    return {"ok": False, "code": "CHECK_BACKEND_UNAVAILABLE", "error": str(error)}
            if action in ("preview_cached", "check_motion"):
                if busy:
                    return {"ok": False, "code": "BUSY"}
                if action == "preview_cached":
                    self.plan = None
                    if self.nodes is None:
                        return {"ok": False, "code": "CAMERA_CACHE_UNAVAILABLE"}
                    from .inputs import CachedInputs
                    adapter = CachedInputs(self.nodes, clock=self.clock)
                    data = adapter.read(args["vop"], args["provenance"], args["profile"])
                    args = {**args, "observation": data["observation"], "profile": data["profile"],
                            "_camera_info": data["camera_info"]}
                    action = "preview"
                else:
                    if not self.plan or args["plan_id"] != self.plan["plan_id"] or self.clock() > self.plan["expires_at_s"]:
                        return {"ok": False, "code": "PLAN_EXPIRED_OR_UNKNOWN"}
                    try:
                        from .collision import check_plan
                        checked = check_plan(self.plan, args["joint_state"], args["scene"], side=args["side"],
                                             backend=args.get("backend", "numpy_reference"),
                                             root_frame=args["root_frame"], tip_link=args["tip_link"])
                    except (ImportError, RuntimeError) as error:
                        return {"ok": False, "code": "CHECK_BACKEND_UNAVAILABLE", "error": str(error), "motion_ready": False}
                    return {"ok": True, **checked}
            if action == "simulate":
                if args["startup_id"] != self.startup_id:
                    return {"ok": False, "code": "STALE_STARTUP"}
                rid = args["request_id"]
                if not isinstance(rid, str) or not 1 <= len(rid) <= 128:
                    raise ValueError("request_id length must be 1..128")
                fingerprint = json.dumps({"plan_id": args["plan_id"], "startup_id": args["startup_id"]}, sort_keys=True)
                if rid in self.requests:
                    old = self.requests[rid]
                    return deepcopy(old[1]) if old[0] == fingerprint else {"ok": False, "code": "REQUEST_CONFLICT"}
                if busy:
                    return {"ok": False, "code": "BUSY"}
                if len(self.requests) >= 100:
                    return {"ok": False, "code": "SIMULATION_HISTORY_FULL"}
                if not self.plan or args["plan_id"] != self.plan["plan_id"] or self.clock() > self.plan["expires_at_s"]:
                    return {"ok": False, "code": "PLAN_EXPIRED_OR_UNKNOWN"}
                self.cancel_event = threading.Event()
                self.task = {"task_id": uuid4().hex, "state": "simulating", "phase": "accepted",
                             "control_state": "simulated_moving", "holding": False,
                             "verification_level": "offline_simulation_only", "evidence": [],
                             "hardware_commands_sent": 0}
                accepted = self._status()
                self.requests[rid] = (fingerprint, self.task)
                self.worker = threading.Thread(
                    target=self._run, args=(deepcopy(self.plan), self.task, self.cancel_event), daemon=True,
                )
                self.worker.start()
                return accepted
            if action == "reset_simulation":
                if self.task and self.task["state"] == "simulating":
                    return {"ok": False, "code": "BUSY"}
                self.task = None
                return self._status()
            if busy:
                return {"ok": False, "code": "BUSY"}
            if action == "preview":
                self.plan = None
                observation, profile = deepcopy(args["observation"]), deepcopy(args["profile"])
                target_id = args.get("target_id")
                if args.get("target_label") is not None:
                    selected = select_target(observation.get("objects"), args["target_label"], target_id)
                    if not selected["ok"]:
                        return selected
                    target_id = selected["target_id"]
                if not isinstance(target_id, str) or not target_id:
                    raise ValueError("target_id or target_label is required")
                now = self.clock()
                candidate = build_preview(observation, profile, target_id, args["place_id"], now)
                if "_camera_info" in args:
                    candidate["camera_info"] = deepcopy(args["_camera_info"])
                    candidate["source_capture_metadata_native"] = False
                digest = hashlib.sha256(json.dumps([observation, profile, target_id, args["place_id"]],
                                                   sort_keys=True, allow_nan=False).encode()).hexdigest()
                self.plan = {**candidate, "plan_id": uuid4().hex, "input_sha256": digest,
                             "expires_at_s": observation["captured_at_s"] + 5}
                return {"ok": True, **deepcopy(self.plan)}
            raise ValueError("unknown action")

    def _joint_feedback(self, key):
        if self.nodes is None:
            return {}
        lock = getattr(self.nodes, "_joint_cache_lock", None)
        cache = getattr(self.nodes, "_joint_cache", {})
        if lock is None:
            return deepcopy(cache.get(key, {}))
        with lock:
            return deepcopy(cache.get(key, {}))

    def _run_composed(self, executor, trajectory, task, cancel_event):
        def update(value):
            with self.lock:
                if self.task is task:
                    task.update(value)
        try:
            result = executor.run(trajectory, cancel_event, update=update)
        except Exception as error:
            result = {
                "ok": False, "state": "execution_failed", "result": "execution_failed",
                "control_state": "stream_not_started_or_stopped_needs_operator",
                "reason": str(error), "hardware_commands_sent": task.get("hardware_commands_sent", 0),
                "verification_level": "existing_cards_with_joint_feedback",
                "physical_grasp_confirmed": False, "physical_stop_confirmed": None,
                "resource_retained": False,
            }
        with self.lock:
            if self.task is task:
                task.update(result)

    def _run(self, plan, task, cancel_event):
        try:
            for phase in PHASES:
                with self.lock:
                    if cancel_event.is_set():
                        break
                    task["phase"] = phase
                if not self.backend.step(phase, deepcopy(plan), cancel_event):
                    if not cancel_event.is_set():
                        raise RuntimeError("simulation backend declined stage")
                    break
                with self.lock:
                    if phase == "closing":
                        task["holding"] = True
                    if phase == "releasing":
                        task["holding"] = False
                    task["evidence"].append({"phase": phase, "source": "simulation_surrogate"})
            with self.lock:
                task["state"] = "simulation_cancelled" if cancel_event.is_set() else "simulation_completed"
                task["control_state"] = "simulated_holding" if task["holding"] else "released"
        except Exception as error:
            with self.lock:
                task.update(state="simulation_failed", error=str(error),
                                 control_state="simulated_holding" if task["holding"] else "released")
