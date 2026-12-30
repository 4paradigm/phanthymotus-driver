"""MCP card declarations for Panther."""

from __future__ import annotations

import math

from common.camera_info import build as build_camera_info
from contracts import (
    ARM_JOINT_FIELDS,
    ARM_MAX_SPEED_DEG_S,
    HEAD_GESTURE_ACTIONS,
    HEAD_GESTURE_CYCLES_DEFAULT,
    HEAD_GESTURE_CYCLES_MAX,
    HEAD_GESTURE_CYCLES_MIN,
    HEAD_GESTURE_NOD_DEFAULT_DEG,
    HEAD_GESTURE_NOD_MAX_DEG,
    HEAD_GESTURE_NOD_MIN_DEG,
    HEAD_GESTURE_SCAN_DEFAULT_DEG,
    HEAD_GESTURE_SCAN_HOLD_DEFAULT_S,
    HEAD_GESTURE_SCAN_HOLD_MAX_S,
    HEAD_GESTURE_SCAN_HOLD_MIN_S,
    HEAD_GESTURE_SCAN_MAX_DEG,
    HEAD_GESTURE_SCAN_MIN_DEG,
    HEAD_GESTURE_SHAKE_DEFAULT_DEG,
    HEAD_GESTURE_SHAKE_MAX_DEG,
    HEAD_GESTURE_SHAKE_MIN_DEG,
    HEAD_GESTURE_SPEED_DEFAULT,
    HEAD_GESTURE_SPEED_RATIOS,
    effective_head_cfg_bounds_deg,
    head_gesture_amplitude_bounds_deg,
    head_gesture_completion_timeout_s,
    head_gesture_speeds_deg_s,
    odom_interface,
)
from panther_media import ENCODE_TIMEOUT_S, MAX_DURATION_S


ARM_JOINT_TITLES = (
    "Shoulder Rotation",
    "Shoulder Abduction",
    "Shoulder Raise",
    "Elbow Rotation",
    "Elbow Flexion/Extension",
    "Wrist 1",
    "Wrist 2",
    "Wrist 3",
)

def _sensor_schema():
    return {
        "type": "object",
        "properties": {"action": {"type": "string", "enum": ["start", "stop", "info"]}},
        "required": ["action"],
        "additionalProperties": False,
    }


class SensorPlugin:
    def __init__(self, device, name: str, description: str, topic_cards: list[str]):
        self.device = device
        self.name = name
        self.description = description
        self.topic_cards = topic_cards

    def get_tool(self):
        return {
            "name": self.name,
            "type": "sensor",
            "multiInstance": False,
            "description": self.description,
            "inputSchema": _sensor_schema(),
            "topic_out": [self.device.topics[card] for card in self.topic_cards],
        }

    def start(self):
        return None

    def stop(self):
        return None

    def dispatch(self, action, args):
        del args
        if action == "stop":
            return {"state": "idle"}
        if action == "start" and self.name == "robot_state":
            # robot_state includes controller readiness. Query it now instead
            # of reporting failure merely because the background poll has not
            # completed its first cycle yet.
            self.device.controller_states()
        data = self.device.sensor_info(self.name)
        if action == "start":
            state = "running" if data.get("available") and data.get("fresh") else "waiting_for_data"
        else:
            state = "running" if data.get("fresh") else "unavailable"
        return {"state": state, "armed": action == "start", "data": data,
                "topic_out": [self.device.topics[card] for card in self.topic_cards]}


class JointsPlugin(SensorPlugin):
    def get_tools(self):
        return [super().get_tool(), {
            "name": "model", "type": "resource", "multiInstance": False,
            "description": "Panther articulated display URDF with matching joint stream",
            "inputSchema": {"type": "object", "properties": {}, "additionalProperties": False},
        }]

    def dispatch(self, action, args):
        if action == "model" or args.get("_tool_name") == "model":
            return self.device.sensor_info("model")
        return super().dispatch(action, args)


class ImuPlugin(SensorPlugin):
    """Keep body display; append the optional camera-motion computation port."""

    def get_tool(self):
        tool = super().get_tool()
        if "camera_imu" in self.device.topics:
            tool["topic_out"].append({**self.device.topics["camera_imu"], "name": "camera_imu"})
            tool["imu_status"] = self.device.camera_imu("info")
        return tool

    def dispatch(self, action, args):
        result = super().dispatch(action, args)
        if "camera_imu" in self.device.topics:
            result["imu_status"] = self.device.camera_imu(action)
            result["topic_out"] = self.get_tool()["topic_out"]
        return result

    def stop(self):
        if "camera_imu" in self.device.topics:
            self.device.camera_imu("stop")


class OdomPlugin(SensorPlugin):
    def get_tool(self):
        tool = super().get_tool()
        tool["odom_interface"] = odom_interface(self.device.topics["odom"]["topic"])
        return tool

    def dispatch(self, action, args):
        result = super().dispatch(action, args)
        result["odom_interface"] = self.get_tool()["odom_interface"]
        return result


class ActuatorPlugin:
    def __init__(self, device, name, description, schema, method):
        self.device = device
        self.name = name
        self.description = description
        self.schema = schema
        self.method = method

    def get_tool(self):
        return {"name": self.name, "type": "actuator", "multiInstance": False,
                "description": self.description, "inputSchema": self.schema}

    def start(self):
        return None

    def stop(self):
        if self.name == "base_drive":
            self.device.cancel_drive()
        elif self.name == "arm_control":
            self.device.arm({"action": "stop"})
        elif self.name == "arm_gesture":
            self.device.arm_gesture({"action": "stop"})
        elif self.name == "head":
            self.device.head({"action": "stop"})
        elif self.name == "head_gesture":
            self.device.head_gesture({"action": "stop"})
        elif self.name == "vision_capture":
            self.device.vision_capture({"action": "stop"})

    def dispatch(self, action, args):
        payload = dict(args); payload["action"] = action
        return self.method(payload)

    def response_sent(self, action_id):
        if self.name == "head_gesture":
            self.device.head_gesture_response_sent(action_id)
        elif self.name == "arm_gesture":
            self.device.arm_gesture_response_sent(action_id)
        elif self.name == "vision_capture":
            self.device.vision_capture_response_sent(action_id)


class CameraPlugin:
    """Canvas-lazy camera card backed by the shared Panther camera runtime."""

    def __init__(self, device, name: str, kind: str, description: str):
        self.device = device
        self.name = name
        self.kind = kind
        self.description = description

    def get_tool(self):
        topic = self.device.topics[self.name]
        depth = self.kind == "depth"
        tool = {
            "name": self.name,
            "type": "sensor",
            "multiInstance": False,
            "description": self.description,
            "inputSchema": _sensor_schema(),
            "topic_out": [topic],
            "camera_info": [build_camera_info(
                topic=topic["topic"],
                id=f"unixai/panther/{self.name}",
                format=topic["format"],
                width=640 if depth else None,
                height=480 if depth else None,
                source="unknown",
                pipeline=[f"unixai/panther/{self.kind}"]
                         + (["unixai/panther/depth-crop-resize"] if depth else []),
                vendor={"camera": "Orbbec Gemini 2 RGB-D", "transport": "ros2"},
            )],
        }
        declaration = getattr(self.device, "camera_info", None)
        if callable(declaration):
            actual = declaration(self.kind)
            if actual:
                tool["camera_info"] = [actual]
        return tool

    def start(self):
        # DriverBundle.start_all() runs at container startup. Camera hardware is
        # deliberately armed only by dispatch(action=start) from the canvas.
        return None

    def stop(self):
        self.device.camera(self.kind, {"action": "stop"})

    def dispatch(self, action, args):
        del args
        result = self.device.camera(self.kind, {"action": action})
        result["topic_out"] = [self.device.topics[self.name]]
        result["camera_info"] = self.get_tool()["camera_info"]
        return result


class StereoCameraPlugin:
    def __init__(self, device, eye):
        self.runtime = device._stereo_camera
        self.eye = eye
        self.name = f"camera_{eye}"
        self.topic = device.topics[self.name]

    def get_tool(self):
        return {
            "name": self.name,
            "type": "sensor",
            "multiInstance": False,
            "description": f"Panther {self.eye} eye image from the Pixe XYZ stereo camera",
            "inputSchema": _sensor_schema(),
            **self._outputs(),
        }

    def _outputs(self):
        return {
            "topic_out": [self.topic],
            "camera_info": [self.runtime.declaration(self.eye, self.topic)],
        }

    def start(self):
        # Canvas dispatch controls the subscription.
        return None

    def stop(self):
        self.runtime.stop(self.eye)

    def dispatch(self, action, args):
        if action == "start":
            self.runtime.start(self.eye)
        elif action == "stop":
            self.stop()
        return {**self.runtime.info(self.eye), **self._outputs()}


def _action_schema(actions, properties, required_by_action=None, resource=None,
                   completion=None, interruptible=False):
    schema = {
        "type": "object",
        "properties": {
            "action": {"type": "string", "enum": list(actions)},
            **properties,
        },
        "required": ["action"],
        "additionalProperties": False,
    }
    if required_by_action:
        schema["x-action-params"] = required_by_action
    if resource:
        schema["x-resource"] = resource
    if completion:
        schema["x-completion"] = completion
    if interruptible:
        schema["x-hooks"] = {
            "on_interrupt_motion": {"action": "stop"},
            "on_interrupt_all": {"action": "stop"},
        }
    return schema


def build_plugins(config, namespace, device):
    enabled = config.get("plugins", {})
    plugins = []

    def on(name):
        return bool(enabled.get(name, {}).get("enabled", False))

    if on("joints"):
        plugins.append(JointsPlugin(device, "joints", "Panther skeleton with live joint feedback", ["joints"]))
    for name, description in (
        ("robot_state", "Panther motion readiness, controller, diagnostic and hardware summary"),
        ("battery", "Panther battery percentage, voltage, current, temperature and power status"),
        ("imu", "Panther IMU state"),
        ("odom", "Panther wheel odometry"),
    ):
        if on(name):
            cls = ImuPlugin if name == "imu" else OdomPlugin if name == "odom" else SensorPlugin
            plugins.append(cls(device, name, description, [name]))
    if on("laser_scan"):
        plugins.append(SensorPlugin(
            device, "laser_scan", "Panther planar XYZ point cloud projected from /scan",
            ["laser_scan"],
        ))
    if on("camera_color"):
        plugins.append(CameraPlugin(
            device, "camera_color", "rgb", "Panther Gemini 2 RGB stream (lazy host-service start)"
        ))
    if on("camera_depth"):
        plugins.append(CameraPlugin(
            device, "camera_depth", "depth", "Panther Gemini 2 depth stream (zlib 16UC1)"
        ))
    for eye in ("left", "right"):
        if on(f"camera_{eye}"):
            plugins.append(StereoCameraPlugin(device, eye))
    if on("vision_capture"):
        schema = _action_schema(
            ["capture_photo", "record_video", "list", "delete", "start", "info", "stop"],
            {"duration_s": {"type": "integer", "minimum": 1, "maximum": MAX_DURATION_S, "default": 5,
                            "description": "Video duration in seconds"},
             "include_audio": {"type": "boolean", "default": False,
                               "description": "Off by default, which keeps the microphone closed; "
                                              "true requests microphone audio"},
             "name": {"type": "string", "description": "Complete filename returned by list"}},
            {"capture_photo": {"params": [], "description": "Save the next RGB frame as a JPEG"},
             "record_video": {"params": ["duration_s", "include_audio"],
                              "description": "Record a silent RGB MP4; include_audio adds microphone audio, "
                                             "silent if unavailable. The reply names the destination file"},
             "list": {"params": [], "description": "List saved photos and videos"},
             "delete": {"params": ["name"], "description": "Delete one saved photo or video"},
             "start": {"params": [], "description": "Mark the card ready; camera_available reports the RGB source"},
             "info": {"params": [], "description": "Read the camera status and media directories"},
             "stop": {"params": [], "description": "Cancel a recording and discard the unfinished video"}},
            completion={"actions": ["record_video"], "timeout": MAX_DURATION_S + ENCODE_TIMEOUT_S + 15},
        )
        plugins.append(ActuatorPlugin(
            device, "vision_capture", "Capture, list and delete Panther RGB photos and videos",
            schema, device.vision_capture,
        ))
    if on("mic") or on("speaker"):
        from audio import AudioPlugin
        for name in ("mic", "speaker"):
            if on(name):
                plugin = AudioPlugin(name, namespace, enabled["audio"])
                plugins.append(plugin)
                if name == "mic" and on("vision_capture"):
                    # Reuse the resolved device/UID overrides, never the mic card's process.
                    device.vision_capture_configure_mic(plugin.config.copy())

    if on("controlled_spatial"):
        from controlled_spatial import ControlledSpatialPlugin
        spatial = ControlledSpatialPlugin(enabled["controlled_spatial"], namespace, device._executor)
        spatial.base_device = device
        device._controlled_spatial = spatial
        plugins.append(spatial)
        if on("spatial_map"):
            from spatial_map import SpatialMapPlugin
            plugins.append(SpatialMapPlugin(spatial, namespace))

    if on("base_servo"):
        from base_servo import BaseServoPlugin
        servo = BaseServoPlugin(device, enabled["base_servo"])
        device._base_servo = servo
        plugins.append(servo)

    if on("loco_relative_move"):
        from loco_relative_move import LocoRelativeMovePlugin
        relative_move = LocoRelativeMovePlugin(device, enabled["loco_relative_move"])
        device._loco_relative_move = relative_move
        plugins.append(relative_move)

    if on("base_drive"):
        cfg = enabled["base_drive"]
        schema = _action_schema(
            ["start", "info", "move", "stop", "cancel"],
            {
                "linear_x": {"type": "number", "minimum": -cfg["max_linear_mps"], "maximum": cfg["max_linear_mps"],
                             "description": f"[-{cfg['max_linear_mps']:g}, {cfg['max_linear_mps']:g}] m/s; +forward, -backward"},
                "linear_y": {"type": "number", "minimum": -cfg["max_linear_mps"], "maximum": cfg["max_linear_mps"],
                             "description": f"[-{cfg['max_linear_mps']:g}, {cfg['max_linear_mps']:g}] m/s; +left, -right"},
                "angular_z_deg_s": {"type": "number", "minimum": -cfg["max_angular_deg_s"], "maximum": cfg["max_angular_deg_s"],
                                    "description": f"[-{cfg['max_angular_deg_s']:g}, {cfg['max_angular_deg_s']:g}] deg/s; +turn left, -turn right"},
                "duration_s": {"type": "number", "minimum": 0.1, "maximum": cfg["max_duration_s"],
                               "description": f"[0.1, {cfg['max_duration_s']:g}] s; auto-stops when elapsed"},
            },
            {"move": {"params": ["linear_x", "linear_y", "angular_z_deg_s", "duration_s"],
                      "description": "Move with bounded velocity for a finite duration"},
             "stop": {"params": [], "description": "Stop immediately"},
             "cancel": {"params": [], "description": "Cancel the active move and stop"},
             "start": {"params": [], "description": "Check controller readiness"},
             "info": {"params": [], "description": "Read controller readiness"}},
            "base",
            {"actions": ["move"], "timeout": cfg["max_duration_s"] + 10},
            True,
        )
        plugins.append(ActuatorPlugin(device, "base_drive", "Finite-duration omnidirectional Panther base drive", schema, device.drive))
    if on("arm_control"):
        joint_limits = device.schema_joint_limits_deg() or {}

        def format_range(bounds: tuple[float | None, float | None]) -> str:
            lower, upper = bounds
            if lower is None or upper is None:
                return "unavailable"
            return f"[{lower:.1f}, {upper:.1f}] deg"

        def joint_field(name: str, title: str) -> dict:
            lower, upper = joint_limits.get(name, (None, None))
            field = {"type": "number", "title": f"{title} (deg)",
                     "description": f"Range {format_range((lower, upper))}"}
            if lower is not None and upper is not None:
                field.update(minimum=lower, maximum=upper)
            return field

        separate_joint_fields = {
            **{f"l_{field}": joint_field(f"joint_la{i}", f"Left {ARM_JOINT_TITLES[i]}")
               for i, field in enumerate(ARM_JOINT_FIELDS)},
            **{f"r_{field}": joint_field(f"joint_ra{i}", f"Right {ARM_JOINT_TITLES[i]}")
               for i, field in enumerate(ARM_JOINT_FIELDS)},
        }

        def shared_joint_field(index: int) -> dict:
            left = joint_limits.get(f"joint_la{index}", (None, None))
            right = joint_limits.get(f"joint_ra{index}", (None, None))
            bounds = [value for value in (*left, *right) if value is not None]
            field = {
                "type": "number",
                "title": f"{ARM_JOINT_TITLES[index]} (deg)",
                "description": f"L/B {format_range(left)}; R {format_range(right)}",
            }
            if len(bounds) == 4:
                field.update(minimum=min(bounds), maximum=max(bounds))
            return field

        shared_joint_fields = {
            field: shared_joint_field(index)
            for index, field in enumerate(ARM_JOINT_FIELDS)
        }
        legacy_joint_fields = {
            **{f"j{i}_deg": {**shared_joint_field(i), "x-ui-hidden": True}
               for i in range(8)},
            **{f"la{i}_deg": {**joint_field(f"joint_la{i}", f"Left {ARM_JOINT_TITLES[i]}"),
                                "x-ui-hidden": True}
               for i in range(8)},
            **{f"ra{i}_deg": {**joint_field(f"joint_ra{i}", f"Right {ARM_JOINT_TITLES[i]}"),
                                "x-ui-hidden": True}
               for i in range(8)},
        }
        schema = _action_schema(
            ["start", "info", "move", "move_separate", "home", "stop"],
            {
                "side": {"type": "string", "enum": ["left", "right", "both"], "default": "left",
                         "description": "left, right, or mirrored both arms"},
                **shared_joint_fields,
                **separate_joint_fields,
                **legacy_joint_fields,
                "positions_deg": {"type": "array", "items": {"type": "number"}, "minItems": 8, "maxItems": 8,
                                  "description": "8 joint targets in deg; selected arm; live URDF limits"},
                "left_positions_deg": {"type": "array", "items": {"type": "number"}, "minItems": 8, "maxItems": 8,
                                       "description": "8 left-arm targets in deg; live URDF limits"},
                "right_positions_deg": {"type": "array", "items": {"type": "number"}, "minItems": 8, "maxItems": 8,
                                        "description": "8 right-arm targets in deg; live URDF limits"},
                "duration_s": {"type": "number", "minimum": 1.0,
                               "maximum": enabled["arm_control"]["max_duration_s"],
                               "description": (
                                   f"[1, {enabled['arm_control']['max_duration_s']:g}] s; lengthened if any joint "
                                   f"would exceed {enabled['arm_control'].get('max_speed_deg_s', ARM_MAX_SPEED_DEG_S):g} deg/s")},
            },
            {"move": {"params": ["side", *shared_joint_fields, "duration_s"],
                      "description": "Move one arm, or both arms as a mirrored 8-axis pose"},
             "move_separate": {"params": [*separate_joint_fields, "duration_s"],
                               "description": "Move both arms with 16 independent joint targets"},
             "home": {"params": ["side"], "description": "Move selected arms to the candidate home pose"},
             "stop": {"params": [], "description": "Cancel the active arm motion"},
             "start": {"params": [], "description": "Check controller and feedback readiness"},
             "info": {"params": [], "description": "Read controller and feedback readiness"}},
            ["arm_l", "arm_r"],
            {"actions": ["move", "move_separate", "home"], "timeout": enabled["arm_control"]["max_duration_s"] + 15},
            True,
        )
        plugins.append(ActuatorPlugin(device, "arm_control", "Safe P2P arm control with verified controller switching", schema, device.arm))
    if on("arm_gesture"):
        if not on("arm_control"):
            print(
                "[arm_gesture] plugins.arm_control is disabled; skipping arm_gesture registration",
                flush=True,
            )
        else:
            from arm_gesture import (
                ARM_GESTURE_ACTIONS,
                ARM_GESTURE_ALLOWED_SIDES,
                ARM_GESTURE_CYCLES_DEFAULT,
                ARM_GESTURE_CYCLES_MAX,
                ARM_GESTURE_CYCLES_MIN,
                ARM_GESTURE_DEFAULT_SIDE,
                ARM_GESTURE_HOLD_DEFAULT_S,
                ARM_GESTURE_HOLD_MAX_S,
                ARM_GESTURE_HOLD_MIN_S,
                ARM_GESTURE_SPEED_DEFAULT,
                ARM_GESTURE_SPEED_RATIOS,
                arm_gesture_completion_timeout_s,
                arm_gesture_side_description,
                arm_gesture_speeds_deg_s,
            )
            arm_cfg = enabled.get("arm_control", {})
            model_limits_deg = device.schema_joint_limits_deg() or {}
            model_limits_rad = {
                name: (math.radians(lo), math.radians(hi))
                for name, (lo, hi) in model_limits_deg.items()
            }
            try:
                speeds = arm_gesture_speeds_deg_s(arm_cfg)
                timeout_s = arm_gesture_completion_timeout_s(
                    arm_cfg, model_limits_rad=model_limits_rad or None
                )
            except (ValueError, TypeError, RuntimeError) as exc:
                # Skip arm_gesture rather than crashing the whole bundle or
                # advertising gestures whose home/speed config cannot execute.
                print(
                    f"[arm_gesture] invalid arm_control config ({exc}); skipping arm_gesture registration",
                    flush=True,
                )
            else:
                speed_label = ", ".join(
                    f"{tier}={ARM_GESTURE_SPEED_RATIOS[tier]:g}x ({speeds[tier]:g} deg/s)"
                    for tier in ARM_GESTURE_SPEED_RATIOS
                )
                all_allowed_sides = [
                    side
                    for side in ("left", "right", "both")
                    if any(side in sides for sides in ARM_GESTURE_ALLOWED_SIDES.values())
                ]
                schema = _action_schema(
                    ["start", "info", "wave", "welcome", "raise", "handshake", "reset", "stop_move", "stop"],
                    {
                        "side": {
                            "type": "string",
                            "enum": all_allowed_sides,
                            "description": arm_gesture_side_description(),
                        },
                        "cycles": {
                            "type": "integer",
                            "minimum": ARM_GESTURE_CYCLES_MIN,
                            "maximum": ARM_GESTURE_CYCLES_MAX,
                            "default": ARM_GESTURE_CYCLES_DEFAULT,
                            "description": (
                                f"[{ARM_GESTURE_CYCLES_MIN}, {ARM_GESTURE_CYCLES_MAX}] wave "
                                f"repetitions (default {ARM_GESTURE_CYCLES_DEFAULT})"
                            ),
                        },
                        "hold_s": {
                            "type": "number",
                            "minimum": ARM_GESTURE_HOLD_MIN_S,
                            "maximum": ARM_GESTURE_HOLD_MAX_S,
                            "default": ARM_GESTURE_HOLD_DEFAULT_S,
                            "description": (
                                f"[{ARM_GESTURE_HOLD_MIN_S:g}, {ARM_GESTURE_HOLD_MAX_S:g}] s "
                                f"hold time at gesture peak (default {ARM_GESTURE_HOLD_DEFAULT_S:g} s)"
                            ),
                        },
                        "speed": {
                            "type": "string",
                            "title": f"Speed ({speed_label}; default {ARM_GESTURE_SPEED_DEFAULT})",
                            "enum": list(ARM_GESTURE_SPEED_RATIOS),
                            "default": ARM_GESTURE_SPEED_DEFAULT,
                            "description": f"{speed_label}; default {ARM_GESTURE_SPEED_DEFAULT}",
                        },
                    },
                    {
                        "wave": {
                            "params": ["side", "cycles", "speed"],
                            "description": (
                                f"Wave hello ({'/'.join(ARM_GESTURE_ALLOWED_SIDES['wave'])}) and return home "
                                f"(defaults: side={ARM_GESTURE_DEFAULT_SIDE['wave']}, "
                                f"cycles={ARM_GESTURE_CYCLES_DEFAULT}, speed={ARM_GESTURE_SPEED_DEFAULT})"
                            ),
                        },
                        "welcome": {
                            "params": ["side", "hold_s", "speed"],
                            "description": (
                                f"Open welcoming gesture ({'/'.join(ARM_GESTURE_ALLOWED_SIDES['welcome'])}), "
                                f"hold, and return home (defaults: side={ARM_GESTURE_DEFAULT_SIDE['welcome']}, "
                                f"hold_s={ARM_GESTURE_HOLD_DEFAULT_S:g} s, speed={ARM_GESTURE_SPEED_DEFAULT})"
                            ),
                        },
                        "raise": {
                            "params": ["side", "hold_s", "speed"],
                            "description": (
                                f"Raise arm high ({'/'.join(ARM_GESTURE_ALLOWED_SIDES['raise'])}), "
                                f"hold, and return home (defaults: side={ARM_GESTURE_DEFAULT_SIDE['raise']}, "
                                f"hold_s={ARM_GESTURE_HOLD_DEFAULT_S:g} s, speed={ARM_GESTURE_SPEED_DEFAULT})"
                            ),
                        },
                        "handshake": {
                            "params": ["side", "hold_s", "speed"],
                            "description": (
                                f"Extend arm forward ({'/'.join(ARM_GESTURE_ALLOWED_SIDES['handshake'])}), "
                                f"hold, and return home (defaults: side={ARM_GESTURE_DEFAULT_SIDE['handshake']}, "
                                f"hold_s={ARM_GESTURE_HOLD_DEFAULT_S:g} s, speed={ARM_GESTURE_SPEED_DEFAULT})"
                            ),
                        },
                        "reset": {
                            "params": ["side"],
                            "description": (
                                f"Return arm(s) ({'/'.join(ARM_GESTURE_ALLOWED_SIDES['reset'])}) "
                                f"to configured home pose at low speed ({speeds['low']:g} deg/s; "
                                f"default side={ARM_GESTURE_DEFAULT_SIDE['reset']})"
                            ),
                        },
                        "stop_move": {
                            "params": [],
                            "description": "Stop and cancel the active arm gesture immediately",
                        },
                        "stop": {
                            "params": [],
                            "description": "Cancel the active arm gesture",
                        },
                        "start": {
                            "params": [],
                            "description": "Check arm controller and joint feedback readiness",
                        },
                        "info": {
                            "params": [],
                            "description": "Read arm controller, feedback, and active motion status",
                        },
                    },
                    ["arm_l", "arm_r"],
                    {"actions": list(ARM_GESTURE_ACTIONS), "timeout": timeout_s},
                    True,
                )
                plugins.append(ActuatorPlugin(
                    device,
                    "arm_gesture",
                    "Semantic dual-arm gestures (wave, welcome, raise, handshake, reset) with verified trajectory switching",
                    schema,
                    device.arm_gesture,
                ))
    if on("teleop_control"):
        from device import _notify_completion
        from teleop_control import TeleopControlPlugin
        from panther_teaching import PantherTeaching
        control = TeleopControlPlugin(device, enabled["teleop_control"], notify=_notify_completion)
        plugins.extend([control, PantherTeaching(control)])
    if on("gripper"):
        schema = _action_schema(
            ["start", "info", "set", "open", "close", "stop"],
            {"side": {"type": "string", "enum": ["left", "right", "both"], "default": "both",
                      "description": "left, right, or both grippers"},
             "position": {"type": "number", "minimum": 0.0, "maximum": 1.0,
                          "description": "[0, 1]; 0=open, 1=closed"}},
            {"set": {"params": ["side", "position"], "description": "Set normalized gripper position"},
             "open": {"params": ["side"], "description": "Open selected grippers"},
             "close": {"params": ["side"], "description": "Close selected grippers"},
             "stop": {"params": [], "description": "End the card lifecycle"},
             "start": {"params": [], "description": "Check controller and feedback readiness"},
             "info": {"params": [], "description": "Read controller and feedback readiness"}}, ["hand_l", "hand_r"])
        plugins.append(ActuatorPlugin(device, "gripper", "Left/right Panther gripper position control", schema, device.gripper))
    if on("lifting"):
        schema = _action_schema(
            ["start", "info", "set_position", "home", "stop"],
            {"position_m": {"type": "number", "minimum": enabled["lifting"].get("min_position_m", 0.0), "maximum": enabled["lifting"]["max_position_m"],
                            "description": f"[{enabled['lifting'].get('min_position_m', 0.0):g}, {enabled['lifting']['max_position_m']:g}] m"}},
            {"set_position": {"params": ["position_m"], "description": "Set lifting height"},
             "home": {"params": [], "description": f"Move to {enabled['lifting'].get('home_position_m', 0.6):g} m home height"},
             "stop": {"params": [], "description": "End the card lifecycle"},
             "start": {"params": [], "description": "Check controller and feedback readiness"},
             "info": {"params": [], "description": "Read controller and feedback readiness"}}, "waist")
        plugins.append(ActuatorPlugin(device, "lifting", "Panther lifting position control", schema, device.lifting))
    if on("head"):
        head_limits = device.schema_joint_limits_deg() or {}
        try:
            raw_yaw_min, raw_yaw_max, raw_pitch_min, raw_pitch_max = effective_head_cfg_bounds_deg(
                enabled["head"], head_limits
            )
        except (ValueError, TypeError, RuntimeError):
            raw_yaw_min, raw_yaw_max, raw_pitch_min, raw_pitch_max = -90.0, 90.0, -86.0, 20.0
        # Round inward to 0.1 deg so every advertised slider value stays inside the bundled URDF.
        yaw_min = math.ceil(raw_yaw_min * 10.0) / 10.0
        yaw_max = math.floor(raw_yaw_max * 10.0) / 10.0
        pitch_min = math.ceil(raw_pitch_min * 10.0) / 10.0
        pitch_max = math.floor(raw_pitch_max * 10.0) / 10.0
        schema = _action_schema(
            ["start", "info", "look", "home", "stop"],
            {"yaw_deg": {"type": "number", "minimum": yaw_min,
                         "maximum": yaw_max,
                         "description": f"[{yaw_min:g}, {yaw_max:g}] deg; +left, -right"},
             "pitch_deg": {"type": "number", "minimum": pitch_min,
                           "maximum": pitch_max,
                           "description": f"[{pitch_min:g}, {pitch_max:g}] deg; +down, -up"},
             "speed": {"type": "string", "enum": ["low", "high"], "default": "high",
                       "description": f"low={enabled['head'].get('low_speed_deg_s', 10.0):g} deg/s; high={enabled['head'].get('high_speed_deg_s', 20.0):g} deg/s"}},
            {"look": {"params": ["yaw_deg", "pitch_deg", "speed"], "description": "Move smoothly to a pan/tilt target"},
             "home": {"params": [], "description": "Return home at low speed"},
             "stop": {"params": [], "description": "Cancel the active head motion"},
             "start": {"params": [], "description": "Check controller and feedback readiness"},
             "info": {"params": [], "description": "Read controller and feedback readiness"}}, "head",
            {"actions": ["look", "home"], "timeout": 30}, True,
        )
        plugins.append(ActuatorPlugin(device, "head", "Panther head pan/tilt control using live URDF limits", schema, device.head))
    if on("head_gesture") and not on("head"):
        print(
            "[head_gesture] plugins.head is disabled; skipping head_gesture registration",
            flush=True,
        )
    if on("head") and on("head_gesture"):
        head_cfg = {**enabled.get("head", {}), **enabled.get("head_gesture", {})}
        head_limits = device.schema_joint_limits_deg() or {}
        try:
            bounds = head_gesture_amplitude_bounds_deg(head_cfg, head_limits)
            speeds = head_gesture_speeds_deg_s(head_cfg)
            timeout_s = head_gesture_completion_timeout_s(head_cfg, head_limits)
        except (ValueError, TypeError, RuntimeError) as exc:
            # Fall back to safe static hints so a misconfigured head block never
            # prevents the rest of the bundle from registering; dispatch still
            # validates config, bundled URDF, and live URDF strictly.
            print(
                f"[head_gesture] invalid head config ({exc}); using fallback schema hints",
                flush=True,
            )
            bounds = {
                "nod": (HEAD_GESTURE_NOD_MIN_DEG, HEAD_GESTURE_NOD_MAX_DEG, HEAD_GESTURE_NOD_DEFAULT_DEG),
                "shake": (HEAD_GESTURE_SHAKE_MIN_DEG, HEAD_GESTURE_SHAKE_MAX_DEG, HEAD_GESTURE_SHAKE_DEFAULT_DEG),
                "scan": (HEAD_GESTURE_SCAN_MIN_DEG, HEAD_GESTURE_SCAN_MAX_DEG, HEAD_GESTURE_SCAN_DEFAULT_DEG),
            }
            speeds = head_gesture_speeds_deg_s({})
            timeout_s = 120
        nod_min, nod_max, nod_default = bounds["nod"]
        shake_min, shake_max, shake_default = bounds["shake"]
        scan_min, scan_max, scan_default = bounds["scan"]
        speed_label = (
            f"low=0.3x ({speeds['low']:g} deg/s), "
            f"medium=0.6x ({speeds['medium']:g} deg/s), "
            f"high=1.0x ({speeds['high']:g} deg/s)"
        )
        schema = _action_schema(
            ["start", "info", "nod", "shake", "scan", "reset", "cancel", "stop"],
            {
                "cycles": {
                    "type": "integer",
                    "minimum": HEAD_GESTURE_CYCLES_MIN,
                    "maximum": HEAD_GESTURE_CYCLES_MAX,
                    "default": HEAD_GESTURE_CYCLES_DEFAULT,
                    "description": f"[{HEAD_GESTURE_CYCLES_MIN}, {HEAD_GESTURE_CYCLES_MAX}] gesture repetitions (default {HEAD_GESTURE_CYCLES_DEFAULT})",
                },
                "nod_amplitude_deg": {
                    "type": "number",
                    "minimum": nod_min,
                    "maximum": nod_max,
                    "default": nod_default,
                    "description": f"[{nod_min:g}, {nod_max:g}] deg; downward nod pitch amplitude (default {nod_default:g} deg)",
                },
                "shake_amplitude_deg": {
                    "type": "number",
                    "minimum": shake_min,
                    "maximum": shake_max,
                    "default": shake_default,
                    "description": f"[{shake_min:g}, {shake_max:g}] deg; left/right shake yaw amplitude (default {shake_default:g} deg)",
                },
                "scan_amplitude_deg": {
                    "type": "number",
                    "minimum": scan_min,
                    "maximum": scan_max,
                    "default": scan_default,
                    "description": f"[{scan_min:g}, {scan_max:g}] deg; left/right scan yaw amplitude (default {scan_default:g} deg)",
                },
                "scan_hold_s": {
                    "type": "number",
                    "minimum": HEAD_GESTURE_SCAN_HOLD_MIN_S,
                    "maximum": HEAD_GESTURE_SCAN_HOLD_MAX_S,
                    "default": HEAD_GESTURE_SCAN_HOLD_DEFAULT_S,
                    "description": f"[{HEAD_GESTURE_SCAN_HOLD_MIN_S:g}, {HEAD_GESTURE_SCAN_HOLD_MAX_S:g}] s; pause on each side during scan (default {HEAD_GESTURE_SCAN_HOLD_DEFAULT_S:g} s)",
                },
                "speed": {
                    "type": "string",
                    "title": f"Speed (low=0.3/{speeds['low']:g}, medium=0.6/{speeds['medium']:g}, high=1.0/{speeds['high']:g} deg/s; default {HEAD_GESTURE_SPEED_DEFAULT})",
                    "enum": list(HEAD_GESTURE_SPEED_RATIOS),
                    "default": HEAD_GESTURE_SPEED_DEFAULT,
                    "description": f"{speed_label}; default {HEAD_GESTURE_SPEED_DEFAULT}",
                },
            },
            {
                "nod": {"params": ["cycles", "nod_amplitude_deg", "speed"],
                        "description": f"Nod the head down and back smoothly (defaults: cycles={HEAD_GESTURE_CYCLES_DEFAULT}, amplitude={nod_default:g} deg, speed={HEAD_GESTURE_SPEED_DEFAULT})"},
                "shake": {"params": ["cycles", "shake_amplitude_deg", "speed"],
                          "description": f"Shake the head left and right, then return home (defaults: cycles={HEAD_GESTURE_CYCLES_DEFAULT}, amplitude={shake_default:g} deg, speed={HEAD_GESTURE_SPEED_DEFAULT})"},
                "scan": {"params": ["cycles", "scan_amplitude_deg", "scan_hold_s", "speed"],
                         "description": f"Look left and right with pauses, then return home (defaults: cycles={HEAD_GESTURE_CYCLES_DEFAULT}, amplitude={scan_default:g} deg, hold={HEAD_GESTURE_SCAN_HOLD_DEFAULT_S:g} s, speed={HEAD_GESTURE_SPEED_DEFAULT})"},
                "reset": {"params": [],
                          "description": f"Return the head to its home pose at low speed (0.3x = {speeds['low']:g} deg/s)"},
                "cancel": {"params": [], "description": "Stop and cancel the active head gesture immediately"},
                "stop": {"params": [], "description": "Cancel the active head gesture"},
                "start": {"params": [], "description": "Check controller and feedback readiness"},
                "info": {"params": [], "description": "Read controller and feedback readiness"},
            },
            "head",
            {"actions": list(HEAD_GESTURE_ACTIONS), "timeout": timeout_s},
            True,
        )
        plugins.append(ActuatorPlugin(
            device,
            "head_gesture",
            "Panther semantic head gestures (nod, shake, scan, reset) using live URDF limits",
            schema,
            device.head_gesture,
        ))
    return plugins

