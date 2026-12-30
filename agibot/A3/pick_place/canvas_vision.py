"""Canvas stream ingress using the shared driver's core ROS node."""
from copy import deepcopy
import json

from .ros_inputs import detection_packet, frame_packet
from .streaming import RGB, DEPTH


class CanvasVision:
    def __init__(self, card):
        self.card = card
        self.subscriptions = []
        self.topics = {}
        self.error = None
        self.received = {}
        self.generation = 0

    def close(self):
        self.generation += 1
        core = getattr(self.card.nodes, "core", None)
        for subscription in self.subscriptions:
            core.destroy_subscription(subscription)
        self.subscriptions.clear()
        self.topics.clear()

    def start(self, args):
        incoming = args.get("input_topics") or ([args["input_topic"]] if args.get("input_topic") else [])
        if not isinstance(incoming, list) or any(not isinstance(t, str) or not t.startswith("/") for t in incoming):
            raise ValueError("input_topics must contain absolute ROS topic names")
        incoming = list(dict.fromkeys(incoming))
        if not incoming:
            self.close()
            return {"state": "ready"}
        configured = self.card.vision_config
        roles = {}
        for role, suffix in (("vop", "/objects"), (RGB, "_rgb"), (DEPTH, "_depth")):
            explicit = configured.get(role + "_topic")
            matches = [t for t in incoming if t == explicit] if explicit else [t for t in incoming if t.endswith(suffix)]
            if len(matches) != 1:
                raise ValueError("connect exactly one " + role + " stream or configure its topic explicitly")
            roles[role] = matches[0]
        if len(set(roles.values())) != 3 or set(roles.values()) != set(incoming):
            raise ValueError("all connected streams must resolve to one RGB, depth and VOP input")
        core = getattr(self.card.nodes, "core", None)
        if core is None:
            raise ValueError("core ROS node unavailable")
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import CompressedImage
        from std_msgs.msg import String
        self.close()
        if self.card.observation_history:
            self.card.observation_history.clear()
        generation = self.generation
        try:
            for role, topic in roles.items():
                callback = lambda message, key=role: self.receive(key, message, generation)
                message_type = String if role == "vop" else CompressedImage
                self.subscriptions.append(core.create_subscription(message_type, topic, callback, qos_profile_sensor_data))
        except Exception:
            self.close()
            raise
        self.topics = roles
        self.error = None
        self.received = {}
        return self.status()

    def receive(self, role, message, generation=None):
        with self.card.lock:
            if self.card.closed or (generation is not None and generation != self.generation):
                return
            try:
                if role == "vop":
                    context = deepcopy(self.card.vision_config)
                    if not all(context.get(key) for key in ("profile", "provenance", "place_id")):
                        raise ValueError("configure profile, provenance and place_id before geometry processing")
                    result = self.card.dispatch("stream_observe", {
                        "vop": detection_packet(message),
                        **{key: context[key] for key in ("profile", "provenance", "place_id")}})
                else:
                    result = self.card.dispatch("stream_frame", {"frame": frame_packet(role, message)})
                self.received[role] = self.received.get(role, 0) + 1
                self.error = None if result.get("ok") else result.get("code", result.get("error", "observation rejected"))
            except (ValueError, KeyError, TypeError, OverflowError) as error:
                self.error = str(error)

    def status(self):
        formats = {"vop": "data/json", RGB: "image/jpeg", DEPTH: "image/depth-zlib"}
        return {"state": "running" if self.subscriptions else "ready",
                "topic_in": [{"topic": topic, "format": formats[role]} for role, topic in self.topics.items()],
                "received": dict(self.received), "vision_error": self.error,
                "target": deepcopy(self.card.target_config), "hardware_commands_sent": 0}
