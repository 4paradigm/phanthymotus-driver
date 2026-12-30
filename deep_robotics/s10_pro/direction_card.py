"""S10 Pro public direction sensor. The mic card owns the only ALSA reader."""

import json
import queue
import threading
import time
from pathlib import Path

from common.vendor_runtime import action_schema, tool
from deep_robotics.s10_pro.sound_direction import Estimator

DEFAULT_CALIBRATION = "/opt/phanthy-motus/data/s10_pro/sound_direction_calibration.json"
STALE_S = 2.0
REPEAT_S = 0.5


class S10SoundDirectionPlugin:
    PREFIX = "sound_direction"

    def __init__(self, config, namespace, mic):
        self.topic = f"/{namespace}/sound_direction" if namespace else "/sound_direction"
        self.mic = mic
        self.settings = config.get("sound_direction", {})
        self._publisher = None
        self._worker = None
        self._stop = threading.Event()
        self._lock = threading.RLock()
        self._lifecycle = threading.Lock()
        self._observation = {"state": "unavailable", "reason": "not_started"}
        self._published = 0.0
        self._estimator = None
        self._session = None
        self._last_frame = None

    def get_tool(self):
        return tool(self.PREFIX, "sensor", "山猫 S10 Pro 声源方向，机头 0°，左正右负。需已标定的原生多通道 mic。",
                    action_schema({
                        "start": ([], "Start monitoring the shared microphone."),
                        "stop": ([], "Stop direction monitoring only."),
                        "info": ([], "Read direction and availability."),
                    }, {}),
                    topic_out=[{"topic": self.topic, "format": "sensor/sound-direction"}])

    def _publish(self, observation):
        with self._lock:
            now = time.monotonic()
            if observation == self._observation and now - self._published < REPEAT_S:
                return
            self._observation = observation
            if self._publisher is not None:
                from std_msgs.msg import String
                message = String()
                message.data = json.dumps(observation, allow_nan=False)
                if self._publisher.publish(message) is False:
                    self._observation = {"state": "unavailable", "reason": "bridge_error"}
            self._published = now

    def start(self):
        with self._lifecycle:
            if self._worker and self._worker.is_alive():
                return
            if self.mic.nodes is None:
                self._publish({"state": "unavailable", "reason": "bridge_unavailable"})
                return
            from std_msgs.msg import String
            self._publisher = self.mic.nodes.bridge.create_publisher(
                self.PREFIX, self.topic, String, queue_depth=4, latest_only=True)
            self._estimator = None
            self._session = self._last_frame = None
            if self.mic.layout_error or self.mic.channels < 4:
                self._publish({"state": "unavailable", "reason": "native_array_required"})
            else:
                try:
                    path = Path(self.settings.get("calibration_path", DEFAULT_CALIBRATION))
                    data = json.loads(path.read_text(encoding="utf-8"))
                    self._estimator = Estimator(data, self.mic.device, self.mic.channels,
                                                self.settings.get("sensitivity") == "noisy")
                except (OSError, ValueError, TypeError, OverflowError) as exc:
                    print(f"[s10-direction] calibration unavailable: {exc}", flush=True)
                    self._publish({"state": "unavailable", "reason": "uncalibrated"})
                else:
                    self._publish({"state": "unavailable", "reason": "waiting_for_audio"})
            self._stop.clear()
            self._worker = threading.Thread(target=self._run, name="s10-direction", daemon=True)
            self._worker.start()

    def stop(self):
        with self._lifecycle:
            self._stop.set()
            if self._worker:
                self._worker.join(timeout=1)
            self._publish({"state": "no_event"})

    def _watchdog(self):
        with self._lock:
            if self._estimator is not None:
                if self.mic.capture_session is None or self.mic.capture_session is not self._session:
                    self._publish({"state": "unavailable", "reason": "mic_unavailable"})
                    return
                now = time.monotonic()
                if ((self._last_frame is not None and now - self._last_frame >= STALE_S)
                        or (self._observation["state"] == "fresh" and now - self._published >= STALE_S)):
                    self._publish({"state": "stale"})
                    return
            if self._observation["state"] != "fresh":
                self._publish(self._observation)

    def _run(self):
        while not self._stop.is_set():
            if self._estimator is None:
                if not self._stop.wait(REPEAT_S):
                    self._watchdog()
                continue
            try:
                session, start_us, raw = self.mic.array_frames.get(timeout=0.1)
            except queue.Empty:
                self._watchdog()
                continue
            if session is None or session is not self.mic.capture_session:
                self._watchdog()
                continue
            if self._session is not session:
                self._estimator.reset()
                with self._lock:
                    self._session = session
                    self._publish({"state": "no_event"})
            try:
                event = self._estimator.push(raw, start_us, time.time_ns() // 1000)
            except (ValueError, ArithmeticError) as exc:
                print(f"[s10-direction] bad audio: {exc}", flush=True)
                self._estimator.reset()
                event = {"state": "unavailable", "reason": "invalid_audio"}
            if not self._stop.is_set() and self.mic.capture_session is session:
                self._last_frame = time.monotonic()
                if event is not None:
                    self._publish(event)

    def dispatch(self, action, _args):
        if action == "start":
            self.start()
        elif action == "stop":
            self.stop()
            return {"state": "idle"}
        elif action != "info":
            return None
        with self._lock:
            running = self._worker is not None and self._worker.is_alive()
            if running:
                self._watchdog()
            elif self._observation["state"] == "fresh":
                self._publish({"state": "unavailable", "reason": "worker_stopped"})
            observation = self._observation.copy()
            state = "running" if running else "idle"
            if observation["state"] in ("unavailable", "stale"):
                state = "unavailable"
            axes = []
            if self._estimator is not None:
                axes = ["front", "right"]
                if self._estimator.sectors is not None:
                    axes.extend(["back", "left"])
            return {"state": state, "sound_direction": observation,
                    "calibrated_directions": axes,
                    "topic_out": self.get_tool()["topic_out"]}
