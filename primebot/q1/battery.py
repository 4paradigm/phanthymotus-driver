"""Q1 battery sensor card on the Motus DDS domain."""
import json
import multiprocessing
import time
from threading import Lock

from rclpy.node import Node
from std_msgs.msg import String

from common.vendor_runtime import action_schema, tool
from robot import read_robot

RESTART_DELAY_S = 5


class BatteryCard:
    PREFIX = "battery"

    def __init__(self, namespace, ros, robot_domain, loco_state_output=None, *, commands=None):
        self.topic = f"/{namespace}/{self.PREFIX}"
        self.output = [{"topic": self.topic, "format": "data/json"}]
        self.node = Node("primebot_q1_battery", context=ros.ctx_core)
        self.publisher = self.node.create_publisher(String, self.topic, 5)
        ros.executor_core.add_node(self.node)
        self.lock = Lock()
        self.latest = None
        self.active = True
        # Fast DDS profiles are process-wide. Only the vendor reader uses the physical LAN.
        self.robot_domain = robot_domain
        self.commands = commands
        self.loco_state_output = loco_state_output
        self.mp = multiprocessing.get_context("spawn")
        self.stopping = self.mp.Event()
        self.motion_stopped = self.mp.Event() if commands is not None else None
        self.reader = self.receiver = None
        self.reader_started = 0.0
        self.tick_failed = False
        self.timer = None

    def get_tool(self):
        return tool(
            self.PREFIX,
            "sensor",
            "Live Q1 battery state of charge (SOC), voltage, current, power, temperature, "
            "remaining capacity, and cycle count",
            action_schema(
                {
                    "info": ([], "Get the card status, output topic, and latest battery reading"),
                    "start": ([], "Resume publishing battery readings"),
                    "stop": ([], "Pause publishing battery readings"),
                },
                {},
            ),
            topic_out=self.output,
        )

    def spawn_reader(self):
        self.receiver, sender = self.mp.Pipe(duplex=False)
        if self.motion_stopped is not None:
            self.motion_stopped.clear()
        self.reader = self.mp.Process(target=read_robot,
                                      args=(self.robot_domain, sender, self.stopping, self.loco_state_output,
                                            self.commands, self.motion_stopped), daemon=True)
        self.reader.start()
        sender.close()
        self.reader_started = time.monotonic()

    def end_reader(self):
        if self.reader is not None:
            # A motion worker owns the final zero and input-source release.
            # Keep draining telemetry until it finishes or its process exits.
            while self.motion_stopped is not None and self.reader.is_alive() and not self.motion_stopped.wait(0.1):
                if self.receiver.poll():
                    try:
                        self.receiver.recv()
                    except EOFError:
                        pass
            self.reader.join(timeout=3)
            if self.reader.is_alive():
                self.reader.terminate()
                self.reader.join()
        if self.receiver is not None:
            self.receiver.close()

    def start(self):
        with self.lock:
            self.spawn_reader()
        self.timer = self.node.create_timer(0.5, self.tick)

    def stop(self):
        if self.stopping.is_set():
            return
        self.stopping.set()
        if self.timer:
            self.timer.cancel()
        with self.lock:
            self.end_reader()
            self.node.destroy_node()

    def snapshot(self):
        if self.latest is None:
            return {"battery": {"state": "waiting"}}
        stamp, values = self.latest
        age = max(0, time.monotonic() - stamp)
        return {"battery": {"state": "live" if age <= 5 else "stale",
                            "age_s": round(age, 2), **values}}

    def tick(self):
        with self.lock:
            if self.stopping.is_set():
                return
            # A timer on the shared core executor: an exception here ends its spin
            # loop and stops every core topic of this driver.
            try:
                try:
                    while self.receiver.poll():
                        self.latest = self.receiver.recv()
                except EOFError:
                    pass
                if (not self.reader.is_alive()
                        and time.monotonic() - self.reader_started >= RESTART_DELAY_S):
                    print(f"[q1] battery reader exited ({self.reader.exitcode}); restarting", flush=True)
                    self.end_reader()
                    self.spawn_reader()
                if self.active:
                    self.publisher.publish(String(data=json.dumps(self.snapshot(), ensure_ascii=False)))
                self.tick_failed = False
            except Exception as exc:
                if not self.tick_failed:
                    print(f"[q1] battery tick failed: {exc!r}", flush=True)
                self.tick_failed = True

    def dispatch(self, action, args):
        with self.lock:
            if action == "start":
                self.active = True
            elif action == "stop":
                self.active = False
            elif action not in ("info", self.PREFIX):
                return None
            return {"state": "running" if self.active else "idle", "topic_out": self.output,
                    "data": self.snapshot()}
