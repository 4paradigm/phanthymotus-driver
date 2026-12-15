"""Run the local PICO bus in a separate RMW process from the T800 body."""
import multiprocessing
import os
import queue
import threading
import xml.etree.ElementTree as ET
from typing import Callable

from common import logsafe
from common.teleop_contract import COMMAND_TOPIC, STATE_TOPIC, MAX_WIRE_BYTES

DEFAULT_FASTDDS_PROFILE = "/opt/phanthy-motus/dds-local.xml"


def check_profile(path, domain):
    """Reject missing mounts and profiles that enable non-loopback transports."""
    if domain != 42:
        raise ValueError("teleop_requires_domain_42")
    try:
        root = ET.parse(path)
    except (OSError, ET.ParseError) as exc:
        raise ValueError("teleop_dds_profile_unavailable") from exc
    profiles = root.findall(".//{*}participant[@is_default_profile='true']/{*}rtps")
    transports = root.findall(".//{*}transport_descriptor")
    if len(profiles) == len(transports) == 1:
        rtps, transport = profiles[0], transports[0]
        ids = rtps.findall("{*}userTransports/{*}transport_id")
        addresses = transport.findall("{*}interfaceWhiteList/{*}address")
        if (rtps.findtext("{*}useBuiltinTransports") == "false"
                and transport.findtext("{*}type") == "UDPv4"
                and len(ids) == 1 and ids[0].text
                and ids[0].text == transport.findtext("{*}transport_id")
                and [a.text for a in addresses] == ["127.0.0.1"]):
            return
    raise ValueError("teleop_requires_loopback_profile")


def _fastdds_bridge_worker(profile_path: str, domain_id: int, conn, feedback) -> None:
    """Isolated Domain-42 FastDDS bridge child process for PICO teleop interop.

    T800's main driver process uses CycloneDDS on eth1 (domain 69), whereas
    ``pico/4ultra`` uses FastDDS with the host loopback profile on domain 42.
    Running the domain-42 pub/sub in a spawned child lets both RMWs coexist
    cleanly without cross-contamination.
    """
    logsafe.install(check_fd=False)
    check_profile(profile_path, domain_id)
    os.environ["RMW_IMPLEMENTATION"] = "rmw_fastrtps_cpp"
    os.environ["ROS_DOMAIN_ID"] = str(int(domain_id))
    os.environ["FASTRTPS_DEFAULT_PROFILES_FILE"] = profile_path
    os.environ.pop("CYCLONEDDS_URI", None)

    import rclpy
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String

    rclpy.init()
    node = Node("t800_teleop_fastdds_bridge")
    qos = QoSProfile(
        depth=16,
        reliability=ReliabilityPolicy.RELIABLE,
        history=HistoryPolicy.KEEP_LAST,
        durability=DurabilityPolicy.VOLATILE,
    )
    pub = node.create_publisher(String, STATE_TOPIC, qos)

    received = 0

    def on_cmd(msg):
        nonlocal received
        received += 1
        if len(msg.data.encode("utf-8")) > MAX_WIRE_BYTES:
            return
        try:
            conn.send(("cmd", str(msg.data)))
        except (BrokenPipeError, EOFError, OSError):
            pass

    node.create_subscription(String, COMMAND_TOPIC, on_cmd, qos)
    conn.send(("ready", None))
    try:
        while rclpy.ok():
            # As on G1, preserve grip edges while draining a bounded DDS backlog.
            idle = 0
            for index in range(2 * qos.depth):
                before = received
                rclpy.spin_once(node, timeout_sec=.01 if index == 0 else 0.)
                idle = idle + 1 if before == received else 0
                if idle == 2:
                    break
            if conn.poll() and conn.recv() is None:
                return
            try:
                payload = feedback.get_nowait()
            except queue.Empty:
                continue
            msg = String()
            msg.data = payload
            pub.publish(msg)
    except (EOFError, BrokenPipeError, KeyboardInterrupt):
        pass
    finally:
        try:
            node.destroy_node()
        except Exception:  # noqa: BLE001
            pass
        try:
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:  # noqa: BLE001
            pass
        try:
            conn.close()
        except Exception:  # noqa: BLE001
            pass


class FastDdsTeleopBridge:
    """Parent-side handle to the isolated Domain-42 FastDDS bridge process."""

    def __init__(self, profile_path: str, domain_id: int, on_raw_command: Callable[[str], None]):
        self._profile_path = profile_path
        self._domain_id = int(domain_id)
        self._on_raw_command = on_raw_command
        self._lock = threading.RLock()
        self._closed = threading.Event()
        self._conn = None
        self._feedback = None
        self._proc = None
        self._reader: threading.Thread | None = None

    @property
    def running(self):
        return bool(self._proc and self._proc.is_alive() and self._reader and self._reader.is_alive())

    def start(self) -> None:
        check_profile(self._profile_path, self._domain_id)
        with self._lock:
            if self._proc is not None and self._proc.is_alive():
                return
            self._closed.clear()
            ctx = multiprocessing.get_context("spawn")
            parent_conn, child_conn = ctx.Pipe(duplex=True)
            self._feedback = ctx.Queue(maxsize=1)
            proc = ctx.Process(
                target=_fastdds_bridge_worker,
                args=(self._profile_path, self._domain_id, child_conn, self._feedback),
                name="t800-teleop-fastdds",
                daemon=True,
            )
            proc.start()
            child_conn.close()
            self._conn = parent_conn
            self._proc = proc
            try:
                if not parent_conn.poll(5.) or parent_conn.recv() != ("ready", None):
                    raise RuntimeError("teleop_bridge_not_ready")
            except (EOFError, OSError, RuntimeError):
                self.stop()
                raise
            self._reader = threading.Thread(
                target=self._read_loop, args=(parent_conn,), name="t800-teleop-bridge-rx", daemon=True
            )
            self._reader.start()

    def _read_loop(self, conn) -> None:
        while not self._closed.is_set():
            try:
                if not conn.poll(0.05):
                    continue
                item = conn.recv()
            except (EOFError, OSError):
                return
            if not item:
                continue
            kind, raw = item
            if kind == "cmd":
                self._on_raw_command(raw)

    def publish_state(self, payload_str: str) -> None:
        with self._lock:
            if self._feedback is None or self._closed.is_set():
                return
            try:
                self._feedback.put_nowait(payload_str)
            except queue.Full:
                pass  # Never stall joint output on headset feedback.

    def stop(self) -> None:
        self._closed.set()
        with self._lock:
            conn, self._conn = self._conn, None
            if self._feedback is not None:
                self._feedback.cancel_join_thread()
                self._feedback.close()
                self._feedback = None
            proc, self._proc = self._proc, None
            reader, self._reader = self._reader, None
        if conn is not None:
            try:
                conn.send(None)
            except Exception:  # noqa: BLE001
                pass
            try:
                conn.close()
            except Exception:  # noqa: BLE001
                pass
        if proc is not None and proc.is_alive():
            proc.join(timeout=1.5)
            if proc.is_alive():
                proc.terminate()
                proc.join(timeout=0.5)
        if reader is not None and reader.is_alive():
            reader.join(timeout=0.5)
