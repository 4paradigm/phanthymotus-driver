"""Read-only paired FR3 measurements and native desired joint state."""

from __future__ import annotations

import json
import logging
import math
import os
import re
import selectors
import subprocess
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path

from common.control import SCHEMA
from common.vendor_runtime import tool
from franka.fr3.arm_ips import mapping
from franka.fr3.device import FrankaPlugin, JOINT_NAMES as ARM_NAMES
from hardware import canonical_ip


log = logging.getLogger(__name__)
JOINT_NAMES = (*ARM_NAMES, "fr3_gripper")
PUBLISH_HZ = 14.0
STALE_MS = 500
HAND_OPEN = .08
GRIPPER_CONVENTION = "closure_0_open_1_closed"
PNP_SCHEMA = "fr3.pnp_telemetry/1"
PNP_SOURCES = {"following": "pnp_teleop_follow", "playback_running": "pnp_playback"}
MAX_PNP_LINE = 4096


def _finite(value):
    try:
        return type(value) in (int, float) and math.isfinite(value)
    except OverflowError:
        return False


def _joints(values):
    return isinstance(values, (list, tuple)) and len(values) == 7 and all(map(_finite, values))


def _closure(width):
    return 1. - min(HAND_OPEN, max(0., width)) / HAND_OPEN


def _gripper_action_closure(hand):
    motion = hand.get("motion")
    if isinstance(motion, dict):
        status = motion.get("status")
        target = motion.get("target")
        if status == "stopping" and isinstance(target, dict):
            return 0.  # STOP retains the original target on an interrupted native record.
        if status in ("submitted", "accepted", "running", "succeeded") and isinstance(target, dict):
            action = target.get("action")
            if action == "grasp":
                return 1.
            if action == "set_position" and _finite(target.get("width_m")):
                return _closure(target["width_m"])
            if action in ("homing", "stop", "stopmotion"):
                return 0.
    return float(hand["is_grasped"])


def _stamp(sample, capture_key, wall_ms, mono_ns):
    if not isinstance(sample, dict) or sample.get("connected") is not True:
        return None
    stamp = sample.get("timestamp_ms")
    if type(stamp) is not int or not 0 < stamp <= wall_ms:
        return None
    if capture_key in sample:
        capture = sample[capture_key]
        if type(capture) is not int or not 0 < capture <= mono_ns:
            return None
        # Native acquisition can precede receipt at Python by more than a tick.
        stamp = min(stamp, wall_ms - (mono_ns - capture) // 1_000_000)
    return stamp if stamp > 0 and 0 <= wall_ms - stamp < STALE_MS else None


class _PnpStream:
    """A single supervised, read-only SSH reader for one remote emitter."""

    def __init__(self, host, side, address, wall, mono, process_factory):
        self.host, self.side, self.address = host, side, address
        self._wall, self._mono, self._popen = wall, mono, process_factory
        self.users = 0
        self.cancel = threading.Event()
        self._lock = threading.Lock()
        self._sample = None
        self._status = "waiting"
        self._process = None
        self.thread = threading.Thread(target=self._run, name=f"fr3-pnp-telemetry-{side}", daemon=True)

    def _accept_line(self, line):
        line = line.removesuffix(b"\n")
        if not 0 < len(line) <= MAX_PNP_LINE or b"\n" in line or b"\r" in line:
            return False
        try:
            data = json.loads(line.decode("utf-8"))
            if not isinstance(data, dict) or data.get("schema") != PNP_SCHEMA or data.get("side") != self.side:
                return False
            if "robot_ip" in data and canonical_ip(data["robot_ip"]) != self.address:
                return False
            phase = data.get("phase")
            mode = PNP_SOURCES.get(phase) if isinstance(phase, str) else None
            if (mode is None or data.get("source_mode") != mode or
                    data.get("gripper_convention") != GRIPPER_CONVENTION):
                return False
            if any(type(data.get(k)) is not int or data[k] <= 0 for k in ("seq", "observed_ns", "wall_ms")):
                return False
            q, action = data.get("q"), data.get("action_q")
            closure, action_closure = data.get("gripper_closure"), data.get("action_gripper_closure")
            if (not (_joints(q) and _joints(action)) or not all(
                    _finite(value) and 0 <= value <= 1 for value in (closure, action_closure))):
                return False
        except (ValueError, RecursionError):
            return False
        received_ns, wall_ms = int(self._mono() * 1e9), int(self._wall() * 1000)
        with self._lock:
            if self.cancel.is_set():
                return False
            self._sample = received_ns, wall_ms, mode, (*q, closure), (*action, action_closure)
        return True

    def snapshot(self):
        with self._lock:
            status, sample = self._status, self._sample
        if self.cancel.is_set():
            return "unconfigured", None
        if sample is None:
            return status, None
        received_ns, wall_ms, source, q, action = sample
        if not 0 <= int(self._mono() * 1e9) - received_ns < STALE_MS * 1_000_000:
            return "stale", None
        return "fresh", (wall_ms, source, q, action)

    def _set_status(self, status, *, clear=False):
        with self._lock:
            self._status = status
            if clear:
                self._sample = None

    def _command(self):
        from franka.fr3.pnp_initialize import paths

        key, known = paths()
        if not key.is_file() or not known.is_file():
            base = Path("/run/fr3-pnp-ssh")
            key, known = base / "id_ed25519", base / "known_hosts"
        if not key.is_file() or not known.is_file():
            return None
        return ["ssh", "-i", str(key), "-o", "IdentitiesOnly=yes", "-o", f"UserKnownHostsFile={known}",
                "-o", "BatchMode=yes", "-o", "StrictHostKeyChecking=yes", "-o", "ConnectTimeout=4",
                "-o", "ServerAliveInterval=2", "-o", "ServerAliveCountMax=2", "--", self.host,
                "pnp-stream-telemetry", self.side]

    def _read(self, stdout):
        """Discard the entire oversized line, including any valid-looking suffix."""
        line = bytearray()
        oversized = False
        accepted = False
        with selectors.DefaultSelector() as selector:
            selector.register(stdout, selectors.EVENT_READ)
            while not self.cancel.is_set():
                if not selector.select(.2):
                    continue
                chunk = os.read(stdout.fileno(), MAX_PNP_LINE)
                if not chunk:
                    break
                parts = chunk.split(b"\n")
                for part in parts[:-1]:
                    if not oversized and len(line) + len(part) <= MAX_PNP_LINE:
                        accepted |= self._accept_line(bytes(line) + part)
                    line.clear()
                    oversized = False
                tail = parts[-1]
                if len(line) + len(tail) > MAX_PNP_LINE:
                    oversized = True
                    line.clear()
                elif not oversized:
                    line.extend(tail)
        return accepted

    @staticmethod
    def _reap(process):
        try:
            if process.stdin is not None:
                try:
                    process.stdin.close()  # EOF lets the remote command retire its socket.
                except OSError:
                    pass  # A closed pipe must not skip wait/terminate/kill.
            try:
                process.wait(timeout=.5)
            except subprocess.TimeoutExpired:
                process.terminate()
                try:
                    process.wait(timeout=.5)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait(timeout=.5)
        finally:
            if process.stdout is not None:
                process.stdout.close()

    def _run(self):
        delay = 1
        while not self.cancel.is_set():
            process = None
            accepted = False
            try:
                command = self._command()
                if command is None:
                    self._set_status("missing_keys")
                elif not self.cancel.is_set():
                    self._set_status("waiting")
                    process = self._process = self._popen(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                                          stderr=subprocess.DEVNULL)
                    accepted = self._read(process.stdout)
            except (OSError, ValueError, subprocess.SubprocessError):
                self._set_status("reconnecting", clear=True)
            finally:
                if process is not None:
                    self._set_status("reconnecting", clear=True)
                    try:
                        self._reap(process)
                    except (OSError, ValueError, subprocess.SubprocessError):
                        # Preserve the registry slot rather than start a second reader over this one.
                        self._set_status("cleanup_failed", clear=True)
                        log.warning("FR3 PNP telemetry process could not be reaped", exc_info=True)
                        return
                    self._process = None
            if accepted:
                delay = 1
            self.cancel.wait(delay)
            delay = min(10, delay * 2)


@dataclass
class _Run:
    address: str
    epoch: int
    node: object = None
    publish: tuple = ()
    publisher_stop: threading.Event = field(default_factory=threading.Event)
    publisher_thread: threading.Thread | None = None
    close_on_exit: bool = False
    sample_lock: object = field(default_factory=threading.Lock)
    observing: bool = False
    stream: _PnpStream | None = None
    telemetry_source: str | None = None
    local_fci_status: str = "unavailable"
    pnp_stream_status: str = "unconfigured"


@dataclass
class _Card:
    lock: object = field(default_factory=threading.RLock)
    selection: dict = field(default_factory=dict)
    config: dict = field(default_factory=dict)
    run: _Run | None = None
    epoch: int = 0
    pending_stops: int = 0
    seq: int = 0


class FrankaActionStatesPlugin:
    PREFIX = "action_states"

    def __init__(self, config, namespace, ros2, *, arm_manager, gripper_manager,
                 discovery=None, controller_configuration=None,
                 wall_clock=time.time, monotonic_clock=time.monotonic,
                 pnp_teleop=None, process_factory=None):
        self._namespace = namespace.strip("/") or "franka"
        self._ros2 = ros2
        self._arm_manager, self._gripper_manager = arm_manager, gripper_manager
        self._discovery, self._controller = discovery, controller_configuration
        self._teach = pnp_teleop
        self._popen = process_factory if process_factory is not None else subprocess.Popen
        self._pnp_streams = {}
        self._wall, self._mono = wall_clock, monotonic_clock
        self._lock = threading.Lock()
        self._cards = {}
        self._closed = False
        self._fields = ("arm", "publish_hz") if self._controller is not None else FrankaPlugin.CONFIG_FIELDS
        configured = config.get(self.PREFIX, {}) or {}
        self._defaults = {key: configured[key] for key in self._fields if key in configured}

    @staticmethod
    def _slug(key):
        return key.replace("-", "_")

    def _topics(self, key):
        base = f"/{self._namespace}/action_states_{self._slug(key)}"
        return [{"topic": base + "/state/joints", "format": "state/joint"},
                {"topic": base + "/action/joints", "format": "control/joint"}]

    def get_tools(self):
        hz = {"type": "number", "title": "发布频率 (Hz)", "scope": "instance",
              "default": PUBLISH_HZ, "minimum": 1, "maximum": 30}
        if self._controller is not None:
            properties = {"arm": {"type": "string", "enum": ["left", "right"],
                                  "title": "机械臂", "scope": "instance"}}
        else:
            robots = self._discovery.snapshot()["robots"] if self._discovery is not None else []
            options = {robot["ip"]: robot["label"] for robot in robots}
            with self._lock:
                defaults = self._defaults.copy()
                cards = tuple(self._cards.values())
            for ip in [defaults.get("robot_ip"), *(card.config.get("robot_ip") for card in cards)]:
                if ip and ip != "__manual__":
                    options.setdefault(ip, f"已配置 · {ip}")
            options["__manual__"] = "手动输入 IP"
            properties = {"robot_ip": {"type": "string", "title": "机械臂", "scope": "instance", "x-sensitive": True,
                                       "oneOf": [dict(const=ip, title=label) for ip, label in options.items()]},
                          "manual_robot_ip": {"type": "string", "scope": "instance", "x-sensitive": True,
                                              "advanced": True, "title": "手动 IP"}}
        properties["publish_hz"] = hz
        definition = tool(self.PREFIX, "sensor", "FR3 关节实测与原生期望状态（只读）。",
                          topic_out=[{"format": "state/joint"}, {"format": "control/joint"}])
        definition.update(multiInstance=True, robot_type="franka",
                          configSchema={"type": "object", "properties": properties, "required": [self._fields[0]]})
        return [definition]

    def _validate(self, selection):
        config = FrankaPlugin._validate({"publish_hz": PUBLISH_HZ, **selection})
        if self._controller is not None and config.get("arm") not in (None, "left", "right"):
            raise ValueError("Select left or right arm")
        return config

    def _binding(self, config):
        # Teach holds its own lock across SSH actions; only copy locally cached settings.
        hosts = dict(getattr(self._teach, "_hosts", {}))
        if self._controller is not None:
            side = config.get("arm")
            if side is None:
                raise ValueError("Select left or right arm before starting")
            host, arms, user, _ = self._controller.snapshot()
            address = mapping(arms)[side]
            # The confirmed controller is the primary host. Teach may have a
            # separately configured left master, but its cached primary can be stale.
            binding = (hosts.get("left") if side == "left" else None) or (f"{user}@{host}" if user and host else None)
            return address, (binding, side) if binding else None
        address = config.get("robot_ip")
        if not address:
            raise ValueError("Configure robot_ip before starting")
        settings = dict(getattr(self._teach, "_settings", {}))
        for side in ("left", "right"):
            try:
                matches = canonical_ip(settings.get(f"{side}_slave_ip")) == address
            except ValueError:
                continue
            host = hosts.get(side) or hosts.get("right")
            if matches and host:
                return address, (host, side)
        return address, None

    def _attach_pnp(self, key, address):
        if key is None:
            return None
        stream = self._pnp_streams.get(key)
        if stream is None:
            stream = _PnpStream(*key, address, self._wall, self._mono, self._popen)
            stream.thread.start()
            self._pnp_streams[key] = stream
        elif stream.cancel.is_set() or stream.address != address:
            return None  # Never replace a shared stream or consume data for a different address.
        stream.users += 1
        return stream

    def _detach_pnp(self, stream):
        if stream is None:
            return
        with self._lock:
            stream.users -= 1
            if stream.users:
                return
            stream.cancel.set()
        stream.thread.join(timeout=2)
        if stream.thread.is_alive() or stream._process is not None:
            log.warning("FR3 PNP telemetry reader did not retire before its stop deadline")
            return
        with self._lock:
            del self._pnp_streams[(stream.host, stream.side)]

    def _info(self, key, card):
        run, cfg = card.run, card.config
        result = {"state": "running" if run else "idle", "observing": bool(run and run.observing),
                  "robot_type": "franka", "read_only": True, "publish_hz": cfg.get("publish_hz", PUBLISH_HZ),
                  "topic_in": [], "topic_out": self._topics(key)}
        target = self._fields[0]
        result[target] = cfg.get(target)
        pnp_status = run.pnp_stream_status if run else "unconfigured"
        if run and run.stream and pnp_status != "binding_changed":
            pnp_status = run.stream.snapshot()[0]
        result.update(telemetry_source=run.telemetry_source if run else None,
                      local_fci_status=run.local_fci_status if run else "unavailable",
                      pnp_stream_status=pnp_status)
        if run is not None and not run.observing:
            if run.local_fci_status == run.pnp_stream_status == "fresh":
                result["message"] = "Telemetry source conflict: local FCI and PNP are both fresh for this arm"
            elif pnp_status == "binding_changed":
                result["message"] = "PNP telemetry binding changed; restart this card to observe the new endpoint"
            elif run.stream is not None:
                result["message"] = "Waiting for fresh state from active local FR3 arm and Hand sessions or PNP telemetry"
            else:
                result["message"] = "Waiting for fresh state from active local FR3 arm and Hand sessions"
        return result

    def start(self):
        pass  # The plugin owns no hardware; only card start creates a timer.

    def dispatch(self, action, args):
        if args.get("_tool_name", self.PREFIX) != self.PREFIX or action not in ("config", "start", "stop", "info"):
            return None
        key = args.get("instance_id", "")
        supplied = {key: args[key] for key in self._fields if key in args}
        try:
            if action == "config" and key == "":
                with self._lock:
                    if self._closed:
                        raise RuntimeError("Driver is shutting down")
                    selection = {**self._defaults, **supplied}
                    self._validate(selection)
                    self._defaults = selection
                return {"state": "configured", "read_only": True, "robot_type": "franka"}
            if not isinstance(key, str) or not re.fullmatch(r"[A-Za-z0-9_][A-Za-z0-9_-]{0,127}", key):
                raise ValueError("A valid instance_id is required")
            with self._lock:
                if any(other != key and self._slug(other) == self._slug(key) for other in self._cards):
                    raise ValueError("instance_id collides with another card's DDS topic")
                card = self._cards.setdefault(key, _Card())
                if action == "stop":
                    self._gate_stop(card)
                epoch, defaults = card.epoch, self._defaults.copy()
            if action == "stop":
                return self._stop_card(key, card)
            with card.lock:
                if action in ("config", "start"):
                    if not self._current(card, epoch):
                        raise RuntimeError("Card operation was stopped")
                    selection = {**defaults, **card.selection, **supplied}
                    cfg = self._validate(selection)
                    if card.run is not None and cfg != card.config:
                        raise ValueError("Stop the card before changing its target or publish rate")
                    if action == "start" and card.run is None:
                        address, pnp_key = self._binding(cfg)
                        run = _Run(address, epoch)
                        if self._ros2 is not None:
                            self._open_ros(key, card, run, cfg["publish_hz"])
                        try:
                            with self._lock:
                                if self._closed or card.epoch != epoch or card.pending_stops:
                                    raise RuntimeError("Card start was stopped")
                                run.stream = self._attach_pnp(pnp_key, address)
                                card.selection, card.config = selection, cfg
                                card.run = run
                        except Exception:
                            self._close_ros(run)
                            raise
                    else:
                        card.selection, card.config = selection, cfg
                return self._info(key, card)
        except (RuntimeError, ValueError) as exc:
            return {"state": "error", "adapter_ok": False, "message": str(exc)}

    def _open_ros(self, key, card, run, hz):
        from rclpy.node import Node
        from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
        from std_msgs.msg import String

        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST, durability=DurabilityPolicy.VOLATILE)
        node = run.node = Node("action_states_" + self._slug(key), context=getattr(self._ros2, "ctx_core", None))
        try:
            pubs = [node.create_publisher(String, output["topic"], qos) for output in self._topics(key)]

            def send(pub, payload):
                msg = String()
                msg.data = json.dumps(payload, allow_nan=False, separators=(",", ":"))
                pub.publish(msg)

            run.publish = (send, *pubs)
            worker = threading.Thread(target=self._publish_loop, args=(card, run, 1 / hz),
                                      name=f"fr3-action-states-{self._slug(key)}", daemon=True)
            worker.start()
            run.publisher_thread = worker
        except Exception:
            self._close_ros(run)
            raise

    def _publish_loop(self, card, run, period):
        try:
            while not run.publisher_stop.wait(period):
                if card.run is not run:
                    continue  # Start may not yet have committed the run.
                try:
                    self._tick(card, run)
                except Exception:
                    log.exception("FR3 action_states publisher tick failed")
        finally:
            if run.close_on_exit:
                try:
                    self._finish_stop(card, run)
                except Exception:
                    log.exception("FR3 action_states publisher self-stop cleanup failed")

    def _close_ros(self, run):
        run.publisher_stop.set()
        worker = run.publisher_thread
        if worker is not None and worker is not threading.current_thread():
            worker.join()
        try:
            if run.node is not None:
                run.node.destroy_node()
        finally:
            run.node = None
            run.publish = ()

    @staticmethod
    def _gate_stop(card):
        card.epoch += 1
        card.pending_stops += 1
        run = card.run
        if run is not None:
            run.publisher_stop.set()

    def _current(self, card, epoch):
        with self._lock:
            return not self._closed and card.epoch == epoch and not card.pending_stops

    def _stop_card(self, key, card):
        with card.lock:
            run, card.run = card.run, None
            if run is not None and run.publisher_thread is threading.current_thread():
                # Finish the callback before destroying its publisher. Keep the restart gate closed.
                run.close_on_exit = True
                return self._info(key, card)
        self._finish_stop(card, run)
        return self._info(key, card)

    def _finish_stop(self, card, run):
        # Keep pending_stops set, but do not hold the card lock across join.
        try:
            if run is not None:
                try:
                    self._close_ros(run)
                finally:
                    self._detach_pnp(run.stream)
        finally:
            with self._lock:
                card.pending_stops -= 1

    def stop(self):
        with self._lock:
            self._closed = True
            cards = tuple(self._cards.items())
            for _, card in cards:
                self._gate_stop(card)
        for key, card in cards:
            try:
                self._stop_card(key, card)
            except Exception:
                log.exception("FR3 action_states %s: failed to close ROS node", key)

    def tick(self, instance_id):
        with self._lock:
            card = self._cards.get(instance_id)
            run = card.run if card is not None else None
        return self._tick(card, run) if run is not None else None

    def _tick(self, card, run):
        if not self._current(card, run.epoch) or not run.sample_lock.acquire(blocking=False):
            return None
        try:
            local, pnp = None, None
            pnp_status = "unconfigured"
            try:
                address, pnp_key = self._binding(card.config)
            except (RuntimeError, ValueError):
                address, pnp_key = None, None
            if address == run.address:
                try:
                    arm = self._arm_manager.read_active_state(run.address)
                    hand = self._gripper_manager.read_active_state(run.address)
                    local = self._local_sample(arm, hand)
                except (RuntimeError, ValueError):
                    pass  # A local reader failure does not invalidate a trusted PNP frame.
            if run.stream and (address != run.address or pnp_key != (run.stream.host, run.stream.side)):
                pnp_status = "binding_changed"
            elif run.stream:
                # Use the latest buffered packet only after potentially delayed local reads.
                pnp_status, pnp = run.stream.snapshot()
            # Two simultaneously fresh authorities indicate a binding conflict.
            sample = None if local is not None and pnp is not None else local or pnp
            # Do not block teardown on a callback whose reads or lock entry were delayed.
            if not card.lock.acquire(blocking=False):
                return None
            try:
                if card.run is not run or not self._current(card, run.epoch):
                    return None
                run.observing = sample is not None
                run.local_fci_status = "fresh" if local else "unavailable"
                run.pnp_stream_status = pnp_status
                run.telemetry_source = sample[1] if sample is not None else None
                if sample is None:
                    return None
                pair = self._pair(sample)
                state, action = pair
                card.seq += 1
                action["seq"] = card.seq
                if run.publish:
                    send, state_pub, action_pub = run.publish
                    send(state_pub, state)
                    if not self._current(card, run.epoch):
                        return None  # A STOP from inside publish must not send the second frame.
                    send(action_pub, action)
                return pair
            except Exception:
                if run.observing:
                    log.exception("FR3 action_states publication failed")
                run.observing = False
                return None
            finally:
                card.lock.release()
        finally:
            run.sample_lock.release()

    def _local_sample(self, arm, hand):
        wall_ms, mono_ns = int(self._wall() * 1000), int(self._mono() * 1_000_000_000)
        arm_stamp = _stamp(arm, "captured_ns", wall_ms, mono_ns)
        hand_stamp = _stamp(hand, "sdk_received_ns", wall_ms, mono_ns)
        if arm_stamp is None or hand_stamp is None or not (_joints(arm.get("q")) and _joints(arm.get("q_d"))):
            return None
        width, maximum, grasped = hand.get("width"), hand.get("max_width"), hand.get("is_grasped")
        if not (_finite(width) and width >= -.002 and _finite(maximum) and maximum > 0 and type(grasped) is bool):
            return None
        return (min(arm_stamp, hand_stamp), "local_fci", [*arm["q"], _closure(width)],
                [*arm["q_d"], _gripper_action_closure(hand)])

    def _pair(self, sample):
        obs, source, measured, desired = sample
        fields = dict(schema=SCHEMA, dof=len(JOINT_NAMES), joint_names=list(JOINT_NAMES),
                      gripper_convention=GRIPPER_CONVENTION, telemetry_source=source)
        state = dict(fields, kind="joint_state", stamp_ms=obs, values=list(measured))
        action = dict(fields, stamp_ms=max(int(self._wall() * 1000), obs), obs_stamp_ms=obs,
                      ttl_ms=STALE_MS, source="fr3.action_states", priority=50, mode="joint_position",
                      names=list(JOINT_NAMES), values=list(desired),
                      action_source="native_qd_and_gripper_command" if source == "local_fci" else source)
        return state, action
