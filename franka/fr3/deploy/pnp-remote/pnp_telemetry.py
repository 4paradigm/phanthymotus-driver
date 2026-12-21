"""Best-effort workstation telemetry; never sends robot commands."""
import ipaddress
import json
import math
import os
from pathlib import Path
import select
import signal
import socket
import sys
import time


ROOT = Path(__file__).resolve().parent
VALID_SIDES = ("left", "right")
SOURCES = {"following": "pnp_teleop_follow", "playback_running": "pnp_playback"}
VALID_PHASES = tuple(SOURCES)
GRIPPER_OPEN_WIDTH_M = .08
SCHEMA = "fr3.pnp_telemetry/1"
GRIPPER_CONVENTION = "closure_0_open_1_closed"
MAX_PACKET = 4096


def socket_path(side, base_dir=None):
    if side not in VALID_SIDES:
        raise ValueError("Invalid PNP telemetry side")
    return Path(base_dir if base_dir is not None else os.environ.get("FR3_TELEMETRY_DIR") or ROOT) / f"telemetry-{side}.sock"


def _number(value, low, high):
    if isinstance(value, (bool, str, bytes)):
        raise ValueError("Expected a number")
    try:
        value = float(value)
    except (TypeError, ValueError, OverflowError) as exc:
        raise ValueError("Expected a number") from exc
    if not math.isfinite(value) or not low <= value <= high:
        raise ValueError("Telemetry value is not finite or outside its range")
    return value


def _unit(value):
    return min(1., max(0., value))


def closure_from_openness(value):
    return 1. - _unit(_number(value, -.02, 1.02))


def closure_from_width(width_m, open_width_m=GRIPPER_OPEN_WIDTH_M):
    open_width_m = _number(open_width_m, 0., math.inf)
    if open_width_m == 0:
        raise ValueError("Expected a positive opening width")
    return 1. - _unit(_number(width_m, -.002, open_width_m + .005) / open_width_m)


def closure_from_command(value):
    return _unit(_number(value, -.02, 1.02))


def _joints(values):
    if isinstance(values, (bytes, str, dict)) or len(values) != 7:
        raise ValueError("Expected seven arm joints")
    return [_number(value, -math.inf, math.inf) for value in values]


class Emitter:
    def __init__(self, side, robot_ip, phase, *, base_dir=None, root=None):
        self.path = socket_path(side, base_dir if base_dir is not None else root)
        if phase not in VALID_PHASES or not isinstance(robot_ip, str):
            raise ValueError("Invalid PNP telemetry identity")
        self.identity = dict(schema=SCHEMA, side=side, robot_ip=str(ipaddress.IPv4Address(robot_ip)),
                             phase=phase, source_mode=SOURCES[phase], gripper_convention=GRIPPER_CONVENTION)
        self.seq = 0
        self._socket = None

    def close(self):
        if self._socket is not None:
            self._socket.close()
            self._socket = None

    def emit(self, q, gripper_closure, action_q, action_gripper_closure, *, observed_ns=None, wall_ms=None):
        try:
            observed_ns = time.monotonic_ns() if observed_ns is None else observed_ns
            wall_ms = time.time_ns() // 1_000_000 if wall_ms is None else wall_ms
            if any(type(stamp) is not int or stamp <= 0 for stamp in (observed_ns, wall_ms)):
                return False
            payload = dict(self.identity, seq=self.seq + 1, observed_ns=observed_ns, wall_ms=wall_ms,
                           q=_joints(q), gripper_closure=_number(gripper_closure, 0., 1.),
                           action_q=_joints(action_q), action_gripper_closure=_number(action_gripper_closure, 0., 1.))
            packet = json.dumps(payload, separators=(",", ":"), allow_nan=False).encode("ascii")
            if len(packet) > MAX_PACKET:
                return False
            if self._socket is None:
                with_socket = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
                try:
                    with_socket.setblocking(False)
                except OSError:
                    with_socket.close()
                    raise
                self._socket = with_socket
            self._socket.sendto(packet, str(self.path))
        except (OSError, TypeError, ValueError, OverflowError):
            return False
        self.seq += 1
        return True

    def emit_follow(self, obs, action, *, observed_ns=None):
        try:
            measured = obs["joint_positions"]
            if len(measured) != 8 or len(action) != 8:
                return False
            return self.emit(measured[:7], closure_from_openness(measured[7]),
                             action[:7], closure_from_command(action[7]), observed_ns=observed_ns)
        except (KeyError, IndexError, TypeError, ValueError):
            return False


TelemetryEmitter = Emitter


def emit_follow(emitter, obs, action, *, observed_ns=None):
    return emitter.emit_follow(obs, action, observed_ns=observed_ns)


def emit_playback(emitter, q, measured_width_m, action_q, action_closure, *,
                  observed_ns=None, open_width_m=GRIPPER_OPEN_WIDTH_M):
    try:
        return emitter.emit(q, closure_from_width(measured_width_m, open_width_m), action_q,
                            closure_from_command(action_closure), observed_ns=observed_ns)
    except ValueError:
        return False


def _inode(path):
    info = path.lstat()
    return info.st_dev, info.st_ino


def stream(side, *, base_dir=None, root=None):
    path = socket_path(side, base_dir if base_dir is not None else root)
    temporary = path.with_name(f".t-{side}-{os.getpid()}.sock")
    stopped = False

    def stop(_signal, _frame):
        nonlocal stopped
        stopped = True

    signals = (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)
    original = {sig: signal.signal(sig, stop) for sig in signals}
    owned = None
    try:
        with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as receiver:
            receiver.bind(str(temporary))
            owned = _inode(temporary)
            temporary.chmod(0o600)
            temporary.replace(path)
            stdin, stdout = sys.stdin.fileno(), sys.stdout.fileno()
            blocking = os.get_blocking(stdout)
            os.set_blocking(stdout, False)
            output_events = select.poll()
            output_events.register(stdout, select.POLLOUT)
            try:
                while not stopped:
                    readable, _, _ = select.select([stdin, receiver], [], [], .2)
                    pipe_closed = any(event & (select.POLLERR | select.POLLHUP | select.POLLNVAL)
                                      for _, event in output_events.poll(0))
                    if stopped or pipe_closed or (stdin in readable and not os.read(stdin, 4096)):
                        break
                    if receiver not in readable:
                        continue
                    packet = receiver.recv(MAX_PACKET + 1)
                    if not packet or len(packet) > MAX_PACKET or b"\n" in packet or b"\r" in packet:
                        continue
                    try:
                        if os.write(stdout, packet + b"\n") != len(packet) + 1:
                            break  # Never append a new record to a truncated line.
                    except BlockingIOError:
                        continue  # A slow reader must not accumulate old telemetry.
                    except BrokenPipeError:
                        break
            finally:
                os.set_blocking(stdout, blocking)
    finally:
        for candidate in (temporary, path):
            try:
                if owned is not None and _inode(candidate) == owned:
                    candidate.unlink()
            except FileNotFoundError:
                pass
        for sig, handler in original.items():
            signal.signal(sig, handler)


if __name__ == "__main__":
    if len(sys.argv) != 3 or sys.argv[1] != "stream" or sys.argv[2] not in VALID_SIDES:
        sys.exit("usage: pnp_telemetry.py stream left|right")
    stream(sys.argv[2])
