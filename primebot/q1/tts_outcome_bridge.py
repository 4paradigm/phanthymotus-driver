"""Publish retained native TTS outcomes from the Q1 controller's AudioSDK."""
import json
import re
import socket
import tempfile
import time
from collections import defaultdict, deque
from contextlib import ExitStack, contextmanager, suppress
from os import fstat, getuid
from pathlib import Path

TOPIC = "/motus/q1/tts_outcomes"
RETENTION_S = 180
DIAGNOSTIC_LIMIT = 32 * 1024 * 1024
READ_LIMIT = 256 * 1024
TRACE_BINDING = re.compile(
    rb"\[[^\]]+\]\[Info\]\[\d+\]\[audio\.cpp:876\] "
    rb"AudioSDK playback terminal accepted: run_id=run:(?P<engine>[0-9a-f]+)-(?P<run>[0-9a-f]+) "
    rb"session_id=(?P<session>playback:(?P=engine)-[0-9a-f]+) "
    rb"trace_id=(?P<trace>q1-tts-[0-9a-f]{32})_[A-Za-z0-9]{23} input_kind=0 "
    rb"kind=(?P<kind>[01]) active_matches=true"
)
SDK_TERMINAL = re.compile(
    r"run=(?P<run>\d+); severity=0; kind=1; playback terminal: "
    r"session_id=(?P<session>playback:[0-9a-f]+-[0-9a-f]+), kind=(?P<kind>[01]), "
    r"accepted_bytes=[1-9]\d*, actual_sink=[^,]+, stop_reason=(?P<reason><none>|\d+), error=<none>"
)


class Outcomes:
    """Join trace bindings and terminal records by SDK run and playback session."""

    def __init__(self, instance):
        self.instance = instance
        self.records = deque()

    def update(self, bindings, diagnostics, now):
        while self.records and now - self.records[0][0] > RETENTION_S:
            self.records.popleft()
        for line in bindings:
            match = TRACE_BINDING.fullmatch(line)
            if match:
                self.records.append((now, (match["session"].decode(), int(match["run"], 16)),
                                     int(match["kind"]), match["trace"].decode()))
        for line in diagnostics:
            entry = json.loads(line)
            if entry["instance"] != self.instance or entry["category"] != "diagnostic":
                continue
            match = SDK_TERMINAL.fullmatch(entry["message"])
            if match and ((match["kind"] == "0") == (match["reason"] == "<none>")):
                self.records.append((now, (match["session"], int(match["run"])),
                                     int(match["kind"]), None))

        terminals, owners, candidates = defaultdict(set), defaultdict(set), defaultdict(set)
        for _, key, kind, trace in self.records:
            if trace is None:
                terminals[key].add(kind)
            else:
                owners[key].add((trace, kind))
        for key, bindings in owners.items():
            for trace, kind in bindings:
                candidates[trace].add((key, kind))
        result = {}
        for trace, matches in candidates.items():
            if len(matches) == 1:
                key, kind = next(iter(matches))
                if owners[key] == {(trace, kind)} and terminals[key] == {kind}:
                    result[trace] = "completed" if kind == 0 else "stopped"
        return result


def read_records(stream):
    data = stream.read(READ_LIMIT)
    complete, newline, partial = data.rpartition(b"\n")
    if not newline and len(data) == READ_LIMIT:
        raise ValueError("Q1 log record exceeded the read limit")
    if partial:
        stream.seek(-len(partial), 1)
    return complete.split(b"\n") if newline else ()


def follow_agent(stream, path):
    records = read_records(stream)
    if not records:
        with suppress(FileNotFoundError):
            if path.stat().st_ino != fstat(stream.fileno()).st_ino:
                replacement = path.open("rb")
                stream.close()
                return replacement, read_records(replacement)
    return stream, records


@contextmanager
def capture(directory):
    hub, = Path(f"/run/user/{getuid()}/audiosdk/v1/hubs").glob("*.sock")

    def query(command):
        with socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET) as client:
            client.settimeout(2)
            client.connect(str(hub))
            client.sendall((command + "\n").encode())
            return client.recv(8192).decode().strip()

    instance, = (line.split()[1] for line in query("LIST").splitlines()
                 if line.startswith("INSTANCE "))

    def status():
        return query("STATUS " + instance).split()

    if "logging=off" not in status():
        raise RuntimeError("Q1 AudioSDK diagnostics already in use")
    reply = query(f"START {instance} {directory}")
    if not reply.startswith("OK started path="):
        raise RuntimeError(reply)
    try:
        path = Path(reply.removeprefix("OK started path="))
        if path.parent != Path(directory):
            raise RuntimeError("AudioSDK returned an unexpected diagnostic path")
        yield instance, path, status
    finally:
        if query("STOP " + instance) != "OK stopped":
            raise RuntimeError("Could not close this AudioSDK diagnostic capture")


def main():
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from std_msgs.msg import String

    version = Path("/robot/software/aimrt_agent/.version").read_text().split()
    if version[2:4] != ["release-v1.2.1.18", "545ff518"]:
        raise RuntimeError("Unverified Q1 AudioSDK diagnostic format")
    agent_path = Path("/robot/persist/log/agent/agent.log")
    stream = agent_path.open("rb")
    stream.seek(0, 2)
    rclpy.init(domain_id=0)
    node = rclpy.create_node("motus_q1_tts_outcome_bridge")
    publisher = node.create_publisher(String, TOPIC, 1)
    try:
        outcomes = None
        while rclpy.ok():
            with tempfile.TemporaryDirectory(prefix="q1-tts-outcomes-") as directory, ExitStack() as logs:
                with capture(directory) as (instance, path, status):
                    if outcomes is None or outcomes.instance != instance:
                        outcomes = Outcomes(instance)
                    diagnostic = logs.enter_context(path.open("rb"))
                    next_check = 0.0
                    while rclpy.ok() and fstat(diagnostic.fileno()).st_size < DIAGNOSTIC_LIMIT:
                        now = time.monotonic()
                        if now >= next_check:
                            if "logging=on" not in status():
                                raise RuntimeError("Q1 AudioSDK capture is no longer running")
                            next_check = now + 1
                        stream, bindings = follow_agent(stream, agent_path)
                        results = outcomes.update(bindings, read_records(diagnostic), now)
                        publisher.publish(String(data=json.dumps(results)))
                        rclpy.spin_once(node, timeout_sec=0.25)
                # STOP flushes the previous capture. Keep its last callbacks before rotating.
                while records := read_records(diagnostic):
                    stream, bindings = follow_agent(stream, agent_path)
                    outcomes.update(bindings, records, time.monotonic())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        stream.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
