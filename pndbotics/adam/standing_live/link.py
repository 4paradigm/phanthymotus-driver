"""Standing commands and clock sync over a mutually authenticated, single-client link."""
import json
import math
import secrets
import socket
import ssl
import threading
import time
from pathlib import Path

JETSON = "10.10.20.126"
NUC = "10.10.20.127"

PORT = 46576
HEAD_PROTOCOL = "adam-stand/1"
ARM_PROTOCOL = "adam-stand-arm/1"
WATCHDOG_NS = 500_000_000
ZERO = (0., 0.)


def read(file):
    data = file.readline(8192)
    if not data.endswith(b"\n"):
        raise EOFError("closed or oversized Standing record")
    return json.loads(data)


def send(sock, data):
    sock.sendall(json.dumps(data, allow_nan=False, separators=(",", ":")).encode() + b"\n")


def configure(sock):
    sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    sock.settimeout(.5)


def tls(directory, server):
    path = Path(directory)
    role = "nuc" if server else "jetson"
    ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER if server else ssl.PROTOCOL_TLS_CLIENT)
    ctx.minimum_version = ssl.TLSVersion.TLSv1_3
    ctx.verify_mode = ssl.CERT_REQUIRED
    ctx.load_verify_locations(cafile=str(path / "ca.crt"))
    ctx.load_cert_chain(str(path / (role + ".crt")), str(path / (role + ".key")))
    return ctx


class Client:
    def __init__(self, directory, port=PORT, *, host=NUC, source=JETSON, protocol=HEAD_PROTOCOL):
        ctx = tls(directory, False)
        raw = socket.create_connection((host, port), .5, (source, 0))
        configure(raw)
        self.sock = ctx.wrap_socket(raw, server_hostname="adam-nuc")
        self.file = self.sock.makefile("rb")
        self.seq = 0
        try:
            self.sid = secrets.token_hex(16)
            hello = dict(protocol=protocol, sid=self.sid)
            send(self.sock, hello)
            if read(self.file) != hello:
                raise ValueError("Standing peer mismatch")
            self.sync()
        except Exception:
            self.close()
            raise

    def sync(self):
        probes = []
        for _ in range(8):
            a = time.monotonic_ns()
            send(self.sock, "sync")
            b = read(self.file)
            c = time.monotonic_ns()
            probes.append((c-a, b-(a+c)//2))
        self.rtt, self.offset = min(probes)

    def exchange(self, snapshot):
        if self.seq and self.seq % 500 == 0:
            self.sync()
        self.seq += 1
        msg = snapshot()
        expiry = msg.pop("until_ns", 0)
        now = time.monotonic_ns()
        # Transport cannot extend the original ControlSink lease.
        deadline = min(expiry, now+WATCHDOG_NS) + self.offset - self.rtt//2 if expiry else 0
        send(self.sock, dict(msg, sid=self.sid, seq=self.seq, sent=now+self.offset, until=deadline))
        reply = read(self.file)
        if (reply["sid"], reply["seq"]) != (self.sid, self.seq):
            raise ValueError("wrong Standing ACK")
        return dict(reply["status"], sent_op=msg["op"], seq=self.seq, rtt_ms=(time.monotonic_ns()-now)/1e6)

    def close(self):
        self.file.close()
        self.sock.close()


class Inbox:
    """Latest value, never a command queue. One inbox per TLS connection."""
    def __init__(self):
        self.latest = None
        self.status = {"phase": "connecting"}
        self.fault = ""
        self.closed = threading.Event()

    def accept(self, msg, now):
        age = now-msg["sent"]
        if not -50_000_000 <= age < WATCHDOG_NS:
            raise ValueError("stale link packet")
        if msg["op"] not in ("wait", "follow", "pause", "finish", "stop"):
            raise ValueError("unknown Standing action")
        if len(msg["rate"]) != 2 or not all(map(math.isfinite, msg["rate"])):
            raise ValueError("invalid neck rates")
        if not isinstance(msg["until"], int) or msg["until"] > msg["sent"] + WATCHDOG_NS:
            raise ValueError("invalid control lease")
        if self.latest and msg["sent"] <= self.latest["sent"]:
            raise ValueError("packet time regressed")
        self.latest = msg

    def current(self):
        if self.closed.is_set():
            raise ConnectionError(self.fault or "Standing link disconnected")
        msg = self.latest
        if msg and time.monotonic_ns()-msg["sent"] >= WATCHDOG_NS:
            raise ConnectionError("Standing heartbeat expired")
        return msg

    def receive(self, sock, file, sid):
        seq = 0
        try:
            while not self.closed.is_set():
                msg = read(file)
                now = time.monotonic_ns()
                if msg == "sync":
                    send(sock, now)
                    continue
                seq += 1
                if msg["sid"] != sid or msg["seq"] != seq:
                    raise ValueError("unexpected Standing session or sequence")
                self.accept(msg, now)
                send(sock, dict(sid=sid, seq=seq, status=self.status))
                if msg["op"] == "stop":
                    return
        except (OSError, EOFError, TypeError, KeyError, ValueError) as exc:
            self.fault = str(exc)
        finally:
            if not self.latest or self.latest["op"] != "stop":
                self.closed.set()


def serve(directory, handler, *, port=PORT, host=NUC, source=JETSON, protocol=HEAD_PROTOCOL):
    ctx = tls(directory, True)
    with socket.socket() as server:
        server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        server.bind((host, port))
        server.listen(1)
        print(json.dumps(dict(listening=server.getsockname())), flush=True)
        # No session can run until the previous publisher and owner have retired.
        while True:
            raw, peer = server.accept()
            with raw:
                if peer[0] != source:
                    continue
                try:
                    configure(raw)
                    with ctx.wrap_socket(raw, server_side=True) as sock, sock.makefile("rb") as file:
                        hello = read(file)
                        if hello["protocol"] != protocol:
                            raise ValueError("wrong service")
                        inbox = Inbox()
                        send(sock, hello)
                        io = threading.Thread(target=inbox.receive, args=(sock, file, hello["sid"]), daemon=True)
                        io.start()
                        try:
                            handler(inbox, hello["sid"])
                        finally:
                            inbox.closed.set()
                            try:
                                sock.shutdown(socket.SHUT_RDWR)
                            except OSError:
                                pass
                            io.join(1)
                except (OSError, EOFError, TypeError, KeyError, ValueError) as exc:
                    print(json.dumps(dict(link_error=str(exc))), flush=True)
