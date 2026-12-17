"""On-demand WebGL preview of the last successfully published native cloud."""

import json
import secrets
import socket
import struct
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import numpy as np


def encode(cloud, rows, cols, header, limit, meta):
    """Quantize only the web copy. RGB stays byte-exact, including packed floats."""
    meta.update(total=len(rows), frame=header.frame_id,
                stamp=f"{header.stamp.sec}.{header.stamp.nanosec:09d}")
    if limit and len(rows) > limit:
        idx = np.arange(limit) * len(rows) // limit
        rows, cols = rows[idx], cols[idx]
    points = cloud[rows, cols]
    xyz = np.array([points[k] for k in ("x", "y", "z")], dtype=np.float64)
    origin = xyz.min(axis=1)
    scale = np.maximum((xyz.max(axis=1) - origin) / 65535, 1e-9)
    coords = np.rint((xyz - origin[:, None]) / scale[:, None]).astype("<u2")
    bgr = points["rgb"].astype("<u4").view("u1").reshape(-1, 4)[:, :3]
    meta.update(origin=origin.tolist(), scale=scale.tolist(), count=len(points))
    return coords.tobytes() + bgr.T.tobytes()


def local_ip():
    # Route lookup only. No packet is sent.
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        try:
            sock.connect(("192.0.2.1", 80))
            return sock.getsockname()[0]
        except OSError:
            return "127.0.0.1"


class Viewer(ThreadingHTTPServer):
    def __init__(self, options, topic):
        self.page = Path(__file__).with_name("camera_pointcloud_viewer.html").read_bytes()
        self.token = secrets.token_urlsafe(24)
        self.topic = topic
        self.ready = threading.Condition()
        self.latest = None
        self.times = deque(maxlen=30)
        self.closed = False
        self.slots = threading.BoundedSemaphore(8)
        host = options.get("bind", "127.0.0.1")
        address = local_ip() if host == "auto" else host
        super().__init__((address, int(options.get("port", 18088))), Handler)
        self.url = f"http://{self.server_address[0]}:{self.server_port}/#{self.token}"
        threading.Thread(target=self.serve_forever, args=(0.1,), daemon=True,
                         name="t800-cloud-web").start()

    def process_request(self, request, client_address):
        if not self.slots.acquire(False):
            self.shutdown_request(request)
            return
        request.settimeout(4)
        super().process_request(request, client_address)

    def process_request_thread(self, request, client_address):
        try:
            super().process_request_thread(request, client_address)
        finally:
            self.slots.release()

    def update(self, seq, cloud, rows, cols, header):
        with self.ready:
            self.times.append(time.monotonic())
            self.latest = (seq, cloud, rows, cols, header)
            self.ready.notify_all()

    def frame(self, previous, limit):
        with self.ready:
            self.ready.wait_for(lambda: self.closed or
                                (self.latest and self.latest[0] != previous), timeout=1)
            if self.closed:
                return None
            latest = self.latest
            times = list(self.times)
        hz = (len(times)-1) / max(0.001, times[-1]-times[0]) if times else 0
        meta = dict(topic=self.topic, hz=round(hz, 1), seq=latest[0] if latest else 0,
                    age=time.monotonic()-times[-1] if times else None)
        body = b""
        if latest and latest[0] != previous:
            body = encode(*latest[1:], limit, meta)
        info = json.dumps(meta).encode()
        return struct.pack("<I", len(info)) + info + body

    def close(self):
        with self.ready:
            self.closed = True
            self.latest = None
            self.ready.notify_all()
        self.shutdown()
        self.server_close()


class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def log_message(self, *args):
        pass

    def do_GET(self):
        try:
            self.respond()
        except (ConnectionError, TimeoutError):
            self.close_connection = True

    def respond(self):
        server = self.server
        if self.path == "/":
            data, mime = server.page, "text/html; charset=utf-8"
        elif self.path.startswith("/frame?"):
            auth = self.headers.get("Authorization", "").encode()
            if not secrets.compare_digest(auth, ("Bearer " + server.token).encode()):
                return self.send_error(403)
            try:
                seq, limit = map(int, self.path[7:].split("&"))
                if limit not in (0, 6000, 18000, 32000):
                    raise ValueError
            except ValueError:
                return self.send_error(400)
            data, mime = server.frame(seq, limit), "application/octet-stream"
            if data is None or server.closed:
                return self.send_error(503)
        else:
            return self.send_error(404)
        self.send_response(200)
        self.send_header("Cache-Control", "no-store")
        self.send_header("Referrer-Policy", "no-referrer")
        self.send_header("X-Frame-Options", "DENY")
        self.send_header("Content-Type", mime)
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)
