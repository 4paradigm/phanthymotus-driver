"""Loopback RPC transport for the Jetson robot reader; no vendor SDK."""
from common import logsafe
logsafe.install()

import asyncio
import json
import math
import threading
from concurrent.futures import TimeoutError as FutureTimeout
from http.server import BaseHTTPRequestHandler

MAX_BODY_BYTES = 64 * 1024


def _jsonable(value):
    if isinstance(value, float) and not math.isfinite(value):
        return None
    if isinstance(value, dict):
        return {k:_jsonable(v) for k,v in value.items()}
    if isinstance(value, (list,tuple)):
        return [_jsonable(v) for v in value]
    return value


def _encode(payload, *, ensure_ascii=False):
    # ROS snapshots already contain finite floats or None. Let the strict JSON
    # encoder check them in one pass. Other backends can still return NaN/Inf.
    options = dict(ensure_ascii=ensure_ascii, separators=(",", ":"), allow_nan=False)
    try:
        return json.dumps(payload, **options).encode()
    except ValueError:
        return json.dumps(_jsonable(payload), **options).encode()


class AsyncRunner:
    """One asyncio loop for all ROSA calls, independent of HTTP request threads."""

    def __init__(self):
        self._loop = asyncio.new_event_loop()
        self._ready = threading.Event()
        self._thread = threading.Thread(target=self._run, name="cruzr-rpc-async", daemon=True)
        self._thread.start()
        if not self._ready.wait(timeout=5):
            raise RuntimeError("rpc_async_loop_start_timeout")

    def _run(self):
        asyncio.set_event_loop(self._loop)
        self._ready.set()
        self._loop.run_forever()

    def call(self, awaitable, timeout_s=10.0):
        future = asyncio.run_coroutine_threadsafe(awaitable, self._loop)
        try:
            return future.result(timeout=timeout_s)
        except FutureTimeout:
            future.cancel()
            raise

    def close(self):
        self._loop.call_soon_threadsafe(self._loop.stop)
        self._thread.join(timeout=3)
        if not self._thread.is_alive():
            self._loop.close()


def make_handler(backend, runner: AsyncRunner):
    # Shared across request handlers, bounded by this fixed method allowlist.
    hot_methods = frozenset({"camera.capture_frame", "chassis.drive", "chassis.status",
                             "chassis.odometry", "joints.latest", "joints.status",
                             "battery.latest", "estop.latest", "imu.latest", "lidar.latest",
                             "skills.status"})
    counters = {}
    log_lock = threading.Lock()

    class Handler(BaseHTTPRequestHandler):
        def log_request(self, code="-", size="-"):
            method = getattr(self, "_rpc_method", None)
            failed = getattr(self, "_rpc_failed", False) or not isinstance(code, int) or code >= 400
            sample = None
            if method in hot_methods:
                with log_lock:
                    count, previous_failed = counters.get(method, (0, False))
                    count = 0 if failed else count + 1
                    counters[method] = (count, failed)
                if not failed and not previous_failed and count != 1 and count % 100:
                    return
                sample = f" rpc={method} outcome={'error' if failed else 'ok'} sample={count}"
            elif failed:
                sample = " outcome=error"
            self.log_message('"%s" %s %s%s', self.requestline, str(code), str(size), sample or "")

        def log_message(self, fmt, *args):
            safe = (fmt % args).encode("unicode_escape").decode("ascii")[:200]
            print(f"[worker-http] {self.address_string()} {safe}", flush=True)

        def _send(self, status: int, payload: dict):
            # RPC errors use HTTP 200, so inspect the envelope before logging.
            self._rpc_failed = "error" in payload
            result = payload.get('result')
            if isinstance(result,dict) and isinstance(result.get('data_bytes'),bytes):
                import struct
                raw = result['data_bytes']
                metadata = {k:v for k,v in result.items() if k != 'data_bytes'}
                metadata['data_length'] = len(raw)
                header = _encode({**payload, 'result': metadata}, ensure_ascii=True)
                if len(header)>65536 or len(raw)>16*1024*1024:
                    raise ValueError('camera_frame_too_large')
                self.send_response(status)
                self.send_header('Content-Type','application/vnd.cruzr.camera-frame')
                self.send_header('Content-Length',str(4+len(header)+len(raw)))
                self.end_headers()
                self.wfile.write(struct.pack('!I',len(header)))
                self.wfile.write(header)
                self.wfile.write(raw)
                return
            body = _encode(payload)
            self.send_response(status)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path == "/health":
                self._send(200, backend.health())
            else:
                self._send(404, {"error": "not_found"})

        def do_POST(self):
            if self.path != "/rpc":
                self._send(404, {"error": "not_found"})
                return
            try:
                length = int(self.headers.get("Content-Length", "0"))
                if not 0 < length <= MAX_BODY_BYTES:
                    raise ValueError("invalid_request_size")
                request = json.loads(self.rfile.read(length))
                request_id = request.get("id")
                method = request.get("method")
                params = request.get("params") or {}
                if not isinstance(method, str) or not isinstance(params, dict):
                    raise ValueError("invalid_request")
                self._rpc_method = method
                result = runner.call(backend.dispatch(method, params))
                self._send(200, {"id": request_id, "result": result})
            except Exception as exc:
                self._send(200, {"id": locals().get("request_id"),
                                 "error": {"code": type(exc).__name__, "message": str(exc)[:500]}})

    return Handler
