"""Y1 cards backed by the Jetson factory-service reader."""

from __future__ import annotations

import json
import math
import os
import ssl
import struct
import threading
import time
import base64
import zlib
from pathlib import Path
from io import BytesIO
from urllib.error import HTTPError, URLError
from urllib.parse import urlparse
from urllib.request import Request, urlopen, build_opener, HTTPSHandler, HTTPRedirectHandler

from common.vendor_runtime import tool
from common.camera_info import build as build_camera_info
from factory_ros import CAMERAS as FACTORY_RGBD, RECORD_COLOR, RECORD_FPS, WRIST_IDS
from head_calibration import HEAD_FRAME, matches_head_optics
from head_camera import HEAD_ID, HeadCapture
from laser_mount import checked_mount, scan_deadline
from laser_self_filter import LaserSelfFilter, NearReturns
from telemetry import source_timing, camera_timing, set_message_stamp, display_fields, check_receipt_age


class WorkerError(RuntimeError):
    """The isolated factory reader rejected or could not complete a request."""


class WorkerClient:
    def __init__(self, base_url: str, timeout_s: float = 5.0, transport=None):
        parsed = urlparse(base_url)
        if parsed.scheme != "http" or parsed.hostname not in ("127.0.0.1", "localhost", "::1"):
            raise ValueError("worker_url must be an http loopback URL")
        if not math.isfinite(float(timeout_s)) or float(timeout_s) <= 0:
            raise ValueError("worker timeout_s must be positive")
        self.base_url = base_url.rstrip("/")
        self.timeout_s = float(timeout_s)
        self._injected_transport = transport
        self._transport = self._http_transport if transport is None else transport
        self._request_id = 0
        self._request_id_lock = threading.Lock()

    def with_timeout(self, timeout_s: float) -> WorkerClient:
        """Share an injected transport, but bind default HTTP to the new client."""
        return WorkerClient(self.base_url, timeout_s, transport=self._injected_transport)

    def _http_transport(self, path: str, payload: dict | None):
        body = None if payload is None else json.dumps(payload).encode("utf-8")
        request = Request(
            self.base_url + path,
            data=body,
            headers={"Content-Type": "application/json"} if body is not None else {},
            method="POST" if body is not None else "GET",
        )
        try:
            with urlopen(request, timeout=self.timeout_s) as response:
                if response.headers.get('Content-Type') == 'application/vnd.cruzr.camera-frame':
                    size = struct.unpack('!I',response.read(4))[0]
                    if not 0 < size <= 65536:
                        raise ValueError('invalid_frame_metadata_size')
                    envelope = json.loads(response.read(size))
                    length = envelope['result'].pop('data_length')
                    if type(length) is not int or not 0 <= length <= 16*1024*1024:
                        raise ValueError('invalid_frame_data_size')
                    raw = response.read(length+1)
                    if len(raw) != length:
                        raise ValueError('invalid_frame_data_size')
                    envelope['result']['data_bytes'] = raw
                    return envelope
                return json.loads(response.read().decode("utf-8"))
        except HTTPError as exc:
            detail = exc.read(4096).decode("utf-8", errors="replace")
            raise WorkerError(f"worker_http_{exc.code}: {detail[:300]}") from None
        except (URLError, TimeoutError, OSError, ValueError, struct.error) as exc:
            raise WorkerError(f"worker_unavailable: {type(exc).__name__}") from None

    def health(self) -> dict:
        return self._transport("/health", None)

    def call(self, method: str, **params) -> dict:
        with self._request_id_lock:
            self._request_id += 1
            request_id = self._request_id
        response = self._transport("/rpc", {
            "id": request_id,
            "method": method,
            "params": params,
        })
        if not isinstance(response, dict) or response.get("id") != request_id:
            raise WorkerError("worker_protocol_error: mismatched response id")
        if response.get("error"):
            error = response["error"]
            raise WorkerError(f"{error.get('code', 'worker_error')}: {error.get('message', '')}")
        result = response.get("result")
        if not isinstance(result, dict):
            raise WorkerError("worker_protocol_error: result must be an object")
        if result.get("source_state") in ("loading", "stale"):
            # Missing telemetry is normal during discovery/link loss. Keep it out
            # of the worker's unthrottled RPC-error access log while refusing to
            # publish it as a fresh measurement.
            raise WorkerError(f"robot_source_{result['source_state']}: {result.get('source', 'unknown')}")
        return result


def _failure(exc: Exception) -> dict:
    return {"state": "error", "error": str(exc)}


def _finite_number(value, name: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{name} must be a finite number")
    value = float(value)
    if not math.isfinite(value):
        raise ValueError(f"{name} must be a finite number")
    return value


def _require_confirmation(args: dict) -> None:
    if args.get("confirm_motion") is not True:
        raise ValueError("confirm_motion=true is required for physical motion")


def _motion_schema(schema: dict, actions) -> dict:
    """Declare per-action acknowledgement; dispatch still validates independently."""
    schema['properties']['confirm_motion'] = {
        'type': 'boolean',
        'description': 'Must explicitly be true for this motion request; confirm the area is clear and the emergency stop is accessible.',
    }
    for action in actions:
        params = schema['x-action-params'][action]
        params['params'].append('confirm_motion')
        params.setdefault('required', []).append('confirm_motion')
    schema.setdefault('allOf', []).append({
        'if': {'properties': {'action': {'enum': list(actions)}}, 'required': ['action']},
        'then': {'required': ['confirm_motion'], 'properties': {'confirm_motion': {'const': True}}},
    })
    return schema


def _acp_notify(action_id: str, status: str, result: dict, tool_name: str) -> None:
    """Complete a long-running arm action at Agent Core."""
    url = os.environ.get("AGENT_CORE_URL", "https://localhost:15678").rstrip("/")
    payload = json.dumps({"action_id": action_id, "status": status,
                          "result": result, "tool": tool_name,
                          "ts": time.time()}, ensure_ascii=False).encode("utf-8")
    parsed = urlparse(url)
    if parsed.scheme not in ('http','https') or parsed.username or parsed.password or parsed.query or parsed.fragment or parsed.path not in ('','/'):
        raise ValueError('invalid_agent_core_callback_url')
    if parsed.hostname not in ('localhost','127.0.0.1','::1') and parsed.scheme != 'https':
        raise ValueError('remote_agent_core_requires_verified_https')
    # The host-network deployment mounts Core's certificate in the data
    # volume. Trust that certificate, not arbitrary self-signed peers. Only
    # loopback may skip hostname matching (the factory cert lacks a SAN).
    loopback = parsed.hostname in ('localhost','127.0.0.1','::1')
    ca = os.environ.get('AGENT_CORE_CA_FILE')
    local_ca = Path('/opt/phanthy-motus/data/certs/cert.pem')
    if not ca and loopback and local_ca.is_file():
        ca=str(local_ca)
    context = ssl.create_default_context(cafile=ca)
    if loopback and ca:
        context.check_hostname=False
    request = Request(url + "/api/acp/complete", data=payload,
                      headers={"Content-Type": "application/json"}, method="POST")
    class NoRedirect(HTTPRedirectHandler):
        def redirect_request(self, req, fp, code, msg, headers, newurl):
            raise ValueError('acp_callback_redirect_rejected')
    opener=build_opener(HTTPSHandler(context=context),NoRedirect())
    try:
        with opener.open(request, timeout=5):
            pass
    except Exception as exc:
        print(f"[ACP] {tool_name} completion failed ({type(exc).__name__})", flush=True)


def _sensor_ack(snapshot: dict, state: str) -> dict:
    """Lifecycle acknowledgement is separate from measured data readiness."""
    return {**snapshot, "data_state": snapshot["state"], "state": state}


def _resolved_distortion_model(model, d, raw, camera_id):
    if model in ('pinhole', 'fisheye', 'equidistant'):
        return model
    n = len(d) if isinstance(d, (list, tuple)) else 0
    if model == 'rational_polynomial' and n in (8, 12, 14):
        return 'rational_polynomial'
    if model == 'plumb_bob':
        if n in (0, 4, 5):
            return 'plumb_bob'
        if n in (8, 12, 14):
            return 'rational_polynomial'
    if camera_id == HEAD_ID and matches_head_optics(raw) and n in (8, 12, 14):
        return 'rational_polynomial'
    return 'unknown'


def camera_declarations(topic, fmt, camera_id, name, metadata):
    """Describe the published pixels, including the factory RGB-D canvas before start."""
    factory = FACTORY_RGBD.get(camera_id)
    raw = metadata.get('camera_info_raw')
    if not factory and not raw:
        return []
    malformed_wrist_info = camera_id in WRIST_IDS and raw is not None and not isinstance(raw, dict)
    raw = raw if isinstance(raw, dict) else {}
    transform = metadata.get('geometry_transform') or {}
    width, height = metadata.get('width'), metadata.get('height')
    output_width = transform.get('output_width', width) or (640 if factory else None)
    output_height = transform.get('output_height', height) or (480 if factory else None)
    header = raw.get('header')
    info_frame = (header.get('frame_id') if isinstance(header, dict) else None) or raw.get('frame_id')
    frame = metadata.get('frame_id')
    model = raw.get('distortion_model', 'unknown')
    k = raw.get('k', raw.get('K'))
    d = raw.get('d', raw.get('D'))

    def finite(values):
        return isinstance(values, (list, tuple)) and all(
            type(v) in (int, float) and math.isfinite(v) for v in values)

    # Never use a calibration from a different source geometry or optical frame.
    status = 'ready'
    if malformed_wrist_info:
        status = 'invalid_camera_calibration'
    elif not raw:
        status = 'waiting_for_camera_info'
        if camera_id in WRIST_IDS:
            status = metadata.get('camera_info_error', status)
    elif (type(width) is not int or type(height) is not int
          or (raw.get('width'), raw.get('height')) != (width, height)):
        status = 'camera_info_size_mismatch'
    elif ((info_frame and frame and info_frame != frame)
          or (camera_id in WRIST_IDS and (not isinstance(frame, str) or not frame or not info_frame))):
        status = 'camera_info_frame_mismatch'
    elif (not finite(k) or len(k) != 9 or k[0] <= 0 or k[4] <= 0
          or list(k[6:]) != [0, 0, 1] or not (0 <= k[2] < width and 0 <= k[5] < height)
          or (d is not None and not finite(d))):
        status = 'invalid_camera_calibration'
    if status == 'ready':
        sx, sy = transform.get('scale_x', 1), transform.get('scale_y', 1)
        k = list(k)
        k[0], k[1], k[2] = k[0]*sx, k[1]*sx, k[2]*sx+transform.get('offset_x', 0)
        k[3], k[4], k[5] = k[3]*sy, k[4]*sy, k[5]*sy+transform.get('offset_y', 0)
    else:
        k = d = None

    # Factory D2C is documented in BOARD_INSPECTION.md. A depth image in the
    # colour frame still does not imply synchronized capture or measured extrinsics.
    vendor = {'native_distortion_model': model, 'rectified': False,
              'frame_id': frame or info_frame, 'geometry_transform': transform,
              'registered_rgbd_validated': False, 'calibration_status': status}
    if factory and fmt == 'image/depth-zlib':
        registered = (status == 'ready' and metadata.get('source') == 'factory_rosbridge'
                      and frame == info_frame == factory + '_color_frame'
                      and (width, height) == (640, 360))
        vendor['registration_to_color'] = 'registered' if registered else 'unknown'
    if camera_id == HEAD_ID and status == 'ready':
        vendor.update(metadata.get('head_vendor', {}))
    return [build_camera_info(
        topic=topic, id='ubtrobot/cruzr_y1/'+(camera_id if factory else name),
        format=fmt, width=output_width, height=output_height, K=k, D=d,
        distortion_model=_resolved_distortion_model(model, d, raw, camera_id),
        source='derived-from-K' if k is not None else 'unknown', vendor=vendor)]


class CameraPlugin:
    """RGB acquisition/encoding worker owned by a multi-instance camera card."""
    FORMAT = "image/jpeg"
    # Match the Y1 500 ms observation budget. This covers host receipt to
    # publication only, not an estimate of sensor or network latency.
    MAX_RECEIPT_AGE_S = .5
    FRAME_FIELDS = ("stream_id", "frame_id", "timestamp", "width", "height", "encoding", "step", "source")
    Y_LUT = tuple(min(255, max(0, round((v-16)*255/219))) for v in range(256))
    C_LUT = tuple(min(255, max(0, round((v-128)*255/224+128))) for v in range(256))

    def __init__(self, config: dict, namespace: str, worker: WorkerClient, ros2):
        self._namespace = namespace
        self._worker = worker
        self._ros2 = ros2
        self._name = str(config.get("name", "camera_head"))
        self._camera_id = str(config.get("camera_id", "camera-head-rgbd"))
        self._stream_id = config.get("stream_id")
        self._stream_type = config.get("stream_type", "color")
        self._viewpoint = config.get("viewpoint")
        self._topic = f"/{namespace}/camera/{self._name.removeprefix('camera_')}"
        self._capture_only = config.get("capture_only", False)
        self._head = (HeadCapture(namespace, self.FORMAT == "image/depth-zlib")
                      if not self._capture_only and self._camera_id == HEAD_ID else None)
        self._hz = max(1.0, min(float(config.get("hz", 10.0)), 15.0))
        if self._capture_only and self._stream_type == RECORD_COLOR:
            self._hz = RECORD_FPS
        self._running = False
        self._stop_event = threading.Event()
        self._thread = None
        self._lifecycle_lock = threading.RLock()
        self._publisher = None
        self._node = None
        self._frames = 0
        self._frame_received_at = None
        self._last_error = ""
        self._metadata = {}
        self._calibration_ready = threading.Event()
        self._calibration_wait_expired = False
        self._pinned_optics = None
        self._last_capture_key = None
        self._encoder_thread = None
        self._frame_condition = threading.Condition()
        self._pending_frame = None
        self._frames_replaced = 0
        self._latest_rgb = None

    def latest_rgb(self, after=None, timeout=0):
        """Return the latest JPEG, optionally waiting for the next receipt within this frame slot."""
        with self._frame_condition:
            if timeout > 0:
                self._frame_condition.wait_for(
                    lambda: self._stop_event.is_set() or
                    (self._latest_rgb is not None and self._latest_rgb[0] != after), timeout)
            return self._running and not self._stop_event.is_set(), self._latest_rgb

    def _ensure_ros(self):
        if self._ros2 is None or self._ros2.ctx_core is None:
            raise RuntimeError("camera_core_ros_context_unavailable")
        if self._publisher is not None:
            return
        from rclpy.node import Node
        from sensor_msgs.msg import CompressedImage

        self._node = Node(f"cruzr_y1_{self._name}", namespace=self._namespace,
                          context=self._ros2.ctx_core)
        self._ros2.executor_core.add_node(self._node)
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        if self._head and self._head.depth:
            from std_msgs.msg import String
            self._head.publisher = self._node.create_publisher(String, self._topic + '/body_mount', 5)
        self._publisher = self._node.create_publisher(CompressedImage, self._topic,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))

    def start(self):
        with self._lifecycle_lock:
            if self._running:
                return _sensor_ack(self._state(), "running")
            if not self._capture_only:
                self._ensure_ros()
            if any(t is not None and t.is_alive() for t in (self._thread,self._encoder_thread)):
                raise RuntimeError("previous_sensor_worker_still_stopping")
            self._camera_started = False
            if self._head:
                self._head.reset()
            self._latest_rgb = None
            self._stop_event = threading.Event()
            self._running = True
            self._frame_received_at = None
            self._metadata = {}
            self._calibration_ready.clear()
            self._calibration_wait_expired = False
            self._pinned_optics = None
            self._last_capture_key = None
            self._last_error = ""
            self._pending_frame = None
            self._frames_replaced = 0
            self._encoder_thread = threading.Thread(target=self._encode_loop,
                name="y1-encode-"+self._name, daemon=True)
            self._thread = threading.Thread(target=self._capture_loop,
                name="y1-capture-"+self._name, daemon=True)
            self._encoder_thread.start()
            self._thread.start()
            return _sensor_ack(self._state(), "running")

    def stop(self):
        with self._lifecycle_lock:
            self._running = False
            self._stop_event.set()
            self._calibration_ready.set()
            with self._frame_condition:
                self._pending_frame = None
                self._latest_rgb = None
                self._frame_condition.notify_all()
        for thread in (self._thread,self._encoder_thread):
            if thread is not None and thread is not threading.current_thread():
                thread.join(timeout=2.0)
                if thread.is_alive():
                    raise RuntimeError('camera_worker_stop_unconfirmed')
        try:
            if self._stream_id:
                self._worker.call("camera.stop_streams", camera_id=self._camera_id, streams=[self._stream_id])
        except WorkerError as exc:
            self._last_error = str(exc)
        return _sensor_ack(self._state(), "idle")

    def _start_camera(self):
        response = self._worker.call("camera.start", camera_id=self._camera_id,
                                     streams=[self._stream_id] if self._stream_id else None,
                                     stream_type=self._stream_type, viewpoint=self._viewpoint)
        self._stream_id = response["streams"][0]
        self._camera_started = True

    def wait_for_calibration(self, timeout_s=1.5):
        # Core snapshots info() immediately after start. Wait outside all
        # lifecycle locks and keep an unavailable camera bounded.
        if self._camera_id in FACTORY_RGBD:
            ready = self._calibration_ready.wait(timeout_s)
            if not ready and self._camera_id in WRIST_IDS:
                self._calibration_wait_expired = True

    @staticmethod
    def _frame_key(frame):
        stamp = (frame.get('timing') or {}).get('source_stamp_ns')
        return frame.get('stream_id'), stamp or frame.get('source_stamp_ns', frame.get('timestamp'))

    def _capture_loop(self):
        interval = 1.0 / self._hz
        source_key = None
        while not self._stop_event.is_set():
            started = time.monotonic()
            try:
                if not self._camera_started:
                    self._start_camera()
                frame = self._worker.call("camera.capture_frame", camera_id=self._camera_id,
                                          stream_id=self._stream_id, timeout_ms=1000,
                                          after_stamp_ns=source_key[1] if source_key else None,
                                          **({'head_sync': True} if self._head else {}))
                if frame.get('frame_unchanged'):
                    self._stop_event.wait(max(0.0, interval - (time.monotonic() - started)))
                    continue
                key = self._frame_key(frame)
                with self._frame_condition:
                    if not self._stop_event.is_set() and (key[1] is None or key != source_key):
                        source_key = key
                        if self._pending_frame is not None:
                            self._frames_replaced += 1
                        # Stamp before encoding so a queued old image cannot
                        # satisfy a later photo request. Keep pixels by reference.
                        self._pending_frame = dict(frame, _rgb_received=time.monotonic())
                        self._frame_condition.notify_all()
            except Exception as exc:
                self._last_error = str(exc)[:256]
            self._stop_event.wait(max(0.0, interval - (time.monotonic() - started)))

    def _encode_loop(self):
        while not self._stop_event.is_set():
            with self._frame_condition:
                self._frame_condition.wait_for(
                    lambda:self._pending_frame is not None or self._stop_event.is_set())
                if self._stop_event.is_set():
                    return
                frame,self._pending_frame = self._pending_frame,None
            self._publish_frame(frame)

    def _publish_frame(self, frame: dict):
        try:
            key = self._frame_key(frame)
            if key[1] is not None and key == self._last_capture_key:
                return
            wire_format, data, transform = self._encode_frame(frame)
            if self._capture_only:
                if wire_format == "jpeg":
                    self._cache_rgb(frame, data)
                self._last_capture_key = key
                return
            from std_msgs.msg import Header
            from sensor_msgs.msg import CompressedImage
            msg = CompressedImage()
            msg.header = Header()
            timing, computation = camera_timing(frame)
            msg.header.frame_id = str(frame.get("frame_id") or self._camera_id)
            msg.format, msg.data = wire_format, data
            metadata = {field: frame.get(field) for field in self.FRAME_FIELDS}
            metadata.update(timing=timing, computation=computation,
                            camera_info_raw=frame.get('camera_info_raw'), transport=frame.get('transport'),
                            geometry_transform=transform)
            # Downstream consumers cache optics at startup. Never publish a
            # different calibration under an already negotiated topic.
            optics = None
            if self._camera_id in FACTORY_RGBD:
                wrist = self._camera_id in WRIST_IDS
                if wrist and frame.get('camera_info_error') == 'factory_rgbd_calibration_mismatch':
                    metadata.update(camera_info_raw=None, camera_info_error=frame['camera_info_error'])
                declaration, = camera_declarations(self._topic, self.FORMAT, self._camera_id,
                                                    self._name, metadata)
                vendor = declaration['vendor']
                status = vendor['calibration_status']
                if wrist and status != 'ready' and self._pinned_optics is None:
                    # Keep the reason, not untrusted (possibly non-finite)
                    # calibration data. This frame cannot complete negotiation.
                    metadata.update(camera_info_raw=None, camera_info_error=status)
                elif status not in ('ready', 'waiting_for_camera_info'):
                    raise ValueError(status)
                calibrated_head = bool(self._head and matches_head_optics(metadata['camera_info_raw']))
                if status == 'ready':
                    optics = (calibrated_head, frame.get('frame_id'), declaration['width'], declaration['height'],
                              declaration['K'], declaration['D'], vendor['native_distortion_model'],
                              vendor.get('registration_to_color'), transform)
                if self._pinned_optics is not None and self._pinned_optics != optics:
                    raise ValueError('camera_calibration_changed_restart_required')
            if self._stop_event.is_set():
                return
            check_receipt_age(timing, max_age_s=self.MAX_RECEIPT_AGE_S)
            if wire_format == "jpeg" and self._head:
                # Local still capture is arrival-based and does not consume poses.
                self._cache_rgb(frame, data)
            if self._head and optics is None and frame.get('source') == 'factory_rosbridge':
                self._last_error = 'waiting_for_camera_info'
                return
            if self._head and optics is not None:
                if calibrated_head:
                    if (frame.get('source') != 'factory_rosbridge' or frame.get('frame_id') != HEAD_FRAME
                            or (self._head.depth and vendor.get('registration_to_color') != 'registered')):
                        raise ValueError('head_camera_geometry_unverified')
                    metadata['head_vendor'] = self._head.vendor(self._topic)
                    # A slow first joint packet must not cause Core to cache a 2D
                    # declaration and then consume mapped timestamps as raw stamps.
                    if self._pinned_optics is None:
                        self._pinned_optics = optics
                        self._metadata = metadata
                    self._head.publish(timing, frame.get('head_sync'))
                else:
                    self._head.status = dict(status='unavailable', reason='head_calibration_not_matched')
            if self._stop_event.is_set():
                return
            set_message_stamp(msg.header, timing)
            self._publisher.publish(msg)
            if wire_format == "jpeg" and not self._head:
                self._cache_rgb(frame, data)
            self._pinned_optics = optics
            self._metadata = metadata
            self._last_capture_key = key
            self._frames += 1
            self._frame_received_at = time.monotonic()
            self._last_error = ""
            if optics is not None and not self._calibration_ready.is_set():
                self._calibration_ready.set()
        except Exception as exc:
            self._last_error = str(exc)[:256]
            if self._head and self._metadata.get('head_vendor'):
                try:
                    self._head.unavailable(self._last_error)
                except Exception:
                    self._last_error = 'head_mount_publish_failed'

    def _cache_rgb(self, frame, data):
        with self._frame_condition:
            if not self._stop_event.is_set():
                self._latest_rgb = (frame.get("_rgb_received", time.monotonic()), data)
                if self._capture_only:
                    self._frame_condition.notify_all()

    def _encode_frame(self, frame):
        width = int(frame.get("width", 0))
        height = int(frame.get("height", 0))
        step = int(frame.get("step", 0))
        encoding = str(frame.get("encoding", ""))
        raw = frame["data_bytes"] if "data_bytes" in frame else base64.b64decode(frame["data_b64"], validate=True)
        if width <= 0 or height <= 0 or step <= 0 or not raw:
            raise ValueError("camera_frame_geometry_invalid")
        # Fixed depth preview protocol is 640x480; use the same canvas for
        # factory RGB without cropping or scaling its 640x360 pixels.
        canvas = (640,480) if frame.get('source') == 'factory_rosbridge' else None
        jpeg = self._jpeg(raw, width, height, step, encoding, canvas=canvas)
        transform = None
        if canvas and width <= 640 and height <= 480:
            transform = {'source_width':width,'source_height':height,
                         'output_width':640,'output_height':480,'scale_x':1.,'scale_y':1.,
                         'offset_x':(640-width)//2,'offset_y':(480-height)//2}
        return "jpeg", jpeg, transform

    @staticmethod
    def _jpeg(raw: bytes, width: int, height: int, step: int, encoding: str, canvas=None) -> bytes:
        from PIL import Image

        encoding = encoding.lower()
        if encoding in ("yuv422_yuy2", "yuyv", "yuy2"):
            if width <= 0 or width % 2 or height <= 0 or step < width*2 or len(raw) < step*height:
                raise ValueError('camera_yuy2_geometry_invalid')
            # YUY2 carries limited-range BT.601 Y/Cb/Cr. Expand channels with
            # Pillow's C-backed operations; no optional NumPy dependency.
            packed = b''.join(raw[row*step:row*step+width*2] for row in range(height))
            luminance = Image.frombytes('L', (width, height), packed[0::2])
            cb = Image.frombytes('L', (width//2, height), packed[1::4])
            cr = Image.frombytes('L', (width//2, height), packed[3::4])
            size = (width, height)
            image = Image.merge('YCbCr', (luminance.point(CameraPlugin.Y_LUT),
                cb.resize(size, Image.Resampling.NEAREST).point(CameraPlugin.C_LUT),
                cr.resize(size, Image.Resampling.NEAREST).point(CameraPlugin.C_LUT))).convert('RGB')
        else:
            if encoding == "rgb8":
                mode, raw_mode = "RGB", "RGB"
            elif encoding == "bgr8":
                mode, raw_mode = "RGB", "BGR"
            elif encoding in ("mono8", "8uc1"):
                mode, raw_mode = "L", "L"
            else:
                raise ValueError(f"camera_color_encoding_unsupported:{encoding}")
            image = Image.frombytes(mode, (width, height), raw, "raw", raw_mode, step, 1)
        if canvas and image.width <= canvas[0] and image.height <= canvas[1]:
            padded = Image.new(image.mode,canvas,0)
            padded.paste(image,((canvas[0]-image.width)//2,(canvas[1]-image.height)//2))
            image = padded
        output = BytesIO()
        image.save(output, format="JPEG", quality=85, optimize=False)
        jpeg = output.getvalue()
        # Core's current binary preview rejects odd byte lengths as malformed
        # PCM before routing by media type. A valid one-byte JPEG COM segment
        # preserves pixels and gives this image transport an even wire length.
        if len(jpeg) % 2:
            jpeg = jpeg[:-2] + b'\xff\xfe\x00\x03\x00' + jpeg[-2:]
        return jpeg

    def _camera_info(self, metadata=None):
        return camera_declarations(self._topic, self.FORMAT, self._camera_id, self._name,
                                   self._metadata if metadata is None else metadata)

    def _state(self):
        age = None if self._frame_received_at is None else time.monotonic() - self._frame_received_at
        state = "error" if self._last_error else "idle"
        if self._running and not self._last_error:
            state = "loading" if age is None else "stale" if age > 3 else "running"
        metadata = self._metadata
        result = {"state": state, "age_s": age,
                  "topic_out": [{"topic": self._topic, "format": self.FORMAT}],
                  "max_receipt_age_s": self.MAX_RECEIPT_AGE_S,
                  "frames_published": self._frames, "frames_replaced": self._frames_replaced,
                  "metadata": dict(metadata), "camera_info": self._camera_info(metadata)}
        if self._camera_id in WRIST_IDS and state == 'running':
            if metadata.get('camera_info_error'):
                result['preview_only'] = True
                result['message'] = metadata['camera_info_error']
            elif self._calibration_wait_expired:
                # A downstream consumer may have cached unknown optics at start.
                result['downstream_refresh_required'] = True
        if self._head:
            status = self._head.status
            if not self._running:
                status = dict(status='unavailable', reason='stream_idle')
            elif self._last_error:
                status = dict(status='unavailable', reason=self._last_error)
            elif age is not None and age > self.MAX_RECEIPT_AGE_S:
                status = dict(status='unavailable', reason='stream_stale')
            result['body_mount_status' if self._head.depth else 'capture_clock_status'] = status
            if self._head.depth:
                mount = (metadata.get('head_vendor') or {}).get('body_mount')
                if isinstance(mount, dict):
                    result['input_metadata'] = {
                        self._topic: {
                            'schema': 'motus.slam_input/1',
                            'topic': self._topic,
                            'format': self.FORMAT,
                            'frame_id': mount.get('child_frame') or metadata.get('frame_id') or HEAD_FRAME,
                            'clock_id': 'host_realtime',
                            'extrinsic': {
                                'mode': 'dynamic',
                                'matrix': None,
                                'parent_frame': mount.get('parent_frame', 'base_link'),
                                'child_frame': mount.get('child_frame', HEAD_FRAME),
                            },
                        }
                    }
        if self._last_error:
            result["message"] = self._last_error
        return result


class DepthCameraPlugin(CameraPlugin):
    """Depth acquisition/encoding worker; lossless compressed 16UC1."""
    FORMAT = "image/depth-zlib"
    FRAME_FIELDS = CameraPlugin.FRAME_FIELDS + ("is_big_endian",)

    def __init__(self, config: dict, namespace: str, worker: WorkerClient, ros2):
        depth_config = dict(config)
        depth_config["stream_id"] = config.get("depth_stream_id")
        depth_config["stream_type"] = "depth"
        depth_config["name"] = ("camera_depth" if config.get("name", "camera_head") == "camera_head"
                                else f"{config['name']}_depth")
        super().__init__(depth_config, namespace, worker, ros2)
        self._topic = f"/{namespace}/camera/{config.get('name', 'camera_head').removeprefix('camera_')}/depth"


    def _encode_frame(self, frame):
        width = int(frame.get("width", 0))
        height = int(frame.get("height", 0))
        step = int(frame.get("step", 0))
        encoding = str(frame.get("encoding", ""))
        if encoding.upper() not in ("16UC1", "MONO16") or width <= 0 or height <= 0 or step < width * 2:
            raise ValueError("camera_depth_requires_16UC1")
        raw = frame["data_bytes"] if "data_bytes" in frame else base64.b64decode(frame["data_b64"], validate=True)
        if len(raw) < step * height:
            raise ValueError("camera_depth_frame_truncated")
        pixels = b"".join(raw[row * step:row * step + width * 2]
                           for row in range(height))
        if bool(frame.get("is_big_endian")):
            swapped = bytearray(pixels)
            swapped[0::2], swapped[1::2] = swapped[1::2], swapped[0::2]
            pixels = bytes(swapped)
        transform = {'source_width': width, 'source_height': height, 'output_width': 640, 'output_height': 480}
        if (width, height) != (640, 480):
            from PIL import Image
            image = Image.frombytes('I;16', (width, height), pixels)
            # Fit the whole field of view, preserving aspect ratio and
            # depth values. Nearest-neighbour enlargement adds no detail.
            scale = min(640/width,480/height)
            out_width,out_height = round(width*scale),round(height*scale)
            image = image.resize((out_width,out_height),Image.Resampling.NEAREST)
            padded = Image.new('I;16',(640,480),0)
            left,top = (640-out_width)//2,(480-out_height)//2
            padded.paste(image,(left,top))
            image = padded
            transform.update(scale_x=out_width/width,scale_y=out_height/height,
                             offset_x=left,offset_y=top)
            pixels = image.tobytes()
        return "16UC1; compressedDepth zlib", zlib.compress(pixels, level=1), transform


class _JsonSensorPlugin:
    FORMAT = "data/json"
    """Poll a documented ROSA sensor and publish its latest snapshot as JSON."""

    def __init__(self, config: dict, namespace: str, worker: WorkerClient, ros2):
        self._namespace = namespace
        self._worker = worker
        self._ros2 = ros2
        self._hz = max(1.0, min(float(config.get("hz", 10.0)), 50.0))
        self._running = False
        self._stop_event = threading.Event()
        self._thread = None
        self._publisher = None
        self._node = None
        self._topic = ""
        self._last = {}
        self._last_error = ""
        self._samples = 0
        self._received_at = None
        self._lock = threading.RLock()

    def _ensure_ros(self):
        if self._ros2 is None or self._ros2.ctx_core is None:
            raise RuntimeError(f"{self.PREFIX}_core_ros_context_unavailable")
        if self._publisher is not None:
            return
        from rclpy.node import Node
        from std_msgs.msg import String

        self._node = Node(f"cruzr_y1_{self.PREFIX}", namespace=self._namespace,
                          context=self._ros2.ctx_core)
        self._ros2.executor_core.add_node(self._node)
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        self._publisher = self._node.create_publisher(String, self._topic,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))

    def get_tool(self):
        return tool(self.PREFIX, "sensor", self.DESCRIPTION,
                    {"type": "object", "properties": {}},
                    topic_out=[{"topic": self._topic, "format": self.FORMAT}])

    def start(self):
        with self._lock:
            if self._running:
                return _sensor_ack(self._state(), "running")
            self._ensure_ros()
            if self._thread is not None and self._thread.is_alive():
                raise RuntimeError("previous_sensor_worker_still_stopping")
            self._stop_event = threading.Event()
            self._running = True
            self._received_at = None
            self._last_error = ""
            self._thread = threading.Thread(target=self._poll_loop,
                                            name=f"cruzr-y1-{self.PREFIX}", daemon=True)
            self._thread.start()
            return _sensor_ack(self._state(), "running")

    def stop(self):
        with self._lock:
            self._running = False
            self._stop_event.set()
            thread = self._thread
        if thread is not None and thread is not threading.current_thread():
            thread.join(timeout=2.0)
        return _sensor_ack(self._state(), "idle")

    def _poll_loop(self):
        interval = 1.0 / self._hz
        while not self._stop_event.is_set():
            started = time.monotonic()
            try:
                payload = self._read()
                if payload is not None and not self._stop_event.is_set():
                    self._publish_payload(payload)
                    self._last = payload
                    self._samples += 1
                    self._received_at = time.monotonic()
                    self._last_error = ""
            except Exception as exc:
                self._last_error = str(exc)[:256]
            self._stop_event.wait(max(0.0, interval - (time.monotonic() - started)))

    def _publish_payload(self, payload):
        self._publisher.publish(self._make_message(payload))

    def _make_message(self, payload):
        from std_msgs.msg import String
        msg = String()
        msg.data = json.dumps(payload, ensure_ascii=False, separators=(",", ":"))
        return msg

    def _state(self):
        age = None if self._received_at is None else time.monotonic() - self._received_at
        state = "idle"
        if self._running:
            state = "error" if self._last_error else "loading" if age is None else "stale" if age > 3 else "running"
        elif self._last_error:
            state = "error"
        result = {"state": state, "age_s": age,
                  "topic_out": [{"topic": self._topic, "format": self.FORMAT}],
                  "samples_published": self._samples,
                  "latest": self._last}
        if self._last_error:
            result["message"] = self._last_error
        return result

    def dispatch(self, action: str, args: dict):
        del args
        try:
            if action == "start":
                return self.start()
            if action == "stop":
                return self.stop()
            if action in ("info", "read"):
                return self._state()
            return {"error": f"unknown action: {action}"}
        except (ValueError, WorkerError, RuntimeError) as exc:
            return _failure(exc)

    def _read(self):
        raise NotImplementedError


class JointsSensorPlugin(_JsonSensorPlugin):
    PREFIX = "joints"
    DESCRIPTION = "Y1 实测关节双输出：JointState JSON 与基于真实 URDF 的关节图；角度 rad、升降 m。"

    def __init__(self, config, namespace, worker, ros2, model=None):
        super().__init__({'hz': 30, **config}, namespace, worker, ros2)
        self._model = model
        self._source_joint_stamp = None
        self._subscribed = False
        self._topic = f"/{namespace}/state/joint_state"
        self._skeleton_topic = f"/{namespace}/state/joints"
        self._skeleton_publisher = None
        self._skeleton_error = ""

    def _topics(self):
        return [{"topic": self._topic, "format": "data/json", "desc": "实测 JointState，保留实际名称和源时间"},
                {"topic": self._skeleton_topic, "format": "sensor/skeleton", "desc": "URDF 关节图，同一次采集的实际位置"}]

    def get_tool(self):
        out = super().get_tool()
        out['topic_out'] = self._topics()
        return out

    def _ensure_ros(self):
        super()._ensure_ros()
        if self._skeleton_publisher is None:
            from std_msgs.msg import String
            self._skeleton_publisher = self._node.create_publisher(String, self._skeleton_topic, 1)

    def _state(self):
        out = super()._state()
        out.update(topic_out=self._topics(), coverage=self._last.get('coverage'),
                   skeleton_available=bool(self._model and self._model.urdf and not self._skeleton_error))
        if self._skeleton_error or not (self._model and self._model.urdf):
            out['degraded'] = self._skeleton_error or 'urdf_unavailable; raw JointState remains available'
        return out

    def stop(self):
        result = super().stop()
        try:
            self._worker.call('joints.stop')
            self._subscribed = False
        except WorkerError as exc:
            return {'state': 'error', 'error': str(exc), 'physical_state': 'subscription_stop_unconfirmed'}
        result['topic_out'] = self._topics()
        return result

    def _read(self):
        if not self._subscribed:
            self._worker.call('joints.start')
            self._subscribed = True
        try:
            raw = self._worker.call("joints.latest")
        except WorkerError:
            self._subscribed = False  # read-only subscription can be re-established
            raise
        timing = source_timing(raw)
        stamp = timing.get('source_stamp_ns')
        if stamp is not None and stamp == self._source_joint_stamp:
            return None
        if stamp is not None:
            self._source_joint_stamp = stamp
        states = raw.get("states", [])
        joints = []
        for state in states:
            name = state['joint_id']
            kind = self._model.joint_types.get(name) if self._model else None
            joint = {"name": name, "q": state['position'], 'type':kind,
                     'position_unit':'m' if kind == 'prismatic' else 'rad'}
            if self._model and name in self._model.joint_indices:
                joint['idx'] = self._model.joint_indices[name]
            for source, target in (('velocity','dq'), ('effort','tau')):
                if state.get(source) is not None:
                    joint[target] = state[source]
            joints.append(joint)
        names = [j['name'] for j in joints]
        missing = set(names) - self._model.joint_names if self._model and self._model.urdf else set()
        self._skeleton_error = 'URDF joint name mismatch: '+','.join(sorted(missing)) if missing else ''
        state = {'header': raw.get('header'), 'name': names, 'position': [j['q'] for j in joints],
                 'velocity': [j.get('dq') for j in joints], 'effort': [j.get('tau') for j in joints],
                 'units': {'revolute_position': 'rad', 'prismatic_position': 'm'},
                 'timing': timing, 'timestamp_ms': timing['stamp_ns']//1_000_000}
        return {"joints": joints, "joint_state": state, "sequence": raw.get("sequence"),
                "timestamp_ms": state['timestamp_ms'], "timing": timing, "coverage": raw.get("coverage"),
                "all_joints": raw.get("all_joints", False),
                "model_sha256": self._model.sha256 if self._model else None}

    def _make_message(self, payload):
        from std_msgs.msg import String
        if self._model and self._model.urdf and not self._skeleton_error:
            skeleton = String()
            skeleton.data = json.dumps({k:v for k,v in payload.items() if k != 'joint_state'}, separators=(',', ':'))
            self._skeleton_publisher.publish(skeleton)
        state = payload['joint_state']
        flat = {'timestamp_ms':state['timestamp_ms'],'joint_count':len(state['name']),
                **display_fields(state['timing'],'timing')}
        for i,name in enumerate(state['name']):
            for field in ('position','velocity','effort'):
                flat[name+'_'+field] = state[field][i]
            flat[name+'_position_unit'] = 'm' if self._model and self._model.joint_types.get(name)=='prismatic' else 'rad'
        return super()._make_message(flat)


class ImuSensorPlugin(_JsonSensorPlugin):
    PREFIX = "imu"
    DESCRIPTION = "Cruzr Y1 底盘 IMU 原始测量与源时间，展示最高 30Hz；不冒充相机 IMU。"

    def __init__(self, config, namespace, worker, ros2):
        super().__init__(config, namespace, worker, ros2)
        self._hz = min(self._hz, 30.0)
        self._topic = f"/{namespace}/state/imu"
        self._source_stamp = None

    def _read(self):
        raw = self._worker.call("imu.latest")
        measurement = raw.get("measurement") if isinstance(raw, dict) else None
        if measurement is None:
            return {"available": False, "sensor_id": "imu-chassis-front"}
        timing = source_timing(raw if raw.get('timing') else measurement)
        stamp = timing.get('source_stamp_ns')
        if stamp is not None and self._source_stamp is not None and stamp <= self._source_stamp:
            return None
        if stamp is not None:
            self._source_stamp = stamp
        return {"available":True,"sensor_id":"imu-chassis-front", **display_fields(measurement),
                "timestamp_ms":timing['stamp_ns']//1_000_000, **display_fields(timing,'timing'),
                "angular_velocity_unit":"rad/s","linear_acceleration_unit":"m/s^2",
                "camera_imu_computation_available":False}

    def _state(self):
        out = super()._state()
        out['display_rate_hz'] = self._hz
        out['camera_imu'] = {'available': False,
                             'reason': 'no_verified_camera_from_body_imu_rotation_or_sensor_origins'}
        return out


class EstopSensorPlugin(_JsonSensorPlugin):
    PREFIX = "estop"
    DESCRIPTION = "Cruzr Y1 底盘及双臂急停/故障反馈；未观测部分明确标为未知。"

    def __init__(self, config, namespace, worker, ros2):
        super().__init__(config, namespace, worker, ros2)
        self._topic = f"/{namespace}/state/estop"

    def _read(self):
        return self._worker.call('estop.latest')


class LidarSensorPlugin:
    PREFIX = "laser_scan"
    DESCRIPTION = "Cruzr Y1 前侧 2D 激光雷达，向 Navi 提供车体坐标系点云，另保留原始扫描。"

    def __init__(self, config, namespace, worker, ros2):
        self._namespace = namespace
        self._worker = worker
        self._ros2 = ros2
        self._hz = max(1.0, min(float(config.get("hz", 10.0)), 30.0))
        self._topic = f"/{namespace}/scan"
        # Deployment-only opt-in. Canvas start arguments cannot change filtering.
        self._self_filter_enabled = config.get("self_filter_enabled") is True
        self._near_returns = NearReturns()
        self._json_topic = f"/{namespace}/state/laser_scan"
        self._points_topic = f"/{namespace}/state/laser_scan/points"
        self._json_publisher = self._points_publisher = None
        self._running = False
        self._stop_event = threading.Event()
        self._thread = None
        self._publisher = None
        self._node = None
        self._last_error = ""
        self._scans = 0
        self._clouds = 0
        self._scan_timing = None
        self._last = {}
        self._lock = threading.RLock()

    def get_tool(self):
        result = tool(self.PREFIX, "sensor", self.DESCRIPTION,
                      {"type": "object", "properties": {}},
                      topic_out=self._topics())
        result["scan_interface"] = self._scan_interface()
        return result

    def _scan_interface(self):
        # Transform and optional self-filter run before float32 encoding.
        # A consumer-side box would discard retained points rounded onto the edge.
        # Cruzr Y1 carries a front-only 2D LiDAR with no rear-hemisphere coverage.
        return {"schema": "motus.scan/1", "frame_id": "base_link",
                "points_topic": self._points_topic, "rate_hz": self._hz,
                "rear_coverage": False,
                "mount_to_base": {"x": 0., "y": 0., "yaw": 0., "source": "chassis_sdk"}}

    def _topics(self):
        return [{"topic": self._points_topic, "format": "sensor/pointcloud",
                 "desc": "Navi 点云 · base_link，X 向前，Y 向左，单位米。使用原厂底盘 TF 或原生 base_link 扫描。"},
                {"topic": self._json_topic, "format": "data/json", "desc": "原始测距与角度，米/弧度"}]

    def _ensure_ros(self):
        if self._ros2 is None or self._ros2.ctx_core is None:
            raise RuntimeError("lidar_core_ros_context_unavailable")
        if (self._publisher is not None and self._json_publisher is not None
                and self._points_publisher is not None):
            return
        from rclpy.node import Node
        from sensor_msgs.msg import LaserScan
        from std_msgs.msg import String, UInt8MultiArray
        from rclpy.qos import QoSProfile, ReliabilityPolicy

        # A previous start may have created only the preview publishers.
        if self._node is None:
            node = Node("cruzr_y1_lidar", namespace=self._namespace, context=self._ros2.ctx_core)
            self._ros2.executor_core.add_node(node)
            self._node = node
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        if self._publisher is None:
            self._publisher = self._node.create_publisher(LaserScan, self._topic, qos)
        if self._json_publisher is None:
            self._json_publisher = self._node.create_publisher(String, self._json_topic, qos)
        if self._points_publisher is None:
            self._points_publisher = self._node.create_publisher(UInt8MultiArray, self._points_topic, qos)

    def start(self):
        with self._lock:
            if self._running:
                return _sensor_ack(self._state(), "running")
            self._ensure_ros()
            if self._thread is not None and self._thread.is_alive():
                raise RuntimeError("previous_sensor_worker_still_stopping")
            # Startup races the independent reader. Retry acquisition from the
            # polling thread rather than leaving this card permanently idle.
            self._source_started = False
            self._source_scan_key = None
            self._near_returns = NearReturns()
            self._stop_event = threading.Event()
            self._running = True
            self._last = {}
            self._scan_timing = None
            self._last_error = ""
            self._thread = threading.Thread(target=self._poll_loop,
                                            name="cruzr-y1-lidar", daemon=True)
            self._thread.start()
            return _sensor_ack(self._state(), "running")

    def stop(self):
        with self._lock:
            self._running = False
            self._stop_event.set()
            thread = self._thread
        if thread is not None and thread is not threading.current_thread():
            thread.join(timeout=2.0)
        try:
            self._worker.call("lidar.stop")
        except WorkerError as exc:
            self._last_error = str(exc)
        return _sensor_ack(self._state(), "idle")

    def _poll_loop(self):
        interval = 1.0 / self._hz
        while not self._stop_event.is_set():
            started = time.monotonic()
            try:
                if not self._source_started:
                    self._worker.call("lidar.start")
                    self._source_started = True
                raw = self._worker.call("lidar.latest")
                scan = raw.get("scan") if isinstance(raw, dict) else None
                key = raw.get('sequence') if isinstance(raw, dict) else None
                if key is None and scan is not None:
                    key = source_timing(scan).get('source_stamp_ns')
                if (scan is not None and not self._stop_event.is_set()
                        and (key is None or key != self._source_scan_key)):
                    self._publish(scan)
                    self._source_scan_key = key
            except Exception as exc:
                self._last_error = str(exc)[:256]
            self._stop_event.wait(max(0.0, interval - (time.monotonic() - started)))

    def _publish_raw(self, scan, payload):
        from std_msgs.msg import Header
        from sensor_msgs.msg import LaserScan
        msg = LaserScan()
        msg.header = Header()
        msg.header.frame_id = str(scan.get("frame_id") or "")
        for field in ("angle_min", "angle_max", "angle_increment", "time_increment",
                      "scan_time", "range_min", "range_max"):
            if scan.get(field) is not None:
                setattr(msg, field, float(scan[field]))
        msg.ranges = [float("inf") if value is None else float(value)
                      for value in scan["ranges"]]
        if scan.get("intensities"):
            msg.intensities = [float("nan") if value is None else float(value)
                               for value in scan["intensities"]]
        set_message_stamp(msg.header, payload['timing'])
        self._publisher.publish(msg)
        # Agent Core's sensor/data formats subscribe to String, not LaserScan.
        # Keep native /scan for ROS consumers and declare matching preview topics.
        if self._json_publisher is not None:
            from std_msgs.msg import String
            raw = String()
            raw.data = json.dumps({k: v for k, v in payload.items() if k != "points"},
                                  allow_nan=False, separators=(",", ":"))
            self._json_publisher.publish(raw)

    def _publish(self, scan):
        if not isinstance(scan, dict):
            raise ValueError("lidar_scan_invalid")
        payload = self.scan_payload(scan)
        first = payload["timing"].get("receipt_monotonic_s")
        reader_to_cloud_ms = None
        # A missing transform must never turn an optical-frame scan into an
        # apparent base_link observation, including an empty "clear" cloud.
        mount = None
        error = ""
        try:
            mount = checked_mount(scan, now=time.monotonic())
        except ValueError as exc:
            error = str(exc)
        if not error and not payload["valid_points"]:
            error = "lidar_no_valid_returns"
        if not error and self._points_publisher is None:
            error = "lidar_points_publisher_unavailable"
        self_filter = None
        proximity = None
        published = 0
        received = deadline = None
        if not error:
            from std_msgs.msg import UInt8MultiArray
            from array import array
            self_filter = LaserSelfFilter(self._self_filter_enabled)
            wire = self.pointcloud_bytes(payload, mount, self_filter)
            # Navi separates near obstacles and distant rays. Only a genuinely
            # empty cloud would give it no observations after masking.
            remaining = payload["valid_points"] - self_filter.removed
            if not remaining:
                error = "lidar_no_returns_after_self_filter"
            # The binary cloud has no source stamp. Check the original deadline
            # again after serialization, before starting Navi's arrival clock.
            if not error:
                cloud = UInt8MultiArray()
                cloud.data = array('B', wire)
                try:
                    ready = time.monotonic()
                    checked_mount(scan, now=ready)
                    received = first if first is not None else ready
                    deadline = min(scan_deadline(received), scan.get("scan_deadline", math.inf))
                    if not received <= ready <= deadline:
                        raise ValueError("lidar_scan_stale")
                    if first is not None:
                        reader_to_cloud_ms = round((ready - first) * 1000, 3)
                except ValueError as exc:
                    error = str(exc)
            if not error:
                self._points_publisher.publish(cloud)
                self._clouds += 1
                published = remaining
                proximity = self._near_returns.describe(scan, self_filter, received)
        if not published:
            self._near_returns = NearReturns()
        # Keep JSON encoding and native preview traffic off the cloud's critical
        # path. Neither diagnostic metadata nor timestamps enter the XYZI wire.
        payload["odom_pair"] = scan.get("odom_pair")
        payload["reader_to_cloud_ms"] = reader_to_cloud_ms
        payload["proximity"] = proximity
        try:
            self._publish_raw(scan, payload)
        except Exception as exc:
            # Retry failed cloud delivery, but a failed preview must never
            # renew Navi's arrival clock for a cloud already on the bus.
            if not published:
                raise
            error = str(exc)[:256] or type(exc).__name__
        self._last = {"frame_id": payload["frame_id"], "ranges": len(payload["ranges"]),
                      "valid_points": payload["valid_points"], "mount_to_base": mount,
                      "timing": payload["timing"], "proximity": proximity,
                      "reader_to_cloud_ms": reader_to_cloud_ms,
                      "odom_pair": payload["odom_pair"],
                      "points_frame_id": "base_link" if published else None,
                      "published_points": published,
                      "self_filter": {
                          "active": bool(self_filter and self_filter.enabled),
                          "candidates": self_filter.candidates if self_filter else None,
                          "removed": self_filter.removed if self_filter else 0,
                      },
                      "timestamp_ms": time.time_ns() // 1_000_000}
        self._scans += 1
        self._scan_timing = (received, deadline) if published else None
        self._last_error = error

    @staticmethod
    def scan_payload(scan):
        ranges_in = scan.get("ranges")
        fields = [scan.get(k) for k in ("angle_min", "angle_increment", "range_min", "range_max")]
        if (not isinstance(ranges_in, list) or not 1 <= len(ranges_in) <= 20000 or
                not all(isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)
                        for v in fields) or fields[1] <= 0 or not 0 <= fields[2] < fields[3] or
                abs(fields[0]) > 2 * math.pi or fields[1] * (len(ranges_in)-1) > 4*math.pi):
            raise ValueError("lidar_scan_invalid")
        angle_min, increment, low, high = map(float, fields)
        points = []
        ranges = []
        for index, value in enumerate(ranges_in):
            valid = (isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value) and
                     value > 0 and low <= value <= high)
            ranges.append(float(value) if valid else None)
            if valid:
                angle = angle_min + index * increment
                points.append({"beam": index, "x": value * math.cos(angle), "y": value * math.sin(angle)})
        return {"valid": True, "units": {"range": "m", "angle": "rad"},
                "header": scan.get('header'), "timing": source_timing(scan),
                "frame_id": scan.get("frame_id", ""), "angle_min": angle_min,
                "angle_increment": increment, "range_min": low, "range_max": high,
                "ranges": ranges, "points": points, "valid_points": len(points)}

    @staticmethod
    def pointcloud_bytes(payload, mount, self_filter=None):
        # Apply the factory transform once, before the frame-less XYZI wire
        # format. This also works with Core versions that omit scan_info.
        points = payload["points"]
        c, s = math.cos(mount["yaw"]), math.sin(mount["yaw"])
        tx, ty, tz = mount["x"], mount["y"], mount["z"]
        buf = bytearray(8 + 16 * len(points))
        count = 0
        for point in points:
            x, y = point["x"], point["y"]
            forward, left = tx + c*x - s*y, ty + s*x + c*y
            if self_filter is not None and self_filter.omit(forward, left, point.get('beam')):
                continue
            struct.pack_into('<ffff', buf, 8 + 16*count, forward, left, tz, 0.)
            count += 1
        struct.pack_into('<II', buf, 0, 16, count)
        del buf[8 + 16*count:]
        return bytes(buf)

    def _state(self):
        timing = self._scan_timing
        now = time.monotonic()
        age = None if timing is None else now - timing[0]
        state = "error" if self._last_error else "idle"
        if self._running and not self._last_error:
            state = "loading" if timing is None else "stale" if now > timing[1] else "running"
        result = {"state": state, "age_s": age,
                  "topic_out": self._topics(),
                  "self_filter_enabled": self._self_filter_enabled,
                  "self_filter_profile": LaserSelfFilter.PROFILE,
                  "self_filter_half_length_m": LaserSelfFilter.HALF_LENGTH_M,
                  "self_filter_half_width_m": LaserSelfFilter.HALF_WIDTH_M,
                  "self_filter_corner_cut_m": LaserSelfFilter.CORNER_CUT_M,
                  "scan_interface": self._scan_interface(),
                  "native_topic": {"topic": self._topic, "type": "sensor_msgs/msg/LaserScan"},
                  "scans_published": self._scans, "clouds_published": self._clouds,
                  "latest": self._last}
        # The hardware identifier is not a TF frame. Keep raw scans intact.
        if result["latest"] and not result["latest"].get("frame_id"):
            result["native_topic"]["frame_id_error"] = "lidar_scan_frame_missing"
        if self._last_error:
            result["message"] = self._last_error
        return result

    def dispatch(self, action: str, args: dict):
        del args
        try:
            if action == "start":
                return self.start()
            if action == "stop":
                return self.stop()
            if action in ("info", "read"):
                return self._state()
            return {"error": f"unknown action: {action}"}
        except (ValueError, WorkerError, RuntimeError) as exc:
            return _failure(exc)


class BatterySensorPlugin(_JsonSensorPlugin):
    PREFIX = 'battery'
    DESCRIPTION = 'Cruzr Y1 整机电池：实测电量/充电状态与厂商原始字段；不使用交互板 Android 伪电池值。'

    def __init__(self, config, namespace, worker, ros2):
        super().__init__({**config, 'hz': min(float(config.get('hz', 1)), 1)}, namespace, worker, ros2)
        self._topic = f'/{namespace}/state/battery'

    def _read(self):
        return self._worker.call('battery.latest')


def build_plugins(config: dict, namespace: str, ros2):
    from cards import ModelPlugin, MotionGate, BaseDrivePlugin, LocoStatePlugin, FactoryMotionPlugin
    from lift import LiftPlugin
    from chest_panel import ChestPanelPlugin
    from base_servo import BaseServoPlugin
    from controlled_spatial import ControlledSpatial
    from spatial_map import SpatialMapPlugin
    from camera import CameraCard, StereoCameraCard
    from interaction import ExtMicPlugin, SpeakerPlugin
    plugins = config.get('plugins', {})
    def enabled(name):
        return plugins.get(name, {}).get('enabled', False)
    worker_cfg = config.get('worker', {})
    worker = WorkerClient(os.environ.get('CRUZR_Y1_WORKER_URL', worker_cfg.get('url', 'http://127.0.0.1:18748')),
                          float(worker_cfg.get('timeout_s', 10)))
    gate, model = MotionGate(), ModelPlugin(plugins.get('model', {}))
    cards = []
    if enabled('base_drive'):
        cards.append(BaseDrivePlugin(plugins.get('base_drive', {}), worker, gate))
    if enabled('base_servo'):
        drive = plugins.get('base_drive', {})
        cards.append(BaseServoPlugin(plugins['base_servo'], drive, namespace, ros2, worker, gate))
    if enabled('arm_gesture'):
        cards.append(FactoryMotionPlugin(plugins.get('arm_gesture', {}), worker, gate))
    if enabled('camera') or enabled('vision_capture'):
        camera = CameraCard(plugins.get('camera', {}), namespace, worker, ros2)
        if enabled('camera'):
            cards.append(camera)
        if enabled('vision_capture'):
            from vision_capture import VisionCapture
            cards.append(VisionCapture(camera))
    for side in ('left','right'):
        if enabled('camera_'+side):
            cards.append(StereoCameraCard(plugins.get('camera_'+side,{}),namespace,worker,ros2,side))
    for name, cls in (('joints', JointsSensorPlugin), ('imu', ImuSensorPlugin), ('estop', EstopSensorPlugin),
                      ('laser_scan', LidarSensorPlugin), ('loco_state', LocoStatePlugin),
                      ('battery', BatterySensorPlugin)):
        if enabled(name):
            cfg = plugins.get(name, {})
            cards.append(cls(cfg, namespace, worker, ros2, model) if name == 'joints' else cls(cfg, namespace, worker, ros2))
    if enabled('controlled_spatial'):
        cards.append(ControlledSpatial(plugins.get('controlled_spatial',{}),worker,gate))
    if enabled('spatial_map'):
        cards.append(SpatialMapPlugin(namespace,worker,ros2))
    if enabled('lifting'):
        cards.append(LiftPlugin(plugins.get('lifting', {}), worker, gate, model.urdf or '<robot/>'))
    if enabled('chest_panel'):
        cards.append(ChestPanelPlugin(worker, gate))
    if enabled('model'):
        cards.append(model)
    if enabled('speaker'):
        cards.append(SpeakerPlugin(namespace, ros2))
    if enabled('ext_mic'):
        cards.append(ExtMicPlugin(namespace, ros2))
    return cards
