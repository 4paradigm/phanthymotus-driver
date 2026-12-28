"""U1 Pro photos and silent MP4 recordings from the existing RGB streams."""

import io
import math
import os
import shutil
import socket
import subprocess
import tempfile
import threading
import time
from datetime import datetime, timezone
from pathlib import Path

from common import snapshot_archive as archive
from common.ffmpeg import ffmpeg_executable
from common.vendor_runtime import action_schema, tool

FIRST_FRAME_S = 5
# CPU YUYV-to-JPEG conversion on U1 Pro yielded about five frames per second.
FPS = 5
# The earlier publish-time measurements saw ~0.9 s gaps under x264 load.
# This budget now includes queue and conversion delay from driver arrival.
# It also bounds encoder lag. Output samples may repeat a cached frame.
MAX_GAP_S = 2.0
DEFAULT_DURATION_S = 5
MAX_DURATION_S = 300
COMPLETION_GRACE_S = 45  # First-frame wait, encoder flush and ACP delivery.
MAX_VIDEO_BYTES = 128 * 1024**2
MIN_FREE_BYTES = 64 * 1024**2
ARCHIVE_SUBDIR = 'u1_pro'


def jpeg_dimensions(data, *, decode=False):
    """Read baseline/progressive JPEG headers with the existing camera dependency."""
    from PIL import Image

    if not data.startswith(b'\xff\xd8') or not data.endswith(b'\xff\xd9'):
        return None
    try:
        with Image.open(io.BytesIO(data), formats=('JPEG',)) as image:
            if decode:
                image.load()
            return image.size
    except (OSError, ValueError, SyntaxError, Image.DecompressionBombError):
        return None


class UnsupportedResolution(archive.FrameUnavailable):
    """The RGB stream dimensions cannot be encoded with this video format."""


def _video_limit(duration_s):
    # 3 Mbit/s plus 20% mux/rate-control allowance. Keep the original budget
    # for short clips and cap five-minute recordings at 128 MiB.
    return min(MAX_VIDEO_BYTES, max(24 * 1024**2, duration_s * 450_000))

ACTIONS = {
    'capture_photo': (['camera', 'image_name'], '从所选 RGB 相机拍摄一张新照片，保存为 JPEG。'),
    'record_video': (['camera', 'duration_s'], '后台录制无声 H.264 MP4。queued 表示已受理，'
                     '收到 completed 后核对 info.last_recording.action_id 取路径，或查看 list。'),
    'info': ([], '查看相机、存档目录、当前录像及最近一次拍摄结果。'),
    'list': ([], '按时间倒序列出本卡的照片和录像。'),
    'delete': (['name'], '用 list 返回的完整文件名删除单个存档。'),
    'cancel': ([], '取消当前后台录像并清理未完成的文件。普通语音打断不会停止录像。'),
    'start': ([], '启用拍摄卡，沿用已有相机流。'),
    'stop': ([], '停止拍摄，保留原相机流。'),
}
PARAMETERS = {key for keys, _ in ACTIONS.values() for key in keys}


class _Frames:
    """Read immutable JPEGs without locking the ROS callback during I/O."""

    def __init__(self, eye, camera, cancel):
        self.eye = eye
        self.camera = camera
        self.cancel = cancel
        self.requested = time.monotonic()
        self.dimensions = None

    def latest(self):
        running, frame = self.eye.latest_frame()
        if not running:
            raise archive.FrameUnavailable(f'请先启动 {self.camera} 相机卡')
        return frame

    def frame_info(self):
        running, frame = self.eye.latest_frame()
        return {'camera': self.camera, 'running': running, 'valid': bool(frame and jpeg_dimensions(frame[1])),
                'frame_age_s': round(time.monotonic() - frame[0], 3) if frame else None}

    def take_frame(self, *, decode=True):
        deadline = self.requested + FIRST_FRAME_S
        while not self.cancel.is_set() and time.monotonic() < deadline:
            frame = self.latest()
            # The RGB cache lock may have delayed this read past stop or timeout.
            if self.cancel.is_set() or time.monotonic() >= deadline:
                break
            if frame and frame[0] > self.requested:
                seen, data = frame
                self.dimensions = jpeg_dimensions(data, decode=decode)
                if self.cancel.is_set() or time.monotonic() >= deadline:
                    break
                if self.dimensions:
                    return archive.Frame(data, time.monotonic() - seen)
            self.cancel.wait(.02)
        reason = '拍摄已停止' if self.cancel.is_set() else '未收到新的 RGB JPEG，请检查相机连接'
        raise archive.FrameUnavailable(f'{self.camera} {reason}')


class VisionCapturePlugin:
    PREFIX = 'vision_capture'

    def __init__(self, cameras):
        self._cameras = {name: cameras[name] for name in ('camera_left', 'camera_right')}
        # Encoder probing may start a subprocess. Resolve before publishing
        # the card so no request or lifecycle lock waits for that probe.
        self._encoder_executable = ffmpeg_executable()
        self._root = Path(os.environ.get('U1_PRO_DATA_DIR', '/opt/phanthy-motus/data')) / self.PREFIX
        self._output = self._root / ARCHIVE_SUBDIR
        self._recorder = archive.RecordingSlot(self.PREFIX, notify=self._notify_recording)
        self._lifecycle = threading.Lock()
        self._stopped = threading.Event()
        self._photo = threading.Lock()
        self._last_capture = None
        self._recording = None
        self._stop_error = None

    def get_tool(self):
        schema = action_schema(ACTIONS, {
            'camera': {'type': 'string', 'enum': list(self._cameras), 'default': 'camera_left',
                       'description': 'U1 Pro 物理摄像头，camera_left 左眼，camera_right 右眼。'},
            'image_name': {'type': 'string', 'description': '可选，照片名不含 .jpg，留空自动命名。'},
            'duration_s': {'type': 'integer', 'minimum': 1, 'maximum': MAX_DURATION_S,
                           'default': DEFAULT_DURATION_S, 'description': '录像时长（秒），1–300 秒，最长 5 分钟'},
            'name': {'type': 'string', 'description': '存档文件名，含 .jpg 或 .mp4 后缀。'},
        })
        schema['x-action-params']['delete']['required'] = ['name']
        # RecordingSlot enforces one take even when Core skips the background
        # action's barrier. Keep video cancellation separate from joint recorders.
        schema.update({'additionalProperties': False, 'x-resource': self.PREFIX,
                       'x-hooks': {'on_interrupt_vision_capture': {'action': 'cancel'}},
                       'x-completion': {'actions': ['record_video'], 'background': True,
                                        'timeout': MAX_DURATION_S + COMPLETION_GRACE_S,
                                        'grace': COMPLETION_GRACE_S}})
        return tool(self.PREFIX, 'actuator', 'U1 Pro 左右眼 RGB 拍照、无声录像和存档管理。', schema)

    def start(self):
        with self._lifecycle:
            if self._stop_error is not None:
                result = self._cancel_recording()
                if result['state'] == 'error':
                    return result
            self._stopped.clear()
        return {'state': 'ready'}

    def _recording_phase(self):
        # Caller holds the slot lock. Output and cleanup are final when the
        # slot commits last, but it remains occupied until ACP delivery ends.
        action_id = self._recorder.active_action_id
        if action_id is None:
            return None
        last = self._recorder.last
        return 'notifying' if last and last['action_id'] == action_id else 'recording'

    def _cancel_recording(self):
        # _lifecycle prevents a new admission between stop and the phase check.
        result = self._recorder.stop()
        # Cancellation cleanup can hold the slot lock past the join deadline.
        # Only report idle if we can confirm that output has stopped.
        if result['state'] == 'stopping' and self._recorder.lock.acquire(blocking=False):
            try:
                phase = self._recording_phase()
            finally:
                self._recorder.lock.release()
            if phase is None:
                result['state'] = 'idle'
            elif phase == 'notifying':
                result.update(state='idle', completion_pending=True)
        if result['state'] == 'idle':
            self._stop_error = None
            return result
        self._stopped.set()
        self._stop_error = archive.error(
            'RECORD_STOP_TIMEOUT', '录制收尾尚未完成，请稍后重试 stop 或 start')
        return dict(self._stop_error)

    def stop(self):
        with self._lifecycle:
            self._stopped.set()
            result = self._cancel_recording()
            if result['state'] == 'error':
                # An in-flight photo can also be waiting on the slot lock.
                return result
            # Drain an in-flight synchronous photo before acknowledging stop.
            with self._photo:
                if result.get('completion_pending'):
                    return {'state': 'idle', 'completion_pending': True}
                return {'state': 'idle'}

    def response_sent(self, action_id):
        self._recorder.response_sent(action_id)

    def _notify_recording(self, action_id, status, result):
        # The worker's terminal result is delivered through ACP, outside the
        # HTTP request sampler. Log it once before the bounded delivery retries.
        print(f'[{self.PREFIX}] action_id={action_id} status={status} '
              f'state={result.get("state", status)}', flush=True)
        archive.acp_notify(action_id, status, result, self.PREFIX, retries=2)

    def _sources(self):
        return [_Frames(self._cameras[camera], camera, self._stopped).frame_info()
                for camera in self._cameras]

    def _channel_path(self, path):
        # Archives live under u1_pro; the shared channel mount starts above it.
        return archive.build_channel_path(path, self._root)

    def _info(self):
        with self._recorder.lock:
            capture = self._last_capture
            last = self._recorder.last
            phase = self._recording_phase()
            active = dict(self._recording, phase=phase) if phase else None
        result = archive.ok('idle' if self._stopped.is_set() else 'ready',
                          cameras=self._sources(),
                          output_dir=str(self._output), encoder_available=bool(self._encoder_executable),
                          fps=FPS, max_duration_s=MAX_DURATION_S, active_recording=active,
                          last_capture=capture, last_recording=last)
        stop_error = self._stop_error
        if stop_error is not None:
            result['stop_error'] = {'code': stop_error['code'], 'message': stop_error['message']}
        return result

    def dispatch(self, action, args):
        if not isinstance(action, str) or action not in ACTIONS:
            return archive.error('UNKNOWN_ACTION', 'Unsupported vision_capture action')
        if action == 'start':
            return self.start()
        if action == 'stop':
            return self.stop()
        if action == 'cancel':
            with self._lifecycle:
                return self._cancel_recording()
        if action == 'info':
            return self._info()
        # Canvas also submits populated fields hidden by x-action-params.
        # Only read fields relevant to this action, e.g. never use a leftover
        # image_name as the filename for delete.
        args = args or {}
        if set(args) - PARAMETERS - {'instance_id', '_tool_name', '_trace_id'}:
            return archive.error('INVALID_ARGUMENT', f'Unexpected parameter for {action}')
        try:
            if action in ('delete', 'list'):
                return self._archive(action, args.get('name'))
            camera = args.get('camera', 'camera_left')
            if not isinstance(camera, str) or camera not in self._cameras:
                return archive.error('INVALID_CAMERA', '请选择 info.cameras 中的 RGB 相机')
            if action == 'capture_photo':
                return self._capture(camera, args)
            return self._admit(camera, args.get('duration_s', DEFAULT_DURATION_S))
        except OSError as exc:
            return archive.error('STORAGE_ERROR', str(exc))

    def _check_dirs(self):
        if any(p.is_symlink() for p in (self._root, self._output,
                                        self._output / 'photos', self._output / 'videos')):
            raise OSError('Media directories must not be symbolic links')

    def _archive(self, action, name):
        self._check_dirs()
        if action == 'delete':
            return archive.delete_by_ext(self._output, name)
        files = archive.list_all(self._output)['files']
        files = [item for item in files if not Path(item['path']).is_symlink()]
        for item in files:
            item['channel_reply_path'] = self._channel_path(item['path'])
        return archive.ok('listed', files=files)

    def _capture(self, camera, args):
        if 'image_name' in args and not isinstance(args['image_name'], str):
            return archive.error('INVALID_ARGUMENT', 'Photo name must be a string')
        if not self._photo.acquire(blocking=False):
            return archive.error('CAPTURE_IN_PROGRESS', '请等待本次拍照完成')
        try:
            if self._stopped.is_set():
                return archive.error('STOPPED', '请先启动 vision_capture')
            self._check_dirs()
            folder = self._output / 'photos'
            folder.mkdir(parents=True, exist_ok=True)
            required = MIN_FREE_BYTES + 2 * 1024**2
            if shutil.disk_usage(folder).free < required:
                return archive.error('INSUFFICIENT_STORAGE', f'拍照至少需要 {required // 1024**2} MiB 可用空间')
            source = _Frames(self._cameras[camera], camera, self._stopped)
            result = archive.save_photo(source, self._output, args.get('image_name'),
                                        auto_prefix=camera)
            if result['ok']:
                result['camera'] = camera
                result['image_width'], result['image_height'] = source.dimensions
                result['channel_reply_path'] = self._channel_path(result['file_path'])
            elif self._stopped.is_set():
                result = archive.error('STOPPED', '拍摄已停止，请先启动 vision_capture')
            # Publish the snapshot without making info wait for a new frame.
            with self._recorder.lock:
                self._last_capture = result.copy()
            return result
        finally:
            self._photo.release()

    def _admit(self, camera, duration):
        if type(duration) is not int or not 1 <= duration <= MAX_DURATION_S:
            return archive.error('INVALID_DURATION', f'duration_s must be an integer in [1, {MAX_DURATION_S}]')
        with self._lifecycle, self._recorder.lock:
            if self._stopped.is_set():
                return archive.error('STOPPED', '请先启动 vision_capture')
            if not self._cameras[camera].latest_frame()[0]:
                return archive.error('CAMERA_UNAVAILABLE', f'请先启动 {camera} 相机卡')
            executable = self._encoder_executable
            if not executable:
                return archive.error('ENCODER_UNAVAILABLE', 'Recording requires ffmpeg')
            reply = self._recorder.start(
                lambda session: self._record(session, camera, executable), duration_s=duration)
            if not reply['ok']:
                # Only an admission may register an action_id with Agent Core.
                reply.pop('action_id', None)
                return reply
            self._recording = {'action_id': str(reply['action_id']), 'camera': camera, 'duration_s': duration}
            return {**reply, 'camera': camera, 'media_type': 'video',
                    'requested_duration_s': duration, 'expected_duration_s': duration}

    def _record(self, session, camera, executable):
        self._check_dirs()
        folder = self._output / 'videos'
        folder.mkdir(parents=True, exist_ok=True)
        limit = _video_limit(session.duration_s)
        required = MIN_FREE_BYTES + limit
        if shutil.disk_usage(folder).free < required:
            required_mib = math.ceil(required / 1024**2)
            return archive.error('INSUFFICIENT_STORAGE', f'录像至少需要 {required_mib} MiB 可用空间')
        stamp = datetime.now(timezone.utc).strftime('%Y%m%d_%H%M%SZ')
        path = folder / f'{camera}_{stamp}_{session.action_id[-8:]}.mp4'
        source = _Frames(self._cameras[camera], camera, session.cancel_event)
        tmp = tempfile.NamedTemporaryFile(dir=folder, prefix='.recording-', suffix='.mp4', delete=False)
        try:
            session.set_temp_output(tmp.name)
            try:
                _encode(session, source, tmp.name, limit, executable)
            except UnsupportedResolution as exc:
                return archive.error('UNSUPPORTED_RESOLUTION', str(exc))
            except archive.FrameUnavailable as exc:
                return archive.error('CAMERA_UNAVAILABLE', str(exc))
            if session.cancelled:
                return {}
            size = os.fstat(tmp.fileno()).st_size
            if size == 0:
                return archive.error('RECORD_FAILED', 'FFmpeg 生成的 MP4 为空')
            if size > limit:
                return archive.error('RECORD_FAILED', f'MP4 大小 {size} 字节超过上限 {limit} 字节')
            # The final hard link shares this inode. Allow channel readers to
            # read a finished clip while keeping the in-progress file private.
            if hasattr(os, 'fchmod'):
                os.fchmod(tmp.fileno(), 0o644)
            os.fsync(tmp.fileno())
            archive.publish_file(tmp.name, path)
            session.set_final_output(path)
            return archive.ok('recorded', media_type='video', camera=camera, filename=path.name,
                              file_path=str(path), channel_reply_path=self._channel_path(path),
                              mime='video/mp4', size=size, recorded_duration_s=session.duration_s,
                              frames=session.duration_s * FPS, fps=FPS, include_audio=False)
        finally:
            tmp.close()
            Path(tmp.name).unlink(missing_ok=True)


def _encode(session, source, output, limit, executable):
    """Pace JPEG sampling by wall time, with bounded backpressure and no frame queue."""
    first = source.take_frame(decode=False)
    width, height = source.dimensions
    if width * height > 4096 * 2160 or width % 2 or height % 2:
        raise UnsupportedResolution(f'RGB resolution {width}x{height} requires even dimensions and at most 8847360 pixels')
    count = session.duration_s * FPS
    command = [
        executable, '-nostdin', '-loglevel', 'error', '-xerror', '-y',
        '-f', 'mjpeg', '-framerate', str(FPS), '-i', 'pipe:0', '-an',
        '-c:v', 'libx264', '-threads', '2', '-preset', 'ultrafast', '-pix_fmt', 'yuv420p',
        '-maxrate', '3M', '-bufsize', '3M', '-fs', str(limit),
        '-movflags', '+faststart', '-progress', 'pipe:1', '-stats_period', '60', '-f', 'mp4', output,
    ]
    # A private socket lets stop() kill ffmpeg without closing a buffered
    # Python stdin while another thread is writing to it.
    reader, writer = socket.socketpair()
    with reader, writer:
        writer.settimeout(1)
        process = subprocess.Popen(command, stdin=reader, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
        reader.close()
        session.set_process(process)
        try:
            start = time.monotonic()
            for index in range(count):
                due = start + index / FPS
                if session.cancel_event.wait(max(0, due - time.monotonic())):
                    return
                if time.monotonic() - due > MAX_GAP_S:
                    raise RuntimeError('RGB encoding fell behind real time')
                data = first.data
                if index:
                    frame = source.latest()
                    if not frame or frame[0] <= source.requested or time.monotonic() - frame[0] > MAX_GAP_S:
                        raise archive.FrameUnavailable(f'{source.camera} 录像期间断流')
                    data = frame[1]
                    dimensions = jpeg_dimensions(data)
                    if dimensions is None:
                        raise archive.FrameUnavailable(f'{source.camera} 录像期间收到无效 JPEG')
                    if dimensions != source.dimensions:
                        raise archive.FrameUnavailable('RGB resolution changed during recording')
                try:
                    writer.sendall(data)
                except BrokenPipeError as exc:
                    raise RuntimeError(f'{source.camera} FFmpeg 提前关闭了视频输入') from exc
                except socket.timeout as exc:
                    raise RuntimeError(
                        f'{source.camera} 写入 FFmpeg 超时，编码器未及时接收视频帧，请检查设备负载'
                    ) from exc
            writer.close()
            progress, _ = process.communicate(timeout=8)
            # A size-limited or prematurely closed stream can still exit zero.
            if process.returncode or f'frame={count}'.encode() not in progress.splitlines():
                raise RuntimeError('ffmpeg did not finish the requested H.264 recording')
        finally:
            archive.terminate_process(process)
            process.stdout.close()
            session.set_process(None)
