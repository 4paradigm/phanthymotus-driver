"""Render Q1 screen media for native image playback or a short local video."""
import base64
from collections import OrderedDict, deque
from concurrent.futures import Future, TimeoutError as FutureTimeout
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from io import BytesIO
from ipaddress import IPv4Address
import json
import math
import os
from pathlib import Path
import threading
import time
import uuid

from PIL import Image, ImageColor, ImageDraw, ImageFont, ImageOps

if __package__:
    from .screen_fetch import fetch_picture
    from .screen_player import ScreenPlayer
    from .screen_transfer import PLAYER_DIR, ScreenTransfer
    from .screen_video import FPS, encode_mp4
else:
    from screen_fetch import fetch_picture
    from screen_player import ScreenPlayer
    from screen_transfer import PLAYER_DIR, ScreenTransfer
    from screen_video import FPS, encode_mp4

WIDTH, HEIGHT = 800, 480
MAX_IMAGE_BYTES = 2 * 1024 * 1024
MAX_IMAGE_PIXELS = 4_000_000
MAX_DRAWING_BYTES = 36_000
FONT_PATH = "/usr/share/fonts/truetype/wqy/wqy-microhei.ttc"
PROTOCOL = "motus.workbench/1"
PREPARED_ACTIONS = ("show_text", "draw", "show_drawing", "show_image")
SYNC_WAIT = 1.0
SHUTDOWN_GRACE = 3.0  # Allow one ACP notification timeout across all submissions.
HISTORY_SIZE = 16
# Up to 10 s for preparation and 15 s for the native worker. Declare this
# explicitly so Core does not estimate show_text as speech from its length.
SUBMISSION_SECONDS = 25
ACP_GRACE = 5


def integer(value, lower, upper, label):
    if type(value) is not int or not lower <= value <= upper:
        raise ValueError(f"{label} 必须是 {lower} 至 {upper} 的整数")
    return value


def color(value):
    if not isinstance(value, str) or len(value) > 32:
        raise ValueError("颜色须为颜色名称或 #RRGGBB")
    rgb = ImageColor.getrgb(value)
    if len(rgb) != 3:
        raise ValueError("请使用不透明颜色")
    return rgb


def point(value):
    if not isinstance(value, list) or len(value) != 2:
        raise ValueError("坐标须为 [x,y]")
    return (integer(value[0], 0, WIDTH - 1, "x"),
            integer(value[1], 0, HEIGHT - 1, "y"))


def font(size, font_path):
    if not isinstance(font_path, str) or not font_path:
        raise ValueError("font_path 须为可读字体文件路径")
    return ImageFont.truetype(font_path, integer(size, 8, 160, "font_size"))


def text_value(value):
    if not isinstance(value, str) or not value.strip() or len(value) > 500:
        raise ValueError("请输入 1 至 500 字符的文字")
    return value


def png(image):
    output = BytesIO()
    image.save(output, format="PNG")
    return output.getvalue()


def render_text(args, font_path):
    image = Image.new("RGB", (WIDTH, HEIGHT), color(args.get("background", "#000000")))
    draw = ImageDraw.Draw(image)
    face = font(args.get("font_size", 48), font_path)
    lines = []
    for paragraph in text_value(args.get("text")).splitlines():
        line = ""
        for char in paragraph:
            if line and draw.textlength(line + char, font=face) > WIDTH - 48:
                lines.append(line)
                line = ""
            line += char
        lines.append(line)
    text = "\n".join(lines)
    box = draw.multiline_textbbox((0, 0), text, font=face, align="center", spacing=8)
    if box[3] - box[1] > HEIGHT - 32:
        raise ValueError("文字超出屏幕，请缩小字号或减少字数")
    draw.multiline_text(((WIDTH - box[2] + box[0]) / 2 - box[0],
                         (HEIGHT - box[3] + box[1]) / 2 - box[1]),
                        text, font=face, fill=color(args.get("color", "#ffffff")),
                        align="center", spacing=8)
    return png(image)


def drawing_shapes(args):
    raw = args.get("drawing")
    if not isinstance(raw, str) or len(raw.encode("utf-8")) > MAX_DRAWING_BYTES:
        raise ValueError("drawing 须为不超过 36 KB 的 JSON 数组字符串")
    try:
        shapes = json.loads(raw)
    except RecursionError:
        raise ValueError("drawing 嵌套层级过多") from None
    if not isinstance(shapes, list) or len(shapes) > 200:
        raise ValueError("drawing 须包含 0 至 200 个图元")
    return shapes


def paint_shapes(image, shapes, font_path):
    draw = ImageDraw.Draw(image)
    for shape in shapes:
        if not isinstance(shape, dict):
            raise ValueError("每个图元须为 JSON 对象")
        kind = shape.get("type")
        ink = color(shape.get("color", "#ffffff"))
        width = integer(shape.get("width", 4), 1, 40, "width")
        if kind in ("line", "polyline", "arrow"):
            points = shape.get("points")
            if not isinstance(points, list) or not 2 <= len(points) <= 1000:
                raise ValueError("线条须包含 2 至 1000 个坐标")
            points = [point(p) for p in points]
            if kind != "polyline" and len(points) != 2:
                raise ValueError("线段和箭头需要两个坐标")
            draw.line(points, fill=ink, width=width, joint="curve")
            if width > 1:
                # Match the round caps used by the browser, including a single pen tap.
                for x, y in (points[0], points[-1]):
                    left, top = x - width // 2, y - width // 2
                    draw.ellipse((left, top, left + width - 1, top + width - 1), fill=ink)
            if kind == "arrow":
                (x1, y1), (x2, y2) = points
                if (x1, y1) == (x2, y2):
                    raise ValueError("箭头起点和终点须不同")
                angle = math.atan2(y2 - y1, x2 - x1)
                length = min(max(12, width * 4), math.hypot(x2 - x1, y2 - y1))
                head = [(x2, y2)] + [(x2 - length * math.cos(angle + delta),
                                      y2 - length * math.sin(angle + delta))
                                     for delta in (-0.45, 0.45)]
                draw.polygon(head, fill=ink)
        elif kind in ("rectangle", "circle"):
            fill = color(shape["fill"]) if "fill" in shape else None
            if kind == "rectangle":
                x1, y1 = point(shape.get("start"))
                x2, y2 = point(shape.get("end"))
                draw.rectangle((min(x1, x2), min(y1, y2), max(x1, x2), max(y1, y2)),
                               fill=fill, outline=ink, width=width)
            else:
                x, y = point(shape.get("center"))
                radius = integer(shape.get("radius"), 1, int(math.hypot(WIDTH, HEIGHT)), "radius")
                draw.ellipse((x - radius, y - radius, x + radius, y + radius),
                             fill=fill, outline=ink, width=width)
        elif kind == "text":
            draw.text(point(shape.get("position")), text_value(shape.get("text")),
                      font=font(shape.get("font_size", 32), font_path), fill=ink)
        else:
            raise ValueError("图元类型须为 line、polyline、arrow、rectangle、circle 或 text")


def render_drawing(args, font_path):
    image = Image.new("RGB", (WIDTH, HEIGHT), color(args.get("background", "#000000")))
    paint_shapes(image, drawing_shapes(args), font_path)
    return png(image)


def partial_shape(shape, progress):
    """Reveal a single validated primitive. Keep completed strokes on the canvas."""
    def between(a, b, fraction):
        return [round(x + (y - x) * fraction) for x, y in zip(a, b)]

    kind = shape["type"]
    if kind in ("line", "polyline", "arrow"):
        points = shape["points"]
        position = progress * (len(points) - 1)
        i = min(int(position), len(points) - 2)
        end = between(points[i], points[i + 1], position - i)
        if kind == "arrow" and end == points[0]:
            return None
        return dict(shape, points=points[:i + 1] + [end])
    if kind == "rectangle":
        return dict(shape, end=between(shape["start"], shape["end"], progress))
    if kind == "circle":
        return dict(shape, radius=max(1, round(shape["radius"] * progress)))
    return shape


def drawing_frames(args, font_path, seconds):
    shapes = drawing_shapes(args)
    canvas = Image.new("RGB", (WIDTH, HEIGHT), color(args.get("background", "#000000")))
    # Validate the entire scene before encoding. Hold the exact final frame.
    final = canvas.copy()
    paint_shapes(final, shapes, font_path)
    finished = png(final)
    count = FPS * seconds
    moving = min(2 * count // 3, 100) if shapes else 0
    painted = 0
    for frame in range(moving):
        progress = frame * len(shapes) / moving
        index = int(progress)
        if painted < index:
            paint_shapes(canvas, shapes[painted:index], font_path)
            painted = index
        layer = canvas.copy()
        stroke = partial_shape(shapes[index], progress - index)
        if stroke:
            paint_shapes(layer, [stroke], font_path)
        yield png(layer)
    for _ in range(count - moving):
        yield finished


def render_image(args):
    raw = args.get("image_base64")
    if not isinstance(raw, str) or len(raw) > 4 * ((MAX_IMAGE_BYTES + 2) // 3):
        raise ValueError("请输入不超过 2 MiB 的图片 Base64 数据")
    data = base64.b64decode(raw, validate=True)
    return render_image_bytes(data, args)


def render_image_bytes(data, args):
    if len(data) > MAX_IMAGE_BYTES:
        raise ValueError("图片不得超过 2 MiB")
    try:
        with Image.open(BytesIO(data), formats=["PNG", "JPEG", "WEBP", "BMP"]) as src:
            if src.width * src.height > MAX_IMAGE_PIXELS:
                raise ValueError("图片不得超过 400 万像素")
            image = ImageOps.contain(ImageOps.exif_transpose(src).convert("RGBA"), (WIDTH, HEIGHT))
    except (Image.DecompressionBombError, OSError, SyntaxError):
        raise ValueError("无法读取图片，请检查格式、尺寸和文件是否完整") from None
    background = Image.new("RGB", (WIDTH, HEIGHT), color(args.get("background", "#000000")))
    background.paste(image, ((WIDTH - image.width) // 2, (HEIGHT - image.height) // 2), image)
    return png(background)


def _wired_endpoint(robot):
    # The SDK network module uses Linux-only interfaces. Keep it lazy so
    # local drawing tools can still import the renderer on other platforms.
    if __package__:
        from .sdk_network import wired_endpoint
    else:
        from sdk_network import wired_endpoint
    return wired_endpoint(robot)


class TemporaryImages:
    """Serve only generated PNGs, under unguessable URLs, with bounded memory."""

    def __init__(self, config):
        self.host = config.get("image_host")
        self.port = config.get("image_port", 15849)
        self.images = OrderedDict()
        self.lock = threading.Lock()
        self.server = None
        self.thread = None
        self.closed = False

    def publish(self, data):
        with self.lock:
            if self.closed:
                raise RuntimeError("临时图片服务已关闭")
            if self.server is None:
                self._start()
            key = f"/{uuid.uuid4().hex}.png"
            self.images[key] = data
            while len(self.images) > 16:
                self.images.popitem(last=False)
            return f"http://{self.server.server_address[0]}:{self.server.server_port}{key}"

    def _start(self):
        port_env = os.environ.get("Q1_SCREEN_IMAGE_PORT")
        if port_env:
            if not port_env.isascii() or not port_env.isdecimal():
                raise ValueError("Q1_SCREEN_IMAGE_PORT 必须是 0 至 65535 的整数")
            port = integer(int(port_env), 0, 65535, "Q1_SCREEN_IMAGE_PORT")
        else:
            port = integer(self.port, 0, 65535, "image_port")
        host_env = os.environ.get("Q1_SCREEN_IMAGE_HOST")
        host = host_env or self.host
        host_label = "Q1_SCREEN_IMAGE_HOST" if host_env else "image_host"
        auto_host = host is None or host == ""
        robot = os.environ.get("Q1_ROBOT_IP")
        endpoint = None
        if auto_host:
            if not robot:
                raise RuntimeError("请配置 Q1_ROBOT_IP、Q1_SCREEN_IMAGE_HOST 或 screen_media.image_host 以发布临时图片")
            try:
                endpoint = _wired_endpoint(robot)
            except (OSError, ValueError, RuntimeError) as exc:
                raise RuntimeError("无法自动确定图片地址，请配置 Q1_SCREEN_IMAGE_HOST 或 screen_media.image_host 为 Q1 可访问的本机 IPv4 地址") from exc
            host = endpoint[1] if endpoint else robot
        if not isinstance(host, str):
            raise ValueError(f"{host_label} 须为 Q1 可访问的本机 IPv4 地址")
        try:
            address = IPv4Address(host)
        except ValueError as exc:
            raise ValueError(f"{host_label} 须为 Q1 可访问的本机 IPv4 地址") from exc
        if address.is_unspecified:
            raise ValueError(f"{host_label} 须为 Q1 可访问的本机 IPv4 地址")
        if address.is_loopback and robot:
            # A loopback URL only works for firmware on this host. The SDK
            # reports an external endpoint when the driver runs beside the Q1.
            if not auto_host:
                try:
                    endpoint = _wired_endpoint(robot)
                except (OSError, ValueError, RuntimeError) as exc:
                    raise RuntimeError(f"无法确认 Q1 是否与驱动同机，请将 {host_label} 设为 Q1 可访问的本机 IPv4 地址") from exc
            if endpoint is not None:
                raise ValueError(f"外接 Q1 无法访问回环地址，请使用 Q1 可访问的本机 IPv4 地址作为 {host_label}")
        images = self

        class Handler(BaseHTTPRequestHandler):
            def setup(self):
                self.request.settimeout(5)
                super().setup()

            def do_GET(self):
                self.send_image(True)

            def do_HEAD(self):
                self.send_image(False)

            def send_image(self, body):
                with images.lock:
                    data = images.images.get(self.path)
                if data is None:
                    self.send_error(404)
                    return
                self.send_response(200)
                self.send_header("Content-Type", "image/png")
                self.send_header("Content-Length", str(len(data)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                if body:
                    self.wfile.write(data)

            def log_message(self, *_):
                pass

        server = ThreadingHTTPServer((str(address), port), Handler)
        try:
            thread = threading.Thread(target=server.serve_forever, daemon=True)
            thread.start()
        except Exception:
            server.server_close()
            raise
        self.server, self.thread = server, thread

    def stop(self):
        with self.lock:
            self.closed = True
            self.images.clear()
            server, thread = self.server, self.thread
            self.server = self.thread = None
        if server is not None:
            server.shutdown()
            server.server_close()
            thread.join()


class ScreenAction(str):
    """Only the first MCP reply carries this mark. Status queries use plain strings."""

    response_mark = "q1_screen_submission"

    def __new__(cls, value, future):
        token = super().__new__(cls, value)
        token.future = future
        return token


class ScreenMediaCard:
    """Prepare the media under the same screen lock as manual and speaking effects."""

    PREFIX = "screen_media"

    @classmethod
    def from_config(cls, domain, config):
        return cls(ScreenPlayer(domain, config), config)

    def __init__(self, screen, config):
        config = {} if config is None else config
        self.screen = screen
        self.images = TemporaryImages(config)
        self.font_path = config.get("font_path", FONT_PATH)
        mode = os.environ.get("Q1_SCREEN_MODE") or config.get("mode", "image")
        self.mode = mode if mode in ("image", "mp4") else None
        self.mode_error = None if self.mode else "Q1_SCREEN_MODE 或 screen_media.mode 须为 image 或 mp4（小写，无空格）"
        self.transfer = ScreenTransfer() if self.mode == "mp4" else None
        self._history = {}
        self._completed = deque()
        self._state = threading.Condition()
        self._closing = threading.Event()
        self._inflight = set()

    def get_tool(self):
        from common.vendor_runtime import action_schema, tool

        actions = {
            "info": (["action_id", "submission_id"], "查询屏幕和联动状态，或按返回的编号查询一次提交"),
            "show_image": (["path"], "显示 Q1 本机图片或允许来源的 HTTP(S) 图片"),
            "play_video": (["path", "loop_count"], "播放 Q1 本机 MP4"),
            "show_text": (["text", "font_size", "color", "background"], "渲染并显示文字"),
            "draw": (["drawing", "background"], "渲染并显示 JSON 图元"),
            "show_drawing": (["image_base64", "background"], "接收已绘制的 PNG/JPEG/WEBP/BMP 图片 Base64"),
            "reset": ([], "请求恢复平静表情"),
            "ui": ([], "打开临时手绘工作台"),
            "start": ([], "画布启动时启用已配置的状态联动"),
            "stop": ([], "画布停止时关闭状态联动，保留手动显示内容"),
        }
        if self.mode_error:
            image_path = self.mode_error
        else:
            image_path = (f"MP4 模式仅支持 {PLAYER_DIR}/ 下的普通图片，不含子目录"
                          if self.transfer else "原生图片模式支持任意目录下固件可读的 JPG、PNG、WEBP、BMP 绝对路径")
            image_path += "，也可使用允许来源的 HTTP(S) 图片 URL"
        schema = action_schema(actions, {
            "action_id": {"type": "string", "description": "ACP 动作编号，与 submission_id 二选一"},
            "submission_id": {"type": "string", "description": "画板轮询编号，与 action_id 二选一"},
            "_screen_poll": {"type": "boolean", "default": False,
                             "description": "工作台轮询专用。设为 true 时慢请求返回 submission_id，不发送 ACP 完成通知。"},
            "path": {"type": "string", "description": f"视频使用 Q1 本机任意目录下可读的 MP4 绝对路径。{image_path}。"},
            "loop_count": {"type": "integer", "minimum": 0, "maximum": 2147483647, "default": 1,
                           "description": "循环次数，0 为无限循环"},
            "text": {"type": "string", "description": "1 至 500 字符的待显示文字，支持换行"},
            "font_size": {"type": "integer", "minimum": 8, "maximum": 160, "default": 48,
                          "description": "文字像素字号"},
            "color": {"type": "string", "default": "#ffffff", "description": "文字颜色名或 #RRGGBB"},
            "background": {"type": "string", "default": "#000000", "description": "背景颜色名或 #RRGGBB"},
            "drawing": {"type": "string", "description": (
                'JSON 图元数组字符串，800×480 像素，左上角 [0,0]，最大 [799,479]。'
                'line / arrow 使用 points:[[x1,y1],[x2,y2]]；polyline 使用 2 至 1000 个坐标；'
                'rectangle 使用 start:[x1,y1],end:[x2,y2]；circle 使用 center:[x,y],radius:半径；'
                'text 使用 position:[x,y],text:文字,font_size:字号。每项含 type，'
                '可选 color（颜色名或 #RRGGBB）、width（1 至 40），矩形和圆还可选 fill。'
                '例如 [{"type":"arrow","points":[[80,240],[650,240]],"color":"#ffcc00","width":8}]。'
                '最多 200 个图元，[] 表示清空为背景色。')},
            "image_base64": {"type": "string", "description": "图片原始 Base64（不含 data: 前缀，解码后不超过 2 MiB）"},
        })
        # ACP finishes when PlayEmotion answers, never on an assumed playback timer.
        schema["x-completion"] = {"actions": list(PREPARED_ACTIONS), "timeout": SUBMISSION_SECONDS + ACP_GRACE,
                                  "grace": ACP_GRACE}
        if self.transfer:
            schema["properties"]["duration_sec"] = {
                "type": "integer", "minimum": 1, "maximum": 10, "default": 5,
                "description": "生成的视频时长（秒），只播放一次"}
            schema["properties"]["animate"] = {
                "type": "boolean", "default": False, "description": "按绘制顺序逐笔播放图元"}
            for name in PREPARED_ACTIONS:
                schema["x-action-params"][name]["params"].append("duration_sec")
            schema["x-action-params"]["draw"]["params"].append("animate")
        # Core requires info and stop in the page's allowlist. Only the project
        # starts effects. Keep lifecycle calls out of the actuator's LLM tools
        # (x-action-params). The canvas also filters system actions from its menu.
        schema["x-workbench"] = {"protocol": PROTOCOL, "kind": "screen-drawing",
                                 "title": "Q1 临时画板", "entry": "ui",
                                 "actions": ["info", "draw", "show_drawing", "reset", "stop"]}
        for internal in ("ui", "start", "stop"):
            schema["x-action-params"].pop(internal)
        for action, key in (("show_image", "path"), ("play_video", "path"), ("show_text", "text"),
                            ("draw", "drawing"), ("show_drawing", "image_base64")):
            schema["x-action-params"][action]["required"] = [key]
        schema["x-action-params"]["info"]["readOnly"] = True
        description = "Q1 屏幕图片、视频、文字、绘图及恢复表情。回执仅确认请求受理。"
        if self.screen.speech_effect is not None:
            # Core calls hooks on the raw MCP tool. Keep effect out of the
            # x-action-params menu and the workbench's callable actions.
            hooks = list(self.screen.speech_effect.hooks)
            schema["properties"]["action"]["enum"].append("effect")
            schema["properties"]["hook_id"] = {"type": "string", "enum": hooks}
            schema["if"] = {"properties": {"action": {"const": "effect"}}}
            schema["then"] = {"required": ["hook_id"]}
            schema["x-hooks"] = {hook: {"action": "effect", "params": {"hook_id": hook}}
                                 for hook in hooks}
            schema["x-stop"] = {"pending_states": ["stopping"], "pending_flags": {"speech_stop_pending": True},
                                "failed_states": ["unknown", "rejected"]}
            description += "画布启动后按对话状态联动表情。"
        return tool(self.PREFIX, "actuator", description, schema)

    def _sftp_config_error(self):
        try:
            self.transfer.validate_config()
        except (ValueError, RuntimeError) as exc:
            return str(exc)
        return None

    def start(self):
        # The shared player can still play expressions and robot-local videos.
        if self.mode == "image":
            print("[screen_media] mode=image，Q1 探索版 v1.0.0.4 实测拒绝原生图片请求，"
                  "请设置 Q1_SCREEN_MODE=mp4 并配置 SFTP", flush=True)
        elif self.mode == "mp4":
            print("[screen_media] mode=mp4", flush=True)
        error = self._sftp_config_error() if self.transfer else self.mode_error
        if error:
            print(f"[screen_media] {error}", flush=True)
        self.screen.start()

    def stop(self):
        # Only bundle shutdown closes submissions. A canvas stop just ends hooks.
        with self._state:
            if self._closing.is_set():
                return
            self._closing.set()
        deadline = time.monotonic() + SHUTDOWN_GRACE
        if self.transfer:
            self.transfer.stop()
        self.screen.stop()
        self.images.stop()
        with self._state:
            remaining = max(0, deadline - time.monotonic())
            if not self._state.wait_for(lambda: not self._inflight, timeout=remaining):
                print(f"[screen_media] shutdown with {len(self._inflight)} unfinished submissions", flush=True)

    def _check_open(self):
        if self._closing.is_set() or self.screen.closed.is_set():
            raise RuntimeError("屏幕驱动已关闭，未发送播放请求")

    def _finished(self, future):
        with self._state:
            self._inflight.discard(future)
            if not self._inflight:
                self._state.notify_all()

    def _prepare(self, action, args):
        self._check_open()
        deadline = time.monotonic() + 10
        if self.mode_error:
            raise ValueError(self.mode_error)
        seconds = integer(args.get("duration_sec", 5), 1, 10, "duration_sec") if self.transfer else None
        frames = None
        if action == "show_text":
            data = render_text(args, self.font_path)
        elif action == "draw":
            animate = args.get("animate", False) if self.transfer else False
            if not isinstance(animate, bool):
                raise ValueError("animate 必须是布尔值")
            if animate and self.transfer:
                frames = drawing_frames(args, self.font_path, seconds)
                data = None
            else:
                data = render_drawing(args, self.font_path)
        elif action == "show_image":
            path = args.get("path")
            if not isinstance(path, str) or not 1 <= len(path) <= 4096:
                raise ValueError("请输入有效的图片路径")
            if path.startswith("/") and not path.startswith("//"):
                if not self.transfer:
                    return args  # The native player can read a Q1-local file directly.
                raw = self.transfer.read_picture(path, MAX_IMAGE_BYTES, deadline)
            else:
                # Keep redirects and origin checks under driver control in both modes.
                raw = fetch_picture(path, MAX_IMAGE_BYTES, deadline)
            data = render_image_bytes(raw, args)
        else:
            data = render_image(args)
        self._check_open()
        if not self.transfer:
            return {"path": self.images.publish(data)}
        clip = encode_mp4(data, seconds, frames=frames, deadline=deadline)
        self._check_open()
        remote = self.transfer.publish(clip, deadline)
        if time.monotonic() >= deadline:
            raise RuntimeError("屏幕视频准备超时，未发送播放请求")
        return {"path": remote, "loop_count": 1}

    @staticmethod
    def _pending(field, token, action):
        return {"state": "pending", field: token, "requested_action": action, "busy": True,
                "expected_duration_s": SUBMISSION_SECONDS,
                "accepted": None, "request_sent": None, "playback_completed": None,
                "message": f"正在处理屏幕请求，请用 {field} 查询结果，勿重复提交"}

    def _remember(self, key, action, future):
        # Only completed receipts count toward the limit, in completion order.
        def completed(_):
            with self._state:
                self._completed.append(key)
                if len(self._completed) > HISTORY_SIZE:
                    del self._history[self._completed.popleft()]

        with self._state:
            self._history[key] = (action, future)
        future.add_done_callback(completed)

    def _status(self, field, token):
        with self._state:
            entry = self._history.get((field, token)) if isinstance(token, str) else None
        if entry is None:
            raise ValueError("提交编号不存在或已过期")
        action, future = entry
        if not future.done():
            return self._pending(field, str(token), action)
        return {**future.result(), field: str(token)}

    def response_sent(self, token):
        """Register the ACP callback only after the runtime writes the initial reply."""
        if not isinstance(token, ScreenAction):
            return
        with self._state:
            future, token.future = token.future, None
        if future is None:
            return

        # done() becomes true before callbacks run. Drain through the ACP
        # notification even if it runs on the thread writing the MCP reply.
        def notify(done):
            try:
                from common.snapshot_archive import acp_notify

                result = done.result()
                status = "completed" if result.get("accepted") is True else "error"
                acp_notify(str(token), status, result, self.PREFIX, verify_ack=True)
            finally:
                self._finished(done)

        future.add_done_callback(notify)

    def _submit_media(self, action, args):
        if not isinstance(args.get("_screen_poll", False), bool):
            raise ValueError("_screen_poll 必须是布尔值")
        future = Future()

        def submit():
            # The existing nonblocking screen lock covers preparation and the
            # single vendor request. A competing action returns busy, never queues.
            try:
                result = self.screen.submit("play_video" if self.transfer else "show_image", {}, self.PREFIX,
                                            requested_action=action, prepare=lambda: self._prepare(action, args))
            except Image.DecompressionBombError as exc:
                result = {"state": "error", "accepted": False, "request_sent": False,
                          "playback_completed": None, "message": str(exc)}
            except Exception as exc:
                print(f"[screen_media] submission failed: {type(exc).__name__}", flush=True)
                result = {"state": "unknown", "accepted": None, "request_sent": None,
                          "playback_completed": None, "message": "屏幕请求异常，结果未知，请勿重复提交"}
            future.set_result({**result, "requested_action": action})

        with self._state:
            self._check_open()
            threading.Thread(target=submit, name="q1-screen-submit", daemon=True).start()
            self._inflight.add(future)
        try:
            result = future.result(timeout=SYNC_WAIT)
        except FutureTimeout:
            # Core registers a pending ACP action by the JSON key, even when its
            # value is a plain string. Only advertise action_id with a callback.
            poll = "_tool_name" not in args or args.get("_screen_poll") is True
            field = "submission_id" if poll else "action_id"
            token = "q1_screen_" + uuid.uuid4().hex
            self._remember((field, token), action, future)
            if poll:
                future.add_done_callback(self._finished)
            else:
                token = ScreenAction(token, future)
            return self._pending(field, token, action)
        self._finished(future)
        return result

    def dispatch(self, action, args):
        try:
            if action in ("start", "stop", "effect"):
                return self.screen.dispatch(action, args)
            if action == "ui":
                if self.mode_error:
                    # Core expects a workbench page even when the entry action fails.
                    # Use the fixed diagnostic, never the raw deployment value.
                    return {"protocol": PROTOCOL, "html": f'<p role="alert">{self.mode_error}</p>',
                            "state": "error", "message": self.mode_error, "request_sent": False}
                html = Path(__file__).with_name("screen_media.html").read_text(encoding="utf-8")
                return {"protocol": PROTOCOL, "html": html.replace("__Q1_SCREEN_MODE__", self.mode)}
            if action == "info":
                ids = [key for key in ("action_id", "submission_id") if args.get(key) not in (None, "")]
                if len(ids) > 1:
                    raise ValueError("请只提供一个查询编号")
                if ids:
                    return self._status(ids[0], args[ids[0]])
                result = self.screen.submit(action, args, self.PREFIX)
                result = {**result, "mode": self.mode, "mode_config_error": self.mode_error}
                if self.transfer:
                    result["sftp_config_error"] = self._sftp_config_error()
                return result
            if action in ("play_video", "reset"):
                return self.screen.submit(action, args, self.PREFIX)
            if action in PREPARED_ACTIONS:
                return self._submit_media(action, args)
            return None
        except (ValueError, OSError, RuntimeError, Image.DecompressionBombError) as exc:
            return {"state": "error", "accepted": False, "request_sent": False,
                    "playback_completed": None, "message": str(exc)}
