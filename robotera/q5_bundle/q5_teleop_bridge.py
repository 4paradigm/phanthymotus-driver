#!/usr/bin/env python3
"""把 PICO 遥操命令转发给 Q5 teleop_control（跨 domain 的控制侧 bridge）。

Q5 本体在 Domain 211（CycloneDDS），PICO driver 在共享层 Domain 42（Fast DDS）。
本进程与 q5_bus_bridge 一样运行在 Domain 42，订阅 PICO 发布的 /teleop/command
（std_msgs/String，data 为 JSON），把输入帧通过本地 MCP 转发给 teleop_control：
operation 动作映射到 start/calibrate/stop，input 帧映射到 calibrate/submit_frame。

安全边界：
- 所有消息先过 common.teleop_contract 的版本/来源/序列号/新鲜度/单位四元数校验，
  再决定是否转发，杜绝任意 Domain-42 发布者冒充 PICO 或重放旧数据；
- clock_id 取本机内核 boot_id，与 G1 一致，要求 PICO driver 与本 driver 同主机部署；
- 模式真相源只有卡片 config：启动时通过 MCP info 同步卡片 mode，bridge 不自行决定；
  若显式 Q5_TELEOP_MODE 与卡片不一致则拒绝启动。live 下 input 帧只缓存，绝不自动
  start 或触发厂商准备，必须等显式 operation(begin/calibrate)；
- 观测时间戳用 PICO driver 记录的 received_monotonic_ns 换算 wall 时间，DDS 排队
  延迟不会让旧帧变新鲜；诊断 info 在后台线程拉取，不阻塞输入回调；
- 进程不直接访问 Q5 SDK 或控制话题，只通过 MCP 调用 teleop_control 这一张卡，
  白名单写死。核心转发逻辑不依赖 rclpy，可在无 ROS 环境用 mock MCP 单测。
"""
from __future__ import annotations

from collections import deque
import json
import os
import threading
import time
import urllib.error
import urllib.request
from pathlib import Path

from common.logsafe import install as _install_logsafe
from common.teleop_contract import (
    MAX_OPERATION_AGE_NS,
    canonical_instance,
    validate_input,
    validate_operation,
)
from fastdds_transport import configure_fastdds_transport
from source_auth import SourceAuthenticator

CARD = "teleop_control"
DEFAULT_DRIVER_URL = "http://127.0.0.1:15793/mcp"
DEFAULT_COMMAND_TOPIC = "/teleop/command"
DEFAULT_STATE_TOPIC = "/teleop/state"
DEFAULT_FEEDBACK_HZ = 10.0
DEFAULT_TIMEOUT_SECONDS = 1.0
MAX_WIRE_BYTES = 65536
WARN_THROTTLE_SECONDS = 2.0
CAPTURE_WALL_FIELD = "capture_wall_ms"
# 已处理 operation 的 request_id 去重缓存上限；超出后按插入序淘汰最旧，
# 避免长跑 bridge 因唯一 request_id 无限增长而吃内存。
MAX_HANDLED_REQUESTS = 256


def _reject_duplicate_key(pairs):
    decoded = {}
    for key, value in pairs:
        if key in decoded:
            raise ValueError("duplicate_key:" + key)
        decoded[key] = value
    return decoded


_SAFE_CHARS = set(
    "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_ ")
MAX_REASON_LEN = 80


def _sanitize_reason(exc) -> str:
    """把远程输入派生的错误转成 ASCII 清洗的稳定码，不逐字记录攻击者内容。"""
    code = str(exc).split(":", 1)[0]  # 丢弃冒号后攻击者控制的字段
    cleaned = "".join(c if c in _SAFE_CHARS else "?" for c in code)
    return cleaned[:MAX_REASON_LEN] or "rejected"


def _host_boot_id():
    try:
        return Path("/proc/sys/kernel/random/boot_id").read_text().strip()
    except OSError:
        return None


DEFAULT_CONFIG_PATH = "/work/config.yaml"


def _allowed_from_dict(cfg):
    """从已解析的 config 提取 plugins.teleop_control.allowed_device_id。"""
    if not isinstance(cfg, dict):
        return None
    plugin = (cfg.get("plugins") or {}).get("teleop_control")
    if not isinstance(plugin, dict):
        return None
    value = plugin.get("allowed_device_id")
    return value.strip() if isinstance(value, str) and value.strip() else None


def resolve_allowed_device_id(*, config_path=None, env=None):
    """配对设备 id：环境变量优先，其次 config.yaml；都没有则 None（fail-closed）。"""
    env = os.environ if env is None else env
    explicit = env.get("Q5_TELEOP_ALLOWED_DEVICE_ID")
    if isinstance(explicit, str) and explicit.strip():
        return explicit.strip()
    path = config_path or env.get("Q5_CONFIG_PATH", DEFAULT_CONFIG_PATH)
    try:
        import yaml  # 运行镜像内置 python3-yaml
    except ImportError:
        return None
    try:
        with open(path, "r", encoding="utf-8") as handle:
            return _allowed_from_dict(yaml.safe_load(handle))
    except (OSError, yaml.YAMLError):
        return None


def _positive_float(name, default):
    try:
        value = float(os.environ.get(name, default))
    except ValueError:
        value = default
    return value if value > 0 else default


def _configured_pairing(allowed_device_id, pairing_secret):
    return bool(
        (isinstance(allowed_device_id, str) and allowed_device_id.strip())
        or (isinstance(pairing_secret, str) and pairing_secret.strip()))


def build_source_authenticator(*, resolved_mode, allowed_device_id,
                               pairing_secret):
    """按同步后的模式与配置构造来源准入器。

    - 与 G1 默认一致：PICO 输入不做 HMAC，未配置白名单/密钥时不挂准入；
    - 显式配置时仍做纵深校验：白名单总生效，配置密钥时再校验签名。
    """
    if not _configured_pairing(allowed_device_id, pairing_secret):
        return None
    return SourceAuthenticator(
        allowed_device_id=allowed_device_id,
        pairing_secret=pairing_secret,
        require_signature=bool(
            isinstance(pairing_secret, str) and pairing_secret.strip()))


def _wait_for_mcp_sync(forwarder, *, timeout_s=30.0, poll_s=0.5):
    """并发启动时等待 MCP server 就绪后再同步模式。

    仅对连接类错误（未监听/拒绝连接）退避重试；应用层、配置类错误立即抛出，
    不拖延启动。吸收 bridge 与 main.py 同时启动的竞态窗口。
    """
    deadline = time.monotonic() + timeout_s
    while True:
        try:
            return forwarder.sync_mode()
        except (urllib.error.URLError, OSError):
            if time.monotonic() >= deadline:
                raise
            time.sleep(poll_s)


class McpClient:
    """只走 tools/call 的最小 JSON-RPC 客户端，目标卡由调用方白名单约束。"""

    def __init__(self, url, timeout_seconds=DEFAULT_TIMEOUT_SECONDS):
        self._url = url
        self._timeout_seconds = timeout_seconds
        self._request_id = 0

    def call_tool(self, name, arguments):
        self._request_id += 1
        payload = json.dumps({
            "jsonrpc": "2.0", "id": self._request_id,
            "method": "tools/call",
            "params": {"name": name, "arguments": arguments},
        }).encode("utf-8")
        request = urllib.request.Request(
            self._url, data=payload,
            headers={"Content-Type": "application/json", "Accept": "application/json"},
            method="POST",
        )
        with urllib.request.urlopen(request, timeout=self._timeout_seconds) as response:
            envelope = json.loads(response.read().decode("utf-8"))
        if not isinstance(envelope, dict):
            raise ValueError("MCP response is not an object")
        if "error" in envelope:
            raise RuntimeError(f"MCP error: {envelope['error']}")
        result = envelope.get("result")
        content = result.get("content") if isinstance(result, dict) else None
        if not isinstance(content, list) or not content:
            raise ValueError("MCP response has no content")
        text = content[0].get("text") if isinstance(content[0], dict) else None
        if not isinstance(text, str):
            raise ValueError("MCP content is not text")
        return json.loads(text)


class LatestCommandBuffer:
    """Coalesce input frames while preserving lifecycle operations.

    The DDS callback must not block on MCP: at 70+ Hz with a 1 s MCP timeout the
    callback queue grows without bound and every delivered frame is stale by the
    time it is forwarded. Input frames only need the newest observation, so a
    single slot is enough; operations (begin/calibrate/finish) are rare and must
    stay in order, so they get a separate FIFO.
    """

    def __init__(self):
        self._condition = threading.Condition()
        self._operations = deque()
        self._latest = None
        self._stopped = False
        self._coalesced = 0

    @property
    def coalesced(self):
        with self._condition:
            return self._coalesced

    def put(self, value):
        with self._condition:
            if value.get("kind") == "operation":
                self._operations.append(value)
            else:
                if self._latest is not None:
                    self._coalesced += 1
                self._latest = value
            self._condition.notify()

    def get(self):
        with self._condition:
            while (not self._stopped and not self._operations
                   and self._latest is None):
                self._condition.wait(0.5)
            if self._stopped:
                return None
            if self._operations:
                return self._operations.popleft()
            value, self._latest = self._latest, None
            return value

    def stop(self):
        with self._condition:
            self._stopped = True
            self._condition.notify_all()


class InfoPoller(threading.Thread):
    """后台线程定期拉 info，缓存结果，避免在 spin 线程同步阻塞输入回调。"""

    def __init__(self, mcp, interval_seconds):
        super().__init__(name="q5-teleop-info", daemon=True)
        self._mcp = mcp
        self._interval = interval_seconds
        self._stop = threading.Event()
        self._latest = None
        self._lock = threading.Lock()

    def run(self):
        while not self._stop.wait(self._interval):
            try:
                value = self._mcp.call_tool(CARD, {"action": "info"})
            except (ValueError, RuntimeError, OSError, urllib.error.URLError) as exc:
                value = {"error": str(exc)}
            with self._lock:
                self._latest = value

    def latest(self):
        with self._lock:
            return self._latest

    def stop(self):
        self._stop.set()


class TeleopForwarder:
    """PICO 消息到 teleop_control 动作的状态机，与 ROS 解耦便于单测。"""

    def __init__(self, mcp, *, explicit_mode=None, clock_id=None,
                 clock=time.monotonic_ns, source_auth=None):
        self._mcp = mcp
        self._explicit_mode = explicit_mode
        self._mode = explicit_mode if explicit_mode in ("shadow", "live") else "shadow"
        self._auto_calibrate = self._mode == "shadow"
        self.clock = clock
        self.clock_id = clock_id or _host_boot_id()
        if not self.clock_id:
            raise ValueError("clock_id_unavailable")
        self._source_auth = source_auth
        self.started = False
        self.calibrated = False
        self._calibrating = False
        self._pending_frame = None
        self.inputs = 0
        self.operations = 0
        self.rejected = 0
        self._instance_id = None
        self._input_identity = None
        self._input_sequence = -1
        self._handled_requests = {}

    def set_source_auth(self, authenticator):
        """模式同步后再挂载准入器（准入策略依赖解析出的 live/shadow）。"""
        self._source_auth = authenticator

    def sync_mode(self):
        """以卡片 config 的 mode 为唯一真相源，显式覆盖值不一致则拒绝。"""
        info = self._mcp.call_tool(CARD, {"action": "info"})
        card_mode = info.get("mode")
        if card_mode not in ("shadow", "live"):
            raise ValueError("card_mode_unavailable")
        if self._explicit_mode and self._explicit_mode != card_mode:
            raise ValueError("mode_mismatch")
        self._mode = card_mode
        self._auto_calibrate = card_mode == "shadow"
        return card_mode

    @staticmethod
    def _identity(frame):
        return frame["device_id"], frame["connection_epoch"], frame["space_epoch"]

    def _bind_instance(self, value):
        instance_id = canonical_instance(value["instance_id"])
        if self._instance_id is None:
            self._instance_id = instance_id
        elif instance_id != self._instance_id:
            raise ValueError("input_binding_mismatch")
        return self._instance_id

    def _check_source(self, frame):
        # 配对源白名单 + HMAC 认证；未配置 authenticator 时（单测）跳过
        if self._source_auth is not None:
            self._source_auth.admit(frame)

    def _admit(self, value):
        """契约校验 + 来源代次/序列号检查，返回 (admitted, duplicate)。"""
        kind = value.get("kind")
        if kind == "input":
            frame = validate_input(
                value,
                clock_id=self.clock_id,
                now_ns=self.clock(),
                instance_id=self._instance_id,
            )
            # 先认证：未配对/未签名帧被拒时不得绑定实例或推进代次/序列号。
            self._check_source(frame)
            self._bind_instance(frame)
            identity = self._identity(frame)
            old = self._input_identity
            if old and identity[0] == old[0] and (
                    identity[1] < old[1] or identity[2] < old[2]):
                raise ValueError("old_input_generation")
            duplicate = identity == old and frame["sequence"] <= self._input_sequence
            if not duplicate:
                # 只有真正被接受的新帧才能推进水位；乱序/重复帧不能把
                # highest accepted sequence 降回去，否则重放较早的 N 会被
                # 当成新帧再次转发。
                self._input_identity = identity
                self._input_sequence = frame["sequence"]
            return frame, duplicate
        if kind == "operation":
            candidate = canonical_instance(value["instance_id"])
            if self._instance_id is not None and candidate != self._instance_id:
                raise ValueError("input_binding_mismatch")
            operation = validate_operation(
                value,
                instance_id=candidate,
                clock_id=self.clock_id,
                now_ns=self.clock(),
            )
            # 先认证：未配对/未签名 operation 不得绑定实例或进入去重状态。
            self._check_source(operation)
            self._instance_id = candidate
            return operation, False
        raise ValueError("unsupported_kind")

    def _stamp(self, frame):
        """用 PICO driver 的 received_monotonic_ns 换算 wall 时间（同主机同源）。

        这是帧到达 PICO driver 的时间，比 bridge 的 DDS 到达更早，DDS 排队不会
        让旧帧变新鲜。头显曝光到 driver 接收之间的小延迟不在此度量内。
        """
        stamped = dict(frame)
        mono_now = time.monotonic_ns()
        wall_now_ms = time.time() * 1000
        received = frame.get("received_monotonic_ns")
        if isinstance(received, (int, float)):
            stamped[CAPTURE_WALL_FIELD] = int(
                wall_now_ms - (mono_now - received) / 1e6)
        else:
            stamped[CAPTURE_WALL_FIELD] = int(wall_now_ms)
        return stamped

    def _call_card(self, action, frame=None):
        arguments = {"action": action}
        if frame is not None:
            arguments["frame"] = self._stamp(frame)
        return self._mcp.call_tool(CARD, arguments)

    def _admit_calibration_result(self, result):
        """归并卡片校准响应。

        live 校准是后台长动作：返回 preparing 时既不判成功也不判失败，
        就绪/失败靠 info 轮询回写；只有 state=calibrated 才置就绪，避免
        桥接侧超时把进行中的准备误判为 rejected。
        """
        if not isinstance(result, dict) or not result.get("ok"):
            self.calibrated = False
            self._calibrating = False
            # 卡片当前没有会话时，本地 started 也必须回退，否则下一帧仍会
            # 直接 submit，永远收不到 NOT_STARTED 之外的恢复机会。
            if isinstance(result, dict) and result.get("code") == "NOT_STARTED":
                self.started = False
            return
        state = result.get("state")
        if state == "calibrated":
            self.calibrated = True
            self._calibrating = False
        elif state == "preparing":
            self._calibrating = True
            self.calibrated = False
        elif state in ("waiting_calibration",
                       "waiting_baseline_confirmation"):
            self.calibrated = False
            self._calibrating = False
        else:
            # 兼容未返回 state 的旧响应：ok 即视为就绪。
            self.calibrated = True
            self._calibrating = False

    def sync_from_info(self, info):
        """把后台轮询到的卡片 info 回写会话状态（异步校准就绪/失败）。"""
        if not isinstance(info, dict) or info.get("error"):
            return
        if info.get("calibrated") is True:
            self.calibrated = True
            self._calibrating = False
        elif info.get("calibration_state") == "failed":
            self.calibrated = False
            self._calibrating = False

    def _admit_submit_result(self, result):
        """卡片拒绝会话/校准状态时回退本地标志，下一帧重新 start/calibrate。

        卡片可能被画布或 teaching 卡 stop/start 过，而 bridge 的 started /
        calibrated 是本地缓存；只靠 info 轮询会有一拍延迟，且旧版轮询只升不降。
        这里以卡片对当前帧的直接应答为准，收到 NOT_STARTED / NOT_CALIBRATED
        就清掉对应标志，让自动状态机重新建立会话。
        """
        if not isinstance(result, dict) or result.get("ok"):
            return
        code = result.get("code")
        if code == "NOT_STARTED":
            self.started = False
            self.calibrated = False
            self._calibrating = False
        elif code == "NOT_CALIBRATED":
            self.calibrated = False
            self._calibrating = False

    def handle_operation(self, value):
        self.operations += 1
        action = value.get("action")
        request_id = value.get("request_id")
        if request_id:
            cached = self._cached_result(request_id)
            if cached is not None:
                # 重复 DDS 投递不重跑 lifecycle 动作
                return cached
        if action == "begin":
            result = self._call_card("start")
            if result.get("ok"):
                self.started = True
                self.calibrated = False
                self._calibrating = False
        elif action == "calibrate":
            # 必须先 begin 建立会话，且校准基于已缓存的真实输入帧
            if not self.started:
                raise ValueError("calibrate_before_begin_rejected")
            if self._pending_frame is None:
                raise ValueError("no_pending_input_for_calibration")
            # calibrate 不再是卡片的 MCP 动作；用内部 submit_frame 触发校准。
            result = self._call_card("submit_frame", self._pending_frame)
            self._admit_calibration_result(result)
            self._admit_submit_result(result)
        elif action in ("finish", "stop"):
            result = self._call_card("stop")
            self.started = False
            self.calibrated = False
            self._calibrating = False
            self._pending_frame = None
        else:
            result = {"ignored_operation": action}
        if request_id:
            self._remember_request(request_id, result, value)
        return result

    def _cached_result(self, request_id):
        entry = self._handled_requests.get(request_id)
        if entry is None:
            return None
        result, expires = entry
        if self.clock() >= expires:
            self._handled_requests.pop(request_id, None)
            return None
        return result

    def _remember_request(self, request_id, result, value):
        now = self.clock()
        expiry = value.get("expires_monotonic_ns")
        if (type(expiry) is not int or isinstance(expiry, bool)
                or expiry <= now):
            expiry = now + MAX_OPERATION_AGE_NS
        self._handled_requests[request_id] = (result, expiry)
        # 先清已过期项，再按插入序淘汰最旧，把缓存大小压住上限。
        for old_id in list(self._handled_requests):
            if self.clock() >= self._handled_requests[old_id][1]:
                self._handled_requests.pop(old_id, None)
        while len(self._handled_requests) > MAX_HANDLED_REQUESTS:
            self._handled_requests.pop(next(iter(self._handled_requests)), None)

    def handle_input(self, value):
        self.inputs += 1
        stamped = self._stamp(value)
        self._pending_frame = stamped
        if not self.started:
            if self._mode == "live":
                # live：只缓存，等显式 begin，不自动建立会话。
                return {"waiting_begin": True}
            result = self._call_card("start")
            if not result.get("ok"):
                return result
            self.started = True
        if not self.calibrated:
            if self._mode == "live":
                # G1 的 X+A 基准在卡片内完成；live 也必须把帧送到卡片，
                # 否则按钮永远到不了状态机。未校准阶段只做 preview/等待按键。
                result = self._call_card("submit_frame", stamped)
                self._admit_calibration_result(result)
                self._admit_submit_result(result)
                return result
            if self._auto_calibrate:
                if self._calibrating:
                    return {"waiting_calibration": True}
                # calibrate 不是公开动作；submit_frame 在未校准时内部完成一次
                # 校准，后续帧继续走正常解算。
                result = self._call_card("submit_frame", stamped)
                self._admit_calibration_result(result)
                self._admit_submit_result(result)
                return result
            return {"waiting_calibration": True}
        result = self._call_card("submit_frame", stamped)
        self._admit_submit_result(result)
        return result

    def handle_message(self, value):
        if not isinstance(value, dict):
            raise ValueError("invalid_message")
        admitted, duplicate = self._admit(value)
        if value.get("kind") == "operation":
            return self.handle_operation(admitted)
        if duplicate:
            return {"ignored": "duplicate_sequence"}
        return self.handle_input(admitted)


def main() -> None:
    _install_logsafe()
    fastdds_profile = configure_fastdds_transport()
    try:
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
        from std_msgs.msg import String
    except ImportError as exc:
        raise SystemExit(f"[q5-teleop] ROS 2 String support is required: {exc}")

    driver_url = os.environ.get("Q5_DRIVER_URL", DEFAULT_DRIVER_URL)
    command_topic = os.environ.get("Q5_TELEOP_COMMAND_TOPIC", DEFAULT_COMMAND_TOPIC)
    state_topic = os.environ.get("Q5_TELEOP_STATE_TOPIC", DEFAULT_STATE_TOPIC)
    feedback_hz = _positive_float("Q5_TELEOP_FEEDBACK_HZ", DEFAULT_FEEDBACK_HZ)
    explicit_mode = os.environ.get("Q5_TELEOP_MODE")
    if explicit_mode is not None:
        explicit_mode = explicit_mode.strip().lower()

    # 配对源准入：白名单 + （live）HMAC 签名；设备 id 从 config.yaml 读取、
    # 环境变量可覆盖，密钥经环境注入、不走 DDS。
    # 准入策略依赖解析出的 live/shadow，因此先同步模式，再构造并挂载准入器。
    allowed_device_id = resolve_allowed_device_id()
    pairing_secret = os.environ.get("Q5_TELEOP_PAIRING_SECRET")

    rclpy.init()
    node = Node("q5_teleop_bridge")
    mcp_client = McpClient(driver_url)
    forwarder = TeleopForwarder(
        mcp_client, explicit_mode=explicit_mode, source_auth=None)
    # 以卡片 config 为唯一真相源同步模式；不一致直接退出，不进入运行态。
    # 启动竞态下等待 MCP server 就绪，连接类错误退避重试。
    resolved_mode = _wait_for_mcp_sync(forwarder)
    # live fail-closed 始终挂准入；shadow 缺省不挂，配置了白名单/密钥才校验。
    authenticator = build_source_authenticator(
        resolved_mode=resolved_mode,
        allowed_device_id=allowed_device_id,
        pairing_secret=pairing_secret)
    forwarder.set_source_auth(authenticator)
    state_publisher = node.create_publisher(String, state_topic, 16)

    poller = InfoPoller(mcp_client, 1.0 / feedback_hz)
    poller.start()

    qos = QoSProfile(
        reliability=ReliabilityPolicy.RELIABLE,
        history=HistoryPolicy.KEEP_LAST,
        depth=16,
    )

    def publish_bridge_state(last_result):
        message = String()
        message.data = json.dumps({
            "bridge": "q5_teleop_bridge",
            "mode": resolved_mode,
            "started": forwarder.started,
            "calibrated": forwarder.calibrated,
            "inputs": forwarder.inputs,
            "operations": forwarder.operations,
            "rejected": forwarder.rejected,
            "coalesced": commands.coalesced,
            "last_result": last_result,
        }, ensure_ascii=False)
        state_publisher.publish(message)

    last_warn_at = 0.0
    warn_lock = threading.Lock()
    commands = LatestCommandBuffer()

    def warn(reason):
        nonlocal last_warn_at
        now = time.monotonic()
        with warn_lock:
            if now - last_warn_at < WARN_THROTTLE_SECONDS:
                return
            # 只记录 ASCII 清洗的稳定码，远程输入无法注入日志。
            node.get_logger().warning(f"teleop forward rejected: {reason}")
            last_warn_at = now

    def on_command(message):
        raw = message.data
        if len(raw.encode("utf-8")) > MAX_WIRE_BYTES:
            forwarder.rejected += 1
            return
        try:
            value = json.loads(raw, object_pairs_hook=_reject_duplicate_key)
        except ValueError as exc:
            forwarder.rejected += 1
            warn(_sanitize_reason(exc))
            return
        # 回调只做解析和入队，绝不在 DDS 回调里同步等 MCP。
        commands.put(value)

    def run_commands():
        while True:
            value = commands.get()
            if value is None:
                return
            try:
                forwarder.sync_from_info(poller.latest())
                result = forwarder.handle_message(value)
            except (ValueError, RuntimeError, OSError, urllib.error.URLError) as exc:
                forwarder.rejected += 1
                reason = _sanitize_reason(exc)
                warn(reason)
                result = {"error": reason}
            publish_bridge_state(result)

    node.create_subscription(String, command_topic, on_command, qos)
    command_worker = threading.Thread(
        target=run_commands, name="q5-teleop-commands", daemon=True)
    command_worker.start()

    def feedback_tick():
        card_info = poller.latest()
        if card_info is None:
            return
        forwarder.sync_from_info(card_info)
        message = String()
        message.data = json.dumps(
            {"bridge_feedback": True, "card_info": card_info}, ensure_ascii=False)
        state_publisher.publish(message)

    node.create_timer(1.0 / feedback_hz, feedback_tick)
    print(
        f"[q5-teleop] {command_topic} -> MCP {driver_url} -> {CARD}; "
        f"mode={resolved_mode}; state {state_topic}, feedback {feedback_hz:g}Hz; "
        f"Fast DDS profile={fastdds_profile or 'deployment-default'}",
        flush=True,
    )
    try:
        rclpy.spin(node)
    finally:
        commands.stop()
        command_worker.join(timeout=2.0)
        poller.stop()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
