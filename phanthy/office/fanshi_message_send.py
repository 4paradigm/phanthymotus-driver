"""Robot-independent Fanshi+ group messaging in the Phanthy Office MCP driver."""
import base64
from collections import OrderedDict, deque
import copy
import json
import os
from pathlib import Path
import queue
import re
import ssl
import threading
import time
from typing import NamedTuple
from urllib.error import HTTPError, URLError
from urllib.parse import urlsplit
from urllib.request import Request, HTTPRedirectHandler, HTTPSHandler, build_opener
from uuid import uuid4

from fanshi_callback import Binding, group_message


# Base64 must be strictly below 1,000,000 bytes: 4 * ceil(n / 3).
MAX_IMAGE_BYTES = 749_997
INBOX_SIZE = 128


class _AcceptedSend(str):
    """The runtime returns this ID to response_sent after writing the queued reply."""
    __slots__ = ("written",)
    response_mark = "fanshi_send_accepted"

    def __new__(cls, value):
        action_id = super().__new__(cls, value)
        action_id.written = threading.Event()
        return action_id


class Settings(NamedTuple):
    webhook_url: str
    group_id: int
    binding: Binding | None


def _validate_image_bytes(filename, raw):
    if not raw or len(raw) > MAX_IMAGE_BYTES:
        raise ValueError("图片必须为 1..749,997 字节，Base64 小于 1,000,000 字节。")
    suffix = Path(filename).suffix.lower()
    is_png = raw.startswith(b"\x89PNG\r\n\x1a\n")
    is_jpeg = raw.startswith(b"\xff\xd8\xff")
    if not ((suffix == ".png" and is_png) or
            (suffix in (".jpg", ".jpeg") and is_jpeg)):
        raise ValueError("仅支持扩展名与文件头匹配的 PNG/JPEG 图片。")


def validate_image_upload(filename, stream):
    """Validate bounded bytes before file_intake can create a stored upload."""
    from common.file_intake import IntakeError
    raw = stream.read(MAX_IMAGE_BYTES + 1)
    if len(raw) > MAX_IMAGE_BYTES:
        raise IntakeError("image exceeds the 749,997 byte limit", status=413)
    try:
        _validate_image_bytes(filename, raw)
    except ValueError as error:
        raise IntakeError(str(error), status=415) from None


def _reply(status, message, **extra):
    result = {"ok": status in ("accepted", "queued", "sending", "ready", "idle", "configured", "received"),
              "status": status, "message": message, **extra}
    if not result["ok"]:
        result.update(state="error", error=message)
    return result


class _NoRedirect(HTTPRedirectHandler):
    def redirect_request(self, req, fp, code, msg, headers, newurl):
        return None


def _post_json(url, payload, timeout=15, context=None):
    handlers = [_NoRedirect()]
    if context is not None:
        handlers.append(HTTPSHandler(context=context))
    opener = build_opener(*handlers)
    request = Request(url, data=json.dumps(payload, ensure_ascii=False).encode("utf-8"),
                      headers={"Content-Type": "application/json"}, method="POST")
    try:
        with opener.open(request, timeout=timeout) as response:
            return response.status, response.read(65_537)
    except HTTPError as exc:
        with exc:
            return exc.code, exc.read(65_537)


def _interpret(status, raw):
    if status >= 500 or status == 408:
        return _reply("unknown", "平台响应不确定，请先核对群聊，不要自动重发。")
    if not 200 <= status < 300:
        return _reply("failed", f"HTTP {status}，请检查平台权限、地址或限流。")
    try:
        if len(raw) > 65_536:
            raise ValueError()
        data = json.loads(raw)
        if not isinstance(data, dict):
            raise ValueError()
        codes = [data[key] for key in ("errcode", "errorcode") if key in data]
        if not codes or any(type(code) is not int for code in codes) or len(set(codes)) != 1:
            raise ValueError()
        detail = data.get("data")
        if detail is not None and not isinstance(detail, dict):
            raise ValueError()
    except (ValueError, UnicodeError):
        return _reply("unknown", "平台响应格式异常，请先核对群内是否收到。")
    failures = (detail or {}).get("fail")
    if codes[0] != 0 or failures:
        # Keep numeric per-group diagnostics; never echo a request or Webhook.
        failed_groups = {}
        if isinstance(failures, dict):
            for group, value in list(failures.items())[:32]:
                if re.fullmatch(r"[0-9]{1,20}", str(group)):
                    if type(value) is int:
                        failed_groups[str(group)] = value
                    elif isinstance(value, str) and re.fullmatch(r"-?[0-9]{1,12}", value):
                        failed_groups[str(group)] = int(value)
                    else:
                        failed_groups[str(group)] = "detail_unavailable"
        message = ("平台拒绝请求，请结合 platform_code 排查。"
                   if codes[0] != 0 else
                   "平台返回群投递失败，请查看 failed_groups 错误码；不能仅凭此认定为权限问题。")
        return _reply("failed", message, platform_code=codes[0],
                      has_group_failures=bool(failures), failed_groups=failed_groups)
    return _reply("accepted", "平台接受消息且无失败群；最终到达及图片展示以群内为准。")


def _split_payload(payload):
    """Plan requests before sending; no mixed request or fallback retry."""
    body = payload["message"]["body"]
    has_text = any(item["type"] == "TEXT" for item in body)
    has_image = any(item["type"] == "IMAGE" for item in body)
    if not (has_text and has_image):
        return [("image" if has_image else "text", payload)]
    requests = []
    for kind, items in (
        ("text", [item for item in body if item["type"] != "IMAGE"]),
        ("image", [item for item in body if item["type"] == "IMAGE"]),
    ):
        request = copy.deepcopy(payload)
        request["message"]["body"] = copy.deepcopy(items)
        requests.append((kind, request))
    return requests


def _combine_results(parts):
    accepted = sum(part["status"] == "accepted" for part in parts)
    if len(parts) == 1:
        result = {key: value for key, value in parts[0].items()
                  if key not in ("part", "attempted")}
    elif accepted == len(parts):
        result = _reply("accepted", "文字和图片已分别被平台接受，群内将显示为两条消息。")
    elif any(part["status"] == "unknown" for part in parts):
        result = _reply("unknown", "部分结果未确认；查看 parts 和群聊，勿整组重发。")
    elif accepted:
        result = _reply("partial", "仅部分消息被平台接受；查看 parts，勿重复发送已成功部分。")
    elif parts[0]["status"] == "cancelled":
        result = _reply("cancelled", "发送前卡片停止或配置改变，本组消息未发送。")
    else:
        result = _reply("failed", "发送失败，后续部分未发送；请查看 parts 的具体错误。")
    result.update(parts=parts, accepted_parts=accepted, total_parts=len(parts),
                  request_count=sum(part["attempted"] for part in parts))
    return result


def _agent_core():
    """Return the loopback Agent Core endpoint and its TLS context.

    Only this local Core may be relaxed; Webhook TLS checks are never relaxed.
    """
    endpoint = os.environ.get("AGENT_CORE_URL", "https://localhost:15678").rstrip("/")
    parsed = urlsplit(endpoint)
    if parsed.scheme not in ("http", "https") or parsed.hostname not in ("localhost", "127.0.0.1", "::1"):
        raise ValueError("ACP requires the local Agent Core endpoint")
    context = None
    if parsed.scheme == "https":
        # The repository's loopback ACP endpoint uses a self-signed certificate.
        context = ssl.create_default_context()
        context.check_hostname = False
        context.verify_mode = ssl.CERT_NONE
    return endpoint, context


def _message_event(account, message):
    """Describe one inbound group message for the agent as an Agent Core event."""
    sender = message["from_userid"]
    text = message["text"].strip()
    if message["text_truncated"]:
        text += "（内容过长，已截断）"
    return {
        # Agent Core routes event sources containing "message" to the main agent
        # (priority 1), so a group request starts a turn instead of waiting in the
        # background buffer until some other completion wakes the agent.
        "source": f"mcp:{FanshiMessageSendPlugin.PREFIX}",
        "text": (f"范式+群 {message['group_id']} 的成员 {sender} @了本机群机器人 {account}，"
                 f"消息 ID {message['message_id']}：\n{text}\n"
                 "请把这条消息当作该成员的请求立即处理。需要在群里答复时调用 fanshi_message_send 的 send，"
                 f"可用 at_userid=\"{sender}\" @回对方。这条消息已在收件箱，无需为它再调用 receive。"),
        "payload": {"type": "fanshi_group_message", "robot_account": account, **message},
    }


def _notify_agent(event):
    """POST one inbound message to the local Agent Core event bus."""
    endpoint, context = _agent_core()
    request = Request(endpoint + "/api/event",
                      data=json.dumps(event, ensure_ascii=False).encode("utf-8"),
                      headers={"Content-Type": "application/json"}, method="POST")
    from common.file_intake import access_token
    token = access_token()
    if token:
        # Unlike /api/acp/complete, /api/event is not exempt from Core token auth.
        request.add_header("Authorization", "Bearer " + token)
    opener = build_opener(_NoRedirect(), *([HTTPSHandler(context=context)] if context else []))
    try:
        with opener.open(request, timeout=5) as response:
            code = response.status
    except HTTPError as exc:
        with exc:
            code = exc.code
    if not 200 <= code < 300:
        raise ValueError(f"Agent Core rejected the event with HTTP {code}")


def _complete(action_id, result):
    """Report ACP completion to the local Core."""
    endpoint, context = _agent_core()
    status = "completed" if result["status"] == "accepted" else "error"
    if result["status"] == "cancelled":
        status = "cancelled"
    code, _ = _post_json(endpoint + "/api/acp/complete", {
        "action_id": action_id, "status": status, "result": result,
        "tool": FanshiMessageSendPlugin.PREFIX, "ts": time.time(),
    }, timeout=5, context=context)
    if not 200 <= code < 300:
        raise ValueError("ACP rejected completion")


class FanshiMessageSendPlugin:
    PREFIX = "fanshi_message_send"

    def __init__(self, plugin_config=None):
        self._lock = threading.RLock()
        self._settings = None
        self._active = False
        self._generation = 0
        self._busy = False
        self._recent = deque()
        self._jobs = OrderedDict()
        self._inbox = OrderedDict()
        self._cursor = ""
        self._worker_thread = None
        # Inbound messages are announced to Agent Core in arrival order by one
        # thread, so the platform callback is answered without waiting on Core.
        self._notices = queue.Queue(maxsize=INBOX_SIZE)
        self._notifier_thread = None
        self._notify_stats = {"sent": 0, "failed": 0, "dropped": 0}
        self._image_roots = (Path("/opt/phanthy-motus/data/images"),
                             Path(os.environ.get("FILE_INTAKE_DIR", "/work/uploads")))
        # YAML is an optional fallback for hand-run deployments. Invalid or
        # empty settings disable sending, without preventing visitor_badge use.
        try:
            self._settings = self._validate_config(plugin_config or {})
        except (TypeError, ValueError, AttributeError):
            pass

    def get_tool(self):
        tool = {
            "name": self.PREFIX, "type": "actuator", "multiInstance": False,
            "description": (
                "向预先配置的范式+群发送文字和可选单张图片、@一个成员。"
                "开通群机器人回调后，群内 @ 本机的文字消息会立即推送给智能体处理；"
                "receive 可按游标补读群内发给本机的消息。"
                "同时提供文字和图片时，依次发送两条消息，用同一 action_id 跟踪。"
                "全部 accepted 才表示整组被接受；partial 表示部分成功，勿整组重发。"
                "无需原消息 ID。send 返回 queued 只表示已排队；等待完成回执，"
                "或用 result 查询 action_id；accepted 才表示平台接受。"
                "unknown 时先核对群聊，不自动重发。图片使用拍照工具返回的真实 path。"
            ),
            "inputSchema": {
                "type": "object",
                "properties": {
                    "action": {"type": "string", "enum": ["send", "receive", "result", "config", "start", "stop", "info"]},
                    "text": {"type": "string", "description": "文字；文字和图片至少提供一种"},
                    "image_path": {"type": "string", "format": "file", "uploadTo": "mcp",
                                   "accept": ".jpg,.jpeg,.png", "description": "驱动可读取的图片路径"},
                    "at_userid": {"type": "string", "description": "可选：群内 @ 一个真实成员 userid，不是私聊"},
                    "action_id": {"type": "string", "description": "result 查询使用 send 返回的 action_id"},
                    "after_id": {"type": "string", "description": "可选：从指定消息 ID 之后重新读取；留空按本机自动游标继续，无需手动传入"},
                    "limit": {"type": "integer", "minimum": 1, "maximum": 32, "default": 10,
                              "description": "一次读取的最大消息数"},
                },
                "required": ["action"],
                "x-action-params": {
                    "send": {"params": ["text", "image_path", "at_userid"], "description": "发送群消息"},
                    "receive": {"params": ["after_id", "limit"], "description": "读取投给本机群机器人的消息"},
                    "result": {"params": ["action_id"], "description": "查询本次发送结果"},
                    "config": {"params": ["webhook_url", "group_id", "robot_account", "callback_key", "encoding_aes_key"],
                               "description": "配置本机的发送 Webhook 和可选接收绑定"},
                    "start": {"params": [], "description": "启用群消息收发"},
                    "stop": {"params": [], "description": "停止群消息收发"},
                    "info": {"params": [], "description": "查看配置和运行状态，不返回密钥"},
                },
                "x-completion": {"actions": ["send"], "timeout": 45},
            },
            "configSchema": {
                "type": "object",
                "properties": {
                    "webhook_url": {"type": "string", "scope": "shared", "format": "password",
                                    "x-sensitive": True, "description": "完整 HTTPS Webhook"},
                    "group_id": {"type": "string", "scope": "shared", "pattern": "^[0-9]+$",
                                 "x-sensitive": True, "description": "目标群数字 ID，禁止留空"},
                    "robot_account": {"type": "string", "scope": "shared", "x-sensitive": True,
                                      "description": "开通接收时，填本机群机器人所属的范式+账号，用于路由回调"},
                    "callback_key": {"type": "string", "scope": "shared", "format": "password", "x-sensitive": True,
                                     "description": "本机专属的随机回调路径密钥，32–128 位 URL 安全字符"},
                    "encoding_aes_key": {"type": "string", "scope": "shared", "format": "password", "x-sensitive": True,
                                         "description": "复制本机对应群机器人的 EncodingAESKey"},
                },
                "required": ["webhook_url", "group_id"],
            },
        }
        # Expose config parameters to action-specific callers without defaults.
        action_settings = copy.deepcopy(tool["configSchema"]["properties"])
        for field in action_settings.values():
            field.pop("default", None)
        tool["inputSchema"]["properties"].update(action_settings)
        return tool

    def start(self):
        # Bundle lazy-start does not have canvas configuration; dispatch arms it.
        pass

    def stop(self):
        with self._lock:
            self._active = False
            self._generation += 1

    @staticmethod
    def _validate_config(args):
        url = args.get("webhook_url", "")
        group = args.get("group_id", "")
        if not isinstance(url, str) or not url.strip() or any(ord(c) < 32 for c in url):
            raise ValueError()
        url = url.strip()
        if any(c.isspace() for c in url):
            raise ValueError()
        parsed = urlsplit(url)
        if parsed.scheme != "https" or not parsed.hostname or parsed.username or parsed.password or parsed.fragment:
            raise ValueError()
        # Accessing port also validates malformed / out-of-range port strings.
        if parsed.port is not None and parsed.port == 0:
            raise ValueError()
        if isinstance(group, bool) or not re.fullmatch(r"[0-9]{1,20}", str(group)) or int(group) <= 0:
            raise ValueError()
        return Settings(url, int(group), Binding.from_config(args))

    def callback_binding(self, path):
        with self._lock:
            binding = self._settings.binding if self._settings else None
            if binding and binding.matches(path):
                return binding, self._generation
            return None

    def accept_callback(self, generation, event):
        with self._lock:
            if not self._active or generation != self._generation:
                return 503
            settings = self._settings
            if not settings or not settings.binding:
                return 404
            message = group_message(event, settings.group_id)
            if message and message["message_id"] not in self._inbox:
                self._inbox[message["message_id"]] = message
                if len(self._inbox) > INBOX_SIZE:
                    self._inbox.popitem(last=False)
                self._announce(generation, settings.binding.account, message)
            return 200

    def _announce(self, generation, account, message):
        """Queue a new inbound message for Agent Core; caller holds the lock."""
        if not message["text"].strip():
            # A bare @ or an image-only message carries no request to act on.
            # It stays readable through receive.
            return
        try:
            self._notices.put_nowait((generation, _message_event(account, copy.deepcopy(message))))
        except queue.Full:
            self._notify_stats["dropped"] += 1
            print(f"[fanshi_message_send] message_id={message['message_id']} "
                  "agent_notify_dropped; use receive", flush=True)
            return
        if self._notifier_thread is None or not self._notifier_thread.is_alive():
            self._notifier_thread = threading.Thread(target=self._notifier, daemon=True)
            try:
                self._notifier_thread.start()
            except RuntimeError:
                self._notifier_thread = None
                print("[fanshi_message_send] agent_notify_thread_failed; use receive", flush=True)

    def _notifier(self):
        while True:
            try:
                generation, event = self._notices.get(timeout=30)
            except queue.Empty:
                with self._lock:
                    if self._notices.empty():
                        self._notifier_thread = None
                        return
                continue
            message_id = event["payload"]["message_id"]
            with self._lock:
                current = self._active and generation == self._generation
            if not current:
                # Stopped or rebound since arrival: do not start a turn for it.
                continue
            try:
                _notify_agent(event)
                outcome = "sent"
            except Exception as exc:
                outcome = "failed"
                print(f"[fanshi_message_send] message_id={message_id} agent_notify_failed "
                      f"({type(exc).__name__}); use receive", flush=True)
            with self._lock:
                self._notify_stats[outcome] += 1

    def _receive(self, args):
        with self._lock:
            if not self._active or not self._settings or not self._settings.binding:
                return _reply("failed", "请先保存本机接收配置并启动卡片。")
            after = args.get("after_id", "")
            limit = args.get("limit", 10)
            if not isinstance(after, str) or type(limit) is not int or not 1 <= limit <= 32:
                return _reply("failed", "after_id 须为字符串，limit 须为 1–32 的整数。")
            # Omitting after_id continues automatically from the last page this
            # card delivered, so callers never have to copy next_after_id by hand.
            # Passing after_id explicitly still works, e.g. to resync a cursor.
            cursor = after or self._cursor
            ids = list(self._inbox)
            if cursor and cursor not in self._inbox:
                return _reply("cursor_expired", "此游标已过期，清空 after_id 可从现存最早一条读取。")
            start = ids.index(cursor) + 1 if cursor else 0
            page = ids[start:start + limit]
            if page:
                self._cursor = page[-1]
            return _reply("received", "已读取当前收件箱。", robot_account=self._settings.binding.account,
                          messages=[copy.deepcopy(self._inbox[key]) for key in page],
                          next_after_id=page[-1] if page else cursor, has_more=start + len(page) < len(ids))

    def _image_base64(self, raw_path):
        if not isinstance(raw_path, str) or not raw_path.startswith("/"):
            raise ValueError("图片必须是驱动可读取的绝对路径。")
        alias = "/work/resource/images/"
        if raw_path.startswith(alias):
            raw_path = "/opt/phanthy-motus/data/images/" + raw_path[len(alias):]
        path = Path(raw_path).resolve(strict=True)
        if not any(path.is_relative_to(root.resolve()) for root in self._image_roots):
            raise ValueError("图片必须位于驱动图片目录或文件上传目录。")
        if not path.is_file():
            raise ValueError("图片路径必须指向文件。")
        with path.open("rb") as stream:
            raw = stream.read(MAX_IMAGE_BYTES + 1)
        _validate_image_bytes(path.name, raw)
        return base64.b64encode(raw).decode("ascii")

    def _payload(self, group, args):
        text, path, userid = (args.get(k, "") for k in ("text", "image_path", "at_userid"))
        if not all(isinstance(v, str) for v in (text, path, userid)):
            raise ValueError("文字、图片路径和 userid 必须为字符串。")
        body = []
        if text.strip():
            body.append({"type": "TEXT", "content": text})
        if path:
            body.append({"type": "IMAGE", "content": self._image_base64(path)})
        if not body:
            raise ValueError("文字和图片至少填写一种。")
        if userid.strip():
            body.append({"type": "AT", "atuserids": [userid.strip()], "atall": False})
        return {"message": {"header": {"toid": [group]}, "body": body}}

    def _send_parts(self, action_id, settings, generation, payload):
        planned = _split_payload(payload)
        parts = []
        for kind, request in planned:
            with self._lock:
                cancelled = not self._active or generation != self._generation
            if cancelled:
                outcome = _reply("cancelled", "该部分提交前卡片已停止或配置改变。")
                attempted = False
            else:
                attempted = True
                try:
                    outcome = _interpret(*_post_json(settings.webhook_url, request))
                except (OSError, URLError, ValueError):
                    outcome = _reply("unknown", "网络错误或超时；未自动重试，请先核对群聊。")
                except Exception:
                    outcome = _reply("unknown", "发送结果未确认；未自动重试，请先核对群聊。")
            parts.append({**outcome, "part": kind, "attempted": attempted})
            with self._lock:
                self._jobs[action_id]["parts"] = copy.deepcopy(parts)
            if outcome["status"] != "accepted":
                break
        for kind, _ in planned[len(parts):]:
            parts.append({**_reply("not_sent", "前一部分未确认成功，本部分未发送。"),
                          "part": kind, "attempted": False})
        return _combine_results(parts)

    def response_sent(self, action_id):
        if isinstance(action_id, _AcceptedSend):
            action_id.written.set()

    def _worker(self, accepted, settings, generation, payload):
        action_id = str(accepted)
        with self._lock:
            cancelled = not self._active or generation != self._generation
            if not cancelled:
                self._jobs[action_id]["status"] = "sending"
        if cancelled:
            result = _reply("cancelled", "提交前卡片已停止或配置改变，没有发送本条消息。")
        else:
            try:
                result = self._send_parts(action_id, settings, generation, payload)
            except (OSError, URLError, ValueError):
                result = _reply("unknown", "网络错误或超时；未自动重试，请先核对群聊。")
            except Exception:
                result = _reply("unknown", "发送过程异常；请先核对群聊与平台日志。")
        result["action_id"] = action_id
        with self._lock:
            self._jobs[action_id] = result
            self._busy = False
        print(f"[fanshi_message_send] action_id={action_id} status={result['status']}", flush=True)
        try:
            # Direct callers and a stalled MCP connection must not strand a worker.
            if not accepted.written.wait(timeout=5):
                print(f"[fanshi_message_send] action_id={action_id} MCP response unconfirmed", flush=True)
            _complete(action_id, result)
        except Exception:
            print(f"[fanshi_message_send] action_id={action_id} ACP_callback_failed; use result", flush=True)

    def dispatch(self, action, args):
        if action == "receive":
            return self._receive(args)
        if action == "stop":
            self.stop()
            return _reply("idle", "已停止收发新消息。", state="idle")
        if action in ("config", "start", "info", "result"):
            with self._lock:
                if action == "config":
                    try:
                        settings = self._validate_config(args)
                    except (ValueError, TypeError):
                        self._settings = None
                        self._inbox.clear()
                        self._cursor = ""
                        self._active = False
                        self._generation += 1
                        return _reply("failed", "请核对 HTTPS Webhook、群 ID。启用接收时须同时填写账号、回调路径密钥和 EncodingAESKey。", adapter_ok=False)
                    if settings != self._settings:
                        self._settings = settings
                        self._inbox.clear()
                        self._cursor = ""
                        self._generation += 1
                        self._active = False
                    return _reply("configured", "本机配置已校验。", adapter_ok=True)
                if action == "start":
                    if self._settings is None:
                        return _reply("failed", "请先保存 Webhook 和目标群配置。")
                    self._active = True
                    return _reply("ready", "已就绪，启动操作没有发送消息。", state="ready")
                if action == "info":
                    binding = self._settings.binding if self._settings else None
                    return {"state": "ready" if self._active else "idle", "busy": self._busy,
                            "configured": self._settings is not None, "robot_account": binding.account if binding else "",
                            "receive_enabled": bool(binding and self._active), "inbox_count": len(self._inbox),
                            "agent_notify": dict(self._notify_stats),
                            "topic_in": [], "topic_out": []}
                action_id = args.get("action_id", "")
                if not isinstance(action_id, str) or action_id not in self._jobs:
                    return _reply("unknown", "该发送记录不存在或已过期；先查看群聊，不要自动重发。")
                return copy.deepcopy(self._jobs[action_id])
        if action != "send":
            return _reply("failed", "不支持的动作。")
        with self._lock:
            if not self._active or self._settings is None:
                return _reply("failed", "请先保存配置并启动画布项目。")
            settings, generation = self._settings, self._generation
        try:
            payload = self._payload(settings.group_id, args)
        except ValueError as exc:
            return _reply("failed", str(exc))
        except OSError:
            return _reply("failed", "图片不存在或不可读，请使用驱动中的实际路径。")
        request_cost = len(_split_payload(payload))
        with self._lock:
            if not self._active or generation != self._generation:
                return _reply("failed", "准备发送期间卡片停止或配置变化，请核对后重新操作。")
            if self._busy:
                return _reply("failed", "上一条消息正在发送，请先查询其结果。")
            now = time.monotonic()
            while self._recent and now - self._recent[0] >= 60:
                self._recent.popleft()
            if len(self._recent) + request_cost > 30:
                return _reply("failed", "达到本进程每分钟 30 次请求的限制；图文一组占两次。")
            action_id = "fanshi_" + uuid4().hex
            queued = _reply("queued", "已排队，等待完成回执或使用 result 查询；尚未确认平台接受。",
                            state="running", action_id=action_id)
            self._jobs[action_id] = dict(queued)
            while len(self._jobs) > 32:
                self._jobs.popitem(last=False)
            # Only the admission reply releases ACP; result queries carry plain IDs.
            accepted = _AcceptedSend(action_id)
            queued["action_id"] = accepted
            self._busy = True
            self._worker_thread = threading.Thread(target=self._worker,
                args=(accepted, settings, generation, payload), daemon=True)
            try:
                self._worker_thread.start()
            except RuntimeError:
                self._busy = False
                self._jobs[action_id] = _reply("failed", "发送线程未启动，未发送消息。", action_id=action_id)
                return dict(self._jobs[action_id])
            # Reserve both parts under the lock, only after the worker starts.
            self._recent.extend([now] * request_cost)
            return queued
