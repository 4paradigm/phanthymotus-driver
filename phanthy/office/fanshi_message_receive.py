"""Fanshi+ callback inbox and event-driven ROS 2 sensor."""
from collections import OrderedDict
import copy
import json
import queue
import threading

from common import file_intake
from common.vendor_runtime import action_schema, tool
from fanshi_callback import Binding, group_message
from fanshi_http import agent_core, parse_group_id, post_json


INBOX_SIZE = 128


def _error(message, status="failed"):
    return {"ok": False, "status": status, "state": "error", "message": message, "error": message}


def _message_event(payload):
    """Describe one inbound group message for the agent as an Agent Core event."""
    sender = payload["from_userid"]
    text = payload["text"].strip()
    if payload["text_truncated"]:
        text += "（内容过长，已截断）"
    return {
        # Agent Core routes event sources containing "message" to the main agent
        # (priority 1), so a group request starts a turn instead of waiting in the
        # background buffer until some other completion wakes the agent.
        "source": f"mcp:{FanshiMessageReceivePlugin.PREFIX}",
        "text": (f"范式+群 {payload['group_id']} 的成员 {sender} @了本机群机器人 {payload['robot_account']}，"
                 f"消息 ID {payload['message_id']}：\n{text}\n"
                 "请把这条消息当作该成员的请求立即处理。如果画布已接入 fanshi_message_send，需要在群里答复时可调用 send，"
                 f"可用 at_userid=\"{sender}\" @回对方。这条消息已在收件箱，无需为它再调用 receive。"),
        "payload": payload,
    }


def _notify_agent(event):
    endpoint, context = agent_core()
    token = file_intake.access_token()
    headers = {"Authorization": "Bearer " + token} if token else {}
    code, _ = post_json(endpoint + "/api/event", event, timeout=5, context=context, headers=headers)
    if not 200 <= code < 300:
        raise ValueError(f"Agent Core rejected the event with HTTP {code}")


class FanshiMessageReceivePlugin:
    PREFIX = "fanshi_message_receive"

    def __init__(self, config, namespace, node=None):
        self._lock = threading.Lock()
        self._binding = None
        self._group = None
        self._active = False
        self._generation = 0
        self._inbox = OrderedDict()
        self._cursor = ""
        self._notices = queue.Queue(maxsize=INBOX_SIZE)
        self._notifier_thread = None
        self._notify_stats = {"sent": 0, "failed": 0, "dropped": 0}
        # Docker's default hostname can begin with a digit, which ROS names reject.
        if namespace[:1].isdigit():
            namespace = f"robot_{namespace}"
        self._topic_out = [{"topic": f"/{namespace}/office/{self.PREFIX}", "format": "data/json"}]
        self._publisher = None
        if node is not None:
            from std_msgs.msg import String
            self._message_type = String
            self._publisher = node.create_publisher(String, self._topic_out[0]["topic"], 10)
        self._configure(config)

    def get_tool(self):
        fields = {
            "group_id": {"type": "string", "pattern": "^[0-9]+$", "description": "接收群的数字 ID"},
            "robot_account": {"type": "string", "description": "与回调路径一致的群机器人账号"},
            "callback_key": {"type": "string", "format": "password",
                             "description": "本机专属随机回调路径密钥"},
            "encoding_aes_key": {"type": "string", "format": "password",
                                 "description": "群机器人对应的 EncodingAESKey"},
        }
        for field in fields.values():
            field.update(scope="shared", **{"x-sensitive": True})
        actions = {
            "config": (list(fields), "保存群消息回调绑定"),
            "start": ([], "启动群消息接收"),
            "stop": ([], "停止群消息接收"),
            "info": ([], "查看接收状态和 ROS 2 话题"),
            "receive": (["after_id", "limit"], "使用游标补读收件箱"),
        }
        schema = action_schema(actions, {
            **fields,
            "after_id": {"type": "string", "description": "省略时自动续读，空字符串从最早一条读起"},
            "limit": {"type": "integer", "minimum": 1, "maximum": 32, "default": 10},
        })
        definition = tool(self.PREFIX, "sensor", "接收范式+群消息并发布 ROS 2 事件", schema,
                          topic_out=self._topic_out)
        definition["configSchema"] = {"type": "object", "properties": fields, "required": list(fields)}
        return definition

    def start(self):
        # The canvas start action enables receiving after settings are applied.
        pass

    def stop(self):
        with self._lock:
            self._active = False
            self._generation += 1

    def _configure(self, args):
        try:
            binding = Binding.from_config(args)
            group = parse_group_id(args.get("group_id"))
        except ValueError:
            binding, group = None, None
        with self._lock:
            if (binding, group) != (self._binding, self._group):
                self._binding, self._group = binding, group
                self._active = False
                self._generation += 1
                self._inbox.clear()
                self._cursor = ""
        if binding is None:
            return {**_error("请填写接收群 ID、机器人账号、回调路径密钥和 EncodingAESKey。"),
                    "adapter_ok": False}
        return {"ok": True, "status": "configured", "adapter_ok": True}

    def dispatch(self, action, args):
        if action == "config":
            return self._configure(args)
        if action == "receive":
            return self._receive(args)
        if action == "stop":
            self.stop()
            return {"ok": True, "state": "idle"}
        with self._lock:
            if action == "start":
                if self._binding is None:
                    return _error("请先配置范式+群机器人回调。")
                self._active = True
                return {"ok": True, "state": "running", "topic_out": self._topic_out}
            if action == "info":
                return {"state": "running" if self._active else "idle",
                        "configured": self._binding is not None, "receive_enabled": self._active,
                        "robot_account": self._binding.account if self._binding else "",
                        "inbox_count": len(self._inbox), "agent_notify": dict(self._notify_stats),
                        "ros_publishing": self._active and self._publisher is not None,
                        "topic_in": [], "topic_out": self._topic_out}
        return _error("不支持的动作。")

    def _publish_message(self, payload):
        if self._publisher is not None:
            try:
                self._publisher.publish(self._message_type(data=json.dumps(payload, ensure_ascii=False)))
            except Exception as exc:
                print(f"[{self.PREFIX}] ros_publish_failed ({type(exc).__name__})", flush=True)

    def callback_binding(self, path):
        with self._lock:
            binding = self._binding
            if binding and binding.matches(path):
                return binding, self._generation
            return None

    def accept_callback(self, generation, event):
        with self._lock:
            if not self._active or generation != self._generation:
                return 503
            if self._binding is None:
                return 404
            message = group_message(event, self._group)
            if message and message["message_id"] not in self._inbox:
                self._inbox[message["message_id"]] = message
                if len(self._inbox) > INBOX_SIZE:
                    self._inbox.popitem(last=False)
                payload = {"type": "fanshi_group_message", "robot_account": self._binding.account, **message}
                self._publish_message(payload)
                self._announce(generation, payload)
            return 200

    def _announce(self, generation, payload):
        """Queue a new inbound message for Agent Core; caller holds the lock."""
        if not payload["text"].strip():
            # A bare @ or an image-only message carries no request to act on.
            # It stays readable through receive.
            return
        try:
            self._notices.put_nowait((generation, _message_event(payload)))
        except queue.Full:
            self._notify_stats["dropped"] += 1
            print(f"[fanshi_message_receive] message_id={payload['message_id']} "
                  "agent_notify_dropped; use receive", flush=True)
            return
        if self._notifier_thread is None or not self._notifier_thread.is_alive():
            self._notifier_thread = threading.Thread(target=self._notifier, daemon=True)
            try:
                self._notifier_thread.start()
            except RuntimeError:
                self._notifier_thread = None
                print("[fanshi_message_receive] agent_notify_thread_failed; use receive", flush=True)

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
                print(f"[fanshi_message_receive] message_id={message_id} agent_notify_failed "
                      f"({type(exc).__name__}); use receive", flush=True)
            with self._lock:
                self._notify_stats[outcome] += 1

    def _receive(self, args):
        with self._lock:
            if not self._active:
                return _error("请先保存本机接收配置并启动接收卡。")
            after = args.get("after_id", self._cursor)
            limit = args.get("limit", 10)
            if not isinstance(after, str) or type(limit) is not int or not 1 <= limit <= 32:
                return _error("after_id 须为字符串，limit 须为 1–32 的整数。")
            if after and after not in self._inbox:
                return _error("此游标已过期，显式传入空字符串可从现存最早一条读取。", "cursor_expired")
            ids = list(self._inbox)
            start = ids.index(after) + 1 if after else 0
            page = ids[start:start + limit]
            # Omitted after_id advances the saved cursor. An explicit ID is
            # a replay, while an explicit empty string resets the saved cursor.
            if page and ("after_id" not in args or not after):
                self._cursor = page[-1]
            return {
                "ok": True, "status": "received", "message": "已读取当前收件箱。",
                "robot_account": self._binding.account,
                "messages": [copy.deepcopy(self._inbox[key]) for key in page],
                "next_after_id": page[-1] if page else after,
                "has_more": start + len(page) < len(ids),
            }
