"""Send at most one Feishu assistance notification per front desk case."""
from __future__ import annotations

import json
import re
import sqlite3
import urllib.error
import urllib.request
import uuid
from contextlib import closing
from dataclasses import dataclass
from http.client import HTTPException
from pathlib import Path

from common.vendor_runtime import action_schema, tool

FEISHU_API = "https://open.feishu.cn/open-apis"
CASE_ID = re.compile(r"[A-Z0-9][A-Z0-9-]{7,31}")
ENV_PREFIX = "Q1_FRONTDESK_FEISHU_"


@dataclass(frozen=True, repr=False)
class FeishuConfig:
    app_id: str
    app_secret: str
    chat_id: str

    @classmethod
    def from_env(cls, environ):
        return cls(*(environ.get(ENV_PREFIX + key, "").strip() for key in ("APP_ID", "APP_SECRET", "CHAT_ID")))

    @property
    def configured(self):
        return bool(
            self.app_secret
            and re.fullmatch(r"cli_[A-Za-z0-9]+", self.app_id)
            and re.fullmatch(r"oc_[A-Za-z0-9]+", self.chat_id)
        )


def post_feishu(path, payload, token=None):
    headers = {"Content-Type": "application/json; charset=utf-8"}
    if token:
        headers["Authorization"] = f"Bearer {token}"
    request = urllib.request.Request(
        FEISHU_API + path, json.dumps(payload).encode("utf-8"), headers, method="POST",
    )
    with urllib.request.urlopen(request, timeout=6) as response:
        data = json.load(response)
    if not isinstance(data, dict) or type(data.get("code")) is not int:
        raise ValueError("Invalid Feishu API response")
    return data


class FrontDeskNotify:
    def __init__(self, config: FeishuConfig, db_path: Path, post=post_feishu):
        self.config = config
        self.db_path = db_path
        self.post = post

    def start(self):
        with closing(sqlite3.connect(self.db_path)) as db, db:
            db.execute("""CREATE TABLE IF NOT EXISTS notifications (
                case_id TEXT PRIMARY KEY, status TEXT NOT NULL, message_id TEXT
            )""")

    def stop(self):
        """No persistent connections or background workers need cleanup."""
        pass

    def get_tool(self):
        schema = action_schema(
            {"info": ([], "检查飞书通知配置"), "notify": (["case_id"], "发送人工协助通知")},
            {"case_id": {
                "type": "string", "pattern": f"^{CASE_ID.pattern}$",
                "description": "办理编号，由 8 至 32 位大写字母、数字或连字符组成，首位须为字母或数字。",
            }},
        )
        return tool(
            "frontdesk_notify", "actuator",
            "向已配置的飞书会话发送带办理编号的人工协助通知。同一编号最多尝试发送一次。"
            "仅当 status=sent 且返回 message_id 时，才表示飞书已确认接收。",
            schema,
        )

    def dispatch(self, action, args):
        if action in ("start", "info"):
            return {"state": "ready" if self.config.configured else "unconfigured"}
        if action == "stop":
            return {"state": "idle"}
        if action != "notify":
            return None
        case_id = args.get("case_id")
        if not isinstance(case_id, str) or not CASE_ID.fullmatch(case_id):
            return {"status": "failed", "reason": "invalid_case_id"}
        try:
            return self.notify(case_id)
        except sqlite3.Error:
            return {"status": "unknown", "reason": "ledger_unavailable", "case_id": case_id}

    def notify(self, case_id):
        with closing(sqlite3.connect(self.db_path)) as db:
            if row := self.lookup(db, case_id):
                return self.duplicate(case_id, row)
            if not self.config.configured:
                return {"status": "failed", "reason": "unconfigured", "case_id": case_id}
            try:
                login = self.post("/auth/v3/tenant_access_token/internal", {
                    "app_id": self.config.app_id, "app_secret": self.config.app_secret,
                })
                token = login.get("tenant_access_token")
                if login["code"] != 0 or not isinstance(token, str) or not token:
                    return {"status": "failed", "reason": "feishu_authentication_failed", "case_id": case_id}
            except (OSError, ValueError, HTTPException):
                return {"status": "failed", "reason": "feishu_authentication_unavailable", "case_id": case_id}

            # Commit the unique reservation before sending. A crash or timeout leaves
            # delivery unknown and a subsequent call must not send the same case again.
            with db:
                claimed = db.execute(
                    "INSERT OR IGNORE INTO notifications (case_id, status) VALUES (?, 'sending')", (case_id,),
                ).rowcount
            if not claimed:
                return self.duplicate(case_id, self.lookup(db, case_id))

            status, message_id = self.send(case_id, token)
            with db:
                db.execute("UPDATE notifications SET status=?, message_id=? WHERE case_id=?",
                           (status, message_id, case_id))
        return {"status": status, "message_id": message_id, "case_id": case_id}

    def send(self, case_id, token):
        if case_id.startswith("Q1-TEST-"):
            notice = f"【Q1 前台联调】此为模拟通知，无需到场。办理编号 {case_id}。"
        else:
            notice = (
                f"前台有访客需要人工协助，请到场接待。办理编号 {case_id}。"
                f"请回复「{case_id} 正在过来」或「{case_id} 已到前台」。"
            )
        try:
            result = self.post("/im/v1/messages?receive_id_type=chat_id", {
                "receive_id": self.config.chat_id,
                "msg_type": "text",
                "content": json.dumps({"text": notice}, ensure_ascii=False),
                "uuid": str(uuid.uuid5(uuid.NAMESPACE_URL, "motus:q1-frontdesk:" + case_id)),
            }, token)
        except urllib.error.HTTPError as exc:
            return ("failed" if 400 <= exc.code < 500 and exc.code != 408 else "unknown"), None
        except (OSError, ValueError, HTTPException):
            return "unknown", None
        if result["code"] != 0:
            return "failed", None
        data = result.get("data")
        message_id = data.get("message_id") if isinstance(data, dict) else None
        return ("sent", message_id) if isinstance(message_id, str) and message_id else ("unknown", None)

    @staticmethod
    def lookup(db, case_id):
        return db.execute("SELECT status, message_id FROM notifications WHERE case_id=?", (case_id,)).fetchone()

    @staticmethod
    def duplicate(case_id, row):
        status, message_id = row
        return {"status": "unknown" if status == "sending" else status, "message_id": message_id,
                "case_id": case_id, "duplicate": True}
