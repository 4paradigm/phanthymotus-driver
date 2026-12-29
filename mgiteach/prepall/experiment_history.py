"""Named local history records. The sole ISW request is a history lookup."""
from __future__ import annotations

import json
import os
import sqlite3
from contextlib import closing
from datetime import date, datetime
from pathlib import Path
from urllib.parse import urlencode
from urllib.request import Request
from uuid import uuid4

from common.vendor_runtime import tool

FIELDS = ["started", "ended", "result", "note"]
# Agent Core submits hidden fields too. Only consume the selected action's parameters.
ACTIONS = {
    "list": (["q", "page"], [], "List local records, newest first"),
    "create": (["name", *FIELDS], ["name"], "Create a uniquely named local record"),
    "update": (["name", "new_name", *FIELDS], ["name", "new_name"], "Save a new copy, retaining the original"),
    "delete": (["name", "confirm"], ["name", "confirm"], "Delete a local record by repeating its exact name"),
    "check": (["name"], ["name"], "Review historical metadata only. Never run an experiment"),
    "sync": (["from", "to"], ["from", "to"], "Import instrument history summaries for a date range"),
}


def record_name(value):
    # The canvas coerces literal true and false to booleans, even for text fields.
    if isinstance(value, bool):
        value = str(value).lower()
    name = clean(value, 200)
    if not name or not name.isprintable():
        raise ValueError("请输入有效的记录名称")
    return name


def available_name(db, raw):
    base = " ".join(str(raw or "").split())[:200].strip()
    if not base or not base.isprintable():
        base = "未命名"
    name = base
    n = 1
    while db.execute("SELECT 1 FROM history WHERE name=?", (name,)).fetchone():
        n += 1
        suffix = f" ({n})"
        name = base[:200-len(suffix)] + suffix
    return name


def clean(value, limit):
    if not isinstance(value, str) or len(value.strip()) > limit:
        raise ValueError(f"请输入不超过 {limit} 字的文本")
    return value.strip()


def day(value):
    return date.fromisoformat(clean(value, 10))


def stamp(value):
    if not value:
        return ""
    dt = datetime.fromisoformat(value)
    if dt.tzinfo is not None:
        raise ValueError("请使用设备当地时间")
    return dt.isoformat(" ", timespec="seconds")


def fetch_records(client, start, end):
    # V16 p.72 specifies POST with query parameters, not a write to the device.
    query = urlencode(dict(id=0, year=start.year, StartTime=start.isoformat(), EndTime=end.isoformat()))
    req = Request(client.base_url + "/v1/ExperimentalDataApi/GetAllExperimentMain?" + query,
                  method="POST", data=b"")
    with client.opener.open(req, timeout=client.timeout) as res:
        raw = res.read(4194305)
    if len(raw) > 4194304:
        raise ValueError("响应超过 4 MiB，请缩短日期范围")
    data = json.loads(raw)
    if not isinstance(data, dict) or not isinstance(data.get("ExperimentMainList"), list):
        raise ValueError("仪器未返回历史列表")
    if str(data.get("IsSuccess", data.get("isSuccess", True))).lower() not in ("true","1"):
        raise ValueError("仪器报告查询失败")
    return data["ExperimentMainList"]


class HistoryCard:
    name = PREFIX = "experiment_history"

    def __init__(self, backend, path=None):
        self.backend = backend
        self.path = Path(path or os.getenv("PREPALL_HISTORY_DB") or
                         Path.home() / ".prepall" / "history.sqlite3")
        self.start()

    def start(self):
        self.stopped = False

    def stop(self):
        self.stopped = True

    def get_tool(self):
        properties = {
            "action": {"type": "string", "enum": list(ACTIONS)},
            "q": {"type": "string", "description": "Optional name or note filter"},
            "page": {"type": "integer", "minimum": 1, "description": "10 records per page, default 1"},
            "name": {"type": "string", "description": "Exact unique record name"},
            "new_name": {"type": "string", "description": "Required new name. The original is retained."},
            "started": {"type": "string", "description": "YYYY-MM-DD HH:MM:SS"},
            "ended": {"type": "string", "description": "YYYY-MM-DD HH:MM:SS"},
            "result": {"type": "string", "enum": ["default", "unknown", "ok", "fail"],
                       "description": "Default keeps the original result on update"},
            "note": {"type": "string", "description": "Optional note"},
            "confirm": {"type": "string", "description": "Retype the exact name to delete locally"},
            "from": {"type": "string", "description": "YYYY-MM-DD"},
            "to": {"type": "string", "description": "YYYY-MM-DD"},
        }
        return tool(self.name, "processor", "Named experiment history (no hardware execution)", {
            "type": "object", "required": ["action"], "properties": properties,
            "x-action-params": {
                action: {"params": params, "required": required, "description": desc,
                         "readOnly": action in ("list", "check")}
                for action, (params, required, desc) in ACTIONS.items()
            },
        })

    def connect(self):
        self.path.parent.mkdir(parents=True, exist_ok=True, mode=0o700)
        db = sqlite3.connect(self.path, timeout=4)
        db.row_factory = sqlite3.Row
        db.execute("""CREATE TABLE IF NOT EXISTS history(
          id TEXT PRIMARY KEY, source TEXT NOT NULL DEFAULT '', original TEXT,
          name TEXT NOT NULL, alias TEXT NOT NULL DEFAULT '', started TEXT NOT NULL,
          ended TEXT NOT NULL, result TEXT NOT NULL, note TEXT NOT NULL DEFAULT '',
          revision INTEGER NOT NULL DEFAULT 1, UNIQUE(source,original))""")
        try:
            with db:
                db.execute("BEGIN IMMEDIATE")
                if not db.execute("SELECT 1 FROM sqlite_master WHERE type='index' AND name='history_names'").fetchone():
                    # Old databases allowed duplicates and unnamed imports. Preserve every row.
                    seen = set()
                    for row in db.execute("SELECT id,name FROM history ORDER BY rowid").fetchall():
                        name = row["name"]
                        if name in seen or not name.strip() or name != name.strip() or not name.isprintable() or len(name)>200:
                            name = available_name(db, name)
                            db.execute("UPDATE history SET name=? WHERE id=?", (name, row["id"]))
                        seen.add(name)
                    db.execute("CREATE UNIQUE INDEX history_names ON history(name)")
            return db
        except Exception:
            db.close()
            raise

    def dispatch(self, action, args):
        if action == "config":
            return {"state": "unsupported"}
        if action in ("start", "stop", "info"):
            if action != "info":
                getattr(self, action)()
            return {"state": "idle" if self.stopped else "ready", "busy": False}
        if self.stopped or action not in ACTIONS:
            raise ValueError("历史卡已停止或操作不支持")
        if action == "sync":
            return self.sync(args)
        with closing(self.connect()) as db, db:
            db.execute("BEGIN" if action in ("list", "check") else "BEGIN IMMEDIATE")
            if action == "list":
                return self.list_rows(db, args)
            name = record_name(args.get("name"))
            if action == "create":
                return self.save(db, name, args, {})
            row = db.execute("SELECT * FROM history WHERE name=?", (name,)).fetchone()
            if not row:
                raise ValueError("记录不存在，请用 list 核对名称")
            if action == "update":
                return self.save(db, record_name(args.get("new_name")), args, dict(row))
            if action == "delete":
                if record_name(args.get("confirm", "")) != name:
                    raise ValueError("请在 confirm 再次输入完整名称以确认删除")
                db.execute("DELETE FROM history WHERE name=?", (name,))
                return {"deleted": name}
            if action == "check":
                missing = [label for k, label in (("started", "开始时间"), ("ended", "结束时间")) if not row[k]]
                if row["result"] == "unknown":
                    missing.append("运行结果")
                if row["ended"] and row["started"] > row["ended"]:
                    missing.append("起止时间顺序异常")
                return {"name": name, "missing": missing, "executed": False, "snapshot_verified": False}
            raise ValueError("操作不支持")

    @staticmethod
    def save(db, name, args, previous):
        if db.execute("SELECT 1 FROM history WHERE name=?", (name,)).fetchone():
            raise ValueError("名称已存在，请使用新名称")
        start, end = (stamp(clean(args.get(k, previous.get(k, "")), 32)) for k in ("started", "ended"))
        result = args.get("result", "default")
        if result == "default":
            result = previous.get("result", "unknown")
        if result not in ("ok", "fail", "unknown"):
            raise ValueError("运行结果无效")
        if start and end and end < start:
            raise ValueError("结束时间不能早于开始时间")
        note = clean(args.get("note", previous.get("note", "")), 2000)
        db.execute("""INSERT INTO history(id,name,alias,started,ended,result,note)
                      VALUES(?,?,?,?,?,?,?)""",
                   (uuid4().hex, name, previous.get("alias", ""), start, end, result, note))
        return {"saved": name}

    @staticmethod
    def list_rows(db, args):
        q = clean(args.get("q", ""), 200)
        where = " WHERE instr(lower(name||' '||alias||' '||note),lower(?))>0"
        count = db.execute("SELECT count(*) FROM history"+where, (q,)).fetchone()[0]
        page = max(1, min(int(args.get("page", 1)), (count+9)//10))
        rows = db.execute("SELECT name,started,ended,result,alias,note FROM history"+where+
                          " ORDER BY started DESC,rowid DESC LIMIT 10 OFFSET ?", (q, (page-1)*10))
        return {"total": count, "page": page, "rows": [
            {k: v for k, v in dict(row).items() if v} for row in rows]}

    def sync(self,args):
        if not args.get("from") or not args.get("to"):
            raise ValueError("请指定同步日期范围")
        start, end = day(args.get("from")), day(args.get("to"))
        if start > end or start.year != end.year:
            raise ValueError("请按同一自然年选择有效日期范围")
        client = self.backend._snapshot_client()
        rows = fetch_records(client,start,end)
        skipped = 0
        with closing(self.connect()) as db, db:
            db.execute("BEGIN IMMEDIATE")
            for raw in rows:
                if not isinstance(raw,dict) or not isinstance(raw.get("id"), (str,int)) or not str(raw["id"]).strip():
                    skipped += 1
                    continue
                def time_field(key):
                    try:
                        return stamp(str(raw.get(key) or "").strip())
                    except ValueError:
                        return ""
                value = raw.get("RunResult")
                result = "ok" if value is True else "fail" if value is False else "unknown"
                original = str(raw["id"]).strip()
                existing = db.execute("SELECT name FROM history WHERE source=? AND original=?",
                                      (client.base_url, original)).fetchone()
                name = existing["name"] if existing else available_name(db, raw.get("ExperimentName"))
                db.execute("""INSERT INTO history(id,source,original,name,started,ended,result)
                    VALUES(?,?,?,?,?,?,?) ON CONFLICT(source,original) DO UPDATE SET
                    started=excluded.started,ended=excluded.ended,
                    result=excluded.result,revision=history.revision+1""",
                    (uuid4().hex, client.base_url, original, name,
                     time_field("StartTime"),time_field("EndTime"),result))
        return {"synced":len(rows)-skipped,"skipped":skipped}
