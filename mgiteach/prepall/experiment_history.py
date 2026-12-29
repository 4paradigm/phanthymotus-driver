"""Named local history records. The sole ISW request is a history lookup."""
from __future__ import annotations

import hashlib
import http.client
import json
import os
import sqlite3
from contextlib import closing
from datetime import date, datetime, timedelta
from pathlib import Path
from urllib.error import HTTPError
from urllib.parse import urlencode
from urllib.request import Request
from uuid import uuid4

from common.vendor_runtime import tool

NO_ERROR = "未报告异常"
# Agent Core submits hidden fields too. Only consume the selected action's parameters.
ACTIONS = {
    "list": (["search", "from", "to", "cursor"], [], "Sync automatically and list newest records first"),
    "delete": (["name", "confirm"], ["name", "confirm"], "Delete a local record by repeating its exact name"),
    "reproduce": (["name"], ["name"], "Check metadata automatically. Replay blocked without a verified snapshot."),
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
    try:
        with client.opener.open(req, timeout=client.timeout) as res:
            raw = res.read(4194305)
    except HTTPError as exc:
        raise ValueError(f"仪器查询失败（HTTP {exc.code}）") from None
    except (OSError, http.client.HTTPException):
        raise ValueError("无法连接仪器或读取超时，请检查 ISW 地址和网络") from None
    if len(raw) > 4194304:
        raise ValueError("响应超过 4 MiB，请缩短日期范围")
    try:
        data = json.loads(raw)
    except (ValueError, RecursionError):
        raise ValueError("仪器返回的历史数据格式无效") from None
    if not isinstance(data, dict) or not isinstance(data.get("ExperimentMainList"), list):
        raise ValueError("仪器未返回历史列表")
    if str(data.get("IsSuccess", data.get("isSuccess", True))).lower() not in ("true","1"):
        raise ValueError("仪器报告查询失败")
    return data["ExperimentMainList"]


def source_id(url):
    return hashlib.sha256(url.encode()).hexdigest()[:12] if url else "local"


def error_summary(raw):
    # Never persist free text, which can contain sample identifiers and stack traces.
    error = raw.get("Errorinfo")
    if not isinstance(error, str):
        return ""
    if not error.strip():
        return NO_ERROR
    if "do not support 96 channel operation" in error:
        return "耗材不支持 96 通道操作"
    return "仪器报告异常，原文已隐藏"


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
            "cursor": {"type": "string", "description": "Paste next_cursor with unchanged filters. Blank starts a new search."},
            "search": {"type": "string", "description": "Optional name, alias or note filter"},
            "name": {"type": "string", "description": "Exact unique record name"},
            "confirm": {"type": "string", "description": "Retype the exact name to delete locally"},
            "from": {"type": "string", "description": "Optional YYYY-MM-DD"},
            "to": {"type": "string", "description": "Optional YYYY-MM-DD"},
        }
        return tool(self.name, "actuator", "Named experiment history (no hardware execution)", {
            "type": "object", "required": ["action"], "properties": properties,
            "x-action-params": {
                action: {"params": params, "required": required, "description": desc,
                         "readOnly": action in ("list", "reproduce")}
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
                if "error_summary" not in {r["name"] for r in db.execute("PRAGMA table_info(history)")}:
                    db.execute("ALTER TABLE history ADD COLUMN error_summary TEXT NOT NULL DEFAULT ''")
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
            configured = self.backend is not None and self.backend.is_configured()
            if not self.stopped and not configured:
                return {"state": "error", "configured": False, "busy": False,
                        "error": "尚未配置 ISW 地址，仅本地功能可用"}
            return {"state": "idle" if self.stopped else "ready", "configured": configured, "busy": False}
        if self.stopped or action not in ACTIONS:
            raise ValueError("历史卡已停止或操作不支持")
        if action == "list":
            return self.list_rows(args)
        with closing(self.connect()) as db, db:
            db.execute("BEGIN" if action in ("list", "reproduce") else "BEGIN IMMEDIATE")
            name = record_name(args.get("name"))
            row = db.execute("SELECT * FROM history WHERE name=?", (name,)).fetchone()
            if not row:
                raise ValueError("记录不存在，请用 list 核对名称")
            if action == "delete":
                if record_name(args.get("confirm", "")) != name:
                    raise ValueError("请在 confirm 再次输入完整名称以确认删除")
                db.execute("DELETE FROM history WHERE name=?", (name,))
                return {"deleted": name}
            if action == "reproduce":
                missing = [label for k, label in (("started", "开始时间"), ("ended", "结束时间")) if not row[k]]
                if row["result"] == "unknown":
                    missing.append("运行结果")
                if row["ended"] and row["started"] > row["ended"]:
                    missing.append("起止时间顺序异常")
                reason = "缺少可验证的原工程快照、耗材布局和运行参数，未启动仪器"
                return {"name": name, "missing": missing, "executed": False, "snapshot_verified": False,
                        "state": "blocked", "message": ("请核对" + "、".join(missing) + "。" if missing else "") + reason}
            raise ValueError("操作不支持")

    def list_rows(self, args):
        search = clean(args.get("search", ""), 200)
        cursor = clean(args.get("cursor", ""), 32)
        start = day(args["from"]) if args.get("from") else None
        end = day(args["to"]) if args.get("to") else None
        if start and end and start > end:
            raise ValueError("开始日期不能晚于结束日期")
        filters = ["instr(lower(name||' '||alias||' '||note),lower(?))>0"]
        params = [search]
        if start:
            filters.append("started >= ?")
            params.append(start.isoformat())
        if end:
            filters.append("started != '' AND substr(started,1,10) <= ?")
            params.append(end.isoformat())
        status = {}
        if not cursor:
            today = date.today()
            last = end or max(today, start or today)
            first = start or last - timedelta(days=min(6, last.toordinal() - 1))
            try:
                status = self.sync(first, last)
            except ValueError as exc:
                status = {"warning": f"{exc}。仅显示本地记录"}
        with closing(self.connect()) as db, db:
            db.execute("BEGIN")
            where = " WHERE " + " AND ".join(filters)
            total = db.execute("SELECT count(*) FROM history" + where, params).fetchone()[0]
            if cursor:
                anchor = db.execute("SELECT started,rowid FROM history WHERE id=?", (cursor,)).fetchone()
                if not anchor:
                    raise ValueError("记录已变更，请重新查询")
                where += " AND (started,rowid) < (?,?)"
                params.extend(anchor)
            rows = db.execute("SELECT id,source,name,started,ended,result,alias,note,error_summary FROM history"
                              + where + " ORDER BY started DESC,rowid DESC LIMIT 11", params).fetchall()
            items = []
            for row in rows[:10]:
                item = {k: row[k] for k in row.keys() if k not in ("id", "source") and row[k]}
                item["origin"] = source_id(row["source"])
                items.append(item)
            return {"total": total, "rows": items, "next_cursor": rows[9]["id"] if len(rows)>10 else "",
                    **status}

    def sync(self, start, end):
        if end.year - start.year > 1:
            raise ValueError("同步范围过大，请分年查询")
        client = self.backend.snapshot_client()
        rows = []
        for year in range(start.year, end.year + 1):
            rows.extend(fetch_records(client, max(start, date(year, 1, 1)), min(end, date(year, 12, 31))))
        skipped = 0
        with closing(self.connect()) as db, db:
            db.execute("BEGIN IMMEDIATE")
            for raw in rows:
                if not isinstance(raw,dict) or type(raw.get("id")) not in (str, int) or not str(raw["id"]).strip():
                    skipped += 1
                    continue
                def time_field(key):
                    try:
                        return stamp(str(raw.get(key) or "").strip())
                    except ValueError:
                        return ""
                value = raw.get("RunResult")
                started, ended = time_field("StartTime"), time_field("EndTime")
                if not started or not ended or ended < started:
                    value = None
                result = "ok" if value is True else "fail" if value is False else "unknown"
                original = str(raw["id"]).strip()
                existing = db.execute("SELECT name FROM history WHERE source=? AND original=?",
                                      (client.base_url, original)).fetchone()
                name = existing["name"] if existing else available_name(db, raw.get("ExperimentName"))
                db.execute("""INSERT INTO history(id,source,original,name,started,ended,result,error_summary)
                    VALUES(?,?,?,?,?,?,?,?) ON CONFLICT(source,original) DO UPDATE SET
                    started=excluded.started,ended=excluded.ended,
                    result=excluded.result,error_summary=excluded.error_summary,revision=history.revision+1""",
                    (uuid4().hex, client.base_url, original, name,
                     started, ended, result, error_summary(raw)))
        return {"sync_from":start.isoformat(),"sync_to":end.isoformat(),"origin":source_id(client.base_url),"synced":len(rows)-skipped,"skipped":skipped}
