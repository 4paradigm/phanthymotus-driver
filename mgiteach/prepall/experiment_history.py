"""Named local history records. Read-only ISW history lookups and response diagnostics."""
from __future__ import annotations

import hashlib
import http.client
import json
import os
import re
import sqlite3
from contextlib import closing
from datetime import date, datetime
from pathlib import Path
from urllib.error import HTTPError
from urllib.parse import urlencode
from urllib.request import Request
from uuid import uuid4

from common.vendor_runtime import tool
from schemas import _bool_select

DB_TIMEOUT_SECONDS = 4
NO_ERROR = "未报告异常"
DIAGNOSTICS = {
    "steps": "GetWorkFlowStepInfo",
    "settings": "GetWorkFlowSettingInfo",
    "folder": "DownloadFolder",
}
LOCATION = ["folder_path", "protocol_name", "protocol_start_time"]
FOLDER_FIELDS = [*LOCATION, "user_name"]
# Agent Core submits hidden fields too. Only consume the selected action's parameters.
ACTIONS = {
    "list": (["search", "from", "to", "view", "cursor"], [], "Sync automatically and list newest records first"),
    "steps": (LOCATION, LOCATION, "Inspect the workflow step response structure"),
    "settings": (LOCATION, LOCATION, "Inspect the workflow settings response structure"),
    "folder": (FOLDER_FIELDS, FOLDER_FIELDS, "Inspect one folder response, without saving files"),
    "delete": (["name", "confirm"], ["name", "confirm"], "Select T to confirm deletion of the named local record"),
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
    text = clean(value, 10)
    if re.fullmatch(r"[0-9]{4}-[0-9]{1,2}-[0-9]{1,2}", text):
        try:
            return date(*map(int, text.split("-")))
        except ValueError:
            pass
    raise ValueError("请输入有效日期，例如 2026-12-01")


def stamp(value):
    if not value:
        return ""
    dt = datetime.fromisoformat(value)
    if dt.tzinfo is not None:
        raise ValueError("请使用设备当地时间")
    return dt.isoformat(" ", timespec="seconds")


def read_response(client, req):
    try:
        with client.opener.open(req, timeout=client.timeout) as res:
            raw = res.read(4194305)
    except HTTPError as exc:
        raise ValueError(f"仪器查询失败（HTTP {exc.code}）") from None
    except (OSError, http.client.HTTPException):
        raise ValueError("无法连接仪器或读取超时，请检查 ISW 地址和网络") from None
    if len(raw) > 4194304:
        raise ValueError("响应超过 4 MiB，已停止读取")
    return raw


def decode_response(raw):
    try:
        data = json.loads(raw)
    except (ValueError, RecursionError):
        raise ValueError("仪器返回的历史数据格式无效") from None
    return data


def response_shape(value, depth=0, budget=None):
    """Bound the preview and omit values, including free text and binary data."""
    if budget is None:
        budget = [40]
    if depth >= 4 or not budget[0]:
        return type(value).__name__
    if isinstance(value, list):
        shape = {"type": "array", "count": len(value)}
        if value:
            shape["first"] = response_shape(value[0], depth + 1, budget)
        return shape
    if isinstance(value, dict):
        shape = {"type": "object", "count": len(value)}
        fields = {}
        for i, (key, child) in enumerate(value.items()):
            if i == 12 or not budget[0]:
                shape["truncated"] = True
                break
            if not re.fullmatch(r"[A-Za-z_]{1,48}", key):
                key = f"[field {i + 1}]"
            budget[0] -= 1
            fields[key] = response_shape(child, depth + 1, budget)
        shape["fields"] = fields
        return shape
    return type(value).__name__


def inspect_history(client, action, args):
    # V16 pp. 348-351: no documented mapping from the local display name or ID.
    location = {}
    for key, field in zip(LOCATION + ["user_name"], ["FolderPath", "ProtocolName", "ProtocolStartTime", "UserName"]):
        if key == "user_name" and action != "folder":
            continue
        value = clean(args.get(key, ""), 512 if key == "folder_path" else 200)
        if not value or not value.isprintable() or ".." in value.replace("\\", "/").split("/"):
            raise ValueError(f"请填写有效的 {key}")
        location[field] = value
    endpoint = DIAGNOSTICS[action]
    url = client.base_url + "/v1/LhsInstrument/" + endpoint
    if action == "folder":
        body = json.dumps({"DownloadFileInfo": [location]}).encode()
        req = Request(url, data=body, headers={"Content-Type": "application/json"}, method="POST")
    else:
        req = Request(url + "?" + urlencode({"id": 0, **location}), method="GET")
    raw = read_response(client, req)
    result = {"interface": endpoint, "response_bytes": len(raw)}
    try:
        data = decode_response(raw)
    except ValueError:
        return {**result, "status": "non_json" if raw.strip() else "empty", "stage": "response"}
    result["response"] = response_shape(data)
    if not isinstance(data, dict):
        return {**result, "status": "unexpected"}
    fields = {k.lower(): v for k, v in data.items()}
    if ("issuccess" in fields and str(fields["issuccess"]).lower() not in ("true", "1")) or fields.get("code") not in (None, 0, "0"):
        return {**result, "status": "failed"}
    if action == "folder":
        chunk = {}
        for key in ("chunkSize", "totalSize", "offset"):
            number = fields.get(key.lower())
            if type(number) is int and number >= 0:
                chunk[key] = number
        if isinstance(fields.get("islast"), bool):
            chunk["isLast"] = fields["islast"]
        payload = fields.get("data")
        chunk["data_chars"] = len(payload) if isinstance(payload, str) else None
        result["chunk"] = chunk
        result["status"] = "partial" if chunk.get("isLast") is not True else "received"
        if not isinstance(payload, str) or not payload:
            result["status"] = "empty" if payload == "" else "unexpected"
        return result
    info = fields.get("infostr")
    if info is None or (isinstance(info, str) and not info.strip()):
        return {**result, "status": "empty" if "infostr" in fields else "missing"}
    if isinstance(info, str):
        result["info_chars"] = len(info)
        try:
            info = json.loads(info)
        except (ValueError, RecursionError):
            return {**result, "status": "non_json", "stage": "InfoStr"}
    result["info_shape"] = response_shape(info)
    result["status"] = "empty" if info in (None, [], {}, "") else "received"
    return result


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


def history_summary(page):
    """Keep the canvas result shallow. Names are unique in the local database."""
    result = {"本地匹配": f"{page['total']} 条"}
    if page.get("warning"):
        result["提示"] = page["warning"]
    if page.get("skipped"):
        result["跳过"] = page["skipped"]
    for row in page["rows"]:
        status = {"ok": "成功", "fail": "失败"}.get(row.get("result"), "未知")
        key = f"【{status}】{row['name']}"
        start, end = row.get("started"), row.get("ended")
        text = start or "开始时间未知"
        if start and end:
            try:
                delta = datetime.fromisoformat(end) - datetime.fromisoformat(start)
                if delta.total_seconds() >= 0:
                    minutes, seconds = divmod(int(delta.total_seconds()), 60)
                    text = f"{start[5:16]} · {minutes}分{seconds:02d}秒"
            except (TypeError, ValueError):
                pass
        if row.get("error_summary") not in (None, NO_ERROR):
            text += " · " + row["error_summary"]
        result[key] = text
    result["日期"] = page["sync_from"] + " 至 " + page["sync_to"]
    if page["next_cursor"]:
        result["next_cursor"] = page["next_cursor"]
    return result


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
            "view": {"type": "string", "enum": ["summary", "json"],
                     "description": "Compact summary or full record details"},
            "cursor": {"type": "string", "description": "Optional next_cursor for older records"},
            "search": {"type": "string", "description": "Optional name, alias or note filter"},
            "name": {"type": "string", "description": "Exact unique record name"},
            "folder_path": {"type": "string", "description": "ISW history folder, not the script path"},
            "protocol_name": {"type": "string", "description": "Original ISW protocol name"},
            "protocol_start_time": {"type": "string", "description": "Exact ISW protocol start time"},
            "user_name": {"type": "string", "description": "Authorized ISW user for the folder"},
            "confirm": _bool_select(False, "T deletes the local record; F keeps it", true_title="T", false_title="F"),
            "from": {"type": "string", "description": "Optional YYYY-MM-DD"},
            "to": {"type": "string", "description": "Optional YYYY-MM-DD"},
        }
        return tool(self.name, "actuator", "Named experiment history (no hardware execution)", {
            "type": "object", "required": ["action"], "properties": properties,
            "x-action-params": {
                action: {"params": params, "required": required, "description": desc,
                         "readOnly": action == "list" or action in DIAGNOSTICS}
                for action, (params, required, desc) in ACTIONS.items()
            },
        })

    def connect(self):
        self.path.parent.mkdir(parents=True, exist_ok=True, mode=0o700)
        db = sqlite3.connect(self.path, timeout=DB_TIMEOUT_SECONDS)
        db.row_factory = sqlite3.Row
        index_sql = "SELECT 1 FROM sqlite_master WHERE type='index' AND name='history_names'"
        try:
            # A migrated database can serve committed rows during a concurrent sync.
            if (db.execute(index_sql).fetchone() and
                    any(r["name"] == "error_summary" for r in db.execute("PRAGMA table_info(history)"))):
                return db
            with db:
                # Recheck after acquiring the lock: another request may have migrated first.
                db.execute("BEGIN IMMEDIATE")
                db.execute("""CREATE TABLE IF NOT EXISTS history(
                  id TEXT PRIMARY KEY, source TEXT NOT NULL DEFAULT '', original TEXT,
                  name TEXT NOT NULL, alias TEXT NOT NULL DEFAULT '', started TEXT NOT NULL,
                  ended TEXT NOT NULL, result TEXT NOT NULL, note TEXT NOT NULL DEFAULT '',
                  revision INTEGER NOT NULL DEFAULT 1, UNIQUE(source,original))""")
                if "error_summary" not in {r["name"] for r in db.execute("PRAGMA table_info(history)")}:
                    db.execute("ALTER TABLE history ADD COLUMN error_summary TEXT NOT NULL DEFAULT ''")
                if not db.execute(index_sql).fetchone():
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
        if action in DIAGNOSTICS:
            return inspect_history(self.backend.snapshot_client(), action, args)
        if action == "list":
            page = self.list_rows(args)
            return history_summary(page) if args.get("view") == "summary" else page
        if action == "delete":
            name = record_name(args.get("name"))
            if args.get("confirm") is not True:
                raise ValueError("请选择 T 确认删除本地记录")
            try:
                with closing(self.connect()) as db, db:
                    deleted = db.execute("DELETE FROM history WHERE name=?", (name,))
                    if not deleted.rowcount:
                        raise ValueError("记录不存在，请用 list 核对名称")
            except sqlite3.OperationalError:
                raise ValueError("本地历史库暂不可用，请刷新核对后再删除") from None
            return {"deleted": name}
        raise ValueError("操作不支持")

    def list_rows(self, args):
        search = clean(args.get("search", ""), 200)
        cursor = clean(args.get("cursor", ""), 32)
        end = day(args["to"]) if args.get("to") else date.today()
        start = day(args["from"]) if args.get("from") else end.replace(month=1, day=1)
        if start > end:
            raise ValueError("开始日期不能晚于结束日期")
        date_filter = "substr(started,1,10) BETWEEN ? AND ?"
        if not args.get("from") and not args.get("to"):
            # Keep undated legacy records discoverable without an explicit filter.
            date_filter = f"({date_filter} OR started='')"
        filters = ["instr(lower(name||' '||alias||' '||note),lower(?))>0", date_filter]
        params = [search, start.isoformat(), end.isoformat()]
        status = {"sync_from": start.isoformat(), "sync_to": end.isoformat()}
        if not cursor:
            try:
                status.update(self.sync(start, end))
            except ValueError as exc:
                status["warning"] = f"{exc}。仅显示本地记录"
            except sqlite3.OperationalError:
                status["warning"] = "历史同步未完成，仅显示本地记录，请稍后刷新"
        try:
            return self._read_page(filters, params, cursor, status)
        except sqlite3.OperationalError:
            # Do not report an empty history when we could not read the database.
            raise ValueError("暂时无法读取本地历史记录，请稍后重试") from None

    def _read_page(self, filters, params, cursor, status):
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
            rows.extend(client.history_records(max(start, date(year, 1, 1)), min(end, date(year, 12, 31))))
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
        return {"origin":source_id(client.base_url),"synced":len(rows)-skipped,"skipped":skipped}
