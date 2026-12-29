"""Local history workbench. The sole ISW request is a history lookup."""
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

PROTOCOL = "motus.workbench/1"
ACTIONS = ["open", "list", "detail", "create", "update", "delete", "sync", "check", "info", "stop"]
COLUMNS = "id,source,name,alias,started,ended,result,note,revision"
FIELDS = {"name": 200, "alias": 200, "started": 32, "ended": 32, "result": 10, "note": 2000}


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


def summary(row):
    item = {key: row[key] for key in COLUMNS.split(",")}
    item["remote"] = bool(item.pop("source"))
    return item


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
        return tool(self.name, "processor", "Experiment history and record review (no hardware execution)", {
            "type": "object", "required": ["action"],
            "properties": {"action": {"type": "string", "enum": ["open"],
                                      "oneOf": [{"const": "open", "title": "Open history"}]}},
            "x-action-params": {"open": {"params": [], "description": "Open experiment history"}},
            "x-workbench": {"protocol": PROTOCOL, "title": "PrepALL · Experiment history",
                            "entry": "open", "actions": ACTIONS},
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
        return db

    def dispatch(self, action, args):
        if action == "config":
            return {"state": "unsupported"}
        if action in ("start", "stop", "info"):
            if action != "info":
                getattr(self, action)()
            return {"state": "idle" if self.stopped else "ready", "busy": False}
        if self.stopped or action not in ACTIONS:
            raise ValueError("历史卡已停止或操作不支持")
        if action == "open":
            return {"protocol": PROTOCOL, "html": Path(__file__).with_name("history.html").read_text("utf-8")}
        if action == "sync":
            return self.sync(args)
        with closing(self.connect()) as db, db:
            if action == "list":
                return self.list_rows(db, args)
            if action == "create":
                values = self.values(args)
                key = uuid4().hex
                db.execute("""INSERT INTO history(id,name,alias,started,ended,result,note)
                              VALUES(?,?,?,?,?,?,?)""", (key, *values))
                return {"id": key}
            key = clean(args.get("id"), 64)
            row = db.execute("SELECT * FROM history WHERE id=?", (key,)).fetchone()
            if not row:
                raise ValueError("记录已不存在，请刷新列表")
            if action == "detail":
                return summary(row)
            if row["revision"] != args.get("revision"):
                raise ValueError("记录已更新，请重新选择")
            if action == "check":
                # Deliberately limited to historical metadata. Never resolve paths or execute.
                missing = [label for k, label in (("name", "原始名称"), ("started", "开始时间"),
                           ("ended", "结束时间")) if not row[k]]
                if row["result"] == "unknown":
                    missing.append("运行结果")
                if row["ended"] and row["started"] > row["ended"]:
                    missing.append("起止时间顺序异常")
                return {"missing": missing, "executed": False, "snapshot_verified": False}
            if action == "delete":
                if args.get("confirmed") is not True:
                    raise ValueError("请确认删除本地记录")
                cur = db.execute("DELETE FROM history WHERE id=? AND revision=?", (key, row["revision"]))
            elif row["source"]:
                cur = db.execute("UPDATE history SET alias=?,note=?,revision=revision+1 WHERE id=? AND revision=?",
                                 (clean(args.get("alias",""),200), clean(args.get("note",""),2000),key,row["revision"]))
            else:
                cur = db.execute("""UPDATE history SET name=?,alias=?,started=?,ended=?,result=?,note=?,
                                  revision=revision+1 WHERE id=? AND revision=?""",
                                 (*self.values(args), key, row["revision"]))
            if cur.rowcount != 1:
                raise ValueError("记录已变更，请刷新")
            return {"id": key}

    @staticmethod
    def values(args):
        name, alias, start, end, result, note = (clean(args.get(k, ""), n) for k,n in FIELDS.items())
        if not name or result not in ("ok","fail","unknown"):
            raise ValueError("请填写记录名称并选择结果")
        start, end = stamp(start), stamp(end)
        if start and end and end < start:
            raise ValueError("结束时间不能早于开始时间")
        return name, alias, start, end, result, note

    @staticmethod
    def list_rows(db, args):
        filters, params = [], []
        q = clean(args.get("q", ""), 200)
        if q:
            filters.append("instr(lower(name||' '||alias||' '||note),lower(?))>0")
            params.append(q)
        for field, op in (("from",">="),("to","<=")):
            if args.get(field):
                filters.append(f"started!='' AND substr(started,1,10){op}?")
                params.append(day(args[field]).isoformat())
        if args.get("result"):
            filters.append("result=?")
            params.append(clean(args["result"], 10))
        where = " WHERE " + " AND ".join(filters) if filters else ""
        count = db.execute("SELECT count(*) FROM history"+where,params).fetchone()[0]
        page = max(1,min(int(args.get("page",1)),(count+9)//10))
        rows = db.execute("SELECT "+COLUMNS+" FROM history"+where+
                          " ORDER BY started DESC,rowid DESC LIMIT 10 OFFSET ?", (*params,(page-1)*10))
        return {"total":count,"page":page,"rows":[summary(r) for r in rows]}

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
                db.execute("""INSERT INTO history(id,source,original,name,started,ended,result)
                    VALUES(?,?,?,?,?,?,?) ON CONFLICT(source,original) DO UPDATE SET
                    name=excluded.name,started=excluded.started,ended=excluded.ended,
                    result=excluded.result,revision=history.revision+1""",
                    (uuid4().hex,client.base_url,str(raw["id"]).strip(),str(raw.get("ExperimentName") or "").strip()[:200],
                     time_field("StartTime"),time_field("EndTime"),result))
        return {"synced":len(rows)-skipped,"skipped":skipped}
