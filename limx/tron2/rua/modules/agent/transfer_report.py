"""Read selected RUA conversations, print a Markdown report, never issue a control request.

python3 -m rua.modules.agent.transfer_report conv_123456789abc conv_abcdef123456
"""

from __future__ import annotations

import argparse
from collections import Counter
from dataclasses import dataclass
from html import escape
import json
import math
import re
from urllib.request import urlopen

LEVELS = {"upper": "上高台 upper", "lower": "回低台 lower", "unknown": "方向未知"}
MODES = {"confirm": "单步确认", "auto": "自动", "readonly": "只读"}
CHECKS = {"verified": "通过", "failed": "未通过", "unknown": "未确认"}


@dataclass
class Transfer:
    cid: str
    turn: int
    seq: int
    destination: str
    mode: str
    result: dict | None = None

    @property
    def data(self):
        return ((self.result or {}).get("result") or {}).get("data") or {}

    @property
    def status(self):
        return ((self.result or {}).get("result") or {}).get("status", "无回执")

    @property
    def physical(self):
        return self.status != "rejected" and bool(self.data.get("steps"))

    @property
    def check(self):
        # Never promote a raw success if the agent downgraded conflicting evidence.
        return (self.result or {}).get("verification") or self.data.get("verification") or {}

    @property
    def outcome(self):
        value = self.check.get("status")
        if not self.physical or not str(self.check.get("reason") or "").strip():
            return "unknown"
        if value == "verified" and self.status in ("completed", "ok") and not self.result.get("is_error"):
            return "verified"
        return "failed" if value == "failed" else "unknown"


def summarize(detail):
    cid = detail["conversation"]["id"]
    calls, plans, modes = {}, {}, {}
    attempts, models, model_times, tool_times, notes = [], [], [], [], []
    aligned = 0
    for row in detail["messages"]:
        turn = row["turn_index"]
        if row["role"] == "assistant":
            model_times.append(row.get("elapsed_s"))
            models.append((row.get("usage") or {}).get("model") or "未记录")
        for b in row["blocks"]:
            if b["type"] == "text" and row["role"] == "user":
                modes.setdefault(turn, MODES.get(b.get("mode"), "未记录"))
            elif b["type"] == "tool_use":
                name, args = b["name"], b["input"]
                item = None
                if name == "transfer_upright":
                    if args.get("align_only") is True:
                        aligned += 1
                    else:
                        dest = plans.get(str(args.get("plan_id")), "unknown")
                        item = Transfer(cid, turn, row["seq"], dest, modes.get(turn, "未记录"))
                        attempts.append(item)
                calls[turn, b["id"]] = (name, args, item)
            elif b["type"] == "tool_result":
                tool_times.append(b.get("elapsed_s"))
                name, args, item = calls.pop((turn, b["tool_use_id"]), (None, {}, None))
                if name != b["tool_name"]:
                    notes.append(f"#{row['seq']} 回执缺少对应调用")
                    continue
                data = b["result"].get("data") or {}
                if name == "inspect_tabletop":
                    dest = data.get("destination") or args.get("destination")
                    if dest in ("upper", "lower"):
                        if data.get("plan_id"):
                            plans[data["plan_id"]] = dest
                        else:
                            notes.append(
                                f"#{row['seq']} {dest} 预演无计划 · "
                                + str(data.get("unavailable") or b["result"].get("status"))
                            )
                if item is not None:
                    item.result = b
    begin = detail["conversation"].get("created_at")
    end = (detail["messages"][-1] if detail["messages"] else {}).get("created_at")
    duration = None
    if (
        len(modes) == 1
        and detail["conversation"].get("status") == "idle"
        and isinstance(begin, (int, float))
        and isinstance(end, (int, float))
        and end >= begin
    ):
        duration = end - begin
    return dict(
        cid=cid,
        duration=duration,
        attempts=attempts,
        aligned=aligned,
        notes=notes,
        models=", ".join(dict.fromkeys(models)),
        modes=", ".join(dict.fromkeys(modes.values())),
        model_times=model_times,
        tool_times=tool_times,
        status=detail["conversation"].get("status", "—"),
    )


def times(values):
    recorded = [v for v in values if v is not None]
    return f"{sum(recorded):.2f} ({len(recorded)}/{len(values)})" if recorded else f"— (0/{len(values)})"


def line(*cells):
    def safe(value):
        return escape(" ".join(str(value).split())).replace("|", "&#124;") or "—"

    return "| " + " | ".join(map(safe, cells)) + " |"


def report(details):
    dialogs = [summarize(d) for d in details]
    attempts = [a for d in dialogs for a in d["attempts"]]
    aligned = sum(d["aligned"] for d in dialogs)
    lines = [
        "# RUA 直立搬运验收",
        "",
        f"选取 {len(dialogs)} 个对话，共 {len(attempts)} 次完整搬运请求，另有 {aligned} 次仅对准。",
        "",
        "| 目的层 | 对话通过 / 请求对话 | 物理尝试 | 通过 | 未通过 | 未确认 | 物理通过率 | 无动作证据 |",
        "|---|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for dest, label in LEVELS.items():
        selected = [a for a in attempts if a.destination == dest]
        if not selected and dest == "unknown":
            continue
        final = {a.cid: a for a in selected}
        passed = sum(a.outcome == "verified" for a in final.values())
        outcomes = Counter(a.outcome for a in selected if a.physical)
        n = sum(outcomes.values())
        rate = f"{outcomes['verified'] / n:.1%}" if n else "—"
        lines.append(
            line(
                label,
                f"{passed}/{len(final)}" if final else "—",
                n,
                outcomes["verified"],
                outcomes["failed"],
                outcomes["unknown"],
                rate,
                len(selected) - n,
            )
        )
    lines += [
        "",
        "## 对话与耗时",
        "",
        "| 对话 | 模型 | 模式 | 模型秒 | 工具秒 | 单指令整轮秒 | 状态 |",
        "|---|---|---|---:|---:|---:|---|",
    ]
    for d in dialogs:
        lines.append(
            line(
                d["cid"],
                d["models"],
                d["modes"],
                times(d["model_times"]),
                times(d["tool_times"]),
                f'{d["duration"]:.2f}' if d["duration"] is not None else "—",
                d["status"],
            )
        )
    lines.append(
        line(
            "合计",
            "",
            "",
            times([t for d in dialogs for t in d["model_times"]]),
            times([t for d in dialogs for t in d["tool_times"]]),
            times([d["duration"] for d in dialogs]),
            "",
        )
    )
    lines += [
        "",
        "## 完整搬运请求",
        "",
        "| 对话 / 指令 / 消息 | 方向 | 模式 | 动作步数 | 工具秒 | 执行 / 阶段 | 验收 | 依据 |",
        "|---|---|---|---:|---:|---|---|---|",
    ]
    for a in attempts:
        elapsed = (a.result or {}).get("elapsed_s")
        reason = a.check.get("reason") or ""
        if not reason and a.result and a.status != "rejected":
            reason = a.result["result"].get("message", "")
        lines.append(
            line(
                f"{a.cid} / {a.turn} / #{a.seq}",
                a.destination,
                a.mode,
                len(a.data.get("steps") or []),
                f"{elapsed:.2f}" if elapsed is not None else "—",
                a.status + " / " + a.data.get("phase", "—"),
                CHECKS[a.outcome],
                reason,
            )
        )
    locations = []
    for a in attempts:
        placed = a.data.get("placed")
        if placed is None and len(a.data.get("after") or []) == 1:
            placed = a.data["after"][0]
        if a.outcome != "verified" or not placed:
            continue
        try:
            target = a.data["plan"]["landing_mm"]
            top = placed["top_mm"]
            first = a.data["released_top"]
            if any(len(point) != 3 for point in (target, top, first)):
                continue
            xy, change = math.dist(target[:2], top[:2]), math.dist(first, top)
        except (KeyError, ValueError, TypeError):
            continue
        locations.append(line(f"{a.cid} / #{a.seq}", a.destination, f"{xy:.2f}", f"{change:.2f}"))
    if locations:
        lines += [
            "",
            "## 撤爪后观测",
            "",
            "| 对话 / 消息 | 方向 | 瓶盖相对计划落点水平偏差 mm | 两次瓶盖三维位置差 mm |",
            "|---|---|---:|---:|",
            *locations,
            "",
            "只列验收通过且目标唯一、测量完整的记录。瓶盖偏差包含深度测量噪声，不能等同于瓶底定位精度。",
            "",
        ]
    notes = [f"- {d['cid']} · {escape(' '.join(note.split()))}" for d in dialogs for note in d["notes"]]
    if notes:
        lines += ["", *notes]
    lines += [
        "",
        "## 统计口径",
        "",
        "- 按 inspect_tabletop 的 plan_id 关联方向。每个方向按对话最后一次完整搬运请求判定，同一对话可跨两组。",
        "- 完整请求指 transfer_upright 且未设 align_only=true。回执有动作步骤才计物理尝试，含中断和重试。拒绝、缺回执或无步骤单列，不能据此断言没有运动。",
        "- 物理通过率为明确验收通过数除以物理尝试数，未确认计入分母。仅对准、仅预演及未发起搬运的任务不计入通过率。",
        "- 单指令整轮按新建对话到最后消息的时间差计算，含采集、调度和可能的人工等待，仅统计空闲的单指令对话。",
        "- 模式来自各指令记录。模型与工具耗时合计含所选对话全部已记录的模型回复和工具回执，含预演与对准。括号为有计时条数 / 总条数。人工等待、无记录的请求和摘要耗时不计。",
    ]
    return "\n".join(lines)


def main(argv=None):
    parser = argparse.ArgumentParser(description="只读汇总 RUA 搬运对话，输出 Markdown")
    parser.add_argument("ids", nargs="+", help="对话 ID，例如 conv_123456789abc")
    parser.add_argument("--base-url", default="http://127.0.0.1:15795", help="RUA Web 根地址")
    args = parser.parse_args(argv)
    details = []
    for cid in dict.fromkeys(args.ids):
        if not re.fullmatch(r"conv_[a-zA-Z0-9_-]+", cid):
            parser.error(f"无效对话 ID {cid}")
        try:
            with urlopen(f"{args.base_url.rstrip('/')}/api/agent/conversations/{cid}", timeout=15) as res:
                detail = json.load(res)
            if detail["conversation"]["id"] != cid or not isinstance(detail["messages"], list):
                raise ValueError("返回的对话不匹配")
            details.append(detail)
        except (OSError, ValueError, KeyError, TypeError) as exc:
            parser.error(f"读取 {cid} 失败，未生成不完整统计。{exc}")
    print(report(details))


if __name__ == "__main__":
    main()
