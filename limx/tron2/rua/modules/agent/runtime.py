"""Single-active-instruction Agent runtime implementing AgentPort."""

from __future__ import annotations

import asyncio
import logging
import math
from typing import Any, Dict, Optional
import uuid

from fastapi import HTTPException

from ...core import conversation
from .compaction import (
    build_anthropic_messages,
    estimate_context_tokens,
    find_compaction_split,
    format_messages_for_compaction,
    verification_text,
)
from .observe import Observer
from .store import AgentStore

VALID_MODES = frozenset({"confirm", "auto", "readonly"})


def action_verification(result: Dict[str, Any]) -> Dict[str, str]:
    """An execution receipt alone never verifies a physical effect."""
    data = result.get("data")
    check = data.get("verification") if isinstance(data, dict) else None
    if isinstance(check, dict):
        status, reason = check.get("status"), check.get("reason")
        if status in ("verified", "failed", "unknown") and isinstance(reason, str) and reason.strip():
            if status == "verified" and (
                result.get("status") not in ("completed", "ok")
                or result.get("failure_reason")
                or result.get("settled") is False
                or result.get("target_reached") is False
                or result.get("clipped")
            ):
                return dict(status="unknown", reason="验收与执行回执矛盾，请重新观测")
            return dict(status=status, reason=reason.strip())
    if result.get("status") == "empty_grasp":
        return dict(status="failed", reason="疑似空抓，未通过夹持检查")
    return dict(status="unknown", reason="无独立验收证据")


def transfer_hold(result: Dict[str, Any]) -> Optional[str]:
    data = result.get("data") or {}
    if data.get("released") is True or data.get("grasp") == "empty":
        return None
    # These errors originate before Transfer.run starts. In-skill interruptions
    # return structured grasp/release state, not these registry error codes.
    if result.get("status") == "error" and result.get("code") in (
        "invalid_arguments",
        "tool_disabled",
        "scene_mismatch",
    ):
        return None
    return data.get("arm") if data.get("arm") in ("left", "right") else "both"


def hold_warning(arm: str) -> str:
    label = {"left": "左爪", "right": "右爪", "both": "双爪"}[arm]
    return (
        f"搬运中断，{label}可能仍持物。已停止 RUA 动作，可只读观察。"
        f"请先人工确认物体已获支撑并安全处理，待{label}充分张开、双臂静止后再发指令。"
    )


class Runtime(Observer):
    """One active instruction at a time. Implements AgentPort for Motus bridge and Web UI."""

    def __init__(self, directory, snapshot, models, robot, actions) -> None:
        self.store = AgentStore(directory)
        self.store.reset_stale_running_conversations()
        self.snapshot = snapshot
        self.models = models
        self.robot = robot
        self.actions = actions
        self.listeners: set[asyncio.Event] = set()
        self.active: Optional[str] = None
        self.active_mode: Optional[str] = None
        self.active_instruction: str = ""
        self.task: Optional[asyncio.Task] = None
        self.pending: Any = None
        self.stop: Optional[asyncio.Event] = None
        self.phase: str = ""
        self.draft: str = ""
        self.owns_robot: bool = False
        self._run_lock = asyncio.Lock()

    def notify(self, text: str = "") -> None:
        self.draft += text
        for event in self.listeners:
            event.set()

    def progress(self, phase: str) -> None:
        self.phase, self.draft = phase, ""
        self.notify()

    def status(self) -> Dict[str, Any]:
        return dict(
            active=self.active,
            active_mode=self.active_mode,
            instruction=self.active_instruction,
            phase=self.phase,
            draft=self.draft,
            transfer_guard=self.store.transfer_guard(),
            pending=self.pending[0] if self.pending else None,
        )

    def conversation(self, cid: str) -> Dict[str, Any]:
        conv = self.store.get_conversation(cid)
        if not conv:
            raise HTTPException(404, "未找到对话")
        return conv

    def context(self, cid: str, cfg: Dict[str, Any], preview: bool = False) -> Dict[str, Any]:
        conv = self.conversation(cid)
        rows = self.store.list_messages(cid, after_seq=conv["summary_up_to_seq"])
        options = {
            k: cfg[k]
            for k in (
                "keep_recent_image_rounds",
                "image_evict_batch_rounds",
                "pin_initial_images",
                "pin_gripper_keyframes",
                "enable_observation_masking",
                "observation_mask_keep_rounds",
                "prompt_caching",
            )
        }
        messages, stats = build_anthropic_messages(
            rows,
            summary=conv["summary"],
            store=self.store,
            redact_images_for_preview=preview,
            **options,
        )
        allowed = cfg.get("tool_names")
        tools = [
            t
            for t in self.actions.export_anthropic_tools()
            if t["name"] not in cfg["disabled_tools"] and (allowed is None or t["name"] in allowed)
        ]
        guard = self.store.transfer_guard()
        if cfg["mode"] == "readonly" or guard:
            tools = [t for t in tools if not self.actions.get_tool(t["name"]).modifies_robot_state]
        system = cfg["prefix"] + (conv["system_prompt_override"] or cfg["system_prompt"])
        if guard:
            system += "\n" + hold_warning(guard)
        system += (
            "\n仅可使用本轮实际提供的工具。一次只调用一个工具。图像或状态不足时不要盲动。"
            "仅用本次指令、最近一次动作之后的新观测判断现状。历史位置与过程图不可用作当前落点。"
            "completed 仅表示工具执行结束。动作验收只覆盖该子目标，failed 或 unknown 时不能宣称已通过。"
            "最终按用户全部要求逐项核对证据，缺证据时说明未确认的部分。"
        )
        limit = int(cfg["model_context_window"] * cfg["auto_compact_ratio"])
        return dict(
            messages=messages,
            system=system,
            tools=tools,
            stats=stats,
            model=cfg["model"],
            mode=cfg["mode"],
            estimated_tokens=estimate_context_tokens(system, tools, messages),
            threshold=min(limit, cfg["auto_compact_cap_tokens"] or limit),
        )

    def prepare(self, mode: Optional[str], profile_id: Optional[str] = None):
        cfg = dict(self.snapshot())
        if profile_id is not None:
            cfg["profile_id"] = profile_id
        try:
            session = self.models.dialogue(cfg["profile_id"] or None)
        except ValueError as exc:
            raise HTTPException(409, str(exc)) from None
        effective_mode = mode or cfg["execution_mode"]
        if effective_mode not in VALID_MODES:
            raise HTTPException(422, f"不支持的执行模式: {effective_mode}")
        cfg.update(
            mode=effective_mode,
            model=session.model,
            prefix=(session.prefix + "\n" if session.prefix else ""),
        )
        return cfg, session

    def start(
        self,
        cid: str,
        instruction: str,
        mode: Optional[str],
        compact: bool = False,
        *,
        tool_names=None,
        profile_id: Optional[str] = None,
    ) -> None:
        self.conversation(cid)
        if self.active:
            raise HTTPException(409, "已有对话在运行")
        cfg, session = self.prepare(mode, profile_id)
        if tool_names is not None:
            cfg["tool_names"] = list(dict.fromkeys(tool_names))
        self.active_mode = cfg["mode"]
        self.active_instruction = "" if compact else instruction
        self.active, self.stop = cid, asyncio.Event()
        self.store.update_conversation(cid, status="running", last_error=None)
        self.progress("准备中")
        self.task = asyncio.create_task(self.run(cid, instruction, cfg, session, compact))

    async def run_instruction(self, instruction: str, *, mode: Optional[str] = None) -> Dict[str, Any]:
        """AgentPort entry point: replace any active run and start a new conversation."""
        text = instruction.strip() if isinstance(instruction, str) else ""
        if not text:
            raise ValueError("请填写任务指令")
        async with self._run_lock:
            while self.active:
                await self.cancel(wait=True)
            conv = self.store.create_conversation(title=text[:32])
            try:
                self.start(conv["id"], text, mode)
            except HTTPException as exc:
                self.store.delete_conversation(conv["id"])
                raise ValueError(str(exc.detail)) from None
            return {
                "state": "running",
                "instruction": text,
                "conversation_id": conv["id"],
            }

    async def cancel(self, *, wait: bool = False) -> Dict[str, Any]:
        task = self.task
        if self.active and self.stop is not None:
            already_stopping = self.stop.is_set()
            self.stop.set()
            if not already_stopping:
                self.progress("已请求停止")
                if self.owns_robot:
                    await self.robot.cancel_motion()
        if wait and task is not None and not task.done():
            await asyncio.gather(task, return_exceptions=True)
        return self.status()

    async def release_observed(self, arm: str) -> bool:
        """Read only. Require two fresh stationary, open-gripper samples under the motion claim."""
        sides = ("left", "right") if arm == "both" else (arm,)
        previous = []
        try:
            for sample in range(2):
                state = await asyncio.wait_for(self.robot.get_state(fresh=True), timeout=4.0)
                dq = state["joints"]["dq"]
                if (
                    (self.stop and self.stop.is_set())
                    or not state["connected"]
                    or state["motion"]["busy"]
                    or not state["motion_readiness"]["ready"]
                    or len(dq) < 14
                    or not all(abs(v) < 0.07 for v in dq)
                    or not all(79 <= state["grippers"][s]["opening_mm"] <= 86 for s in sides)
                ):
                    return False
                positions = [tuple(state["eef"][s]["position_mm"]) for s in ("left", "right")]
                if sample:
                    return all(len(a) == 3 and math.dist(a, b) <= 2 for a, b in zip(positions, previous))
                previous = positions
                await asyncio.sleep(0.2)
        except Exception:
            return False
        return False

    async def interruptible(self, work):
        call = asyncio.ensure_future(work)
        cancel = asyncio.create_task(self.stop.wait())
        try:
            await asyncio.wait([call, cancel], return_when=asyncio.FIRST_COMPLETED)
            if self.stop.is_set():
                raise asyncio.CancelledError
            return await call
        finally:
            for task in (call, cancel):
                task.cancel()
            await asyncio.gather(call, cancel, return_exceptions=True)

    async def infer(self, session, cfg, system, messages, tools):
        blocks, usage, elapsed = await self.interruptible(
            session.complete(system, messages, tools, cfg, self.notify)
        )
        self.store.add_token_usage(
            self.active,
            **{
                k.replace("_input_tokens", "_tokens"): int(usage.get(k) or 0)
                for k in (
                    "input_tokens",
                    "output_tokens",
                    "cache_read_input_tokens",
                    "cache_creation_input_tokens",
                )
            },
        )
        return blocks, usage, elapsed

    async def compact(self, cid: str, cfg: Dict[str, Any], session, manual: bool) -> bool:
        conv = self.conversation(cid)
        rows = self.store.list_messages(cid, after_seq=conv["summary_up_to_seq"])
        split = find_compaction_split(rows, cfg["keep_recent_messages_on_compact"], allow_nearest=manual)
        if not split:
            if manual:
                raise ValueError("历史过短，没有可压缩的完整轮次")
            return False
        old, seq = split
        self.progress("压缩历史")
        text = conv["summary"] + "\n" + format_messages_for_compaction(old)
        blocks, _, _ = await self.infer(
            session,
            cfg,
            cfg["summary_prompt"],
            [dict(role="user", content=[dict(type="text", text=text)])],
            [],
        )
        summary = "".join(b.get("text", "") for b in blocks).strip()
        if not summary:
            raise ValueError("未生成摘要，已保留原记录")
        # A long instruction can cross several summary boundaries. Include these records
        # verbatim when crossing one, regardless of the summarizer's wording or truncation.
        turn = old[-1]["turn_index"]
        initial, last_action = self.store.compaction_anchors(cid, turn, seq)
        if (
            turn == rows[len(old)]["turn_index"]
            and initial
            and initial["blocks"]
            and initial["blocks"][0].get("type") == "text"
        ):
            summary += f"\n[第 {initial['turn_index']} 条用户原指令]\n" + initial["blocks"][0]["text"]
        if last_action:
            summary += f"\n[原始回执 #{last_action['seq']}] " + verification_text(last_action["blocks"][0])
        self.store.update_conversation(cid, summary=summary, summary_up_to_seq=seq)
        return True

    async def tool(self, cid: str, call: Dict[str, Any], cfg: Dict[str, Any], tools) -> Dict[str, Any]:
        name = call["name"]
        result: Dict[str, Any] = dict(
            type="tool_result",
            tool_name=name,
            tool_use_id=call["id"],
            images=[],
            is_error=True,
        )
        if not any(t["name"] == name for t in tools):
            raise ValueError("模型请求了未启用的工具，执行中断")
        write = self.actions.get_tool(name).modifies_robot_state
        if write and (guard := self.store.transfer_guard()):
            raise ValueError(hold_warning(guard))
        if write and cfg["mode"] == "confirm":
            future = asyncio.get_running_loop().create_future()
            self.pending = ({**call, "approval_id": uuid.uuid4().hex}, future)
            self.progress("等待单步确认")
            try:
                decision = await self.interruptible(future)
            finally:
                self.pending = None
            if not decision.approved:
                return dict(result, result={"status": "rejected", "message": decision.reason or "用户拒绝"})
        if self.stop.is_set():
            raise asyncio.CancelledError
        self.progress("执行 " + name)
        self.store.increment_counters(cid, tool_calls=1)
        transfer = write and name == "transfer_upright" and call["input"].get("align_only") is not True
        if transfer:
            # Persist before dispatch in case the process dies between closure and receipt.
            self.store.set_transfer_guard("both")
        token = conversation.set(cid)
        try:
            receipt = await self.actions.call_tool(name, call["input"], caller="agent")
        except ValueError as exc:
            # A composite action may already have moved before it raised. Reobserve it too.
            receipt = dict(
                result=dict(status="error", code=getattr(exc, "code", "tool_error"), message=str(exc))
            )
        finally:
            conversation.reset(token)
        out = dict(receipt["result"])
        if transfer:
            self.store.set_transfer_guard(transfer_hold(out))
        result.update(
            result=out,
            is_error=out.get("status") not in ("completed", "ok"),
            elapsed_s=receipt.get("elapsed_s"),
        )
        if write:
            result["verification"] = action_verification(out)
            if result["verification"]["status"] == "failed":
                result["is_error"] = True
        for image in receipt.get("tool_images", []):
            ref = self.store.save_observation_image(
                cid,
                "obs_" + uuid.uuid4().hex,
                "tool",
                image["jpeg_bytes"],
                width=image["width"],
                height=image["height"],
            )
            result["images"].append(dict(ref, label=image["label"], key=image.get("key")))
        if write and not self.stop.is_set():
            state, images, warnings = await self._capture_observation(cid, cfg)
            result["post_state"] = state
            result["images"].extend(images)
            if warnings:
                out["observation_warnings"] = warnings
        return result

    async def run(self, cid: str, instruction: str, cfg: Dict[str, Any], session, manual: bool) -> None:
        error = None
        try:
            if self.stop.is_set():
                return
            if manual:
                await self.compact(cid, cfg, session, True)
                return
            if cfg["mode"] != "readonly":
                self.robot.claim(self.stop)
                self.owns_robot = True
                if guard := self.store.transfer_guard():
                    if not await self.release_observed(guard):
                        raise ValueError(hold_warning(guard))
                    self.store.set_transfer_guard(None)
            conv = self.conversation(cid)
            turn = conv["turn_count"] + 1
            if turn == 1 and conv["title"] == "新对话":
                self.store.update_conversation(cid, title=instruction[:32])
            self.store.increment_counters(cid, turns=1)
            self.progress("采集观测")
            state, images, warnings = await self.interruptible(self._capture_observation(cid, cfg))
            initial = [dict(type="text", text=instruction, mode=cfg["mode"])]
            if cfg.get("profile_id"):
                initial[0]["profile_id"] = cfg["profile_id"]
            if cfg.get("tool_names") is not None:
                initial[0]["tool_names"] = cfg["tool_names"]
            if state:
                initial.append(dict(type="robot_state", state=state))
            if warnings:
                initial.append(dict(type="text", text="观测提示：" + " / ".join(warnings)))
            self.store.append_message(cid, "user", initial + images, turn_index=turn)
            seen: set[str] = set()
            for i in range(cfg["max_rounds_per_turn"]):
                if self.stop.is_set():
                    break
                ctx = self.context(cid, cfg)
                if cfg["auto_compact"] and ctx["estimated_tokens"] >= ctx["threshold"]:
                    if await self.compact(cid, cfg, session, False):
                        ctx = self.context(cid, cfg)
                self.progress(f"{session.model} · 第 {i + 1} 轮")
                blocks, usage, elapsed = await self.infer(
                    session, cfg, ctx["system"], ctx["messages"], ctx["tools"]
                )
                self.store.append_message(
                    cid,
                    "assistant",
                    blocks,
                    turn_index=turn,
                    usage=dict(usage, model=session.model),
                    elapsed_s=elapsed,
                )
                calls = [b for b in blocks if b["type"] == "tool_use"]
                if not calls:
                    return
                if len(calls) != 1 or calls[0]["id"] in seen:
                    raise ValueError("拒绝并行或重复工具请求")
                seen.add(calls[0]["id"])
                result = await self.tool(cid, calls[0], cfg, ctx["tools"])
                self.store.append_message(cid, "user", [result], turn_index=turn)
                if cfg["mode"] != "readonly" and (guard := self.store.transfer_guard()):
                    error = hold_warning(guard)
                    break
            else:
                error = "已达到本次指令轮数上限，可发送新指令继续"
        except asyncio.CancelledError:
            self.stop.set()
        except Exception as exc:
            logging.warning("RUA stopped: %s", type(exc).__name__)
            error = getattr(exc, "message", None) or (
                str(exc) if isinstance(exc, (ValueError, RuntimeError)) else "执行异常，请检查设备与模型配置"
            )
        finally:
            if self.owns_robot:
                self.robot.release()
                self.owns_robot = False
            if self.stop.is_set():
                guard = self.store.transfer_guard()
                error = hold_warning(guard) if guard else "已停止调度，请核对机器人实际状态"
            self.store.update_conversation(
                cid,
                status="error" if error and not self.stop.is_set() else "idle",
                last_error=error,
            )
            self.active = self.task = self.pending = self.active_mode = None
            self.active_instruction = ""
            self.progress("")
