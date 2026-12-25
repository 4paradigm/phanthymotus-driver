"""Comprehensive unit & integration tests for the decoupled RUA agent module."""

from __future__ import annotations

import asyncio
import io
import json
from pathlib import Path
import time
from types import SimpleNamespace
from typing import Any, Callable, Dict, List, Optional

from fastapi.testclient import TestClient
import httpx
import pytest

from limx.tron2.rua.core import ToolError, conversation, create_shell
from limx.tron2.rua.modules.agent import Agent, AgentStore, Runtime, install
from limx.tron2.rua.modules.agent import transfer_report as treport
from limx.tron2.rua.modules.agent.compaction import (
    build_anthropic_messages,
    compute_image_retention_plan,
    estimate_context_tokens,
    find_compaction_split,
    format_messages_for_compaction,
    slim_robot_state_summary,
    slim_tool_result_payload,
)
from limx.tron2.rua.modules.agent.observe import format_robot_state_for_llm
from limx.tron2.rua.modules.agent.runtime import action_verification, hold_warning, transfer_hold
from limx.tron2.rua.motus_bridge import create_motus_router


# ── Mock ports matching rua/core/ports.py ─────────────────────────────────────


def make_policy(**overrides: Any) -> Dict[str, Any]:
    cfg: Dict[str, Any] = {
        "profile_id": "primary",
        "system_prompt": "你是双臂机器人助手。",
        "summary_prompt": "请保留关键事实与验收结论。",
        "execution_mode": "confirm",
        "max_rounds_per_turn": 10,
        "stream": True,
        "prompt_caching": True,
        "inject_tcp_state": True,
        "inject_gripper_state": True,
        "inject_head_state": False,
        "inject_cameras": ["head", "left_wrist"],
        "camera_scale": "full",
        "keep_recent_image_rounds": 4,
        "image_evict_batch_rounds": 3,
        "pin_initial_images": True,
        "pin_gripper_keyframes": True,
        "enable_observation_masking": True,
        "observation_mask_keep_rounds": 5,
        "auto_compact": True,
        "model_context_window": 200000,
        "auto_compact_ratio": 0.75,
        "auto_compact_cap_tokens": 100000,
        "keep_recent_messages_on_compact": 6,
        "disabled_tools": [],
    }
    cfg.update(overrides)
    return cfg


def default_robot_state(**overrides: Any) -> Dict[str, Any]:
    state: Dict[str, Any] = {
        "connected": True,
        "serial": "TRON2_MOCK_01",
        "motion": {"busy": False},
        "motion_readiness": {"ready": True},
        "joints": {"dq": [0.0] * 14},
        "head": {"pitch_deg": 12.5, "yaw_deg": -4.0},
        "grippers": {
            "left": {"opening_mm": 82.0},
            "right": {"opening_mm": 82.0},
        },
        "eef": {
            "left": {
                "position_mm": [400.0, 120.0, -90.0],
                "euler_deg": [0.0, 30.0, 0.0],
                "axes_in_reference": {
                    "x": [0.0, 0.0, 1.0],
                    "y": [0.0, 1.0, 0.0],
                    "z": [-1.0, 0.0, 0.0],
                },
            },
            "right": {
                "position_mm": [400.0, -120.0, -90.0],
                "euler_deg": [0.0, 30.0, 0.0],
            },
        },
    }
    state.update(overrides)
    return state


class MockRobot:
    def __init__(
        self,
        *,
        state: Optional[Dict[str, Any]] = None,
        capture_fn: Optional[Callable[..., Any]] = None,
    ) -> None:
        self.operator_task: Optional[asyncio.Task] = None
        self.state = state if state is not None else default_robot_state()
        self._capture_fn = capture_fn
        self.claims: List[asyncio.Event] = []
        self.cancel_motion_calls = 0

    async def get_state(self, *, fresh: bool = False) -> Dict[str, Any]:
        return self.state

    async def capture_cameras(self, cameras: Optional[List[str]] = None, **kwargs: Any) -> Dict[str, Any]:
        names = list(cameras or [])
        if self._capture_fn is not None:
            return await self._capture_fn(names, **kwargs)
        return {
            "images": [{"camera": c, "width": 640, "height": 480} for c in names],
            "raw_bytes": {c: f"jpeg-{c}".encode() for c in names},
        }

    def claim(self, stop_event: asyncio.Event) -> None:
        self.claims.append(stop_event)

    def release(self) -> None:
        assert self.claims, "release() called without matching claim()"
        self.claims.pop()

    async def cancel_motion(self) -> Dict[str, Any]:
        self.cancel_motion_calls += 1
        return {"status": "cancelled"}


class MockActions:
    def __init__(
        self,
        tools: Optional[List[Dict[str, Any]]] = None,
        handler: Optional[Callable[..., Any]] = None,
    ) -> None:
        self._tools = {
            t["name"]: SimpleNamespace(
                name=t["name"],
                modifies_robot_state=bool(t.get("write", False)),
                enabled=bool(t.get("enabled", True)),
                description=t.get("description", t["name"]),
            )
            for t in (
                tools
                or [
                    {"name": "inspect_tabletop", "write": False},
                    {"name": "annotate_image_grid", "write": False},
                    {"name": "control_left_gripper", "write": True},
                    {"name": "control_right_gripper", "write": True},
                    {"name": "transfer_upright", "write": True},
                ]
            )
        }
        self._handler = handler
        self.calls: List[Dict[str, Any]] = []

    def set_tool_enabled(self, name: str, enabled: bool) -> None:
        self._tools[name].enabled = enabled

    def export_anthropic_tools(self) -> List[Dict[str, Any]]:
        return [
            {"name": t.name, "description": t.description, "input_schema": {"type": "object", "properties": {}}}
            for t in self._tools.values()
            if t.enabled
        ]

    def get_tool(self, name: str) -> Any:
        return self._tools[name]

    async def call_tool(self, name: str, args: Dict[str, Any], *, caller: str = "web") -> Dict[str, Any]:
        self.calls.append({"name": name, "args": args, "caller": caller, "conversation_id": conversation.get()})
        if self._handler is not None:
            return await self._handler(name, args, caller)
        return {
            "result": {
                "status": "completed",
                "data": {"verification": {"status": "verified", "reason": "mock 动作已完成"}},
            },
            "elapsed_s": 0.25,
        }


class MockModels:
    def __init__(
        self,
        sessions: Optional[Dict[str, Any]] = None,
        *,
        default_id: str = "primary",
        configured: bool = True,
    ) -> None:
        self.sessions = sessions or {}
        self.default_id = default_id
        self.configured = configured

    def catalog(self) -> Dict[str, Any]:
        profiles = [
            {
                "id": pid,
                "name": pid,
                "model": getattr(sess, "model", pid),
                "configured": self.configured,
            }
            for pid, sess in self.sessions.items()
        ]
        return {"default_id": self.default_id, "profiles": profiles}

    def dialogue(self, profile_id: Optional[str] = None) -> Any:
        pid = profile_id or self.default_id
        if pid not in self.sessions:
            raise ValueError("模型配置不存在")
        return self.sessions[pid]


def wait_status(client: TestClient, predicate: Callable[[Dict[str, Any]], Any], retries: int = 200) -> Dict[str, Any]:
    state: Dict[str, Any] = {}
    for _ in range(retries):
        state = client.get("/api/agent/status").json()
        if predicate(state):
            return state
        time.sleep(0.01)
    raise AssertionError(f"Condition not met; last status: {state}")


def img_ref(camera: str, **kwargs: Any) -> Dict[str, Any]:
    return {"type": "image_ref", "camera": camera, **kwargs}


# ── Store & observation unit tests ────────────────────────────────────────────


def test_store_lifecycle_and_observation_cleanup(tmp_path: Path):
    store = AgentStore(tmp_path)
    try:
        conv = store.create_conversation("测试对话", system_prompt_override=" 自定义提示 ")
        assert conv["title"] == "测试对话"
        assert conv["system_prompt_override"] == "自定义提示"

        ref = store.save_observation_image(conv["id"], "obs_01", "head", b"jpeg-bytes", width=640, height=480)
        assert ref["url"] == "/api/agent/observations/obs_01/head.jpg"
        assert store.load_observation_bytes("obs_01", "head") == b"jpeg-bytes"
        assert store.load_observation_bytes("../etc", "head") is None
        assert store.load_observation_bytes("obs_01", "HEAD!") is None
        with pytest.raises(ValueError):
            store.save_observation_image(conv["id"], "../bad", "head", b"x")

        store.update_conversation(conv["id"], status="running")
        assert store.reset_stale_running_conversations() == 1
        reset_conv = store.get_conversation(conv["id"])
        assert reset_conv["status"] == "idle" and "服务重启" in reset_conv["last_error"]

        store.set_transfer_guard("left")
        assert store.delete_conversation(conv["id"]) is True
        assert store.load_observation_bytes("obs_01", "head") is None
        assert store.transfer_guard() == "left"
    finally:
        store.close()

    reopened = AgentStore(tmp_path)
    try:
        assert reopened.transfer_guard() == "left"
        reopened.set_transfer_guard(None)
        assert reopened.transfer_guard() is None
    finally:
        reopened.close()


def test_format_robot_state_for_llm():
    assert format_robot_state_for_llm({}, include_tcp=False, include_gripper=False, include_head=False) is None
    offline = format_robot_state_for_llm({"connected": False})
    assert offline["connected"] is False and offline["ready"] is False

    raw = default_robot_state(motion_readiness={"ready": False, "reason": "急停按下"})
    formatted = format_robot_state_for_llm(raw, include_tcp=True, include_gripper=True, include_head=True)
    assert formatted["connected"] is True
    assert formatted["ready"] is False
    assert formatted["not_ready_reason"] == "急停按下"
    assert formatted["head"] == {"pitch_deg": 12.5, "yaw_deg": -4.0}
    assert formatted["left_arm"]["tcp_mm"] == [400.0, 120.0, -90.0]
    assert formatted["left_arm"]["pointing_dir_in_base"] == [1.0, 0.0, 0.0]
    assert formatted["left_arm"]["pointing_down_deg"] == 0.0
    assert formatted["left_arm"]["jaw_tilt_deg"] == 0.0
    assert formatted["left_arm"]["gripper_mm"] == 82.0


@pytest.mark.asyncio
async def test_tool_exception_still_reobserves_available_views(tmp_path: Path):
    async def capture(names, **kwargs):
        if names == ["left_wrist"]:
            raise TimeoutError("camera offline")
        return {"images": [{"camera": c, "width": 100, "height": 80} for c in names], "raw_bytes": {c: b"jpg" for c in names}}

    async def fail_tool(*args, **kwargs):
        raise ToolError("动作中断", code="motion_aborted")

    actions = MockActions(handler=fail_tool)
    robot = MockRobot(capture_fn=capture)
    rt = Runtime(tmp_path, make_policy, MockModels(), robot, actions)
    try:
        rt.stop = asyncio.Event()
        cid = rt.store.create_conversation()["id"]
        cfg = make_policy(
            mode="auto",
            inject_tcp_state=False,
            inject_gripper_state=False,
            inject_cameras=["head", "left_wrist", "right_wrist"],
        )
        result = await rt.tool(cid, {"id": "call_1", "name": "control_left_gripper", "input": {}}, cfg, [{"name": "control_left_gripper"}])
        assert result["is_error"] is True
        assert result["result"]["code"] == "motion_aborted"
        assert result["verification"]["status"] == "unknown"
        assert "left_wrist" in result["result"]["observation_warnings"][0]
        assert [img["camera"] for img in result["images"]] == ["head", "right_wrist"]
    finally:
        rt.store.close()


# ── Action verification & compaction / image windowing tests ──────────────────


@pytest.mark.parametrize(
    "payload, expected",
    [
        ({"status": "completed", "contact_likely": True}, "unknown"),
        ({"status": "empty_grasp"}, "failed"),
        ({"status": "interrupted", "data": {"verification": {"status": "verified", "reason": "已放下"}}}, "unknown"),
        ({"status": "completed", "settled": False, "data": {"verification": {"status": "verified", "reason": "ok"}}}, "unknown"),
        ({"status": "completed", "target_reached": False, "data": {"verification": {"status": "verified", "reason": "ok"}}}, "unknown"),
        ({"status": "completed", "clipped": True, "data": {"verification": {"status": "verified", "reason": "ok"}}}, "unknown"),
        ({"status": "completed", "data": {"verification": {"status": "verified"}}}, "unknown"),
        ({"status": "completed", "data": {"verification": {"status": "verified", "reason": "落位后稳定"}}}, "verified"),
        ({"status": "completed", "data": {"verification": {"status": "failed", "reason": "目标未移动"}}}, "failed"),
    ],
)
def test_action_verification(payload: Dict[str, Any], expected: str):
    assert action_verification(payload)["status"] == expected


def test_image_windowing_keyframes_and_previous_turn_isolation():
    rows = [
        {"turn_index": 1, "role": "user", "blocks": [{"type": "robot_state", "state": {"connected": True}}, img_ref("head")]},
        {"turn_index": 1, "role": "assistant", "blocks": [{"type": "text", "text": "收到"}]},
        {"turn_index": 2, "role": "user", "blocks": [{"type": "text", "text": "新指令，观测失败"}]},
    ]
    wire, stats = build_anthropic_messages(rows, summary="", store=None)
    assert stats["images_folded"] == 1 and stats["images_kept"] == 0
    assert "历史" in wire[0]["content"][0]["text"]
    rows[-1]["blocks"].append(img_ref("left_wrist"))
    plan, _ = compute_image_retention_plan(rows)
    assert plan == {2: {0}}

    pick_rows = [
        {"blocks": [img_ref("head")]},
        {
            "blocks": [
                {
                    "type": "tool_result",
                    "tool_name": "pick_top_down",
                    "result": {"arm": "right", "contact_likely": False},
                    "images": [
                        img_ref("tool", key="pick_bottom_right"),
                        img_ref("head"),
                        img_ref("left_wrist"),
                        img_ref("right_wrist"),
                    ],
                }
            ]
        },
        {"blocks": [img_ref("head")]},
    ]
    plan, stats = compute_image_retention_plan(pick_rows, keep_recent_image_rounds=1, image_evict_batch_rounds=1)
    assert plan[1] == {0, 3} and stats["keyframe_images"] == 2
    assert not compute_image_retention_plan(pick_rows, keep_recent_image_rounds=0)[0]

    # Gripper close keyframes (before + after wrist frame) in evicted batch
    grip_rows = [
        {"blocks": [img_ref("head")]},
        {"blocks": [img_ref("left_wrist"), img_ref("head")]},
        {
            "blocks": [
                {
                    "type": "tool_result",
                    "tool_name": "control_left_gripper",
                    "result": {"target_opening_mm": 15.0},
                    "images": [img_ref("left_wrist"), img_ref("right_wrist")],
                }
            ]
        },
        {"blocks": [img_ref("head")]},
    ]
    gplan, gstats = compute_image_retention_plan(grip_rows, keep_recent_image_rounds=1, image_evict_batch_rounds=2)
    assert gplan[1] == {0} and gplan[2] == {0} and gstats["keyframe_images"] == 2


def test_observation_masking_error_image_siblings_and_invariants(tmp_path: Path):
    store = AgentStore(tmp_path)
    try:
        cid = store.create_conversation()["id"]
        ref = store.save_observation_image(cid, "obs_err", "head", b"fakejpg", width=640, height=480)
        rows = [
            {"seq": 1, "turn_index": 1, "role": "user", "blocks": [{"type": "text", "text": "开始"}, {"type": "robot_state", "state": {"connected": True, "left_arm": {"tcp_mm": [1, 2, 3], "gripper_mm": 50}}}]},
            {"seq": 2, "turn_index": 1, "role": "assistant", "blocks": [{"type": "tool_use", "id": "t1", "name": "control_left_gripper", "input": {}}]},
            {"seq": 3, "turn_index": 1, "role": "user", "blocks": [{"type": "tool_result", "tool_use_id": "t1", "tool_name": "control_left_gripper", "is_error": True, "result": {"status": "error", "message": "失败"}, "images": [ref]}]},
            # Interrupted tool call without tool_result -> invariant must synthesize error tool_result
            {"seq": 4, "turn_index": 1, "role": "assistant", "blocks": [{"type": "tool_use", "id": "t_orphan", "name": "inspect_tabletop", "input": {}}]},
            {"seq": 5, "turn_index": 1, "role": "user", "blocks": [{"type": "text", "text": "继续"}]},
        ]
        wire, stats = build_anthropic_messages(
            rows,
            summary="",
            store=store,
            enable_observation_masking=True,
            observation_mask_keep_rounds=1,
            image_evict_batch_rounds=1,
        )
        assert stats["masked_obs_rounds"] == 1
        assert "[历史状态摘要]" in wire[0]["content"][1]["text"]
        # Error tool_result must contain text-only content; image placed as sibling in user message
        tr_msg = wire[2]["content"]
        assert tr_msg[0]["type"] == "tool_result" and tr_msg[0]["is_error"] is True
        assert all(b["type"] == "text" for b in tr_msg[0]["content"])
        assert any(b["type"] == "image" for b in tr_msg[1:])
        # Orphan tool_use got synthesized tool_result before "继续"
        last_user = wire[-1]["content"]
        assert last_user[0]["type"] == "tool_result" and last_user[0]["tool_use_id"] == "t_orphan"

        preview_wire, _ = build_anthropic_messages(rows, summary="", store=store, redact_images_for_preview=True)
        assert "<base64 head 640x480" in json.dumps(preview_wire)
        assert estimate_context_tokens("sys", [], preview_wire) > 200
    finally:
        store.close()


def test_slim_payload_transcript_bounds_and_compaction_split():
    check = {"status": "failed", "reason": "源位置仍可见目标"}
    result = {
        "status": "completed",
        "message": "m" * 400,
        "failure_reason": "x" * 300,
        "data": {"verification": check, **{f"v{i}": "text" * 100 for i in range(8)}},
    }
    slim = slim_tool_result_payload(result, max_chars=360)
    assert len(slim) <= 360 and json.loads(slim)["data"]["verification"] == check

    rows = [{"seq": 1, "role": "user", "blocks": [{"type": "text", "text": "只用左臂"}]}]
    rows.extend({"seq": i + 2, "role": "assistant", "blocks": [{"type": "text", "text": "x" * 400}]} for i in range(80))
    rows.append({"seq": 82, "role": "user", "blocks": [{"type": "tool_result", "result": result, "verification": check}]})
    text = format_messages_for_compaction(rows, max_chars=2000)
    assert len(text) <= 2000 and "只用左臂" in text and check["reason"] in text

    assert slim_robot_state_summary({"connected": False}) == "[历史机械臂状态: 离线]"
    # Split must never divide assistant(tool_use) -> user(tool_result)
    pair_rows = [
        {"seq": 1, "role": "user", "blocks": [{"type": "text", "text": "a"}]},
        {"seq": 2, "role": "assistant", "blocks": [{"type": "tool_use", "id": "1", "name": "see", "input": {}}]},
        {"seq": 3, "role": "user", "blocks": [{"type": "tool_result", "tool_use_id": "1", "result": {}}]},
        {"seq": 4, "role": "assistant", "blocks": [{"type": "tool_use", "id": "2", "name": "see", "input": {}}]},
        {"seq": 5, "role": "user", "blocks": [{"type": "tool_result", "tool_use_id": "2", "result": {}}]},
        {"seq": 6, "role": "assistant", "blocks": [{"type": "text", "text": "done"}]},
    ]
    split = find_compaction_split(pair_rows, keep_recent=2)
    assert split is not None
    old, up_to_seq = split
    assert old[-1]["role"] == "user" and up_to_seq == 3


@pytest.mark.asyncio
async def test_repeated_auto_and_manual_compaction_anchors(tmp_path: Path):
    requests: List[Any] = []

    async def complete(system, history, tools, settings, emit):
        if not tools:
            return [{"type": "text", "text": "摘要遗漏了关键证据"}], {}, 0.1
        requests.append(history)
        n = len(requests)
        if n == 5:
            return [{"type": "text", "text": "结束"}], {"input_tokens": 10, "output_tokens": 5}, 0.1
        return [{"type": "tool_use", "id": str(n), "name": "control_left_gripper" if n == 1 else "inspect_tabletop", "input": {}}], {}, 0.1

    async def call_tool(name, args, caller):
        data = {"verification": {"status": "failed", "reason": "源位置仍可见目标"}} if name == "control_left_gripper" else {}
        return {"result": {"status": "completed", "data": data}, "elapsed_s": 0.5}

    actions = MockActions(handler=call_tool)
    robot = MockRobot()
    models = MockModels({"primary": SimpleNamespace(model="stub", prefix="", complete=complete)})
    policy = lambda: make_policy(
        inject_cameras=[],
        inject_tcp_state=False,
        inject_gripper_state=False,
        auto_compact_cap_tokens=1,
        keep_recent_messages_on_compact=4,
        max_rounds_per_turn=5,
    )
    rt = Runtime(tmp_path, policy, models, robot, actions)
    try:
        cid = rt.store.create_conversation()["id"]
        rt.start(cid, "只用左臂移动", "auto")
        await rt.task
        assert not rt.conversation(cid)["last_error"]
        assert rt.conversation(cid)["summary_up_to_seq"] >= 5
        assert all("只用左臂移动" in str(req) and "源位置仍可见目标" in str(req) for req in requests[1:])
        first_res = rt.store.list_messages(cid)[2]["blocks"][0]
        assert first_res["verification"]["status"] == "failed" and first_res["is_error"] is True

        rt.start(cid, "", "readonly", compact=True)
        await rt.task
        conv = rt.conversation(cid)
        assert not conv["last_error"]
        assert "只用左臂移动" in conv["summary"] and "源位置仍可见目标" in conv["summary"]
    finally:
        rt.store.close()


# ── Transfer guard tests ──────────────────────────────────────────────────────


@pytest.mark.parametrize("grasp", ["uncertain", "possible", "following"])
def test_transfer_hold_possible_hold_stays_blocked(grasp: str):
    receipt = {"status": "interrupted", "data": {"arm": "left", "grasp": grasp, "released": False}}
    assert transfer_hold(receipt) == "left"


@pytest.mark.parametrize(
    "receipt",
    [
        {"status": "empty_grasp", "data": {"grasp": "empty", "released": False}},
        {"status": "interrupted", "data": {"grasp": "empty", "released": False}},
        {"status": "interrupted", "data": {"released": True}},
        {"status": "error", "code": "scene_mismatch"},
        {"status": "error", "code": "invalid_arguments"},
        {"status": "error", "code": "tool_disabled"},
    ],
)
def test_transfer_hold_cleared_on_release_or_preflight(receipt: Dict[str, Any]):
    assert transfer_hold(receipt) is None


@pytest.mark.asyncio
async def test_missing_transfer_receipt_guards_both_arms(tmp_path: Path):
    async def lose_receipt(*args, **kwargs):
        raise asyncio.CancelledError

    actions = MockActions(handler=lose_receipt)
    rt = Runtime(tmp_path, make_policy, MockModels(), MockRobot(), actions)
    rt.stop = asyncio.Event()
    try:
        cid = rt.store.create_conversation()["id"]
        call = {"name": "transfer_upright", "id": "a", "input": {"plan_id": "p1"}}
        with pytest.raises(asyncio.CancelledError):
            await rt.tool(cid, call, make_policy(mode="auto"), [{"name": "transfer_upright"}])
        assert rt.store.transfer_guard() == "both"
        with pytest.raises(ValueError, match="双爪"):
            await rt.tool(cid, {"name": "control_left_gripper", "id": "b", "input": {}}, make_policy(mode="auto"), [{"name": "control_left_gripper"}])
    finally:
        rt.store.close()


@pytest.mark.asyncio
async def test_transfer_guard_blocks_writes_until_manual_release_recovery(tmp_path: Path):
    menus: List[set[str]] = []
    state = default_robot_state(
        grippers={"left": {"opening_mm": 40.0}, "right": {"opening_mm": 0.0}},
    )
    robot = MockRobot(state=state)

    async def handle_tool(name, args, caller):
        if name == "transfer_upright":
            return {
                "result": {
                    "status": "interrupted",
                    "data": {"arm": "left", "phase": "carry", "grasp": "following", "released": False},
                }
            }
        return {"result": {"status": "completed"}}

    actions = MockActions(
        tools=[
            {"name": "transfer_upright", "write": True},
            {"name": "control_left_gripper", "write": True},
            {"name": "inspect_tabletop", "write": False},
        ],
        handler=handle_tool,
    )

    async def complete(system, history, tools, settings, emit):
        menu = {t["name"] for t in tools}
        menus.append(menu)
        executed = [c["name"] for c in actions.calls]
        if not executed:
            name = "transfer_upright"
        elif "control_left_gripper" in menu and "control_left_gripper" not in executed:
            name = "control_left_gripper"
        else:
            return [{"type": "text", "text": "观察完成"}], {}, 0.1
        return [{"type": "tool_use", "name": name, "id": str(len(menus)), "input": {}}], {}, 0.1

    models = MockModels({"primary": SimpleNamespace(model="stub", prefix="", complete=complete)})
    policy = lambda: make_policy(inject_cameras=[], inject_tcp_state=False, inject_gripper_state=False, max_rounds_per_turn=3)

    rt = Runtime(tmp_path, policy, models, robot, actions)

    async def run_once(cid: str, mode: str) -> Optional[str]:
        rt.start(cid, "观察或继续", mode)
        await rt.task
        assert not robot.claims
        return rt.conversation(cid)["last_error"]

    try:
        cid = rt.store.create_conversation()["id"]
        assert "仍持物" in (await run_once(cid, "auto") or "")
        assert [c["name"] for c in actions.calls] == ["transfer_upright"] and len(menus) == 1
        assert rt.store.list_messages(cid)[-1]["blocks"][0]["result"]["data"]["phase"] == "carry"

        # Survives conversation deletion and runtime restart
        rt.store.delete_conversation(cid)
        rt.store.close()
        rt = Runtime(tmp_path, policy, models, robot, actions)
        cid = rt.store.create_conversation()["id"]
        assert rt.status()["transfer_guard"] == "left"
        for mode in ("auto", "confirm"):
            assert "仍持物" in (await run_once(cid, mode) or "")

        # Readonly still works with only non-write tools
        assert await run_once(cid, "readonly") is None
        assert menus[-1] == {"inspect_tabletop"}

        # Open gripper, but moving joints still blocked
        state["grippers"]["left"]["opening_mm"] = 84.0
        state["joints"]["dq"][0] = 0.2
        assert "仍持物" in (await run_once(cid, "auto") or "")

        # Stationary, but disconnected still blocked
        state["joints"]["dq"][0] = 0.0
        state["connected"] = False
        assert "仍持物" in (await run_once(cid, "auto") or "")
        assert [c["name"] for c in actions.calls] == ["transfer_upright"]

        # Connected, stationary, open gripper -> guard clears and write succeeds
        state["connected"] = True
        assert await run_once(cid, "auto") is None
        assert [c["name"] for c in actions.calls] == ["transfer_upright", "control_left_gripper"]
        assert rt.status()["transfer_guard"] is None
    finally:
        rt.store.close()


# ── Multi-turn modes, HTTP routes, SSE & zero-auth header checks ──────────────


@pytest.mark.parametrize("decision", ["approve", "reject", "stop", "auto", "readonly"])
def test_http_routes_modes_observations_and_no_control_header(tmp_path: Path, decision: str):
    sent_histories: List[Any] = []
    robot = MockRobot()

    async def handle_tool(name, args, caller):
        assert caller == "agent"
        assert conversation.get() is not None
        return {
            "result": {"status": "completed", "data": {"verification": {"status": "verified", "reason": "抓取成功"}}},
            "elapsed_s": 0.4,
            "tool_images": [{"jpeg_bytes": b"tool-jpg", "width": 320, "height": 240, "label": "网格图", "key": "grid"}],
        }

    actions = MockActions(handler=handle_tool)

    async def complete(system, history, tools, settings, emit):
        sent_histories.append((history, {t["name"] for t in tools}))
        emit("思考中…")
        if len(sent_histories) == 1 and "control_left_gripper" in {t["name"] for t in tools}:
            return (
                [{"type": "tool_use", "id": "call_1", "name": "control_left_gripper", "input": {"opening_mm": 20}}],
                {"input_tokens": 120, "output_tokens": 30},
                0.2,
            )
        return [{"type": "text", "text": "任务结束"}], {"input_tokens": 80, "output_tokens": 15}, 0.1

    models = MockModels({"primary": SimpleNamespace(model="test-vlm", prefix="前缀", complete=complete)})
    policy = lambda: make_policy(inject_cameras=["head"])
    agent = Agent(tmp_path / "agent", policy, models, robot, actions)
    app = create_shell([agent.module()])

    with TestClient(app) as client:
        # Status always allows control with no X-RUA-Control header
        st = client.get("/api/agent/status").json()
        assert st["can_control"] is True
        assert st["model"] == "test-vlm"
        assert st["configured"] is True
        assert st["instruction"] == ""

        # Static web assets served and stripped of X-RUA-Control
        js_res = client.get("/tabs/agent/index.js")
        assert js_res.status_code == 200
        assert "X-RUA-Control" not in js_res.text
        assert client.get("/tabs/agent/style.css").status_code == 200

        cid = client.post("/api/agent/conversations", json={}).json()["id"]
        url = f"/api/agent/conversations/{cid}"

        # Empty whitespace instruction rejected with 422
        assert client.post(f"{url}/messages", json={"instruction": "   ", "mode": "auto"}).status_code == 422

        mode = decision if decision in ("auto", "readonly") else "confirm"
        # Works WITHOUT X-RUA-Control header
        assert client.post(f"{url}/messages", json={"instruction": "递一杯水", "mode": mode}).status_code == 200

        if mode == "confirm":
            pending_state = wait_status(client, lambda s: s["pending"] is not None)
            assert pending_state["instruction"] == "递一杯水"
            assert not actions.calls
            # Cannot send another message, edit, or delete while active
            assert client.post(f"{url}/messages", json={"instruction": "x", "mode": "auto"}).status_code == 409
            assert client.patch(url, json={"title": "改名"}).status_code == 409
            assert client.delete(url).status_code == 409

            if decision == "stop":
                stop_res = client.post(f"{url}/stop")
                assert stop_res.status_code == 200
            else:
                body = {"approval_id": pending_state["pending"]["approval_id"], "approved": decision == "approve", "reason": "不安全"}
                assert client.post(f"{url}/confirm", json=body).status_code == 200
                assert client.post(f"{url}/confirm", json=body).status_code == 409

        done = wait_status(client, lambda s: not s["active"])
        assert done["instruction"] == ""
        assert not robot.claims
        assert len(actions.calls) == int(decision in ("approve", "auto"))
        assert len(sent_histories) == (1 if decision in ("stop", "readonly") else 2)

        detail = client.get(url).json()
        assert detail["messages"][0]["blocks"][0]["mode"] == mode
        first_img = next(b for b in detail["messages"][0]["blocks"] if b["type"] == "image_ref")
        assert client.get(first_img["url"]).content == b"jpeg-head"

        if decision in ("approve", "auto"):
            tool_msg = detail["messages"][2]["blocks"][0]
            assert tool_msg["verification"]["status"] == "verified"
            tool_img = next(i for i in tool_msg["images"] if i["camera"] == "tool")
            assert client.get(tool_img["url"]).content == b"tool-jpg"

        # Context preview redacts base64 bytes
        ctx_res = client.get(f"{url}/context?mode=confirm")
        assert ctx_res.status_code == 200
        assert "<base64 " in ctx_res.text and "anBlZy1oZWFk" not in ctx_res.text

        # PATCH & DELETE work cleanly once idle
        patched = client.patch(url, json={"title": "重命名对话", "system_prompt_override": "覆盖"}).json()
        assert patched["title"] == "重命名对话" and patched["system_prompt_override"] == "覆盖"
        assert client.delete(url).json()["deleted"] is True
        assert client.get(first_img["url"]).status_code == 404
        assert client.get(url).status_code == 404


def test_per_instruction_tool_names_profile_and_invalid_calls(tmp_path: Path):
    sent_menus: List[set[str]] = []
    actions = MockActions(
        tools=[
            {"name": "annotate_image_grid", "write": False, "enabled": True},
            {"name": "zoom_camera_roi", "write": False, "enabled": False},
            {"name": "control_left_gripper", "write": True, "enabled": True},
            {"name": "control_right_gripper", "write": True, "enabled": True},
        ]
    )

    async def complete(system, history, tools, settings, emit):
        sent_menus.append({t["name"] for t in tools})
        if len(sent_menus) == 1:
            return [{"type": "tool_use", "name": "control_left_gripper", "id": "denied", "input": {}}], {}, 0.1
        if len(sent_menus) == 4:
            # Parallel tool calls must be rejected
            return [
                {"type": "tool_use", "name": "annotate_image_grid", "id": "p1", "input": {}},
                {"type": "tool_use", "name": "annotate_image_grid", "id": "p2", "input": {}},
            ], {}, 0.1
        return [{"type": "text", "text": "结束"}], {}, 0.1

    models = MockModels(
        {
            "fable52": SimpleNamespace(model="fable52", prefix="", complete=complete),
            "astra62": SimpleNamespace(model="astra62", prefix="", complete=complete),
        },
        default_id="fable52",
    )
    policy = lambda: make_policy(
        profile_id="fable52",
        disabled_tools=["control_right_gripper"],
        inject_cameras=[],
        inject_tcp_state=False,
        inject_gripper_state=False,
    )
    app = create_shell([install(tmp_path / "agent", policy, models, MockRobot(), actions)])

    with TestClient(app) as client:
        cid = client.post("/api/agent/conversations", json={}).json()["id"]
        url = f"/api/agent/conversations/{cid}"

        def send(mode: str, **kwargs: Any) -> Dict[str, Any]:
            assert client.post(f"{url}/messages", json={"instruction": "观察", "mode": mode, **kwargs}).status_code == 200
            wait_status(client, lambda s: not s["active"])
            return client.get(url).json()

        names = ["annotate_image_grid", "zoom_camera_roi", "control_right_gripper", "missing"]
        detail = send("auto", tool_names=names)
        assert detail["messages"][0]["blocks"][0]["tool_names"] == names
        assert "未启用" in detail["conversation"]["last_error"]
        assert detail["conversation"]["tool_call_count"] == 0

        detail = send("readonly", tool_names=["control_left_gripper", "annotate_image_grid"], profile_id="astra62")
        assert detail["messages"][-2]["blocks"][0]["profile_id"] == "astra62"
        assert detail["messages"][-1]["usage"]["model"] == "astra62"

        assert client.post(f"{url}/messages", json={"instruction": "观察", "mode": "readonly", "profile_id": "missing"}).status_code == 409

        detail = send("auto", tool_names=[])
        assert detail["messages"][-1]["usage"]["model"] == "fable52"

        detail = send("auto")
        assert "并行" in detail["conversation"]["last_error"]
        assert sent_menus[:3] == [{"annotate_image_grid"}, {"annotate_image_grid"}, set()]
        assert "control_left_gripper" in sent_menus[3] and "control_right_gripper" not in sent_menus[3]


@pytest.mark.asyncio
async def test_sse_events_stream_live_updates(tmp_path: Path):
    gate = asyncio.Event()

    async def complete(system, history, tools, settings, emit):
        emit("流式片段")
        await gate.wait()
        return [{"type": "text", "text": "完成"}], {}, 0.1

    models = MockModels({"primary": SimpleNamespace(model="sse-model", prefix="", complete=complete)})
    policy = lambda: make_policy(inject_cameras=[], inject_tcp_state=False, inject_gripper_state=False)
    agent = Agent(tmp_path / "agent", policy, models, MockRobot(), MockActions())
    app = create_shell([agent.module()])

    chunks: asyncio.Queue[Dict[str, Any]] = asyncio.Queue()
    disconnect = asyncio.Event()

    async def receive():
        await disconnect.wait()
        return {"type": "http.disconnect"}

    async def send(message: Dict[str, Any]):
        await chunks.put(message)

    scope = {
        "type": "http",
        "asgi": {"version": "3.0"},
        "http_version": "1.1",
        "method": "GET",
        "scheme": "http",
        "path": "/api/agent/events",
        "raw_path": b"/api/agent/events",
        "query_string": b"",
        "headers": [],
        "client": ("127.0.0.1", 12345),
        "server": ("127.0.0.1", 15795),
    }

    asgi_task = asyncio.create_task(app(scope, receive, send))
    try:
        start = await asyncio.wait_for(chunks.get(), timeout=2.0)
        assert start["type"] == "http.response.start"
        assert start["status"] == 200
        headers = {k.lower(): v for k, v in start["headers"]}
        assert headers[b"content-type"].startswith(b"text/event-stream")

        first = await asyncio.wait_for(chunks.get(), timeout=2.0)
        initial_payload = json.loads(first["body"].decode().removeprefix("data: ").strip())
        assert initial_payload["active"] is None
        assert initial_payload["instruction"] == ""

        res = await agent.runtime.run_instruction("测试流式", mode="readonly")
        assert res["state"] == "running"

        seen_draft = False
        for _ in range(12):
            msg = await asyncio.wait_for(chunks.get(), timeout=2.0)
            text = msg.get("body", b"").decode()
            if text.startswith("data: "):
                payload = json.loads(text[6:].strip())
                if payload["instruction"] == "测试流式" and payload["draft"] == "流式片段":
                    seen_draft = True
                    break
        assert seen_draft

        disconnect.set()
        await asyncio.wait_for(asgi_task, timeout=2.0)
        assert len(agent.runtime.listeners) == 0
    finally:
        gate.set()
        disconnect.set()
        if not asgi_task.done():
            asgi_task.cancel()
            await asyncio.gather(asgi_task, return_exceptions=True)
        await agent.runtime.cancel(wait=True)
        agent.runtime.store.close()


def test_http_compact_and_max_rounds_limit(tmp_path: Path):
    step = 0

    async def complete(system, history, tools, settings, emit):
        nonlocal step
        if not tools:
            return [{"type": "text", "text": "手工摘要内容"}], {}, 0.05
        step += 1
        return [{"type": "tool_use", "id": f"c_{step}", "name": "inspect_tabletop", "input": {}}], {}, 0.05

    models = MockModels({"primary": SimpleNamespace(model="loop-vlm", prefix="", complete=complete)})
    policy = lambda: make_policy(
        inject_cameras=[],
        inject_tcp_state=False,
        inject_gripper_state=False,
        max_rounds_per_turn=2,
        auto_compact=False,
        keep_recent_messages_on_compact=2,
    )
    app = create_shell([install(tmp_path / "agent", policy, models, MockRobot(), MockActions())])

    with TestClient(app) as client:
        cid = client.post("/api/agent/conversations", json={}).json()["id"]
        url = f"/api/agent/conversations/{cid}"
        assert client.post(f"{url}/messages", json={"instruction": "循环检查", "mode": "readonly"}).status_code == 200
        wait_status(client, lambda s: not s["active"])
        detail = client.get(url).json()
        assert "轮数上限" in detail["conversation"]["last_error"]
        assert detail["conversation"]["status"] == "error"

        assert client.post(f"{url}/compact").status_code == 200
        wait_status(client, lambda s: not s["active"])
        compacted = client.get(url).json()["conversation"]
        assert compacted["last_error"] is None
        assert "手工摘要内容" in compacted["summary"]
        assert compacted["summary_up_to_seq"] > 0


# ── AgentPort (run_instruction / cancel replacement + motus_bridge) ───────────


@pytest.mark.asyncio
async def test_agent_port_run_instruction_replacement_and_motus_bridge(tmp_path: Path):
    first_started = asyncio.Event()
    second_gate = asyncio.Event()
    completed_instructions: List[str] = []

    async def complete(system, history, tools, settings, emit):
        text = history[0]["content"][0]["text"]
        if "任务A" in text:
            first_started.set()
            await asyncio.sleep(30)
        else:
            await second_gate.wait()
        completed_instructions.append(text)
        return [{"type": "text", "text": f"完成:{text}"}], {}, 0.05

    robot = MockRobot()
    actions = MockActions()
    models = MockModels({"primary": SimpleNamespace(model="port-vlm", prefix="", complete=complete)})
    policy = lambda: make_policy(
        execution_mode="auto",
        inject_cameras=[],
        inject_tcp_state=False,
        inject_gripper_state=False,
    )
    agent = Agent(tmp_path / "agent", policy, models, robot, actions)
    rt = agent.runtime

    try:
        # Empty instruction raises ValueError
        with pytest.raises(ValueError, match="请填写任务指令"):
            await rt.run_instruction("   ")

        # Invalid profile converts HTTPException -> ValueError without leaking conversation
        bad_rt = Runtime(
            tmp_path / "bad_agent",
            lambda: make_policy(profile_id="does-not-exist"),
            models,
            MockRobot(),
            MockActions(),
        )
        try:
            with pytest.raises(ValueError, match="模型配置不存在"):
                await bad_rt.run_instruction("拿水")
            assert bad_rt.store.list_conversations() == []
        finally:
            bad_rt.store.close()

        # Start task A
        res_a = await rt.run_instruction("任务A")
        assert res_a["state"] == "running"
        assert res_a["instruction"] == "任务A"
        assert res_a["conversation_id"].startswith("conv_")
        await asyncio.wait_for(first_started.wait(), timeout=2.0)
        assert rt.status()["instruction"] == "任务A"
        assert len(robot.claims) == 1

        # Replace with task B: must cancel task A, call cancel_motion, release robot, then start task B
        res_b = await rt.run_instruction("任务B")
        assert res_b["conversation_id"] != res_a["conversation_id"]
        assert res_b["instruction"] == "任务B"
        assert robot.cancel_motion_calls == 1
        assert rt.status()["active"] == res_b["conversation_id"]
        assert rt.status()["instruction"] == "任务B"
        assert rt.store.get_conversation(res_a["conversation_id"])["status"] == "idle"

        # Finish task B and verify instruction cleared
        second_gate.set()
        assert rt.task is not None
        await rt.task
        assert rt.status()["active"] is None
        assert rt.status()["instruction"] == ""
        assert completed_instructions == ["任务B"]
        assert not robot.claims

        # Test through real motus_bridge HTTP router
        second_gate.clear()
        app = create_shell([agent.module()])
        app.include_router(create_motus_router(rt))
        transport = httpx.ASGITransport(app=app)
        async with httpx.AsyncClient(transport=transport, base_url="http://test") as client:
            assert (await client.get("/api/status")).json() == {"state": "idle", "instruction": ""}
            assert (await client.post("/api/run", json={"instruction": "  "})).status_code == 400

            run_res = await client.post("/api/run", json={"instruction": "通过Motus执行"})
            assert run_res.status_code == 200
            assert run_res.json() == {"state": "running", "instruction": "通过Motus执行"}
            assert (await client.get("/api/status")).json() == {"state": "running", "instruction": "通过Motus执行"}

            cancel_res = await client.post("/api/cancel")
            assert cancel_res.status_code == 200
            assert cancel_res.json() == {"state": "idle", "instruction": ""}
            assert not robot.claims
    finally:
        await rt.cancel(wait=True)
        rt.store.close()


# ── transfer_report tests ─────────────────────────────────────────────────────


def _make_conv(cid: str = "conv_a") -> Dict[str, Any]:
    return {"conversation": {"id": cid, "status": "idle"}, "messages": []}


def _add_trial(
    detail: Dict[str, Any],
    turn: int,
    destination: str,
    outcome: str,
    *,
    mode: Optional[str] = "auto",
    align: bool = False,
    status: str = "completed",
    steps: bool = True,
    reason: str = "检查结果",
    missing: bool = False,
) -> None:
    rows = detail["messages"]
    plan = f"plan_{turn}"

    def add(role: str, block: Dict[str, Any], **fields: Any) -> None:
        rows.append({"role": role, "turn_index": turn, "seq": len(rows) + 1, "blocks": [block], **fields})

    def call(name: str, args: Dict[str, Any], result: Optional[Dict[str, Any]], elapsed: float) -> None:
        add("assistant", {"type": "tool_use", "name": name, "id": name, "input": args}, elapsed_s=1.25, usage={"model": "test-model"})
        if result is not None:
            add("user", {"type": "tool_result", "tool_name": name, "tool_use_id": name, "result": result, "elapsed_s": elapsed})

    add("user", {"type": "text", "text": "私密任务描述", "mode": mode})
    call("inspect_tabletop", {"destination": destination}, {"status": "completed", "data": {"plan_id": plan, "destination": destination}}, 0.25)
    receipt = {
        "status": status,
        "data": {"steps": [{"phase": "open"}] if steps else [], "verification": {"status": outcome, "reason": reason}},
    }
    call("transfer_upright", {"plan_id": plan, "align_only": align}, None if missing else receipt, 2.0)


def test_transfer_report_metrics_edge_cases_and_default_url(monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]):
    one, two = _make_conv(), _make_conv("conv_b")
    _add_trial(one, 1, "upper", "failed", status="empty_grasp", reason="空抓 | 退出\n检查")
    _add_trial(one, 2, "upper", "verified", mode="confirm")
    _add_trial(one, 3, "lower", "unknown", status="interrupted")
    _add_trial(two, 1, "upper", "verified", align=True)
    md = treport.report([one, two])
    assert "3 次完整搬运请求，另有 1 次仅对准" in md
    assert "| 上高台 upper | 1/1 | 2 | 1 | 1 | 0 | 50.0% | 0 |" in md
    assert "| 回低台 lower | 0/1 | 1 | 0 | 0 | 1 | 0.0% | 0 |" in md
    assert "| 合计 | — | — | 10.00 (8/8) | 9.00 (8/8) |" in md
    assert "自动, 单步确认" in md and "空抓 &#124; 退出 检查" in md
    assert "私密任务描述" not in md

    # Contradictory verification, missing receipt, duration & placement metrics
    d = _make_conv("conv_c")
    d["conversation"].update(created_at=10, status="idle", updated_at=95)
    _add_trial(d, 1, "upper", "verified")
    d["messages"][-1]["created_at"] = 18
    d["messages"][-1]["blocks"][0]["result"]["data"].update(
        plan={"landing_mm": [670, 100, -145]},
        after=[{"top_mm": [673, 104, 87]}],
        released_top=[673, 104, 86],
    )
    md2 = treport.report([d])
    assert "8.00 | idle" in md2 and "| 5.00 | 1.00 |" in md2

    # Default --base-url must be localhost:15795 (no hardcoded private IP)
    requests: List[str] = []

    def fake_get(url: str, timeout: int):
        requests.append(url)
        if url.endswith("conv_bad"):
            raise OSError("missing")
        return io.BytesIO(json.dumps(_make_conv(url.rsplit("/", 1)[-1])).encode())

    monkeypatch.setattr(treport, "urlopen", fake_get)
    treport.main(["conv_a", "conv_b", "conv_a"])
    assert requests == [
        "http://127.0.0.1:15795/api/agent/conversations/conv_a",
        "http://127.0.0.1:15795/api/agent/conversations/conv_b",
    ]
    assert "选取 2 个对话" in capsys.readouterr().out
    with pytest.raises(SystemExit):
        treport.main(["conv_a", "conv_bad"])
    assert not capsys.readouterr().out
