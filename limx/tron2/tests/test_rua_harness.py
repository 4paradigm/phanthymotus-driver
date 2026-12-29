"""Unit tests for the decoupled RUA harness module."""

from __future__ import annotations

import ast
from dataclasses import dataclass
import json
from pathlib import Path
from typing import Any, Optional

from fastapi.testclient import TestClient
import pytest

from limx.tron2.rua.core import create_shell
from limx.tron2.rua.modules.harness import (
    COMPACTION_SYSTEM_PROMPT,
    DEFAULT_SYSTEM_PROMPT,
    Harness,
    Policy,
)


@dataclass
class FakeTool:
    name: str
    title: str
    enabled: bool = True
    modifies_robot_state: bool = False
    description: str = ""


class FakeModels:
    """Lightweight mock implementing ModelPort.catalog()."""

    def __init__(self, profiles: Optional[list[dict[str, Any]]] = None, default_id: Optional[str] = "fable52") -> None:
        self._default_id = default_id
        self._profiles = (
            [
                {
                    "id": "fable52",
                    "name": "Claude Fable 5.2",
                    "model": "claude-code/claude-fable-5-2",
                    "protocol": "messages",
                    "configured": True,
                    "base_url": "https://example.invalid",
                    "max_tokens": 64000,
                },
                {
                    "id": "astra62",
                    "name": "GPT-6.2 Astra",
                    "model": "azure-openai/gpt-6.2-astra",
                    "protocol": "responses",
                    "configured": False,
                    "base_url": "https://example.invalid",
                    "max_tokens": 128000,
                },
            ]
            if profiles is None
            else profiles
        )

    def catalog(self) -> dict[str, Any]:
        return {"default_id": self._default_id, "profiles": list(self._profiles)}


class FakeTools:
    """Lightweight mock implementing ToolRegistryPort.list_tools()."""

    def __init__(self, tools: Optional[list[FakeTool]] = None) -> None:
        self._tools = (
            [
                FakeTool(
                    name="inspect_tabletop",
                    title="桌面观测",
                    enabled=True,
                    modifies_robot_state=False,
                    description="测量桌面高度与目标候选",
                ),
                FakeTool(
                    name="transfer_upright",
                    title="直立瓶搬运",
                    enabled=True,
                    modifies_robot_state=True,
                    description="执行规划好的直立瓶搬运",
                ),
                FakeTool(
                    name="move_arm_above_pixel",
                    title="像素悬停",
                    enabled=False,
                    modifies_robot_state=True,
                    description="需要头部标定后可用",
                ),
            ]
            if tools is None
            else tools
        )

    def list_tools(self, *, include_disabled: bool = False) -> list[FakeTool]:
        if include_disabled:
            return list(self._tools)
        return [t for t in self._tools if t.enabled]


def _make_client(tmp_path: Path, models: Optional[FakeModels] = None, tools: Optional[FakeTools] = None):
    m = models or FakeModels()
    t = tools or FakeTools()
    harness = Harness(tmp_path / "harness", m, t)
    app = create_shell([harness.module()])
    return harness, TestClient(app)


def test_policy_defaults_and_validation() -> None:
    policy = Policy()
    assert policy.profile_id == ""
    assert policy.system_prompt == DEFAULT_SYSTEM_PROMPT
    assert policy.execution_mode == "confirm"
    assert policy.max_rounds_per_turn == 999
    assert policy.stream is True
    assert policy.prompt_caching is True
    assert policy.inject_tcp_state is True
    assert policy.inject_gripper_state is True
    assert policy.inject_head_state is False
    assert policy.inject_cameras == ["left_wrist", "head", "right_wrist"]
    assert policy.camera_scale == "full"
    assert policy.keep_recent_image_rounds == 4
    assert policy.image_evict_batch_rounds == 3
    assert policy.pin_initial_images is True
    assert policy.pin_gripper_keyframes is True
    assert policy.enable_observation_masking is True
    assert policy.observation_mask_keep_rounds == 5
    assert policy.auto_compact is True
    assert policy.model_context_window == 1000000
    assert policy.auto_compact_ratio == 0.75
    assert policy.auto_compact_cap_tokens == 400000
    assert policy.keep_recent_messages_on_compact == 6
    assert policy.disabled_tools == []

    # Independent mutable defaults per instance
    other = Policy()
    policy.inject_cameras.pop()
    policy.disabled_tools.append("inspect_tabletop")
    assert other.inject_cameras == ["left_wrist", "head", "right_wrist"]
    assert other.disabled_tools == []


def test_get_harness_payload_and_shell_assets(tmp_path: Path) -> None:
    _, client = _make_client(tmp_path)

    res = client.get("/api/harness")
    assert res.status_code == 200
    body = res.json()

    assert body["can_edit"] is True
    assert body["default_id"] == "fable52"
    assert body["settings"] == Policy().model_dump()
    assert body["defaults"] == Policy().model_dump()
    assert body["profiles"] == [
        {
            "id": "fable52",
            "name": "Claude Fable 5.2",
            "model": "claude-code/claude-fable-5-2",
            "protocol": "messages",
            "configured": True,
        },
        {
            "id": "astra62",
            "name": "GPT-6.2 Astra",
            "model": "azure-openai/gpt-6.2-astra",
            "protocol": "responses",
            "configured": False,
        },
    ]
    assert body["tools"] == [
        {
            "name": "inspect_tabletop",
            "title": "桌面观测",
            "enabled": True,
            "write": False,
            "description": "测量桌面高度与目标候选",
        },
        {
            "name": "transfer_upright",
            "title": "直立瓶搬运",
            "enabled": True,
            "write": True,
            "description": "执行规划好的直立瓶搬运",
        },
        {
            "name": "move_arm_above_pixel",
            "title": "像素悬停",
            "enabled": False,
            "write": True,
            "description": "需要头部标定后可用",
        },
    ]

    # Shell manifest and static web assets are mounted cleanly without S3 IP lockout text
    manifest = client.get("/api/modules").json()
    assert manifest["modules"] == [{"id": "harness", "label": "Harness", "entry": "/tabs/harness/index.js"}]
    js = client.get("/tabs/harness/index.js")
    css = client.get("/tabs/harness/style.css")
    assert js.status_code == 200
    assert css.status_code == 200
    assert "can_edit" not in js.text
    assert "未授权" not in js.text


def test_put_persists_atomically_and_reloads(tmp_path: Path) -> None:
    models = FakeModels()
    tools = FakeTools()
    harness, client = _make_client(tmp_path, models=models, tools=tools)

    updated = Policy(
        profile_id="fable52",
        system_prompt="  自定义测试提示词  ",
        execution_mode="auto",
        max_rounds_per_turn=12,
        stream=False,
        prompt_caching=False,
        inject_tcp_state=False,
        inject_gripper_state=False,
        inject_head_state=True,
        inject_cameras=["head"],
        camera_scale="half",
        keep_recent_image_rounds=2,
        image_evict_batch_rounds=5,
        pin_initial_images=False,
        pin_gripper_keyframes=False,
        enable_observation_masking=False,
        observation_mask_keep_rounds=10,
        auto_compact=False,
        model_context_window=200000,
        auto_compact_ratio=0.5,
        auto_compact_cap_tokens=80000,
        keep_recent_messages_on_compact=8,
        disabled_tools=["transfer_upright"],
    )

    res = client.put("/api/harness", json=updated.model_dump())
    assert res.status_code == 200
    saved = res.json()
    assert saved["profile_id"] == "fable52"
    assert saved["system_prompt"] == "自定义测试提示词"
    assert saved["execution_mode"] == "auto"
    assert saved["inject_cameras"] == ["head"]
    assert saved["disabled_tools"] == ["transfer_upright"]

    # In-memory state and persisted file match
    assert harness.policy.model_dump() == saved
    policy_file = tmp_path / "harness" / "policy.json"
    assert policy_file.is_file()
    assert json.loads(policy_file.read_text(encoding="utf-8")) == saved

    # Reload from disk into a brand-new Harness instance
    reloaded = Harness(tmp_path / "harness", models, tools)
    assert reloaded.policy.model_dump() == saved

    # Subsequent GET reflects persisted policy while defaults stay intact
    after_get = client.get("/api/harness").json()
    assert after_get["settings"] == saved
    assert after_get["defaults"] == Policy().model_dump()


def test_put_rejects_invalid_profile_id_and_bad_schema(tmp_path: Path) -> None:
    harness, client = _make_client(tmp_path)

    bad_profile = Policy(profile_id="missing-profile").model_dump()
    res = client.put("/api/harness", json=bad_profile)
    assert res.status_code == 422
    assert res.json()["detail"] == "模型配置不存在"
    assert harness.policy.profile_id == ""
    assert not harness.file.exists()

    # Empty catalog still allows empty profile_id (follow default), rejects non-empty
    _, empty_client = _make_client(tmp_path / "empty", models=FakeModels(profiles=[], default_id=None))
    assert empty_client.put("/api/harness", json=Policy(profile_id="").model_dump()).status_code == 200
    assert empty_client.put("/api/harness", json=Policy(profile_id="any").model_dump()).status_code == 422

    # Extra unknown field and out-of-range values rejected with 422
    payload = Policy().model_dump()
    payload["unexpected_flag"] = True
    assert client.put("/api/harness", json=payload).status_code == 422

    bad_range = Policy().model_dump()
    bad_range["auto_compact_ratio"] = 0.95
    assert client.put("/api/harness", json=bad_range).status_code == 422

    blank_prompt = Policy().model_dump()
    blank_prompt["system_prompt"] = "   "
    assert client.put("/api/harness", json=blank_prompt).status_code == 422


def test_snapshot_content_and_isolation(tmp_path: Path) -> None:
    harness, client = _make_client(tmp_path)

    snap = harness.snapshot()
    expected = {**Policy().model_dump(), "summary_prompt": COMPACTION_SYSTEM_PROMPT}
    assert snap == expected
    assert "LimX TRON2" in snap["system_prompt"]
    assert "LimX TRON2" in snap["summary_prompt"]

    # Mutating returned snapshot does not alter Harness internal policy
    snap["disabled_tools"].append("inspect_tabletop")
    assert harness.policy.disabled_tools == []

    # Snapshot updates after PUT
    updated = Policy(execution_mode="auto", max_rounds_per_turn=5).model_dump()
    assert client.put("/api/harness", json=updated).status_code == 200
    snap_after = harness.snapshot()
    assert snap_after["execution_mode"] == "auto"
    assert snap_after["max_rounds_per_turn"] == 5
    assert snap_after["summary_prompt"] == COMPACTION_SYSTEM_PROMPT


def test_harness_module_has_zero_sibling_imports() -> None:
    harness_dir = Path(__file__).resolve().parents[1] / "rua" / "modules" / "harness"
    for py_file in harness_dir.rglob("*.py"):
        tree = ast.parse(py_file.read_text(encoding="utf-8"), filename=str(py_file))
        for node in ast.walk(tree):
            if isinstance(node, ast.ImportFrom):
                if node.level == 2:
                    pytest.fail(f"Sibling relative import forbidden in {py_file}: {node.module}")
                if node.module and "rua.modules." in node.module and not node.module.endswith("harness"):
                    pytest.fail(f"Sibling absolute import forbidden in {py_file}: {node.module}")
            elif isinstance(node, ast.Import):
                for alias in node.names:
                    if "rua.modules." in alias.name and "harness" not in alias.name:
                        pytest.fail(f"Sibling import forbidden in {py_file}: {alias.name}")
