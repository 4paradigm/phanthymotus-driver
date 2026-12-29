"""Persistent decision policy, independent of the conversation runtime."""

from __future__ import annotations

from pathlib import Path
from typing import Any, Literal

from fastapi import APIRouter, HTTPException
from pydantic import BaseModel, ConfigDict, Field

from ...core import ModelPort, Module, ToolRegistryPort
from ...core.storage import atomic_write
from .prompts import COMPACTION_SYSTEM_PROMPT, DEFAULT_SYSTEM_PROMPT

__all__ = [
    "COMPACTION_SYSTEM_PROMPT",
    "DEFAULT_SYSTEM_PROMPT",
    "Harness",
    "Policy",
]


class Policy(BaseModel):
    model_config = ConfigDict(extra="forbid", str_strip_whitespace=True)

    profile_id: str = ""
    system_prompt: str = Field(default=DEFAULT_SYSTEM_PROMPT, min_length=1, max_length=64000)
    execution_mode: Literal["confirm", "auto"] = "confirm"
    max_rounds_per_turn: int = Field(999, ge=1, le=999)
    stream: bool = True
    prompt_caching: bool = True
    inject_tcp_state: bool = True
    inject_gripper_state: bool = True
    inject_head_state: bool = False
    inject_cameras: list[Literal["left_wrist", "head", "right_wrist"]] = Field(
        default_factory=lambda: ["left_wrist", "head", "right_wrist"]
    )
    camera_scale: Literal["full", "half"] = "full"
    keep_recent_image_rounds: int = Field(4, ge=0, le=30)
    image_evict_batch_rounds: int = Field(3, ge=1, le=20)
    pin_initial_images: bool = True
    pin_gripper_keyframes: bool = True
    enable_observation_masking: bool = True
    observation_mask_keep_rounds: int = Field(5, ge=1, le=40)
    auto_compact: bool = True
    model_context_window: int = Field(1000000, ge=16000, le=2000000)
    auto_compact_ratio: float = Field(0.75, ge=0.2, le=0.9)
    auto_compact_cap_tokens: int = Field(400000, ge=0, le=2000000)
    keep_recent_messages_on_compact: int = Field(6, ge=2, le=40)
    disabled_tools: list[str] = Field(default_factory=list)


class Harness:
    def __init__(self, directory: Path, models: ModelPort, tools: ToolRegistryPort) -> None:
        self.file = Path(directory) / "policy.json"
        self.models = models
        self.tools = tools
        self.policy = (
            Policy.model_validate_json(self.file.read_bytes())
            if self.file.exists()
            else Policy()
        )

    def snapshot(self) -> dict[str, Any]:
        return {**self.policy.model_dump(), "summary_prompt": COMPACTION_SYSTEM_PROMPT}

    def module(self) -> Module:
        router = APIRouter()

        @router.get("")
        def read() -> dict[str, Any]:
            catalog = self.models.catalog()
            return {
                "settings": self.policy,
                "defaults": Policy(),
                "can_edit": True,
                "default_id": catalog.get("default_id"),
                "profiles": [
                    {k: p[k] for k in ("id", "name", "model", "protocol", "configured")}
                    for p in catalog.get("profiles", [])
                ],
                "tools": [
                    {
                        "name": t.name,
                        "title": t.title,
                        "enabled": t.enabled,
                        "write": t.modifies_robot_state,
                        "description": t.description,
                    }
                    for t in self.tools.list_tools(include_disabled=True)
                ],
            }

        @router.put("")
        async def save(policy: Policy) -> Policy:
            if policy.profile_id and not any(
                p["id"] == policy.profile_id for p in self.models.catalog().get("profiles", [])
            ):
                raise HTTPException(422, "模型配置不存在")
            atomic_write(self.file, policy.model_dump_json(indent=2))
            self.policy = policy
            return policy

        return Module("harness", "Harness", router, Path(__file__).parent / "web")
