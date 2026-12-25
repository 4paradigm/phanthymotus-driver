"""HTTP interface for the RUA conversation module."""

from __future__ import annotations

import asyncio
from contextlib import asynccontextmanager
import json
from pathlib import Path
from typing import Literal, Optional

from fastapi import APIRouter, HTTPException, Response
from fastapi.responses import StreamingResponse
from pydantic import BaseModel, Field

from ...core import Module
from .runtime import Runtime
from .store import AgentStore

Mode = Literal["confirm", "auto", "readonly"]


class Edit(BaseModel):
    title: str = Field(default="新对话", max_length=120)
    system_prompt_override: Optional[str] = Field(default=None, max_length=64000)


class Instruction(BaseModel):
    instruction: str = Field(min_length=1, max_length=8000)
    mode: Mode
    tool_names: Optional[list[str]] = None
    profile_id: Optional[str] = Field(default=None, min_length=1)


class Decision(BaseModel):
    approval_id: str
    approved: bool
    reason: str = Field(default="", max_length=2000)


class Agent:
    """Decoupled RUA conversation module exposing Runtime (AgentPort) and FastAPI Tab routes."""

    def __init__(self, directory, snapshot, models, robot, actions) -> None:
        self.snapshot = snapshot
        self.models = models
        self.runtime = Runtime(directory, snapshot, models, robot, actions)

    def module(self) -> Module:
        rt = self.runtime
        db = rt.store

        @asynccontextmanager
        async def lifespan(_app):
            try:
                yield
            finally:
                await rt.cancel(wait=True)
                db.close()

        router = APIRouter(lifespan=lifespan)

        @router.get("/status")
        async def status():
            cfg = self.snapshot()
            catalog = self.models.catalog()
            uid = cfg["profile_id"] or catalog["default_id"]
            profile = next((p for p in catalog["profiles"] if p["id"] == uid), {})
            return dict(
                **rt.status(),
                can_control=True,
                default_mode=cfg["execution_mode"],
                model=profile.get("model"),
                configured=bool(profile.get("configured")),
                conversations=db.list_conversations(200),
            )

        @router.get("/events")
        async def events():
            async def stream():
                event = asyncio.Event()
                rt.listeners.add(event)
                try:
                    while True:
                        event.clear()
                        yield "data: " + json.dumps(rt.status(), ensure_ascii=False) + "\n\n"
                        try:
                            await asyncio.wait_for(event.wait(), 15)
                        except asyncio.TimeoutError:
                            yield ": ping\n\n"
                        await asyncio.sleep(0.09)
                finally:
                    rt.listeners.discard(event)

            return StreamingResponse(
                stream(),
                media_type="text/event-stream",
                headers={"Cache-Control": "no-cache", "X-Accel-Buffering": "no"},
            )

        @router.post("/conversations")
        async def create(edit: Edit):
            return db.create_conversation(
                title=edit.title.strip() or "新对话",
                system_prompt_override=edit.system_prompt_override,
            )

        @router.get("/conversations/{cid}")
        async def detail(cid: str):
            return dict(conversation=rt.conversation(cid), messages=db.list_messages(cid))

        @router.patch("/conversations/{cid}")
        async def change(cid: str, edit: Edit):
            rt.conversation(cid)
            if rt.active == cid:
                raise HTTPException(409, "运行中不能修改")
            return db.update_conversation(
                cid,
                title=edit.title.strip() or "新对话",
                system_prompt_override=edit.system_prompt_override or None,
            )

        @router.delete("/conversations/{cid}")
        async def delete(cid: str):
            if rt.active == cid:
                raise HTTPException(409, "运行中不能删除")
            return dict(deleted=db.delete_conversation(cid))

        @router.post("/conversations/{cid}/messages")
        async def send(cid: str, msg: Instruction):
            if not msg.instruction.strip():
                raise HTTPException(422, "请输入指令")
            rt.start(
                cid,
                msg.instruction.strip(),
                msg.mode,
                tool_names=msg.tool_names,
                profile_id=msg.profile_id,
            )
            return dict(accepted=True)

        @router.post("/conversations/{cid}/confirm")
        async def confirm(cid: str, d: Decision):
            if (
                rt.active != cid
                or not rt.pending
                or rt.pending[0]["approval_id"] != d.approval_id
                or rt.pending[1].done()
                or rt.stop.is_set()
            ):
                raise HTTPException(409, "确认已过期")
            rt.pending[1].set_result(d)
            return dict(accepted=True)

        @router.post("/conversations/{cid}/stop")
        async def stop(cid: str):
            if rt.active == cid:
                await rt.cancel()
            return rt.status()

        @router.get("/conversations/{cid}/context")
        async def preview(cid: str, mode: Optional[Mode] = None):
            cfg, _ = rt.prepare(mode)
            return rt.context(cid, cfg, True)

        @router.post("/conversations/{cid}/compact")
        async def compact(cid: str):
            rt.start(cid, "", "readonly", True)
            return dict(accepted=True)

        @router.get("/observations/{obs_id}/{camera}.jpg")
        def image(obs_id: str, camera: str):
            data = db.load_observation_bytes(obs_id, camera)
            if not data:
                raise HTTPException(404)
            return Response(data, media_type="image/jpeg")

        return Module("agent", "RUA", router, Path(__file__).parent / "web")


def install(directory, snapshot, models, robot, actions) -> Module:
    """Convenience constructor returning the Agent Tab Module directly."""
    return Agent(directory, snapshot, models, robot, actions).module()


__all__ = ["Agent", "AgentStore", "Runtime", "install"]
