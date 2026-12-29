"""Decoupled RUA recorder module. An armed recorder observes a transfer, never commands it."""

from __future__ import annotations

import asyncio
from contextlib import asynccontextmanager
import logging
from pathlib import Path
import shutil
from typing import Any

from fastapi import APIRouter, HTTPException
from fastapi.responses import FileResponse, Response
from pydantic import BaseModel, ConfigDict, Field

from ...core import Module, MotionTrace, active_trace, conversation
from .service import RecorderError, RecorderService

LOG = logging.getLogger(__name__)
DEFAULT_TASK = "将低台上的矿泉水瓶直立放到前方高台，放稳后松爪并撤离。"


class Config(BaseModel):
    model_config = ConfigDict(str_strip_whitespace=True, extra="forbid")
    enabled: bool
    task: str = Field(default=DEFAULT_TASK, min_length=1, max_length=1000)


class Manual(BaseModel):
    model_config = ConfigDict(str_strip_whitespace=True, extra="forbid")
    task: str = Field(min_length=1, max_length=1000)
    conversation_id: str | None = Field(default=None, max_length=120)


class Recorder:
    def __init__(self, directory: Path | str, controller: Any, bridge: Any) -> None:
        self.service = RecorderService(Path(directory), controller, bridge)
        self.config = Config(enabled=False)
        self.lock = asyncio.Lock()
        self.state = "off"
        self.error: str | None = None

    async def upper(self, execute):
        if not self.config.enabled:
            return await execute()
        # The calling agent or tool dispatcher already holds the motion lease.
        async with self.lock:
            if not self.config.enabled:
                return await execute()
            service = self.service
            trace = MotionTrace()
            self.state, self.error = "recording", None
            try:
                if shutil.disk_usage(service.data_dir).free < 4 * 1024**3:
                    raise RecorderError("录制分区可用空间不足 4 GiB")
                opening = asyncio.create_task(
                    asyncio.to_thread(
                        service.start_recording,
                        task=self.config.task,
                        conversation_id=conversation.get(),
                        automatic=True,
                    )
                )
                try:
                    await asyncio.shield(opening)
                except asyncio.CancelledError:
                    # Cancelling the awaiter cannot cancel the bridge worker.
                    # Keep the lease until we know whether this call owns a writer.
                    try:
                        await opening
                    except Exception:
                        LOG.exception("Recorder warmup failed during cancellation")
                    else:
                        await asyncio.to_thread(service.discard_recording)
                    self.state = "armed"
                    raise
            except Exception as exc:
                self.state, self.error = "error", str(exc)
                raise ValueError(f"启动录制失败，未执行搬运。{exc}") from exc

            token = active_trace.set(trace)
            try:
                result = await execute()
                data = result.get("data", {})
                if (
                    result.get("status") != "completed"
                    or data.get("released") is not True
                    or data.get("grasp") != "empty"
                    or data.get("phase") != "verify"
                    or data.get("verification", {}).get("status") != "verified"
                ):
                    data["recording"] = {"state": "discarded", "reason": "搬运未通过验收"}
                    return result
                # Preserve the physical result even if storage fails. A failed
                # write never authorizes repeating a successful movement.
                self.state = "saving"
                try:
                    start, end = trace.bounds()
                    motion = dict(
                        direction="upper",
                        verification="verified",
                        arm=data["arm"],
                        first_command_ns=trace.first_command_ns,
                        last_command_ns=trace.last_command_ns,
                        settled_ns=trace.settled_ns,
                        confirmed_ns=trace.confirmed_ns,
                        segments=trace.segments,
                        clock="recorder_receive_unix_ns",
                        pick_tcp_mm=data["plan"]["pick_tcp_mm"],
                        landing_mm=data["plan"]["landing_mm"],
                        after=data["after"],
                    )
                    if "source_xy_mm" in data["plan"]:
                        motion["source_xy_mm"] = data["plan"]["source_xy_mm"]
                    if "placed" in data:
                        motion["placed"] = data["placed"]
                    saved = await asyncio.to_thread(
                        service.save_recording,
                        start_ns=start,
                        end_ns=end,
                        motion=motion,
                    )
                    entry = saved["record"]
                    valid = saved["validation"]["passed"] and entry["total_dropped"] == 0
                    data["recording"] = dict(
                        state="saved" if valid else "invalid",
                        filename=entry["filename"],
                        episode_id=entry["episode_id"],
                        duration_s=entry["duration_s"],
                        validation_passed=valid,
                    )
                    if not valid:
                        self.error = "归档自检失败或有丢帧"
                        # Automatic runs deliver only accepted demonstrations.
                        # Preserve the reason and episode ID, never a stale link.
                        await asyncio.to_thread(service.delete_record, entry["filename"])
                        data["recording"].update(
                            filename="",
                            discarded=True,
                            errors=saved["validation"].get("errors", [])[:5],
                        )
                except Exception as exc:
                    LOG.exception("Unable to finalize motion record")
                    self.error = str(exc)
                    data["recording"] = dict(state="error", reason=str(exc))
                return result
            finally:
                active_trace.reset(token)
                if service.is_recording():
                    await asyncio.to_thread(service.discard_recording)
                self.state = "error" if self.error else "armed"

    @asynccontextmanager
    async def lifespan(self, _app):
        self.service.start()
        try:
            yield
        finally:
            await asyncio.to_thread(self.service.stop)

    def module(self) -> Module:
        router = APIRouter(lifespan=self.lifespan)
        service = self.service

        async def invoke(method, *args, **kwargs):
            try:
                return await asyncio.to_thread(method, *args, **kwargs)
            except RecorderError as exc:
                raise HTTPException(exc.http_status, dict(message=str(exc), code=exc.code)) from exc

        async def manual(method, **kwargs):
            if self.config.enabled or self.lock.locked():
                raise HTTPException(409, "自动录制已启用或正在操作录制器")
            async with self.lock:
                return await invoke(method, **kwargs)

        @router.get("/status")
        async def status(monitor: bool = False):
            s = await invoke(service.status, monitor=monitor)
            return dict(
                s,
                auto=self.config.model_dump(),
                auto_state=self.state,
                auto_error=self.error,
                can_control=True,
            )

        @router.get("/camera-info")
        async def info():
            if service.bridge is None:
                return dict(bridge={"enabled": False, "connected": False}, metadata=None)
            service.bridge.touch_monitor_lease(15)
            return dict(bridge=service.bridge.status(), metadata=service.bridge.get_metadata())

        @router.get("/preview/{camera}/depth.png")
        async def depth(camera: str):
            return Response(
                await invoke(service.get_depth_preview_png, camera),
                media_type="image/png",
                headers={"Cache-Control": "no-store"},
            )

        @router.get("/auto")
        async def auto():
            return self.config

        @router.post("/auto")
        async def configure(config: Config):
            if self.lock.locked() or service.is_recording():
                raise HTTPException(409, "请等待当前录制结束")
            self.config = config
            self.state, self.error = ("armed" if config.enabled else "off"), None
            return config

        @router.post("/start")
        async def start(req: Manual):
            return await manual(service.start_recording, **req.model_dump())

        @router.post("/save")
        async def save():
            return await manual(service.save_recording)

        @router.post("/discard")
        async def discard():
            return await manual(service.discard_recording)

        @router.get("/records")
        async def records():
            return dict(data_dir=str(service.data_dir), records=await invoke(service.list_records))

        @router.get("/records/{filename}")
        async def download(filename: str):
            path = await invoke(service.get_record_path, filename)
            return FileResponse(path, media_type="application/zip", filename=path.name)

        @router.post("/records/{filename}/validate")
        async def validate(filename: str):
            return await invoke(service.validate_record, filename)

        @router.delete("/records/{filename}")
        async def delete(filename: str):
            if self.lock.locked():
                raise HTTPException(409, "当前录制尚未结束")
            return await invoke(service.delete_record, filename)

        return Module("recorder", "数据采集", router, Path(__file__).parent / "web")
