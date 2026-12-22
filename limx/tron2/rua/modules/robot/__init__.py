"""TRON2 robot subsystem. Creating a module never sends any hardware command."""

from __future__ import annotations

import asyncio
from contextlib import asynccontextmanager
from pathlib import Path
from typing import Optional

from fastapi import APIRouter

from ...core import Module
from .bridge_client import Tron4BridgeClient
from .cameras import CameraHub
from .config import AppConfig
from .controller import RobotController
from .rgbd import rgbd_routes
from .routes import build_router
from .transport import Tron2Transport


class Robot:
    def __init__(self, config: AppConfig, directory: Optional[str | Path] = None) -> None:
        self.config = config
        self.directory = Path(directory) if directory is not None else None
        self.transport = Tron2Transport(config)
        self.cameras = CameraHub(config)
        self.controller = RobotController(self.transport, self.cameras)
        self.bridge = Tron4BridgeClient(
            config.tron4_bridge_host,
            config.tron4_bridge_port,
            enabled=config.tron4_bridge_enabled and self.directory is not None,
        )

    async def start(self) -> None:
        await self.cameras.start()
        await self.transport.start()
        self.bridge.start()

    async def stop(self) -> None:
        await self.controller.cancel_motion()
        await self.cameras.stop()
        await self.transport.stop()
        await asyncio.to_thread(self.bridge.stop)

    @asynccontextmanager
    async def lifespan(self, _app):
        try:
            await self.start()
            yield
        finally:
            await self.stop()

    def module(self) -> Module:
        router = APIRouter(lifespan=self.lifespan)
        router.include_router(build_router(self.controller))
        router.include_router(rgbd_routes(self.bridge))
        return Module("robot", "机器人操控", router, Path(__file__).parent / "web")


def install(directory: Optional[str | Path] = None) -> Module:
    return Robot(AppConfig.from_env(), directory).module()
