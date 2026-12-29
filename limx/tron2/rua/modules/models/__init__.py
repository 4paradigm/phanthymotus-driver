"""Composition boundary for the model access subsystem."""

from __future__ import annotations

from pathlib import Path

from ...core.module import Module
from .dialogue import Dialogue
from .routes import routes
from .service import ModelService
from .store import Store

__all__ = ['Dialogue', 'ModelService', 'Store', 'install']


def install(directory: Path, service: ModelService | None = None) -> Module:
    return Module(
        'models',
        '模型接入',
        routes(service or ModelService(Store(directory))),
        Path(__file__).parent / 'web',
    )
