"""Composition root for the standalone RUA subprocess.

Only explicitly installed modules receive routes and Web tabs.
Every cross-module link is wired here via dependency injection.
"""

from __future__ import annotations

import os
from pathlib import Path
from typing import Optional

from .core.module import create_shell
from .motus_bridge import create_motus_router
from .modules.agent import Agent
from .modules.harness import Harness
from .modules.models import ModelService, Store, install as install_models
from .modules.recorder import Recorder
from .modules.robot import AppConfig, Robot
from .modules.robot.actions import create_actions
from .modules.tools import Tools


def default_data_dir() -> Path:
    raw = os.environ.get('TRON2_RUA_DATA_DIR') or os.environ.get('RUA_DATA_DIR')
    if raw:
        return Path(raw)
    return Path(__file__).resolve().parent / 'data'


def create_app(data_dir: Optional[Path] = None, *, robot_config: Optional[AppConfig] = None):
    root = Path(data_dir) if data_dir is not None else default_data_dir()
    root.mkdir(parents=True, exist_ok=True)

    models = ModelService(Store(root / 'models'))
    robot = Robot(robot_config or AppConfig.from_env(), root / 'robot')
    actions = create_actions(robot)
    recorder = Recorder(root / 'recorder', robot.controller, robot.bridge)
    actions.set_transfer_recorder(recorder.upper)
    harness = Harness(root / 'harness', models, actions)
    agent = Agent(root / 'agent', harness.snapshot, models, robot.controller, actions)
    tools = Tools(actions, robot.controller)

    app = create_shell([
        install_models(root / 'models', models),
        robot.module(),
        agent.module(),
        harness.module(),
        tools.module(),
        recorder.module(),
    ])
    app.include_router(create_motus_router(agent.runtime))
    app.add_api_route('/mcp', tools.rpc, methods=['POST'])
    return app
