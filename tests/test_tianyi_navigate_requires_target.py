"""导航目标不能有默认值。

天轶 12-09：agent-core 把历史里的工具参数压成了 `"…(略)"`，模型照抄出
`navigate_to_pose({})`。`x`/`y` 默认 0，底盘就被派去了地图原点 ——
飞书里报「目标点被解析为 (0,0)」，一直到不了电梯口。缺目标就该报错。

Run: PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest tests/test_tianyi_navigate_requires_target.py -q
"""

from __future__ import annotations

import importlib.util
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
BUNDLE = ROOT / "x-humanoid" / "tianyi2.0"
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(BUNDLE))

spec = importlib.util.spec_from_file_location(
    "tianyi_controlled_spatial_nav", BUNDLE / "controlled_spatial.py")
mod = importlib.util.module_from_spec(spec)
try:
    spec.loader.exec_module(mod)
except Exception as error:      # pragma: no cover - 环境问题，不是逻辑
    pytest.skip(f"天轶 bundle 导入失败：{error}", allow_module_level=True)


class _NoChassis:
    """任何一次底盘调用都算失败 —— 缺目标的请求不该走到底盘。"""

    def __getattr__(self, name):
        raise AssertionError(f"chassis touched: {name}")


def _card():
    card = mod.ControlledSpatialPlugin.__new__(mod.ControlledSpatialPlugin)
    card._slamtec = _NoChassis()
    card._protected_actions = ()
    return card


@pytest.mark.parametrize("args", [
    {},
    {"x": 1.0},
    {"y": 2.0},
    {"x": "…(略)", "y": 2.0},
    {"x": None, "y": 0},
    {"x": float("nan"), "y": 0},
])
def test_navigate_to_pose_without_a_real_target_moves_nothing(args):
    result = _card().dispatch("navigate_to_pose", args)
    assert "error" in result


def test_schema_declares_the_targets_required():
    source = (BUNDLE / "controlled_spatial.py").read_text()
    for action, fields in (("navigate_to_pose", '["x", "y"]'), ("navigate_to_tag", '["tag_name"]')):
        line = next(l for l in source.splitlines() if f'"{action}": {{"params"' in l)
        assert f'"required": {fields}' in line
