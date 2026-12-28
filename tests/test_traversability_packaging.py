"""Verify the default-off AS2W registration and its shipped dependencies."""

import ast
from pathlib import Path

import yaml

from common.traversability.plugin import TraversabilityPlugin
from common.traversability.schemas import CONFIG_DEFAULTS


AS2W = Path(__file__).resolve().parents[1] / "unitree" / "as2w"


def test_as2w_config_manifest_and_card_schema_agree():
    config = yaml.safe_load((AS2W / "config.yaml").read_text(encoding="utf-8"))
    manifest = yaml.safe_load((AS2W / "driver.yaml").read_text(encoding="utf-8"))
    settings = config["plugins"]["traversability"]
    assert "grid_res_m" not in settings
    assert settings == CONFIG_DEFAULTS and settings["enabled"] is False
    tool = TraversabilityPlugin(settings, "as2w", None).get_tool()
    assert sum(card["name"] == tool["name"] for card in manifest["cards"]) == 1
    assert {"name": tool["name"], "type": tool["type"]} in manifest["cards"]
    assert {name: prop["default"] for name, prop in tool["configSchema"]["properties"].items()} == settings
    assert tool["topic_out"] == [{"topic": "/as2w/traversability/last", "format": "data/json"}]


def test_as2w_registration_is_gated_and_runtime_is_shipped():
    source = ast.parse((AS2W / "main.py").read_text(encoding="utf-8"))
    guarded = [node for node in ast.walk(source) if isinstance(node, ast.If)
               and "traversability" in ast.unparse(node.test) and "enabled" in ast.unparse(node.test)]
    assert any("self.plugins.append" in ast.unparse(node) and "TraversabilityPlugin(" in ast.unparse(node)
               for node in guarded)
    dockerfile = (AS2W / "Dockerfile").read_text(encoding="utf-8")
    assert "COPY common/ /work/common/" in dockerfile
    assert "ros-humble-tf2-ros-py" in dockerfile
    assert "python3-numpy" in dockerfile


def test_g1_neither_registers_nor_advertises_traversability():
    g1 = AS2W.with_name("g1")
    for name in ("main.py", "config.yaml", "driver.yaml"):
        assert "traversability" not in (g1 / name).read_text(encoding="utf-8")


def test_traversability_apt_dependencies_follow_existing_ffmpeg_layer():
    dockerfile = (AS2W / "Dockerfile").read_text(encoding="utf-8")
    ffmpeg_install = dockerfile.index("apt-get install -y --no-install-recommends ffmpeg")
    for package in ("python3-numpy", "ros-humble-tf2-ros-py"):
        assert dockerfile.index(package) > ffmpeg_install
