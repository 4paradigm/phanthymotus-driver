"""The optional hardware configuration must not leak credentials or create paths."""
from pathlib import Path

import yaml

DRIVER = Path(__file__).resolve().parents[1] / "deep_robotics/lynx_m20"


def test_read_only_hikvision_directory():
    service = yaml.safe_load((DRIVER / "deploy/service.yml").read_text())["deep-robotics-lynx-m20"]
    mounts = [v for v in service["volumes"] if isinstance(v, dict)
              and v["target"] == "/run/secrets/hikvision"]
    assert len(mounts) == 1 and mounts[0]["read_only"] is True
    assert mounts[0]["source"] == "/opt/phanthy-motus/drivers/deep-robotics-lynx-m20/hikvision"


def test_installed_hikvision_yaml_is_selected_unless_an_explicit_path_is_set(monkeypatch, tmp_path):
    import os
    from importlib import util

    monkeypatch.syspath_prepend(str(DRIVER))
    spec = util.spec_from_file_location("m20_hikvision_entry", DRIVER / "main.py")
    entry = util.module_from_spec(spec)
    spec.loader.exec_module(entry)
    mounted = tmp_path / "mounted.yaml"
    monkeypatch.setattr(entry, "Path", lambda _: mounted)
    monkeypatch.setenv("CONFIG_PATH", "")
    entry.select_hikvision_config()
    assert "CONFIG_PATH" not in os.environ
    mounted.write_text("audio: {backend: hikvision}", encoding="utf-8")
    entry.select_hikvision_config()
    assert os.environ["CONFIG_PATH"] == str(mounted)
    monkeypatch.setenv("CONFIG_PATH", "/custom/config.yaml")
    entry.select_hikvision_config()
    assert os.environ["CONFIG_PATH"] == "/custom/config.yaml"
