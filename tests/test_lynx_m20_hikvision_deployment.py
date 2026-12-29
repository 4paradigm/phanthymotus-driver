"""The optional hardware configuration must not expose writable credentials."""
from pathlib import Path

import yaml

DRIVER = Path(__file__).resolve().parents[1] / "deep_robotics/lynx_m20"


def test_read_only_hikvision_directory():
    service = yaml.safe_load((DRIVER / "deploy/service.yml").read_text())["deep-robotics-lynx-m20"]
    mounts = [v for v in service["volumes"] if isinstance(v, dict)
              and v["target"] == "/run/secrets/hikvision"]
    assert len(mounts) == 1 and mounts[0]["read_only"] is True
    assert mounts[0]["source"] == "/opt/phanthy-motus/drivers/deep-robotics-lynx-m20/hikvision"


def test_only_explicit_driver_config_selects_audio_settings(monkeypatch, tmp_path):
    from common.vendor_runtime import load_config

    entry = DRIVER / "main.py"
    monkeypatch.delenv("CONFIG_PATH", raising=False)
    image = load_config(entry)
    assert image["audio"]["hikvision"]["exclusive"] is False
    assert image["microphone"]["enabled"] is False
    manual = yaml.safe_load((DRIVER / "deploy/hikvision.override.yml").read_text())
    env = manual["services"]["deep-robotics-lynx-m20"]["environment"]
    assert env["CONFIG_PATH"] == "/run/secrets/hikvision/m20_hikvision_driver.yaml"
    approved = tmp_path / "m20_hikvision_driver.yaml"
    monkeypatch.setenv("CONFIG_PATH", str(approved))
    import pytest
    with pytest.raises(FileNotFoundError):
        load_config(entry)
    image["microphone"]["enabled"] = True
    approved.write_text(yaml.safe_dump(image), encoding="utf-8")
    assert load_config(entry)["microphone"]["enabled"] is True
