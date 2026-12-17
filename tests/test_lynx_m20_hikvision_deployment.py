"""The optional hardware configuration must not leak credentials or create paths."""
from pathlib import Path

import yaml

DRIVER = Path(__file__).resolve().parents[1] / "deep_robotics/lynx_m20"


def test_normal_service_has_explicit_optional_hikvision_mounts():
    service=yaml.safe_load((DRIVER/"deploy/service.yml").read_text(encoding="utf-8"))["deep-robotics-lynx-m20"]
    mounts=[mount for mount in service["volumes"] if isinstance(mount,dict)]
    assert len(mounts)==3
    assert {mount["source"] for mount in mounts} == {"${M20_HIKVISION_CREDENTIAL_FILE:-/dev/null}",
              "${M20_HIKVISION_CA_FILE:-/dev/null}","${M20_HIKVISION_CONFIG_FILE:-/dev/null}"}
    for mount in mounts:
        assert mount["read_only"] is True
        assert mount["bind"]["create_host_path"] is False
    assert "CONFIG_PATH=${M20_HIKVISION_CONFIG_PATH:-}" in service["environment"]


def test_manual_override_only_adds_explicit_pro_configuration():
    override = yaml.safe_load((DRIVER / "deploy/hikvision.override.yml").read_text(encoding="utf-8"))
    service = override["services"]["deep-robotics-lynx-m20"]
    assert "volumes" not in service
    assert service["environment"] == {
        "CONFIG_PATH": "/run/secrets/m20_hikvision_driver.yaml",
        "M20_MODEL_VARIANT": "pro",
    }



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
