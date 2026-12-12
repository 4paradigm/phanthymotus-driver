"""The optional hardware configuration must not leak credentials or create paths."""
from pathlib import Path

import yaml

DRIVER = Path(__file__).resolve().parents[1] / "deep_robotics/lynx_m20"


def test_optional_hikvision_mounts_require_existing_files():
    override = yaml.safe_load((DRIVER / "deploy/hikvision.override.yml").read_text(encoding="utf-8"))
    service = override["services"]["deep-robotics-lynx-m20"]
    mounts = service["volumes"]
    assert {mount["target"] for mount in mounts} == {
        "/run/secrets/m20_hikvision.json", "/run/secrets/m20_hikvision_device_cert.pem",
        "/run/secrets/m20_hikvision_driver.yaml"}
    for mount in mounts:
        assert mount["type"] == "bind"
        assert mount["read_only"] is True
        assert mount["bind"]["create_host_path"] is False
        assert mount["source"].startswith("${M20_HIKVISION_") and ":?" in mount["source"]
    assert service["environment"]["CONFIG_PATH"] == "/run/secrets/m20_hikvision_driver.yaml"
    assert service["environment"]["M20_MODEL_VARIANT"] == "pro"
    docker = (DRIVER / "Dockerfile").read_text(encoding="utf-8")
    assert "COPY deploy/hikvision.override.yml /deploy/hikvision.override.yml" in docker
