"""The optional hardware configuration must not leak credentials or create paths."""
from pathlib import Path

import yaml

DRIVER = Path(__file__).resolve().parents[1] / "deep_robotics/lynx_m20"


def test_platform_service_fragment_contains_all_hikvision_mounts():
    raw=(DRIVER/"deploy/service.yml").read_text(encoding="utf-8")
    # The company run-pr-image tool wraps this single-service fragment in
    # services:, replacing only the image reference. No second file is loaded.
    generated="services:\n"+"\n".join("  "+line for line in raw.splitlines())
    service=yaml.safe_load(generated)["services"]["deep-robotics-lynx-m20"]
    mounts=[mount for mount in service["volumes"] if isinstance(mount,dict)]
    assert {mount["target"] for mount in mounts} == {
        "/run/secrets/m20_hikvision.json", "/run/secrets/m20_hikvision_device_cert.pem",
        "/run/secrets/m20_hikvision_driver.yaml"}
    for mount in mounts:
        assert mount["type"] == "bind"
        assert mount["read_only"] is True
        assert mount["bind"]["create_host_path"] is False
        assert mount["source"].startswith("${M20_HIKVISION_")
    assert "CONFIG_PATH=${M20_HIKVISION_CONFIG_PATH:-/work/deep_robotics/lynx_m20/config.yaml}" in service["environment"]
    assert "M20_MODEL_VARIANT=${M20_MODEL_VARIANT:-standard}" in service["environment"]
    docker = (DRIVER / "Dockerfile").read_text(encoding="utf-8")
    assert "COPY deploy/service.yml /deploy/service.yml" in docker
    assert "hikvision.override.yml" not in docker


def test_normal_service_has_explicit_optional_hikvision_mounts():
    service=yaml.safe_load((DRIVER/"deploy/service.yml").read_text(encoding="utf-8"))["deep-robotics-lynx-m20"]
    mounts=[mount for mount in service["volumes"] if isinstance(mount,dict)]
    assert len(mounts)==3
    assert {mount["source"] for mount in mounts} == {"${M20_HIKVISION_CREDENTIAL_FILE:-/dev/null}",
              "${M20_HIKVISION_CA_FILE:-/dev/null}","${M20_HIKVISION_CONFIG_FILE:-/dev/null}"}
    for mount in mounts:
        assert mount["read_only"] is True
        assert mount["bind"]["create_host_path"] is False
    assert "CONFIG_PATH=${M20_HIKVISION_CONFIG_PATH:-/work/deep_robotics/lynx_m20/config.yaml}" in service["environment"]
