"""The optional Hikvision inputs are mounted read-only; no full driver YAML is consumed."""
from pathlib import Path

import yaml

DRIVER = Path(__file__).resolve().parents[1] / "deep_robotics/lynx_m20"


def test_service_has_explicit_hikvision_secrets():
    service = yaml.safe_load((DRIVER / "deploy/service.yml").read_text(encoding="utf-8"))["deep-robotics-lynx-m20"]
    mounts = [mount for mount in service["volumes"] if isinstance(mount, dict)]
    assert len(mounts) == 2
    assert {mount["source"] for mount in mounts} == {
        "${M20_HIKVISION_CREDENTIAL_FILE:-/dev/null}",
        "${M20_HIKVISION_CA_FILE:-/dev/null}",
    }
    for mount in mounts:
        assert mount["read_only"] is True
        assert mount["bind"]["create_host_path"] is False
    assert all(
        not key.startswith("CONFIG_PATH") and not key.startswith("M20_HIKVISION_CONFIG")
        for key in service["environment"]
    )
