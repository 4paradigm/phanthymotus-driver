import re
from pathlib import Path

import yaml

DRIVER = Path(__file__).resolve().parents[1] / "deep_robotics/lynx_m20"


def test_arm64_wheel_lock_matches_local_dependencies():
    lock = (DRIVER / "requirements.arm64.lock").read_text().splitlines()
    wheels = [line for line in lock if line and not line.startswith("#")]
    pins = (DRIVER / "requirements.txt").read_text().splitlines()
    assert sorted(line.split()[0] for line in wheels) == sorted(pins)
    assert all(re.fullmatch(r"\S+==\S+ --hash=sha256:[a-f0-9]{64}", line) for line in wheels)
    dockerfile = (DRIVER / "Dockerfile").read_text()
    assert "--require-hashes" in dockerfile and "--only-binary=:all:" in dockerfile
    assert "requirements.arm64.lock" in dockerfile


def test_secret_mount_and_switches():
    service = yaml.safe_load((DRIVER / "deploy/service.yml").read_text())["deep-robotics-lynx-m20"]
    mounts = [m for m in service["volumes"] if isinstance(m, dict)]
    (mount,) = [m for m in mounts if m["target"] == "/run/secrets/hikvision"]
    assert mount["source"] == "/opt/phanthy-motus/drivers/deep-robotics-lynx-m20/hikvision"
    assert mount["type"] == "bind" and mount["read_only"] is True
    assert mount["bind"]["create_host_path"] is True
    assert "/opt/phanthy-motus/.env" in service["env_file"]
    overrides = ("CONFIG_PATH", "M20_HIKVISION_", "M20_INSPECTION_")
    assert not any(s.startswith(overrides) for s in service["environment"])
