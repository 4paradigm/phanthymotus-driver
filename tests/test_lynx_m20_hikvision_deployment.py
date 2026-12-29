"""The optional Hikvision inputs are mounted read-only; no full driver YAML is consumed."""

import re
from pathlib import Path

import yaml

DRIVER = Path(__file__).resolve().parents[1] / "deep_robotics/lynx_m20"


def test_arm64_wheel_lock_matches_local_dependencies():
    def entries(name):
        lines = (DRIVER / name).read_text(encoding="utf-8").splitlines()
        return [line.strip() for line in lines if line.strip() and not line.startswith("#")]

    locked = entries("requirements.arm64.lock")
    assert sorted(line.split()[0] for line in locked) == sorted(entries("requirements.txt"))
    assert all(re.fullmatch(r"\S+==\S+ --hash=sha256:[a-f0-9]{64}", line) for line in locked)
    dockerfile = (DRIVER / "Dockerfile").read_text(encoding="utf-8")
    assert "--require-hashes" in dockerfile and "--only-binary=:all:" in dockerfile
    assert "requirements.arm64.lock" in dockerfile
    assert dockerfile.index("command -v strip") < dockerfile.index("pip3 install")
    assert dockerfile.index("pip3 install") < dockerfile.index("strip --strip-debug")


def test_service_has_explicit_hikvision_secrets():
    dockerfile = (DRIVER / "Dockerfile").read_text(encoding="utf-8")
    for module in ("camera", "client", "config", "video"):
        assert f"hikvision_{module}.py" in dockerfile
    service = yaml.safe_load((DRIVER / "deploy/service.yml").read_text(encoding="utf-8"))[
        "deep-robotics-lynx-m20"
    ]
    mounts = [mount for mount in service["volumes"] if isinstance(mount, dict)]
    # Compose does not use service env_file for interpolation.
    # Fixed host paths must work with no shell variables and on fresh robots.
    assert mounts == [
        {
            "type": "bind",
            "source": "/opt/phanthy-motus/drivers/deep-robotics-lynx-m20/hikvision",
            "target": "/run/secrets/hikvision",
            "read_only": True,
            "bind": {"create_host_path": True},
        }
    ]
    assert all(
        not key.startswith("CONFIG_PATH") and not key.startswith("M20_HIKVISION_CONFIG")
        for key in service["environment"]
    )
    # Switches reach the container through env_file; an `environment` entry would override it.
    assert "/opt/phanthy-motus/.env" in service["env_file"]
    assert not any(
        key.split("=", 1)[0]
        in (
            "M20_INSPECTION_CAMERA_ENABLED",
            "M20_HIKVISION_ALLOW_INSECURE_RTSP",
        )
        for key in service["environment"]
    )
