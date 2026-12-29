import io
import os
import re
import sys
from pathlib import Path
from unittest.mock import Mock, patch

import pytest
import yaml

from deep_robotics.lynx_m20 import device
from deep_robotics.lynx_m20.hikvision_camera import Camera
from deep_robotics.lynx_m20.hikvision_client import credentials_from_config
from deep_robotics.lynx_m20.hikvision_config import camera_config

DRIVER = Path(device.__file__).parent
CONFIG = DRIVER / "config.yaml"
SECRET = b'{"username":"demo","password":"synthetic"}'
ENABLE = "M20_INSPECTION_CAMERA_ENABLED"
TRANSPORT = "M20_HIKVISION_ALLOW_INSECURE_RTSP"


@pytest.mark.parametrize("value,allowed", [(" TrUe ", True), ("1", False), ("", False)])
def test_switches_are_independent_and_fail_closed(value, allowed):
    image = yaml.safe_load(CONFIG.read_text(encoding="utf-8"))
    original = image["inspection_camera"].copy()
    assert original["enabled"] is original["allow_insecure_rtsp"] is False
    with patch.dict(os.environ, {ENABLE: value}, clear=True):
        assert camera_config(image) == {**original, "enabled": allowed}
    with patch.dict(os.environ, {TRANSPORT: value}, clear=True):
        assert camera_config(image) == {**original, "allow_insecure_rtsp": allowed}
    assert image["inspection_camera"] == original


@pytest.mark.parametrize("variant,switch,failure,registered", [
    ("standard", "true", None, False),
    ("pro", None, None, False),
    ("pro", "typo", None, False),
    ("pro", "true", None, True),
    ("pro", "true", "configuration", False),
    ("pro", "true", "publisher", False),
])
def test_camera_registration_preserves_pro_tools(variant, switch, failure, registered, caplog):
    image = dict(yaml.safe_load(CONFIG.read_text(encoding="utf-8")), battery={"enabled": False})
    if failure == "configuration":
        image["inspection_camera"] = "private detail"
    env = {"M20_MODEL_VARIANT": variant, "M20_GAS_SENSOR_ENABLED": "false"}
    if switch is not None:
        env[ENABLE] = switch
    nodes = Mock(is_pro=variant == "pro", streams={})
    nodes.core.create_publisher.side_effect = RuntimeError("private detail") if failure == "publisher" else None
    with (
        patch.object(device, "M20Nodes", return_value=nodes),
        patch.dict(os.environ, env, clear=True),
        patch.dict(sys.modules, {"sensor_msgs.msg": Mock()}),
    ):
        plugins = device.build_plugins(image, "test", Mock())
    assert any(isinstance(p, Camera) for p in plugins) is registered
    assert any(isinstance(p, device.M20ProNavigationPlugin) for p in plugins) is nodes.is_pro
    nodes.core.start.assert_called_once()
    assert "private detail" not in caplog.text
    if failure:
        assert f"Skipping inspection_camera during {failure}" in caplog.text
    elif registered:
        assert nodes.core.create_publisher.call_args.args[1] == "/test/lynx_m20/inspection_camera"
        assert nodes.core.method_calls[-1][0] == "start"
    else:
        nodes.core.create_publisher.assert_not_called()


@pytest.mark.parametrize(
    "body", [SECRET.ljust(8193), b"[]", b'{"username":"u","password":""}', b"{"],
    ids=["oversized", "not-object", "empty-password", "malformed"],
)
def test_invalid_credentials(body):
    with patch("pathlib.Path.open", return_value=io.BytesIO(body)), pytest.raises(ValueError):
        credentials_from_config({})


def test_only_read_the_mounted_secret():
    with patch("pathlib.Path.open", return_value=io.BytesIO(SECRET)) as read:
        with pytest.raises(ValueError):
            credentials_from_config({"credential_file": "/tmp/secret"})
        read.assert_not_called()
        assert credentials_from_config({}) == ("demo", "synthetic")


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
