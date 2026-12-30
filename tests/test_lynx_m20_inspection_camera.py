import os
import sys
from pathlib import Path, PurePosixPath
from unittest.mock import Mock, patch

import pytest
import yaml

from deep_robotics.lynx_m20 import device, hikvision_config as config
from deep_robotics.lynx_m20.hikvision_camera import Camera
from deep_robotics.lynx_m20.hikvision_config import camera_config, credentials_from_config

DRIVER = Path(device.__file__).parent
ENABLE = "M20_INSPECTION_CAMERA_ENABLED"
TRANSPORT = "M20_HIKVISION_ALLOW_INSECURE_RTSP"


def test_camera_defaults_and_independent_opt_in():
    image = yaml.safe_load((DRIVER / "config.yaml").read_text(encoding="utf-8"))
    cfg = image["inspection_camera"].copy()
    assert cfg["enabled"] is cfg["allow_insecure_rtsp"] is False
    with patch.dict(os.environ, {ENABLE: " TrUe ", TRANSPORT: "1"}):
        assert camera_config(image) == {**cfg, "enabled": True}
    assert image["inspection_camera"] == cfg


@pytest.mark.parametrize("pro,enabled,fail,registered", [
    (False, "true", False, False), (True, "typo", False, False),
    (True, "true", True, False), (True, "true", False, True),
])
def test_optional_camera_isolated_from_navigation(pro, enabled, fail, registered, caplog):
    nodes = Mock(is_pro=pro, streams={})
    if fail:
        nodes.core.create_publisher.side_effect = RuntimeError("private detail")
    with (
        patch.object(device, "M20Nodes", return_value=nodes),
        patch.dict(os.environ, {ENABLE: enabled}, clear=True),
        patch.dict(sys.modules, {"sensor_msgs.msg": Mock()}),
    ):
        plugins = device.build_plugins({"battery": {"enabled": False}}, "test", Mock())
    assert any(isinstance(p, Camera) for p in plugins) is registered
    assert any(isinstance(p, device.M20ProNavigationPlugin) for p in plugins) is pro
    nodes.core.start.assert_called_once()
    if fail:
        assert "publisher setup" in caplog.text and "private detail" not in caplog.text


def test_credentials_only_from_valid_mounted_secret(tmp_path, monkeypatch):
    monkeypatch.setattr(config, "SECRET_DIR", PurePosixPath(tmp_path.as_posix()))
    path = tmp_path / "m20_hikvision.json"
    secret = b'{"username":"demo","password":"synthetic"}'
    with pytest.raises(ValueError):
        credentials_from_config({"credential_file": "/tmp/secret"})
    path.write_bytes(secret)
    assert credentials_from_config({}) == ("demo", "synthetic")
    path.write_bytes(secret.ljust(8193))
    with pytest.raises(ValueError):
        credentials_from_config({})


@pytest.mark.skipif(not hasattr(os, "O_NOFOLLOW"), reason="requires O_NOFOLLOW")
def test_camera_secret_cannot_be_a_symlink(tmp_path, monkeypatch):
    monkeypatch.setattr(config, "SECRET_DIR", PurePosixPath(tmp_path.as_posix()))
    target = tmp_path / "actual.json"
    target.write_text('{"username":"demo","password":"synthetic"}')
    (tmp_path / "m20_hikvision.json").symlink_to(target)
    with pytest.raises(OSError):
        credentials_from_config({})


def test_camera_mounts_only_credentials_and_uses_image_decoder():
    service = yaml.safe_load((DRIVER / "deploy/service.yml").read_text())["deep-robotics-lynx-m20"]
    mounts = {m["target"]: m for m in service["volumes"] if isinstance(m, dict)}
    assert all("/opt/lynx-m20/pyav" not in str(volume) for volume in service["volumes"])
    secret = mounts["/run/secrets/hikvision"]
    assert secret["source"] == "/opt/phanthy-motus/drivers/deep-robotics-lynx-m20/hikvision"
    assert secret["read_only"] is True
    assert secret["bind"]["create_host_path"] is True
