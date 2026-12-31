"""Host preflight and Compose checks without a Docker daemon, SDK code or USB."""

import json
import os
from pathlib import Path
import shutil
import stat
import subprocess
import sys
from textwrap import indent
from types import SimpleNamespace

import pytest
import yaml

from dobot.cra.camera_layout import RUNTIME
from dobot.cra.deploy import ext_camera_compose as probe
from dobot.cra.deploy import stage_ext_camera_sdk as stage


ELF = b"\x7fELF\x02\x01\x01".ljust(16, b"\0") + b"\x03\x00\xb7\x00" + bytes(44)


def camera(root, port="2-1.1", number=5):
    directory = root / port
    directory.mkdir(exist_ok=True)
    fields = {"idVendor": "2bdf", "idProduct": "0001", "product": "MV-DB02SNU",
              "busnum": 2, "devnum": number, "dev": f"189:{127 + number}", "speed": 5000}
    for field, value in fields.items():
        (directory / field).write_text(str(value) + "\n")
    return directory


@pytest.fixture
def host(tmp_path, monkeypatch):
    monkeypatch.setattr(probe, "SYS_USB", tmp_path / "sys")
    probe.SYS_USB.mkdir()
    monkeypatch.setattr(probe.sys, "platform", "linux")
    monkeypatch.setattr(probe.platform, "machine", lambda: "aarch64")
    original = Path.lstat

    def node_stat(path, *args, **kwargs):
        if path.parent == Path("/dev/bus/usb/002"):
            return SimpleNamespace(st_mode=stat.S_IFCHR, st_rdev=os.makedev(189, 127 + int(path.name)))
        return original(path, *args, **kwargs)

    monkeypatch.setattr(Path, "lstat", node_stat)
    return camera(probe.SYS_USB)


@pytest.fixture
def staged_sdk(tmp_path):
    root = tmp_path / "sdk"
    package = root / "python/Mv3dRgbdImport"
    package.mkdir(parents=True)
    for name in ("Mv3dRgbdApi.py", "Mv3dRgbdDefine.py"):
        (package / name).write_text("raise AssertionError('must not import an SDK in preflight')\n")
    for folder, files in {
        stage.RGBD: ["libMv3dRgbd.so", "libMv3dCalibUtil.so", "libMv3DDataProcess.so",
                     "Mv3dRgbdCfg.ini"],
        stage.MVS: ["libMvCameraControl.so", "libMvUsb3vTL.so", "libMediaProcess.so",
                    "libusb-1.0.so.0", "CommonParameters.ini"],
    }.items():
        libs = root / folder
        libs.mkdir(parents=True)
        for name in files:
            (libs / name).write_bytes(ELF if ".so" in name else b"[test]")
    return root


def test_preflight_supports_isolated_python_invocation(tmp_path):
    result = subprocess.run(
        [sys.executable, "-IB", probe.__file__, "--help"],
        cwd=tmp_path, text=True, capture_output=True, check=True, timeout=10,
    )
    assert all(flag in result.stdout for flag in ("--usb-only", "--sdk-dir", "--port"))


def test_usb_only_targets_exact_node_and_masks_production_mounts(host, capsys):
    probe.main(["--usb-only"])
    captured = capsys.readouterr()
    assert "SDK not checked" in captured.err
    config = json.loads(captured.out)["services"]
    assert list(config) == ["dobot-cra"]
    service = config["dobot-cra"]
    assert not {"devices", "privileged", "device_cgroup_rules"} & service.keys()
    assert service["restart"] == "no"
    assert service["environment"] == {"DOBOT_CONTROLLER_IP": ""}
    assert service["volumes"] == [
        {"type": "tmpfs", "target": "/dev/bus/usb/${DOBOT_CAMERA_USB_BUS:-002}"},
        {"type": "bind", "source": "/dev/bus/usb/002/005", "target": "/dev/bus/usb/002/005",
         "read_only": True, "bind": {"create_host_path": False}},
        {"type": "tmpfs", "target": "/opt/dobot-camera"},
    ]


def test_standard_deployment_has_no_host_usb_by_default_and_keeps_sdk_env_local():
    base = yaml.safe_load(Path(probe.__file__).with_name("service.yml").read_text())["dobot-cra"]
    assert base["container_name"] == "embodied-dobot-cra"
    assert base["restart"] == "always" and base["network_mode"] == "host"
    assert "DOBOT_CONTROLLER_IP=${DOBOT_CONTROLLER_IP:-192.168.200.1}" in base["environment"]
    assert not base.get("devices") and not base.get("privileged")
    assert base["device_cgroup_rules"] == ["c 189:* rw"]
    assert base["cap_drop"] == ["MKNOD"]
    assert [v for v in base["volumes"] if ":/dev" in v] == [
        "${DOBOT_CAMERA_USB_DIR:-/opt/dobot-camera-usb}/${DOBOT_CAMERA_USB_BUS:-002}"
        ":/dev/bus/usb/${DOBOT_CAMERA_USB_BUS:-002}:ro"]
    assert f"${{DOBOT_CAMERA_SDK_DIR:-{RUNTIME}}}:{RUNTIME}:ro" in base["volumes"]
    assert not any(item.startswith(("DOBOT_CAMERA_", "MV3D_", "MVCAM_", "LD_LIBRARY_PATH=",
                                    "PYTHONPATH=")) for item in base["environment"])


def test_compose_preserves_arm_defaults_and_only_camera_overlay_clears_ip(host, staged_sdk, tmp_path):
    standalone = shutil.which("docker-compose")
    compose = [standalone] if standalone else ["docker", "compose"]
    env = {k: os.environ[k] for k in ("PATH", "HOME", "DOCKER_CONFIG") if k in os.environ}
    env["DOCKER_HOST"] = f"unix://{tmp_path}/no-daemon.sock"
    if not shutil.which(compose[0]) or subprocess.run(
        [*compose, "version"], cwd=tmp_path, env=env, capture_output=True, timeout=10
    ).returncode:
        pytest.skip("Compose CLI required for offline configuration resolution")

    fragment = Path(probe.__file__).with_name("service.yml").read_text()
    base = tmp_path / "base.yml"
    base.write_text("services:\n" + indent(fragment.replace("__IMAGE__", "dobot:compose-test"), "  "))

    def resolve(override=None):
        extra = ["-f", "-"] if override is not None else []
        result = subprocess.run(
            [*compose, "-p", "dobot-camera-test", "-f", str(base), *extra, "config"],
            cwd=tmp_path, env=env, input=json.dumps(override), capture_output=True, text=True,
            check=True, timeout=10,
        )
        return yaml.safe_load(result.stdout)["services"]["dobot-cra"]

    for address, expected, bus in [(None, "192.168.200.1", "002"), ("", "192.168.200.1", "002"),
                                   ("192.0.2.10", "192.0.2.10", "007")]:
        if address is not None:
            env.update(DOBOT_CONTROLLER_IP=address, DOBOT_CAMERA_USB_BUS=bus if address else "",
                       DOBOT_CAMERA_USB_DIR="/dev/camera-usb" if address else "",
                       DOBOT_CAMERA_SDK_DIR="/opt/hik/staged" if address else "")
        target = f"/dev/bus/usb/{bus}"
        default = resolve()
        assert default["environment"]["DOBOT_CONTROLLER_IP"] == expected
        mounts = {v["target"]: v for v in default["volumes"]}
        assert [path for path in mounts if path.startswith("/dev/")] == [target]
        assert mounts[target]["source"] == (f"/dev/camera-usb/{bus}" if address
                                             else f"/opt/dobot-camera-usb/{bus}")
        if not address:
            assert not any(v.get("source", "").startswith("/dev/") for v in mounts.values())
        assert mounts[target]["read_only"]
        runtime = mounts["/opt/dobot-camera"]
        assert runtime["source"] == ("/opt/hik/staged" if address else "/opt/dobot-camera")
        assert runtime["read_only"]
        assert runtime.get("bind", {}).get("create_host_path", True)

        for root in (staged_sdk, None):
            single = resolve(probe.override(None, root))
            assert single["environment"] == {**default["environment"], "DOBOT_CONTROLLER_IP": ""}
            assert single["restart"] == "no"
            assert single["cap_drop"] == ["MKNOD"]
            assert single["device_cgroup_rules"] == ["c 189:* rw"]
            assert not single.get("devices")
            node = "/dev/bus/usb/002/005"
            usb = {v["target"]: v for v in single["volumes"] if v["target"].startswith("/dev/")}
            assert set(usb) == {target, node}
            assert usb[target] == {"type": "tmpfs", "target": target}
            assert usb[node]["type"] == "bind" and usb[node]["source"] == node
            assert usb[node]["read_only"]
            sdk_mounts = [v for v in single["volumes"] if v["target"].startswith("/opt/dobot-camera")]
            assert len(sdk_mounts) == 1
            if root is None:
                assert sdk_mounts[0] == {"type": "tmpfs", "target": "/opt/dobot-camera"}
            else:
                assert sdk_mounts[0]["source"] == str(root.resolve())
                assert sdk_mounts[0]["read_only"]


    # Explicit opt-in via the host Compose environment, including a custom bus.
    env["DOBOT_CAMERA_USB_DIR"] = "/dev/bus/usb"
    enabled = resolve()
    visible = [v for v in enabled["volumes"] if v["target"].startswith("/dev/")]
    assert len(visible) == 1 and visible[0]["read_only"]
    assert visible[0]["source"] == visible[0]["target"] == "/dev/bus/usb/007"


@pytest.mark.parametrize("field,value", [
    ("idVendor", "0000"), ("idProduct", "0000"), ("product", "MV-EB435i"),
    ("dev", "189:140"), ("busnum", "0"), ("devnum", "128"),
])
def test_wrong_device_or_stale_number_emits_no_config(host, field, value, capsys):
    (host / field).write_text(value)
    with pytest.raises(SystemExit) as exc:
        probe.main(["--usb-only"])
    assert exc.value.code == 2 and not capsys.readouterr().out


def test_multiple_cameras_require_explicit_selection_and_refresh(host):
    camera(probe.SYS_USB, "2-1.3", 7)
    with pytest.raises(ValueError, match="--port"):
        probe.override(None, None)
    assert probe._camera("2-1.3") == "/dev/bus/usb/002/007"
    camera(probe.SYS_USB, "2-1.3", 11)
    assert probe._camera("2-1.3") == "/dev/bus/usb/002/011"
    with pytest.raises(ValueError, match="No matching"):
        probe._camera("2-1.4")


def test_480_warns_without_claiming_a_super_speed_link(host, capsys):
    (host / "speed").write_text("480")
    probe.main(["--usb-only"])
    assert "480 Mb/s" in capsys.readouterr().err


def test_reject_regular_file_instead_of_device(host, monkeypatch):
    monkeypatch.setattr(Path, "lstat", lambda p: SimpleNamespace(st_mode=stat.S_IFREG, st_rdev=0))
    with pytest.raises(ValueError, match="does not match"):
        probe._camera(None)


def test_single_verified_sdk_root_is_readonly_without_environment_changes(host, staged_sdk, capsys):
    probe.main(["--sdk-dir", str(staged_sdk), "--port", "2-1.1"])
    service = json.loads(capsys.readouterr().out)["services"]["dobot-cra"]
    assert service["environment"] == {"DOBOT_CONTROLLER_IP": ""}
    assert [v for v in service["volumes"] if v["target"].startswith("/opt/")] == [
        {"type": "bind", "source": str(staged_sdk.resolve()), "target": "/opt/dobot-camera",
         "read_only": True, "bind": {"create_host_path": False}}]


@pytest.mark.parametrize("data", [b"MZ", ELF[:18] + b"\x3e\x00" + ELF[20:], ELF[:24]])
def test_wrong_architecture_or_invalid_sdk(host, staged_sdk, data, capsys):
    (staged_sdk / stage.RGBD / "libMv3dRgbd.so").write_bytes(data)
    with pytest.raises(SystemExit):
        probe.main(["--sdk-dir", str(staged_sdk)])
    assert capsys.readouterr().out == ""


@pytest.mark.parametrize("file", [f"{stage.PACKAGE}/Mv3dRgbdDefine.py", f"{stage.MVS}/libMvUsb3vTL.so"])
def test_missing_or_external_file_is_rejected(host, staged_sdk, file, tmp_path):
    target = staged_sdk / file
    external = target.rename(tmp_path / target.name)
    with pytest.raises(ValueError, match="SDK file"):
        probe.override(None, staged_sdk)
    target.symlink_to(external)
    with pytest.raises(ValueError, match="external"):
        probe.override(None, staged_sdk)


def test_missing_or_flat_sdk_cannot_generate_config(host, staged_sdk, tmp_path, capsys):
    missing = tmp_path / "missing"
    with pytest.raises(SystemExit):
        probe.main(["--sdk-dir", str(missing)])
    assert not missing.exists()
    flat = tmp_path / "flat"
    flat.mkdir()
    (staged_sdk / stage.RGBD).rename(flat / "lib")
    (staged_sdk / "python").rename(flat / "python")
    with pytest.raises(SystemExit):
        probe.main(["--sdk-dir", str(flat)])
    assert not capsys.readouterr().out


def test_reject_compose_interpolation_in_checked_sdk_path(host, staged_sdk, tmp_path):
    root = staged_sdk.rename(tmp_path / "sdk$HOME")
    with pytest.raises(ValueError, match="Compose source"):
        probe.override(None, root)


def test_wrong_host_cannot_generate_config(host, monkeypatch):
    monkeypatch.setattr(probe.platform, "machine", lambda: "x86_64")
    with pytest.raises(ValueError, match="Jetson"):
        probe.override(None, None)


def test_wrong_architecture_in_sdk_transport_is_rejected(host, staged_sdk):
    transport = staged_sdk / stage.MVS / "libMvUsb3vTL.so"
    transport.write_bytes(ELF[:18] + b"\x3e\x00" + ELF[20:])
    with pytest.raises(ValueError, match="AArch64"):
        probe.override(None, staged_sdk)
