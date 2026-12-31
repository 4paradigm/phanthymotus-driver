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
    library = tmp_path / "libusb-1.0.so.0"
    library.write_bytes(ELF)
    monkeypatch.setattr(probe, "LIBUSB", library)
    original = Path.lstat

    def node_stat(path, *args, **kwargs):
        if path.parent == Path("/dev/bus/usb/002"):
            return SimpleNamespace(st_mode=stat.S_IFCHR, st_rdev=os.makedev(189, 127 + int(path.name)))
        return original(path, *args, **kwargs)

    monkeypatch.setattr(Path, "lstat", node_stat)
    return camera(probe.SYS_USB)


@pytest.fixture
def sdk(tmp_path):
    root = tmp_path / "sdk"
    package = root / "python/Mv3dRgbdImport"
    package.mkdir(parents=True)
    for name in ("Mv3dRgbdApi.py", "Mv3dRgbdDefine.py"):
        (package / name).write_text("raise AssertionError('must not import an SDK in preflight')\n")
    (root / "lib").mkdir()
    (root / "lib/libMv3dRgbd.so").write_bytes(ELF)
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
    assert service["devices"] == ["/dev/bus/usb/002/005:/dev/bus/usb/002/005:rw"]
    assert "privileged" not in service and "device_cgroup_rules" not in service
    assert service["cap_drop"] == ["MKNOD"] and service["restart"] == "no"
    assert service["environment"]["DOBOT_CONTROLLER_IP"] == ""
    assert service["environment"]["PYTHONPATH"] == "/work"
    assert service["volumes"][:2] == [
        {"type": "tmpfs", "target": "/dev/bus/usb"},
        {"type": "tmpfs", "target": "/opt/dobot-camera"},
    ]
    assert [m["source"] for m in service["volumes"][2:]] == [str(probe.LIBUSB.resolve())]


def test_standard_deployment_uses_usbfs_and_same_runtime_as_staged_sdk(host, staged_sdk):
    base = yaml.safe_load(Path(probe.__file__).with_name("service.yml").read_text())["dobot-cra"]
    assert base["container_name"] == "embodied-dobot-cra"
    assert base["restart"] == "always" and base["network_mode"] == "host"
    assert "DOBOT_CONTROLLER_IP=${DOBOT_CONTROLLER_IP:-192.168.200.1}" in base["environment"]
    assert not base.get("devices") and not base.get("privileged")
    assert base["device_cgroup_rules"] == ["c 189:* rw"]
    assert base["cap_drop"] == ["MKNOD"]
    assert [v for v in base["volumes"] if ":/dev" in v] == [
        "${DOBOT_CAMERA_USB_DIR:-/dev/bus/usb}:/dev/bus/usb:ro"]
    # A bind sourced from a missing host folder would hide the in-image SDK.
    assert all(":/opt/dobot-camera" not in value for value in base["volumes"])
    dockerfile = Path(probe.__file__).parents[1].joinpath("Dockerfile").read_text()
    assert "COPY --from=camera-sdk /opt/dobot-camera/ /opt/dobot-camera/" in dockerfile
    assert "RUN --network=none" in dockerfile and "libMvUsb3vTL.so" in dockerfile
    for key, value in stage._staged_runtime(staged_sdk)[1].items():
        assert f"{key}={value}" in dockerfile
        assert not any(item.startswith(key + "=") for item in base["environment"])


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

    env.update(DOBOT_CAMERA_USB_DIR="")
    for address, expected in [(None, "192.168.200.1"), ("", "192.168.200.1"), ("192.0.2.10", "192.0.2.10")]:
        if address is not None:
            env["DOBOT_CONTROLLER_IP"] = address
        default = resolve()
        assert default["environment"]["DOBOT_CONTROLLER_IP"] == expected
        mounts = {v["target"]: v for v in default["volumes"]}
        assert "/opt/dobot-camera" not in mounts
        assert mounts["/dev/bus/usb"]["source"] == "/dev/bus/usb"
        assert mounts["/dev/bus/usb"]["read_only"]
        single = resolve(probe.override(None, staged_sdk))
        assert single["environment"]["DOBOT_CONTROLLER_IP"] == ""
        assert single["restart"] == "no"
        assert {v["target"] for v in single["volumes"] if v["type"] == "tmpfs"} == {
            "/dev/bus/usb", "/opt/dobot-camera"}
        assert len(single["devices"]) == 1
        assert single["devices"][0]["target"] == "/dev/bus/usb/002/005"

    env.update(DOBOT_CAMERA_SDK_DIR="/opt/hik/staged", DOBOT_CAMERA_USB_DIR="/dev/camera-usb")
    mounts = {v["target"]: v for v in resolve()["volumes"]}
    assert "/opt/dobot-camera" not in mounts
    assert mounts["/dev/bus/usb"]["source"] == "/dev/camera-usb"
    usb_only = resolve(probe.override(None, None))
    assert usb_only["environment"]["PYTHONPATH"] == "/work"
    assert not any(v.get("source") in ("/dev/camera-usb", "/opt/hik/staged") for v in usb_only["volumes"])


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


def test_sdk_mounts_are_narrow_readonly_and_keep_work(host, sdk):
    service = probe.override(None, sdk)["services"]["dobot-cra"]
    mounts = [v for v in service["volumes"] if v["type"] == "bind"]
    assert len(mounts) == 3
    assert all(v["read_only"] and not v["bind"]["create_host_path"] for v in mounts)
    assert [v["source"] for v in mounts[1:]] == [
        str(sdk.resolve() / "lib"), str(sdk.resolve() / "python/Mv3dRgbdImport")]
    assert service["environment"]["PYTHONPATH"] == "/work:/opt/dobot-camera/python"
    assert service["environment"]["LD_LIBRARY_PATH"] == "/opt/dobot-camera/usb:/opt/dobot-camera/lib"


@pytest.mark.parametrize("data", [b"MZ", ELF[:18] + b"\x3e\x00" + ELF[20:], ELF[:24]])
def test_wrong_architecture_or_invalid_sdk(host, sdk, data, capsys):
    (sdk / "lib/libMv3dRgbd.so").write_bytes(data)
    with pytest.raises(SystemExit):
        probe.main(["--sdk-dir", str(sdk)])
    assert capsys.readouterr().out == ""


def test_missing_binding_or_link_outside_mount_is_rejected(host, sdk):
    target = sdk / "python/Mv3dRgbdImport/Mv3dRgbdDefine.py"
    target.unlink()
    with pytest.raises(ValueError, match="SDK file"):
        probe.override(None, sdk)
    target.symlink_to(probe.LIBUSB)
    with pytest.raises(ValueError, match="external"):
        probe.override(None, sdk)


def test_missing_runtime_or_wrong_host_cannot_generate_config(host, monkeypatch):
    probe.LIBUSB.unlink()
    with pytest.raises(ValueError, match="Missing library"):
        probe.override(None, None)
    monkeypatch.setattr(probe.platform, "machine", lambda: "x86_64")
    with pytest.raises(ValueError, match="Jetson"):
        probe.override(None, None)


@pytest.fixture
def staged_sdk(sdk):
    for folder, files in {
        "Mv3dRgbdSDK": ["libMv3dRgbd.so", "libMv3dCalibUtil.so", "libMv3DDataProcess.so",
                        "Mv3dRgbdCfg.ini"],
        "MVS": ["libMvCameraControl.so", "libMvUsb3vTL.so", "libMediaProcess.so",
                "libusb-1.0.so.0", "CommonParameters.ini"],
    }.items():
        libs = sdk / folder / "lib/aarch64"
        libs.mkdir(parents=True)
        for name in files:
            (libs / name).write_bytes(ELF if ".so" in name else b"[test]")
    return sdk


def test_staged_sdk_uses_bundled_usb_and_separate_component_roots(host, staged_sdk):
    probe.LIBUSB.unlink()
    service = probe.override(None, staged_sdk)["services"]["dobot-cra"]
    env = service["environment"]
    rgbd = "/opt/dobot-camera/Mv3dRgbdSDK/lib/aarch64"
    mvcc = "/opt/dobot-camera/MVS/lib/aarch64"
    assert env["LD_LIBRARY_PATH"] == f"{rgbd}:{mvcc}"
    assert env["MVCAM_COMMON_RUNENV"] + "/aarch64" == mvcc
    assert env["MV3D_RGBD_COMMON_RUNENV"] + "/aarch64" == rgbd
    assert env["MV3D_RGBD_SDK_PATH"] + "/lib/aarch64" == rgbd
    assert env["DOBOT_CONTROLLER_IP"] == ""
    assert env["PYTHONPATH"] == "/work:/opt/dobot-camera/python"
    assert [m["target"] for m in service["volumes"] if m["type"] == "bind"] == [
        rgbd, mvcc, "/opt/dobot-camera/python/Mv3dRgbdImport"]
    assert all(m["read_only"] for m in service["volumes"] if m["type"] == "bind")


def test_broken_staged_runtime_cannot_fall_back_to_flat_runtime(host, staged_sdk):
    transport = staged_sdk / "MVS/lib/aarch64/libMvUsb3vTL.so"
    transport.write_bytes(ELF[:18] + b"\x3e\x00" + ELF[20:])
    with pytest.raises(ValueError, match="AArch64"):
        probe.override(None, staged_sdk)
    transport.unlink()
    transport.symlink_to(probe.LIBUSB)
    with pytest.raises(ValueError, match="external"):
        probe.override(None, staged_sdk)
