import json
import subprocess
from unittest.mock import patch

import pytest

from agilex.piper.deploy import configure_feedback as socketcan


def test_adapter_identity_comes_from_usb_parent(tmp_path, monkeypatch):
    net = tmp_path / "net"
    net.mkdir()
    usb = tmp_path / "usb" / "2-1"
    device = usb / "interface"
    device.mkdir(parents=True)
    (usb / "serial").write_text("test-adapter\n", encoding="ascii")
    driver = tmp_path / "gs_usb"
    driver.mkdir()
    (device / "driver").symlink_to(driver, target_is_directory=True)
    interface = net / "can1"
    interface.mkdir()
    (interface / "device").symlink_to(device, target_is_directory=True)
    monkeypatch.setattr(socketcan, "SYS_NET", net)

    assert socketcan.adapter_serial("can1") == "test-adapter"
    (device / "driver").unlink()
    driver = tmp_path / "mttcan"
    driver.mkdir()
    (device / "driver").symlink_to(driver, target_is_directory=True)
    with pytest.raises(ValueError, match="expected gs_usb"):
        socketcan.adapter_serial("can1")


def test_down_interface_is_brought_up_at_piper_bitrate():
    with (
        patch.object(socketcan, "adapter_serial", return_value="test-adapter"),
        patch.object(socketcan.subprocess, "check_output", return_value='[{"flags":[]}]'),
        patch.object(socketcan.subprocess, "run") as run,
    ):
        socketcan.activate("can1", "test-adapter")

    run.assert_called_once_with(
        [
            "ip", "link", "set", "dev", "can1", "up", "type", "can",
            "bitrate", "1000000", "listen-only", "off", "loopback", "off",
        ],
        check=True,
    )


@pytest.mark.parametrize(
    ("bitrate", "modes"),
    [(1_000_000, []), (500_000, []), (1_000_000, ["LISTEN-ONLY"]), (1_000_000, ["FD"])],
)
def test_active_interface_is_never_reconfigured(bitrate, modes):
    details = {
        "flags": ["UP"],
        "linkinfo": {"info_data": {"bittiming": {"bitrate": bitrate}, "ctrlmode": modes}},
    }
    with (
        patch.object(socketcan, "adapter_serial", return_value="test-adapter"),
        patch.object(socketcan.subprocess, "check_output", return_value=json.dumps([details])),
        patch.object(socketcan.subprocess, "run") as run,
    ):
        if bitrate == 1_000_000 and not modes:
            socketcan.activate("can1", "test-adapter")
        else:
            with pytest.raises(ValueError, match="different CAN settings"):
                socketcan.activate("can1", "test-adapter")
    run.assert_not_called()


def test_bus_off_interface_requires_operator_attention():
    details = {
        "flags": ["UP"],
        "linkinfo": {"info_data": {"bittiming": {"bitrate": 1_000_000}, "state": "BUS-OFF"}},
    }
    with (
        patch.object(socketcan, "adapter_serial", return_value="test-adapter"),
        patch.object(socketcan.subprocess, "check_output", return_value=json.dumps([details])),
        patch.object(socketcan.subprocess, "run") as run,
        pytest.raises(ValueError, match="BUS-OFF"),
    ):
        socketcan.activate("can1", "test-adapter")
    run.assert_not_called()


def test_changed_adapter_cannot_trigger_any_ip_command():
    with (
        patch.object(socketcan, "adapter_serial", return_value="different-adapter"),
        patch.object(socketcan.subprocess, "check_output") as check_output,
        patch.object(socketcan.subprocess, "run") as run,
        pytest.raises(ValueError, match="no longer belongs"),
    ):
        socketcan.activate("can1", "test-adapter")
    check_output.assert_not_called()
    run.assert_not_called()


def test_install_binds_named_interface_and_starts_connected_device(tmp_path, monkeypatch):
    monkeypatch.setattr(socketcan, "HELPER", tmp_path / "phanthy-piper-socketcan")
    monkeypatch.setattr(socketcan, "SYSTEMD_DIR", tmp_path)
    monkeypatch.setattr(socketcan, "UDEV_DIR", tmp_path)
    monkeypatch.setattr(socketcan, "INSTALL_LOCK", tmp_path / "install.lock")
    interface = "piper-left.1"
    unit_name = f"phanthy-piper-{interface}.service"
    escaped_device = r"sys-subsystem-net-devices-piper\x2dleft.1.device"
    with (
        patch.object(socketcan, "adapter_serial", return_value="test-adapter"),
        patch.object(socketcan, "socketcan_is_up", return_value=True),
        patch.object(socketcan.subprocess, "check_output", return_value=escaped_device) as escape,
        patch.object(socketcan.subprocess, "run") as run,
    ):
        socketcan.install(interface)
        socketcan.install(interface)

    escape.assert_called_with(
        ["systemd-escape", "--path", "--suffix=device", f"/sys/subsystem/net/devices/{interface}"],
        text=True,
    )
    unit = (tmp_path / unit_name).read_text(encoding="utf-8")
    rule = (tmp_path / f"91-phanthy-piper-{interface}.rules").read_text(encoding="utf-8")
    assert f"BindsTo={escaped_device}" in unit
    assert f"After={escaped_device}" in unit
    assert f"ExecStart=/usr/bin/python3 {socketcan.HELPER} activate {interface} test-adapter" in unit
    assert 'ACTION=="add"' in rule
    assert f'KERNEL=="{interface}"' in rule
    assert 'ENV{ID_NET_DRIVER}=="gs_usb"' in rule
    assert 'ATTRS{serial}=="test-adapter"' in rule
    assert f'ENV{{SYSTEMD_WANTS}}+="{unit_name}"' in rule
    configure = [
        ["systemd-analyze", "verify", str(tmp_path / unit_name)],
        ["systemctl", "daemon-reload"],
        ["udevadm", "control", "--reload-rules"],
    ]
    restart = ["systemctl", "restart", unit_name]
    state = ["systemctl", "is-active", "--quiet", unit_name]
    assert [call.args[0] for call in run.call_args_list] == configure + [restart] + configure + [state, restart]


def test_install_leaves_boot_files_untouched_for_incompatible_link(tmp_path, monkeypatch):
    monkeypatch.setattr(socketcan, "INSTALL_LOCK", tmp_path / "install.lock")
    with (
        patch.object(socketcan, "adapter_serial", return_value="test-adapter"),
        patch.object(socketcan, "socketcan_is_up", side_effect=ValueError("incompatible link")),
        patch.object(socketcan, "install_boot_files") as write,
        pytest.raises(ValueError, match="incompatible link"),
    ):
        socketcan.install("can1")
    write.assert_not_called()


def test_install_restores_boot_files_when_service_start_fails(tmp_path, monkeypatch):
    unit = tmp_path / "phanthy-piper-can1.service"
    helper = tmp_path / "helper"
    rule = tmp_path / "boot.rules"
    unit.write_bytes(b"prior unit")
    unit.chmod(0o600)

    commands = []

    def fail_restart(command, *, check):
        commands.append(command)
        if command[:2] == ["systemctl", "restart"]:
            raise subprocess.CalledProcessError(1, command)
        return subprocess.CompletedProcess(command, 0)

    monkeypatch.setattr(socketcan.subprocess, "run", fail_restart)
    with pytest.raises(subprocess.CalledProcessError):
        socketcan.install_boot_files(
            unit,
            {helper: (b"new helper", 0o755), unit: (b"new unit", 0o644), rule: (b"new rule", 0o644)},
        )

    assert unit.read_bytes() == b"prior unit"
    assert unit.stat().st_mode & 0o777 == 0o600
    assert not helper.exists()
    assert not rule.exists()
    assert commands[-3:] == [
        ["systemctl", "daemon-reload"],
        ["udevadm", "control", "--reload-rules"],
        ["systemctl", "start", unit.name],
    ]
