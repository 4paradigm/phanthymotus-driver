import json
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


def test_install_binds_boot_hook_and_starts_already_connected_device(tmp_path, monkeypatch):
    monkeypatch.setattr(socketcan, "HELPER", tmp_path / "phanthy-piper-socketcan")
    monkeypatch.setattr(socketcan, "SYSTEMD_DIR", tmp_path)
    monkeypatch.setattr(socketcan, "UDEV_DIR", tmp_path)
    with (
        patch.object(socketcan, "adapter_serial", return_value="test-adapter"),
        patch.object(socketcan.subprocess, "run") as run,
    ):
        socketcan.install("can1")
        socketcan.install("can1")

    service = "phanthy-piper-can1.service"
    unit = (tmp_path / service).read_text(encoding="utf-8")
    rule = (tmp_path / "91-phanthy-piper-can1.rules").read_text(encoding="utf-8")
    assert "BindsTo=sys-subsystem-net-devices-can1.device" in unit
    assert "After=sys-subsystem-net-devices-can1.device" in unit
    assert f"ExecStart=/usr/bin/python3 {socketcan.HELPER} activate can1 test-adapter" in unit
    assert 'ACTION=="add"' in rule
    assert 'KERNEL=="can1"' in rule
    assert 'ENV{ID_NET_DRIVER}=="gs_usb"' in rule
    assert 'ATTRS{serial}=="test-adapter"' in rule
    assert f'ENV{{SYSTEMD_WANTS}}+="{service}"' in rule
    assert len(list(tmp_path.iterdir())) == 3
    assert [call.args[0] for call in run.call_args_list] == [
        ["systemctl", "daemon-reload"],
        ["udevadm", "control", "--reload-rules"],
        ["systemctl", "restart", service],
    ] * 2
