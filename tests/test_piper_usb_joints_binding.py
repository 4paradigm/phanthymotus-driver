import json

import pytest

from agilex.piper.deploy import configure_feedback


def add_usb_device(sysfs, port, serial, *, vendor="1d50", product="606f"):
    device = sysfs / port
    device.mkdir()
    for name, value in (("idVendor", vendor), ("idProduct", product), ("serial", serial)):
        (device / name).write_text(f"{value}\n", encoding="ascii")


def test_uses_chosen_adapter_serial_with_two_arms(tmp_path):
    add_usb_device(tmp_path, "1-2.3", "arm-one")
    add_usb_device(tmp_path, "1-2.4", "arm-two")

    assert configure_feedback.compose_override("1-2.4", tmp_path) == {
        "services": {
            "agilex-piper": {
                "volumes": ["/dev/bus/usb:/dev/bus/usb"],
                "device_cgroup_rules": ["c 189:* rmw"],
                "environment": {
                    "PIPER_CAN_INTERFACE": "",
                    "PIPER_USB_CAN_SERIAL": "arm-two",
                }
            }
        }
    }


@pytest.mark.parametrize("serial", ["", "invalid$${serial}"])
def test_rejects_unusable_serial(tmp_path, serial):
    add_usb_device(tmp_path, "1-2.3", serial)
    with pytest.raises(ValueError, match="usable serial"):
        configure_feedback.compose_override("1-2.3", tmp_path)


def test_never_falls_back_to_another_adapter(tmp_path):
    add_usb_device(tmp_path, "1-2.3", "arm-one")
    add_usb_device(tmp_path, "1-2.4", "camera", vendor="8086", product="0b07")
    with pytest.raises(ValueError, match="usable serial"):
        configure_feedback.compose_override("1-2.4", tmp_path)


def test_rejects_duplicate_serials(tmp_path):
    add_usb_device(tmp_path, "1-2.3", "same-serial")
    add_usb_device(tmp_path, "1-2.4", "same-serial")
    with pytest.raises(ValueError, match="duplicate USB serial"):
        configure_feedback.compose_override("1-2.4", tmp_path)


def test_cli_preserves_override_on_invalid_selection(tmp_path, monkeypatch):
    output = tmp_path / "joints.override.json"
    output.write_text("prior configuration", encoding="utf-8")
    command = ["usb-direct", "wrong-port", "--output", str(output)]
    sysfs = tmp_path / "usb"
    sysfs.mkdir()
    add_usb_device(sysfs, "1-2.3", "arm-one")
    monkeypatch.setattr(configure_feedback, "USB_DEVICES", sysfs)

    assert configure_feedback.main(command) == 1
    assert output.read_text(encoding="utf-8") == "prior configuration"

    command[1] = "1-2.3"
    assert configure_feedback.main(command) == 0
    expected = configure_feedback.compose_override("1-2.3", sysfs)
    assert json.loads(output.read_text(encoding="utf-8")) == expected


def test_cli_selects_serial_and_uses_existing_service_name(tmp_path, monkeypatch, capsys):
    add_usb_device(tmp_path, "3-2.7", "arm-one")
    monkeypatch.setattr(configure_feedback, "USB_DEVICES", tmp_path)

    assert configure_feedback.main(["usb-direct", "--serial", "arm-one", "--service", "workcell-piper"]) == 0

    override = json.loads(capsys.readouterr().out)
    assert override["services"] == {
        "workcell-piper": {
            "volumes": ["/dev/bus/usb:/dev/bus/usb"],
            "device_cgroup_rules": ["c 189:* rmw"],
            "environment": {"PIPER_CAN_INTERFACE": "", "PIPER_USB_CAN_SERIAL": "arm-one"}
        }
    }


def test_serial_selection_requires_a_unique_connected_adapter(tmp_path):
    add_usb_device(tmp_path, "1-2.3", "other-arm")
    with pytest.raises(ValueError, match="No connected candleLight"):
        configure_feedback.compose_override(None, tmp_path, serial="arm-one")

    add_usb_device(tmp_path, "1-2.4", "arm-one")
    add_usb_device(tmp_path, "1-2.5", "arm-one")
    with pytest.raises(ValueError, match="duplicate USB serial"):
        configure_feedback.compose_override(None, tmp_path, serial="arm-one")
