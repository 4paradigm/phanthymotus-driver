import pytest

from agilex.piper.deploy.bind_usb_joints import compose_override


def add_usb_device(sysfs, port, serial, *, vendor="1d50", product="606f"):
    device = sysfs / port
    device.mkdir()
    for name, value in (("idVendor", vendor), ("idProduct", product), ("serial", serial)):
        (device / name).write_text(f"{value}\n", encoding="ascii")


def test_uses_chosen_adapter_serial_with_two_arms(tmp_path):
    add_usb_device(tmp_path, "1-2.3", "arm-one")
    add_usb_device(tmp_path, "1-2.4", "arm-two")

    assert compose_override("1-2.4", tmp_path) == {
        "services": {
            "agilex-piper": {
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
        compose_override("1-2.3", tmp_path)


def test_never_falls_back_to_another_adapter(tmp_path):
    add_usb_device(tmp_path, "1-2.3", "arm-one")
    add_usb_device(tmp_path, "1-2.4", "camera", vendor="8086", product="0b07")
    with pytest.raises(ValueError, match="usable serial"):
        compose_override("1-2.4", tmp_path)


def test_rejects_duplicate_serials(tmp_path):
    add_usb_device(tmp_path, "1-2.3", "same-serial")
    add_usb_device(tmp_path, "1-2.4", "same-serial")
    with pytest.raises(ValueError, match="duplicate USB serial"):
        compose_override("1-2.4", tmp_path)
