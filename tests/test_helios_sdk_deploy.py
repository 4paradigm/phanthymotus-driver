"""Check the Helios runtime mounts shipped in the Bot's standalone service fragment."""

from pathlib import Path

import yaml


def test_bot_service_mounts_both_sdk_components_read_only():
    service_file = Path(__file__).resolve().parents[1] / "rokae/helios/deploy/service.yml"
    volumes = yaml.safe_load(service_file.read_text(encoding="utf-8"))["rokae-helios"]["volumes"]
    runtime = "/home/admin/helios-dev/native-odom-runtime"
    assert f"${{HELIOS_SDK_PYTHON_DIR:-{runtime}/sdk-python}}:/opt/sdk-python:ro" in volumes
    assert f"${{HELIOS_VMR_SDK_DIR:-{runtime}/vmr-sdk}}:/opt/vmr-sdk:ro" in volumes
