"""Offline checks for the registry source and optional SDK mirror."""

from pathlib import Path
import re

import pytest

from dobot.cra.deploy import build_camera_sdk as build


CRA = Path(build.__file__).parents[1]


def test_reject_wrong_archive_before_extracting(tmp_path):
    target = tmp_path / "runtime"
    broken = tmp_path / "truncated.zip"
    broken.write_bytes(b"PK")
    with pytest.raises(ValueError, match="SHA-256"):
        build.install(broken, target)
    assert not target.exists()


def test_standard_build_uses_pinned_runtime_without_vendor_archive():
    dockerfile = (CRA / "Dockerfile").read_text()
    assert re.search(r"^ARG HIKROBOT_RUNTIME=bj-warehouse\.tencentcloudcr\.com/"
                     r"phanthy-motus/[^\s]+@sha256:[0-9a-f]{64}$", dockerfile, re.M)
    assert "FROM ${HIKROBOT_RUNTIME} AS camera-sdk" in dockerfile
    assert not list((CRA / "third_party").rglob("*.zip"))
    runtime = dockerfile.split("FROM ${ROS_BASE_IMAGE}\nWORKDIR /work\n")[1]
    assert "COPY --from=camera-sdk /opt/dobot-camera/ /opt/dobot-camera/" in runtime
    assert "RUN --network=none" in runtime and "libMvUsb3vTL.so" in runtime
    assert "HIKROBOT_SDK_URL" not in runtime and "sdk.zip" not in runtime


def test_mirror_build_pins_zip_before_offline_staging():
    dockerfile = (CRA / "Dockerfile").read_text()
    assert "ARG HIKROBOT_SDK_URL\n" in dockerfile
    assert f"ADD --checksum=sha256:{build.SHA256} " + "${HIKROBOT_SDK_URL} ./sdk.zip" in dockerfile
    assert "COPY deploy/build_camera_sdk.py deploy/stage_ext_camera_sdk.py ./" in dockerfile
    assert "RUN --network=none python3 -B build_camera_sdk.py" in dockerfile
    assert "ext_camera_compose.py" not in dockerfile and "COPY deploy/*.py" not in dockerfile
