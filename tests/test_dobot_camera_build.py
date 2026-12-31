"""Check image boundaries without Docker, a vendor SDK or a network."""

from pathlib import Path
import re


CRA = Path(__file__).resolve().parents[1] / "dobot/cra"


def test_build_does_not_embed_or_fetch_camera_sdk():
    contents = (CRA / "Dockerfile").read_text()
    assert "COPY deploy/service.yml /deploy/service.yml" in contents
    assert "COPY *.py config.yaml driver.yaml /work/dobot/cra/" in contents
    assert not re.search(r"HIKROBOT_|camera-(archive|sdk)|/opt/dobot-camera|Mv3dRgbd|"
                         r"libMvUsb3vTL|camera_sdk\.py|sdk\.zip", contents, re.I)
    assert not (CRA / "deploy/build_camera_sdk.py").exists()
    assert not list((CRA / "third_party").rglob("*.zip"))


def test_driver_image_keeps_camera_library_paths_out_of_process_environment():
    contents = (CRA / "Dockerfile").read_text().replace("\\\n", " ")
    env = "\n".join(re.findall(r"^ENV\s+(.+)$", contents, re.M | re.I))
    assert "ENV PYTHONPATH=/work PYTHONUNBUFFERED=1 RCUTILS_COLORIZED_OUTPUT=0" in contents
    assert re.findall(r"\bPYTHONPATH=(\S+)", env) == ["/work"]
    assert not re.search(r"\b(?:LD_LIBRARY_PATH|MV3D_\w+|MVCAM_\w+|DOBOT_CAMERA_\w+)\b", env)
