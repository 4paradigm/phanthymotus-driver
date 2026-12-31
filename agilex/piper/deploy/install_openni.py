"""Build-time only. Install the two Orbbec OpenNI binaries for the image architecture."""
import hashlib
from pathlib import Path
import platform
from urllib.request import urlopen

BASE = "https://raw.githubusercontent.com/orbbec/ros_astra_camera/210f530144314da7c70072215bacba12130d9b20/include/openni2_redist"
FILES = ("libOpenNI2.so", "OpenNI2/Drivers/liborbbec.so")
PINS = {
    "aarch64": (
        "arm64",
        "7f0dfca9067de833d8ab92beae21250df9150d0efe5265bf0a5497f98771ff07",
        "abdef7a830793579930d5889544aa5d1c3f2c4614293f332fd22c2e9cc2581ed",
    ),
    "x86_64": (
        "x64",
        "29e9cafea8fec360edf50f88e2afc5b4b793664d28b6d91e144095893f0efe17",
        "116aade45a425af1dbbf50c1afec227c415594b78a187bf9bd2c2254c56fee3e",
    ),
}


def install():
    arch, *checksums = PINS[platform.machine()]
    for name, expected in zip(FILES, checksums, strict=True):
        with urlopen(f"{BASE}/{arch}/{name}", timeout=90) as response:
            data = response.read()
        if hashlib.sha256(data).hexdigest() != expected:
            raise RuntimeError(f"Orbbec checksum mismatch: {arch}/{name}")
        dest = Path("/opt/piper-openni") / name
        dest.parent.mkdir(parents=True, exist_ok=True)
        dest.write_bytes(data)


if __name__ == "__main__":
    install()
