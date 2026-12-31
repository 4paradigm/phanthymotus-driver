"""Build-time only. Install the two Orbbec OpenNI binaries for the image architecture."""
import hashlib
from http.client import HTTPException
from io import BytesIO
from pathlib import Path
import platform
from urllib.request import urlopen
from zipfile import BadZipFile, ZipFile

REV = "210f530144314da7c70072215bacba12130d9b20"
CDN = f"https://cdn.jsdelivr.net/gh/orbbec/ros_astra_camera@{REV}/include/openni2_redist"
ARCHIVE = f"https://github.com/orbbec/ros_astra_camera/archive/{REV}.zip"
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


def _download(url, limit):
    with urlopen(url, timeout=20) as response:
        data = response.read(limit + 1)
    if len(data) > limit:
        raise ValueError("OpenNI download exceeds size limit")
    return data


def _cdn(arch):
    return [_download(f"{CDN}/{arch}/{name}", 2 << 20) for name in FILES]


def _archive(arch):
    # Same official archive endpoint as the PiPER SDK. Never extract arbitrary paths.
    with ZipFile(BytesIO(_download(ARCHIVE, 8 << 20))) as archive:
        prefix = f"ros_astra_camera-{REV}/include/openni2_redist/{arch}/"
        return [archive.read(prefix + name) for name in FILES]


def install(root=Path("/opt/piper-openni")):
    arch, *checksums = PINS[platform.machine()]
    for source in (_cdn, _archive, _cdn):
        try:
            libraries = source(arch)
        except (OSError, HTTPException, BadZipFile, KeyError, ValueError) as exc:
            print(f"OpenNI {arch} {source.__name__} failed: {exc}", flush=True)
            continue
        if [hashlib.sha256(data).hexdigest() for data in libraries] != checksums:
            print(f"OpenNI {arch} {source.__name__} checksum mismatch", flush=True)
            continue
        break
    else:
        raise RuntimeError(f"No verified OpenNI binaries available for {arch} at {REV}")

    for name, data in zip(FILES, libraries, strict=True):
        dest = root / name
        dest.parent.mkdir(parents=True, exist_ok=True)
        dest.write_bytes(data)


if __name__ == "__main__":
    install()
