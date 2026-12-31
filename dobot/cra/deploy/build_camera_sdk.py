"""Fetch and verify the V1.4.0.3 SDK at image build time, never on the robot."""

from hashlib import sha256
from http.client import HTTPException
from io import BytesIO
import os
from pathlib import Path
import time
from urllib.parse import urlsplit
from urllib.request import Request, urlopen
from zipfile import ZipFile
import zlib

if __package__:
    from .stage_ext_camera_sdk import RUNTIME, stage
else:
    from stage_ext_camera_sdk import RUNTIME, stage


# https://forum.youyeetoo.com/t/fhl-d435i-ros-library-arm64/1207
# The first file in the 20250418 bundle is SDK_Mv3dRgbd_Linux_V1.4.0.3_250213.zip.
# Pin just this raw DEFLATE member so unrelated packages are not downloaded.
BUNDLE = ("https://drive.usercontent.google.com/download?"
          "id=1CULy0L3frJedtBTYsNHOD8DzctW-zUKp&export=download&confirm=t")
OFFSET = 250
PACKED_SIZE = 44922488
PACKED_SHA256 = "65587f7ae5362da6379196515aa7ffa096bd205f02313a3cdf7640dd3af91713"
SDK_SIZE = 46006021
SDK_SHA256 = "e9f641c31d90224350222dd3a2cf6b5a8b0d53d292334ce696b6bd5caded0bff"
NOTICE = "Res/license/Mv3dRgbdSDK_OpenSourceSoftware_Licenses.txt"


def _download(mirror):
    request = Request(mirror or BUNDLE)
    if urlsplit(request.full_url).scheme != "https":
        raise ValueError("SDK source must use HTTPS")
    if not mirror:
        end = OFFSET + PACKED_SIZE - 1
        request.add_header("Range", f"bytes={OFFSET}-{end}")
    with urlopen(request, timeout=60) as response:
        if urlsplit(response.geturl()).scheme != "https":
            raise ValueError("SDK download redirected away from HTTPS")
        if mirror:
            return response.read(SDK_SIZE + 1)
        if (response.status != 206 or
                response.headers.get("Content-Range") != f"bytes {OFFSET}-{end}/539599610"):
            raise ValueError("Expected the pinned SDK byte range. Check the source or set HIKROBOT_SDK_URL")
        packed = response.read(PACKED_SIZE + 1)
    if len(packed) != PACKED_SIZE or sha256(packed).hexdigest() != PACKED_SHA256:
        raise ValueError("Unexpected compressed SDK size or SHA-256")
    return zlib.decompress(packed, -zlib.MAX_WBITS)


def fetch():
    # Builders with a local mirror can serve the identical inner ZIP directly.
    mirror = os.environ.get("HIKROBOT_SDK_URL")
    for attempt in range(3):
        try:
            data = _download(mirror)
            break
        except (OSError, HTTPException):
            if attempt == 2:
                raise
            time.sleep(2 ** attempt)
    if len(data) != SDK_SIZE or sha256(data).hexdigest() != SDK_SHA256:
        raise ValueError("Unexpected Linux SDK size or SHA-256")
    return data


def main():
    data = fetch()
    target = Path(RUNTIME)
    stage(BytesIO(data), target)
    with ZipFile(BytesIO(data)) as source:
        (target / Path(NOTICE).name).write_bytes(source.read(NOTICE))
    target.chmod(0o755)
    print("Verified Mv3dRgbd Linux SDK V1.4.0.3", SDK_SHA256)


if __name__ == "__main__":
    main()
