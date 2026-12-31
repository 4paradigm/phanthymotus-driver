"""Verify and stage a mirrored Linux ARM64 runtime, without network access."""

from hashlib import sha256
from io import BytesIO
from pathlib import Path
from zipfile import ZipFile

if __package__:
    from .stage_ext_camera_sdk import RUNTIME, stage
else:
    from stage_ext_camera_sdk import RUNTIME, stage


SHA256 = "37b17d934ad067c530406b7be69ddce0dc664a4eeb235875dc3ae2db3a31bcf9"
NOTICE = "Res/license/Mv3dRgbdSDK_OpenSourceSoftware_Licenses.txt"


def install(archive, target):
    data = archive.read_bytes()
    if sha256(data).hexdigest() != SHA256:
        raise ValueError("Unexpected ARM64 RGB-D SDK SHA-256")
    with ZipFile(BytesIO(data)) as source:
        notice = source.read(NOTICE)
    stage(BytesIO(data), target)
    (target / Path(NOTICE).name).write_bytes(notice)
    target.chmod(0o755)


if __name__ == "__main__":
    install(Path("sdk.zip"), Path(RUNTIME))
