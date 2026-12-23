"""Build-only PiPER model download. No registry credentials or robot access."""
import hashlib
from io import BytesIO
import json
from pathlib import Path
import tarfile
from urllib.request import Request, urlopen


REGISTRY = 'https://bj-warehouse.tencentcloudcr.com'
REPO = 'phanthy-motus/drivers/agilex/piper'
LAYER = '3146adef42239e397ee932b11b6064beb7786bc04858afa8efed7e36777b9728'
ARCHIVE = '242390e6114e09c452b96364862740b30d67f603e558a75825b6713cb527fcb9'
UPSTREAM = 'https://raw.githubusercontent.com/agilexrobotics/piper_ros/'
MODEL = 'ac41fcbcdda598f01b51cf6175ed9a24d0dacadc/src/piper_description/'
SRDF = ('017ffefa64511bc6325bd77ddc4e16065c152051/src/piper_moveit/'
        'piper_with_gripper_moveit/config/piper.srdf')


def download(request, digest):
    for attempt in (1, 2):
        try:
            with urlopen(request, timeout=20) as response:
                data = response.read(4 * 1024 * 1024)
            if hashlib.sha256(data).hexdigest() != digest:
                raise ValueError('PiPER model SHA-256 mismatch')
            return data
        except OSError:
            if attempt == 2:
                raise
            print('PiPER model download interrupted, retrying')


def registry_layer():
    # The published release contains a separate 3 MB model layer. Fetch only
    # that blob, with anonymous pull scope limited to this repository.
    url = f'{REGISTRY}/service/token?service=harbor-registry&scope=repository:{REPO}:pull'
    with urlopen(url, timeout=15) as response:
        token = json.load(response)['token']
    request = Request(f'{REGISTRY}/v2/{REPO}/blobs/sha256:{LAYER}')
    request.add_unredirected_header('Authorization', f'Bearer {token}')
    return download(request, LAYER)


def install(directory, url):
    manifest = (directory / 'moveit.sha256').read_text().splitlines()
    files = [line.split() for line in manifest]
    target = directory / 'moveit'
    (target / 'meshes').mkdir(parents=True, exist_ok=True)
    if url:
        print('Downloading PiPER model archive')
        data, prefix = download(url, ARCHIVE), ''
    else:
        print('Fetching pinned PiPER model layer from Tencent registry')
        try:
            data = registry_layer()
        except OSError:
            print('Registry unavailable, using pinned upstream files')
            for digest, name in files:
                print(name)
                path = SRDF if name == 'piper.srdf' else MODEL + name
                (target / name).write_bytes(download(UPSTREAM + path, digest))
            return
        prefix = 'work/agilex/piper/resource/moveit/'
    with tarfile.open(fileobj=BytesIO(data)) as archive:
        for _, name in files:
            (target / name).write_bytes(archive.extractfile(prefix + name).read())


if __name__ == '__main__':
    import sys
    install(Path(sys.argv[1]), sys.argv[2])
