"""Extract only base_sdk/lib from a verified VMR ZIP, without other SDK assets."""
from pathlib import Path, PurePosixPath
import shutil
import stat
import sys
import zipfile


def extract_lib(archive, destination):
    destination = Path(destination)
    count = size = 0
    with zipfile.ZipFile(archive) as source:
        selected = []
        for entry in source.infolist():
            if not entry.filename.startswith("base_sdk/lib/"):
                continue
            path = PurePosixPath(entry.filename)
            if ".." in path.parts or "\\" in entry.filename or stat.S_ISLNK(entry.external_attr >> 16):
                raise ValueError(f"unsafe SDK archive member: {entry.filename}")
            if not entry.is_dir():
                selected.append((entry, Path(*path.parts[2:])))
        if not selected:
            raise ValueError("SDK archive has no base_sdk/lib files")
        for entry, relative in selected:
            target = destination / relative
            target.parent.mkdir(parents=True, exist_ok=True)
            with source.open(entry) as data, target.open("wb") as out:
                shutil.copyfileobj(data, out)
            count += 1
            size += entry.file_size
    print(f"installed {count} SDK library files ({size} bytes)", flush=True)
    return size


if __name__ == "__main__":
    extract_lib(*sys.argv[1:])
