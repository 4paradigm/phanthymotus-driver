"""Build an incremental release for the installed 2d330d78 + receiver-fix pair."""

import hashlib
import shutil
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
from package import package


def sha(file):
    return hashlib.sha256(file.read_bytes()).hexdigest()


def manifest(dest, name, files):
    (dest / name).write_text("".join(f"{sha(p)}  {p.relative_to(dest)}\n" for p in sorted(files)))


def build(dest):
    dest.mkdir()
    with tempfile.TemporaryDirectory() as tmp:
        full = Path(tmp) / "bundle"
        package(full, "release.261225.75fa120")
        shutil.copytree(full / "nuc", dest / "nuc")
    (dest / "jetson").mkdir()
    for name in ("head_servo.py", "standing_servo.py"):
        shutil.copyfile(HERE.parents[1] / name, dest / "jetson" / name)
    for name in ("update.py", "jetson.sh", "install.sh", "override.yaml", "README.md"):
        shutil.copyfile(HERE / name, dest / name)
    (dest / "new.sha256").write_text(
        "".join(sha(dest / "nuc" / name) + "\n" for name in ("adam-standing.pyz", "run.sh"))
    )
    manifest(dest, "nuc.sha256", [dest / "update.py", dest / "new.sha256", *(dest / "nuc").iterdir()])
    manifest(
        dest, "jetson.sha256", [dest / "jetson.sh", dest / "override.yaml", *(dest / "jetson").iterdir()]
    )
    manifest(dest, "SHA256SUMS", [p for p in dest.rglob("*") if p.is_file()])


if __name__ == "__main__":
    build(Path(sys.argv[1]))
