"""Package only engineering inputs; verify archive members and SHA-256 hashes."""
import hashlib
import gzip
import io
import json
from pathlib import Path
import tarfile


def main():
    a3 = Path(__file__).resolve().parents[1]
    root = a3.parents[1]
    files = sorted(a3.glob("teleop_*.py")) + [
        a3 / "resource/a3_ultra_t3d0_arms.urdf",
        a3 / "engineering/Dockerfile",
        a3 / "engineering/Dockerfile.humble-types",
        a3 / "engineering/joint_msgs.CMakeLists.txt",
        a3 / "engineering/run_behavior.sh",
        a3 / "engineering/README.md",
    ]
    payloads = {str(path.relative_to(root)): path.read_bytes() for path in files}
    hashes = {name: hashlib.sha256(data).hexdigest() for name, data in payloads.items()}
    payloads["SOURCE_MANIFEST.json"] = json.dumps(hashes, indent=2).encode()
    directory = a3 / "engineering/dist"
    directory.mkdir(exist_ok=True)
    target = directory / "a3-pico-engineering-source.tar.gz"
    with target.open("wb") as raw:
        with gzip.GzipFile(fileobj=raw, mode="wb", mtime=0) as compressed:
            with tarfile.open(fileobj=compressed, mode="w|", format=tarfile.PAX_FORMAT) as archive:
                for name, data in payloads.items():
                    info = tarfile.TarInfo(name)
                    info.size = len(data)
                    info.mode = 0o644
                    info.mtime = 0
                    archive.addfile(info, io.BytesIO(data))
    with tarfile.open(target, "r:gz") as archive:
        assert set(archive.getnames()) == set(payloads)
        for name, digest in hashes.items():
            assert hashlib.sha256(archive.extractfile(name).read()).hexdigest() == digest
    print(json.dumps({"path": str(target), "files": len(payloads),
                      "bytes": target.stat().st_size,
                      "sha256": hashlib.sha256(target.read_bytes()).hexdigest(),
                      "verified": True}, indent=2))


if __name__ == "__main__":
    main()
