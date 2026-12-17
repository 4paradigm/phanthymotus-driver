"""Update wheel metadata for the trimmed copy in the A3 Docker build."""
import base64
import csv
import hashlib
import os
from pathlib import Path
import sys
import sysconfig


def checksum(data):
    digest = hashlib.sha256(data).digest()
    return "sha256=" + base64.urlsafe_b64encode(digest).decode().rstrip("=")


def refresh(site):
    lib = site / "cmeel.prefix/lib"
    libraries = {p.relative_to(site).as_posix() for p in lib.rglob("*.so*") if p.is_file()}
    if not libraries:
        raise RuntimeError("missing cmeel shared libraries")
    # hardlink(1) in the pinned ROS image aborts on some overlay xattrs.
    # Only share regular files with matching permissions and no xattrs.
    identical = {}
    digests = {}
    for record in site.glob("*.dist-info/RECORD"):
        with record.open(newline="") as stream:
            rows = list(csv.reader(stream))
        output = []
        for path, digest, size in rows:
            if path.startswith(("cmeel.prefix/include/", "cmeel.prefix/lib/cmake/",
                                "cmeel.prefix/lib/pkgconfig/")) or (
                    Path(path).parent == Path("cmeel.prefix/lib") and path.endswith(".a")):
                continue
            if path in libraries:
                file = site / path
                stat = file.stat()
                key = stat.st_dev, stat.st_ino
                if key not in digests:
                    digests[key] = checksum(file.read_bytes())
                digest, size = digests[key], str(stat.st_size)
                if not file.is_symlink() and not os.listxattr(file):
                    identity = digest, stat.st_mode, stat.st_uid, stat.st_gid
                    source = identical.setdefault(identity, file)
                    if not source.samefile(file):
                        file.unlink()
                        os.link(source, file)
                libraries.remove(path)
            elif record.parent.name.startswith("cmeel_") and Path(path).parent == Path("../../../bin"):
                # pip rewrites #!python in wheel scripts. Only accept that
                # substitution, never bless an arbitrary change to a wrapper.
                script = site / path
                data = script.read_bytes()
                header, _, body = data.partition(b"\n")
                if (script.is_symlink() or header != b"#!" + os.fsencode(sys.executable)
                        or digest not in (checksum(data), checksum(b"#!python\n" + body))):
                    raise RuntimeError("unexpected wheel script: " + path)
                digest, size = checksum(data), str(len(data))
            elif path.startswith("cmeel.prefix/") and not (site / path).is_file():
                raise RuntimeError("unexpected missing file: " + path)
            output.append([path, digest, size])
        if output != rows:
            with record.open("w", newline="") as stream:
                csv.writer(stream).writerows(output)
    if libraries:
        raise RuntimeError("untracked cmeel libraries: " + str(sorted(libraries)))


if __name__ == "__main__":
    refresh(Path(sysconfig.get_path("purelib")))
