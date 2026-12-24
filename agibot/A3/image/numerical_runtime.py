"""Assemble the A3 runtime from a separate, unmodified pip --root tree."""
import base64
import csv
import hashlib
import os
from pathlib import Path
import shutil
import subprocess
import sys
import sysconfig


def checksum(data):
    return "sha256=" + base64.urlsafe_b64encode(hashlib.sha256(data).digest()).decode().rstrip("=")


def assemble(root, runtime):
    site = Path(sysconfig.get_path("purelib")).relative_to("/")
    strip = shutil.which("strip")
    aliases = {}
    for record in (root / site).glob("*.dist-info/RECORD"):
        manifest = runtime / record.relative_to(root)
        manifest.parent.mkdir(parents=True, exist_ok=True)
        with record.open(newline="") as source, manifest.open("x", newline="") as target:
            writer = csv.writer(target)
            for name, digest, size in csv.reader(source):
                if name == record.relative_to(root / site).as_posix():
                    writer.writerow([name, "", ""])
                    continue
                if name.startswith(("cmeel.prefix/include/", "cmeel.prefix/lib/cmake/",
                                    "cmeel.prefix/lib/pkgconfig/")) or (
                        Path(name).parent == Path("cmeel.prefix/lib") and name.endswith(".a")):
                    continue

                src = (root / site / name).resolve(strict=True)
                dest = runtime / src.relative_to(root)
                dest.parent.mkdir(parents=True, exist_ok=True)
                data = src.read_bytes()
                if checksum(data) != digest:
                    # pip may expand a wheel's #!python marker in entry scripts.
                    header, _, body = data.partition(b"\n")
                    if (not name.startswith("../../../bin/") or header != b"#!" + os.fsencode(sys.executable)
                            or checksum(b"#!python\n" + body) != digest):
                        raise ValueError("unexpected installed wheel contents: " + name)

                # Identical library aliases share space only in the output tree.
                library = name.startswith("cmeel.prefix/lib/") and ".so" in src.name
                key = digest, src.stat().st_mode
                if library and key in aliases:
                    os.link(aliases[key], dest)
                elif library and strip:
                    subprocess.run([strip, "--strip-unneeded", "-o", dest, src], check=True)
                    shutil.copymode(src, dest)
                else:
                    shutil.copy2(src, dest)
                if library:
                    aliases[key] = dest
                writer.writerow([name, checksum(dest.read_bytes()), dest.stat().st_size])
    if not aliases:
        raise ValueError("missing A3 numerical libraries")


if __name__ == "__main__":
    assemble(Path("/wheels"), Path("/runtime"))
