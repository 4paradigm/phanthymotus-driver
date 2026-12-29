"""Offline pin for the three unmodified ActuCore numerical modules.

Run this file with a local phanthymotus checkout and a reviewed commit
to verify the pin or stage an update in an empty directory (see G1 README).
"""
import hashlib
from pathlib import Path
import subprocess


CORE = Path(__file__).resolve().parents[1] / "unitree/g1/arm_ik"
REV = "2bab1af72eb6bbf8612c7ad0ee45d3860d203888"
FILES = {
    "collision.py": "af1fb22341dbddf7ae6eea4c7984ff85ac3d69f498a96322179da20535dbcc23",
    "kinematics.py": "db330a9d06ea344ec00a7b79351f929ae4a1960718460b85e6c3c32e545c9ef0",
    "qp_solver.py": "eb47999d0a3e4fcb4053feacbc337df766a34263f2a01c544e6da6493aeccae4",
}


def test_motion_core_matches_pinned_actucore():
    assert REV in (CORE / "__init__.py").read_text(encoding="utf-8")
    for name, digest in FILES.items():
        content = (CORE / name).read_bytes().replace(b"\r\n", b"\n")
        assert hashlib.sha256(content).hexdigest() == digest, name


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("checkout")
    parser.add_argument("--rev", default=REV)
    parser.add_argument("--stage", type=Path)
    args = parser.parse_args()
    if args.rev != REV and not args.stage:
        parser.error("use --stage NEW_DIR to review a different commit")
    if len(args.rev) != 40 or any(c not in "0123456789abcdef" for c in args.rev):
        parser.error("provide the full lowercase commit ID")
    sources = {name: subprocess.check_output([
        "git", "-C", args.checkout, "show", f"{args.rev}:actucore/plugins/motion_core/{name}"
    ]) for name in FILES}
    if args.stage:
        args.stage.mkdir()
    for name, content in sources.items():
        print(name, hashlib.sha256(content).hexdigest())
        if args.stage:
            (args.stage / name).write_bytes(content)
        elif content != (CORE / name).read_bytes().replace(b"\r\n", b"\n"):
            raise SystemExit(f"{name} differs from {REV}")
