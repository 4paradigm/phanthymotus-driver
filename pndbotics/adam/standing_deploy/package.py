"""Bundle the NUC application and the matching Jetson CI image reference, never keys."""
import argparse
import hashlib
from pathlib import Path
import re
import shutil
import zipfile

HERE = Path(__file__).resolve().parent
DRIVER = HERE.parent
IMAGE = "bj-warehouse.tencentcloudcr.com/phanthy-motus/drivers/pndbotics/adam:"


def package(out, tag):
    if not re.fullmatch(r"release\.[0-9]{6}\.[a-f0-9]{7,40}", tag):
        raise ValueError("Supply the Adam release tag from the PR build result")
    out.mkdir(mode=0o700)
    nuc, jetson = out / "nuc", out / "jetson"
    nuc.mkdir()
    jetson.mkdir()
    for name in ("prepare.sh", "keys.sh"):
        shutil.copyfile(HERE / name, out / name)
    shutil.copyfile(DRIVER / "STANDING_HEAD_SERVO.md", out / "README.md")
    shutil.copyfile(HERE / "run.sh", nuc / "run.sh")
    shutil.copyfile(HERE / "deploy.sh", jetson / "deploy.sh")
    compose = (HERE / "compose.yaml").read_text()
    (jetson / "compose.yaml").write_text(compose.replace("__IMAGE__", IMAGE + tag))
    with zipfile.ZipFile(nuc / "adam-standing.pyz", "x", zipfile.ZIP_DEFLATED) as app:
        app.writestr("__main__.py", "from standing_live.nuc import main\nmain()\n")
        for file in ("estop.py", "standing_mpc.py"):
            app.write(DRIVER / file, file)
        for name in ("__init__", "arm", "hand_feedback", "link", "motion", "nuc", "transition", "transport"):
            file = f"standing_live/{name}.py"
            app.write(DRIVER / file, file)
    hashes = [f"{hashlib.sha256(p.read_bytes()).hexdigest()}  {p.relative_to(out)}\n"
              for p in sorted(out.rglob("*")) if p.is_file()]
    (out / "SHA256SUMS").write_text("".join(hashes))


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("out", type=Path)
    parser.add_argument("tag")
    args = parser.parse_args()
    package(args.out, args.tag)
