"""One-shot HOST read-only evidence. No ROS, control RPC or package installs.

Run on ADU/HDU/MDU separately only where authorized. Inspects bounded config
paths and allowlisted scalar keys, never dumps configuration or credentials.
Reports service/port hints, not evidence that a service is safe or supported.
"""
import argparse
import json
from pathlib import Path
import re
import socket
import subprocess
import time

MODULES = ("motion_player", "motion_control", "mc", "teleop_avatar", "ta", "pnc_arm", "skillpilot")
KEY = re.compile(r"(?i)(timeout|watchdog|deadman|hold|publish.*(hz|rate|period)|rpc.*port|http.*port|listen.*port|preset)")
SECRET = re.compile(r"(?i)(password|passwd|secret|token|credential|private.key|certificate)")
SCALAR = re.compile(r"^\s*([A-Za-z_][\w.-]*)\s*:\s*([A-Za-z0-9_.+/-]+)\s*(?:#.*)?$")


def config_hints(roots):
    results, skipped = [], 0
    seen = set()
    for root in roots:
        root = Path(root)
        if not root.is_dir():
            continue
        for module in MODULES:
            directory = root/module
            if not directory.is_dir():
                continue
            for path in directory.rglob("*"):
                if len(seen) >= 120:
                    return results, skipped
                if path.suffix not in (".yaml", ".yml", ".json") or path.is_symlink():
                    continue
                try:
                    resolved = path.resolve()
                    if resolved in seen or len(path.relative_to(directory).parts) > 5:
                        continue
                    seen.add(resolved)
                    if path.stat().st_size > 512*1024:
                        skipped += 1
                        continue
                    matches = []
                    for line_number, line in enumerate(path.read_text(errors="replace").splitlines(), 1):
                        if not KEY.search(line) or SECRET.search(line):
                            continue
                        scalar = SCALAR.match(line)
                        if scalar and KEY.search(scalar.group(1)):
                            matches.append({"line": line_number, "key": scalar.group(1),
                                            "value": scalar.group(2)[:120]})
                        if len(matches) >= 25:
                            break
                    results.append({"path": str(path), "hints": matches})
                except (OSError, ValueError):
                    skipped += 1
    return results, skipped


def command(args):
    try:
        result = subprocess.run(args, capture_output=True, text=True, timeout=5)
        return {"returncode": result.returncode, "output": result.stdout[:32000],
                "error": result.stderr[:1000]}
    except (OSError, subprocess.TimeoutExpired) as exc:
        return {"error": str(exc)}


def capture(output):
    hints, skipped = config_hints(("/agibot/software/v0/config", "/opt/agibot/config"))
    data = {"read_only": True, "host": socket.gethostname(), "created_epoch": time.time(),
        "config_hints": hints, "skipped": skipped,
        "tcp_listeners": command(["ss", "-lnt"]),
        "cpu_count": command(["nproc"]),
        "not_proven": ["runtime stop behaviour", "service API availability", "safe motion handback"]}
    destination = Path(output)
    destination.write_text(json.dumps(data, ensure_ascii=False, indent=2))
    print(str(destination.resolve()))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", default="/tmp/a3-control-evidence.json")
    capture(parser.parse_args().output)
