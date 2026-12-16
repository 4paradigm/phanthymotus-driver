"""Reject recording interface collisions before Docker copies files into the SDK."""
from pathlib import Path
import sys


def check_sdk(sdk):
    if not sdk.is_dir():
        raise SystemExit(f"Missing aimdk_msgs directory: {sdk}")
    root = Path(__file__).resolve().parent
    names = {path.name for pattern in ("msg/*.msg", "srv/*.srv") for path in root.glob(pattern)}
    # The SDK's CMake build collects definitions recursively and flattens paths.
    collisions = sorted(str(path) for path in sdk.rglob("*") if path.name in names)
    if collisions:
        raise SystemExit("Q1 recording interfaces conflict with existing definitions: " + ", ".join(collisions))


if __name__ == "__main__":
    check_sdk(Path(sys.argv[1]))
