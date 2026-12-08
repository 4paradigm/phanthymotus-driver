"""Side-effect-free architecture contract checks."""
from pathlib import Path
import os
import subprocess

ROOT = Path(__file__).resolve().parents[1]


def run(script, *args):
    return subprocess.run(
        [os.environ.get("DRIVER_TEST_BASH", r"C:\Program Files\Git\bin\bash.exe" if os.name == "nt" else "bash"), script, *args], cwd=ROOT,
        env={**os.environ, "PIPER_BUILD_PLATFORM": "linux/amd64"},
        capture_output=True, encoding="utf-8", errors="replace", timeout=15,
    )


def test_protocol():
    result = run("build.sh", "--arch-protocol-version")
    assert result.returncode == 0, result.stderr
    assert result.stdout.strip() == "driver-build-arch-v1"


def test_base_query():
    # Check source before invoking: the historical script treats this as an image tag.
    source = (ROOT / "agilex/piper/build-local.sh").read_text(encoding="utf-8")
    assert '"--print-base-image"' in source
    result = run("agilex/piper/build-local.sh", "--print-base-image")
    assert result.returncode == 0, result.stderr
    assert result.stdout.strip().startswith("ros:humble-ros-base@sha256:")
    assert len(result.stdout.splitlines()) == 1


def test_registration_uses_arch():
    source = (ROOT / "build.sh").read_text(encoding="utf-8")
    assert r'\"cpu_arch\": \"${CPU_ARCH}\"' in source
