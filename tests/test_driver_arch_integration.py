"""Exercise the release script with fake Docker and HTTP commands only."""
import json
import os
from pathlib import Path
import shutil
import subprocess

import pytest

ROOT = Path(__file__).resolve().parents[1]
BASH = os.environ.get("DRIVER_TEST_BASH", r"C:\Program Files\Git\bin\bash.exe" if os.name == "nt" else "bash")


@pytest.fixture
def sandbox(tmp_path):
    # A minimal copy has no real .env or credentials.
    repo = tmp_path / "repo"
    driver = repo / "agilex/piper"
    driver.mkdir(parents=True)
    for name in ("Dockerfile", "driver.yaml", "build-local.sh"):
        shutil.copyfile(ROOT / "agilex/piper" / name, driver / name)
    shutil.copyfile(ROOT / "build.sh", repo / "build.sh")
    (repo / "common").mkdir()
    (repo / "common/vendor_runtime.py").touch()
    (repo / "bin").mkdir()
    scripts = {
        "docker": '''#!/usr/bin/env bash
set -eu
printf 'docker %s\\n' "$*" >> commands.log
case "$1 $2" in
    "image inspect") printf '%s\\n' "$TEST_PLATFORM" ;;
    "push "*) printf 'digest: sha256:%064d\\n' 1 ;;
    "buildx imagetools") printf 'Name: fake\\nDigest: sha256:%064d\\n' "${TEST_REMOTE_DIGEST:-1}" ;;
    "buildx build") test -f "${@: -1}/common/vendor_runtime.py"; exit "$TEST_BUILD_EXIT" ;;
esac
''',
        "curl": '''#!/usr/bin/env bash
set -eu
printf 'curl\\n' >> commands.log
while [[ $# -gt 0 ]]; do
    case "$1" in
        -o) printf '{}' > "$2"; shift 2 ;;
        -d) printf '%s' "$2" > payload.json; shift 2 ;;
        *) shift ;;
    esac
done
printf '%s' "$TEST_HTTP"
''',
        "uname": '#!/usr/bin/env bash\nprintf "x86_64\\n"\n',
    }
    for name, body in scripts.items():
        path = repo / "bin" / name
        path.write_text(body, encoding="utf-8", newline="\n")
        path.chmod(0o755)
    return repo


def run(repo, *args, platform="linux/amd64", http="201", build_exit="0", publish=True):
    env = {**os.environ, "REGISTRY": "example.invalid", "IMAGE_NAMESPACE": "test",
           "REGISTRY_USER": "fake" if publish else "", "REGISTRY_PASSWORD": "fake",
           "RESOURCE_CENTER_API_KEY": "fake", "RESOURCE_CENTER_URL": "https://example.invalid",
           "TEST_PLATFORM": platform, "TEST_HTTP": http, "TEST_BUILD_EXIT": build_exit}
    result = subprocess.run(
        [BASH, "-c", 'export PATH="$PWD/bin:$PATH"; exec bash build.sh --mirror none "$@"', "test", *args],
        cwd=repo, env=env, stdin=subprocess.DEVNULL, capture_output=True,
        encoding="utf-8", errors="replace", timeout=30)
    log = repo / "commands.log"
    return result, log.read_text() if log.exists() else ""


def test_amd64_publish(sandbox):
    result, log = run(sandbox, "--arch", "amd64", "agilex/piper")
    assert result.returncode == 0, result.stdout + result.stderr
    assert "--platform linux/amd64" in log
    assert "ROS_BASE_IMAGE=ros:humble-ros-base@sha256:" in log
    assert log.split("--tag ", 1)[1].split()[0].endswith("-amd64")
    assert log.index("docker image inspect") < log.index("docker push") < log.index("docker buildx imagetools") < log.index("curl")
    assert json.loads((sandbox / "payload.json").read_text(encoding="utf-8"))["cpu_arch"] == "amd64"


def test_wrong_platform_never_publishes(sandbox):
    result, log = run(sandbox, "--arch", "amd64", "agilex/piper", platform="linux/arm64")
    assert result.returncode != 0
    assert "docker image inspect" in log
    assert "docker push" not in log and "curl" not in log


def test_build_failure_never_publishes(sandbox):
    result, log = run(sandbox, "--arch", "amd64", "agilex/piper", build_exit="1")
    assert result.returncode != 0
    assert "docker push" not in log and "curl" not in log


def test_registration_failure_is_failure(sandbox):
    result, log = run(sandbox, "--arch", "amd64", "agilex/piper", http="500")
    assert result.returncode != 0
    assert "docker push" in log and "curl" in log


def test_default_arm64(sandbox):
    result, log = run(sandbox, "agilex/piper", publish=False)
    assert result.returncode == 0, result.stdout + result.stderr
    assert "--platform linux/arm64" in log
    tag = log.split("--tag ", 1)[1].split()[0]
    assert not tag.endswith("-amd64")
    assert "docker push" not in log and "curl" not in log


@pytest.mark.parametrize("args", [("--arch", "riscv64", "agilex/piper"),
                                  ("--arch", "amd64", "other/driver")])
def test_rejected_before_docker(sandbox, args):
    result, log = run(sandbox, *args)
    assert result.returncode != 0
    assert not log

def test_conflicting_architecture_never_builds(sandbox):
    result, log = run(sandbox, "--arch", "amd64", "--arch", "arm64", "agilex/piper")
    assert result.returncode != 0
    assert not log


def test_missing_exact_piper_target_never_builds(sandbox):
    driver = sandbox / "agilex/piper"
    driver.rename(sandbox / "agilex/piper-extra")
    result, log = run(sandbox, "--arch", "amd64", "agilex/piper")
    assert result.returncode != 0
    assert not log

def test_remote_digest_mismatch_never_registers(sandbox, monkeypatch):
    monkeypatch.setenv("TEST_REMOTE_DIGEST", "2")
    result, log = run(sandbox, "--arch", "amd64", "agilex/piper")
    assert result.returncode != 0
    assert "docker push" in log and "docker buildx imagetools" in log
    assert "curl" not in log


def test_mirror_overrides_preserve_digest(sandbox, monkeypatch):
    monkeypatch.setenv("PIPER_AMD64_ROS_REPOSITORY", "mirror.invalid/library/ros")
    monkeypatch.setenv("PIPER_APT_MIRROR", "apt.invalid")
    monkeypatch.setenv("PIPER_SDK_URL", "https://sdk.invalid/pinned.zip")
    result, log = run(sandbox, "--arch", "amd64", "agilex/piper", publish=False)
    assert result.returncode == 0, result.stdout + result.stderr
    assert "ROS_BASE_IMAGE=mirror.invalid/library/ros@sha256:860e53793ccf575e5369b5e9a19939de2bfcfb46a299954d06f54f2af54fed19" in log
    assert "PIPER_APT_MIRROR=apt.invalid" in log
    assert "PIPER_SDK_URL=https://sdk.invalid/pinned.zip" in log

def test_explicit_local_mode_never_publishes(sandbox, monkeypatch):
    monkeypatch.setenv("PUSH_ENABLED", "false")
    result, log = run(sandbox, "--arch", "amd64", "agilex/piper")
    assert result.returncode == 0, result.stdout + result.stderr
    assert "docker login" not in log and "docker push" not in log and "curl" not in log


def test_sdk_override_cannot_replace_hash(sandbox, monkeypatch):
    monkeypatch.setenv("PIPER_SDK_URL", "https://sdk.invalid/pinned.zip#sha256=wrong")
    result, log = run(sandbox, "--arch", "amd64", "agilex/piper", publish=False)
    assert result.returncode != 0
    assert "docker buildx build" not in log
