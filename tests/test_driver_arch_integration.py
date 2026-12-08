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


def run(repo, *args, platform="linux/amd64", http="201", build_exit="0", publish=True, mirror="none"):
    env = {**os.environ, "REGISTRY": "example.invalid", "IMAGE_NAMESPACE": "test",
           "REGISTRY_USER": "fake" if publish else "", "REGISTRY_PASSWORD": "fake",
           "RESOURCE_CENTER_API_KEY": "fake", "RESOURCE_CENTER_URL": "https://example.invalid",
           "TEST_PLATFORM": platform, "TEST_HTTP": http, "TEST_BUILD_EXIT": build_exit}
    result = subprocess.run(
        [BASH, "-c", 'export PATH="$PWD/bin:$PATH"; exec bash build.sh --mirror "$@"', "test", mirror, *args],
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

def test_tuna_only_selects_ubuntu_mirror(sandbox):
    result, log = run(sandbox, "--arch", "amd64", "agilex/piper", publish=False, mirror="tuna")
    assert result.returncode == 0, result.stdout + result.stderr
    assert "PIPER_APT_MIRROR=mirrors.tuna.tsinghua.edu.cn" in log
    assert "PIPER_ROS_APT_MIRROR=" not in log


def test_explicit_ros_mirror_forwarded_independently(sandbox, monkeypatch):
    monkeypatch.setenv("PIPER_ROS_APT_MIRROR", "https://ros.example.invalid/ros2/ubuntu")
    result, log = run(sandbox, "--arch", "amd64", "agilex/piper", publish=False)
    assert result.returncode == 0, result.stdout + result.stderr
    assert "PIPER_APT_MIRROR=" not in log
    assert "PIPER_ROS_APT_MIRROR=https://ros.example.invalid/ros2/ubuntu" in log


@pytest.mark.parametrize("layout", ["ros2.list", "ros2.sources"])
@pytest.mark.parametrize("ros_override", ["", "https://ros.example.invalid/ros2/ubuntu"])
def test_dockerfile_apt_rewrite(tmp_path, layout, ros_override):
    # Exercise the actual Dockerfile RUN block without touching host APT or network.
    apt = tmp_path / "apt"
    sources = apt / "sources.list.d"
    sources.mkdir(parents=True)
    (apt / "sources.list").write_text("deb http://archive.ubuntu.com/ubuntu/ jammy main\n")
    original = ("deb [signed-by=/key.gpg] http://packages.ros.org/ros2/ubuntu jammy main\n"
                if layout.endswith(".list") else
                "Types: deb deb-src\nURIs: http://packages.ros.org/ros2/ubuntu\nSigned-By: /key.gpg\n")
    source = sources / layout
    source.write_text(original)
    result = run_apt_rewrite(tmp_path, "ubuntu.example.invalid", ros_override)
    assert result.returncode == 0, result.stdout + result.stderr
    assert "https://ubuntu.example.invalid/ubuntu/" in (apt / "sources.list").read_text()
    actual = source.read_text()
    if ros_override:
        assert ros_override in actual
        assert "http://packages.ros.org" not in actual
        assert "/key.gpg" in actual
    else:
        assert actual == original


def run_apt_rewrite(tmp_path, ubuntu_mirror, ros_mirror):
    dockerfile = (ROOT / "agilex/piper/Dockerfile").read_text(encoding="utf-8")
    script = dockerfile.split("RUN set -e; missing=", 1)[1].split("\nWORKDIR", 1)[0]
    script = "set -e; missing=" + script.replace("\\\n", "")
    script = (script.replace("/etc/apt", "./apt").replace("/var/lib/apt/lists", "./apt/lists")
              .replace("/usr/share/ros-apt-source", '"$PWD/ros-apt-source"'))
    script = "dpkg-query() { return 1; }; apt-get() { touch apt-called; }; " + script
    result = subprocess.run([BASH, "-c", script], cwd=tmp_path,
                            env={**os.environ, "PIPER_APT_MIRROR": ubuntu_mirror,
                                 "PIPER_ROS_APT_MIRROR": ros_mirror},
                            capture_output=True, encoding="utf-8", errors="replace", timeout=15)
    return result


@pytest.mark.parametrize("ubuntu_mirror,ros_mirror", [
    ("https://ubuntu.example.invalid", ""),
    ("ubuntu.example.invalid/path", ""),
    ("ubuntu.example.invalid;echo unsafe", ""),
    ("", "http://ros.example.invalid/ros2/ubuntu"),
    ("", "https://ros.example.invalid/ros2/ubuntu?x=1"),
    ("", "https://ros.example.invalid/ros2/ubuntu#fragment"),
    ("", "https://user@ros.example.invalid/ros2/ubuntu"),
    ("", "https://ros.example.invalid/ros2/ubuntu;echo unsafe"),
])
def test_malformed_mirror_rejected_before_apt(tmp_path, ubuntu_mirror, ros_mirror):
    sources = tmp_path / "apt" / "sources.list.d"
    sources.mkdir(parents=True)
    result = run_apt_rewrite(tmp_path, ubuntu_mirror, ros_mirror)
    assert result.returncode != 0, result.stdout + result.stderr
    assert not (tmp_path / "apt-called").exists()
