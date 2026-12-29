"""Only switch the idle, local Standing companion. Never change vendor or Jetson services."""

import fcntl
import hashlib
import os
import select
import shutil
import signal
import subprocess
import sys
import tempfile
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
PID = ROOT / "server.pid"
LOG = ROOT / "server.log"
BACKUP = HERE / "original"
NEW = HERE / "nuc"
FILES = ("adam-standing.pyz", "run.sh")
OLD_HASH = (
    "d6457f03fb94503112366acdde8b666fa5e485f6f940bdee0f99aa434ca21193",
    "c8008fda3a95e2f06964771ebd27c88154ceb123d9c31717308a0659f1f382c0",
)


NEW_HASH = tuple((HERE / "new.sha256").read_text().split())
PROFILE = HERE / "profile"
MODES = ("legacy", "dual_small", "dual")


def require(ok, reason):
    if not ok:
        raise RuntimeError(reason)


def check(folder, hashes):
    for name, expected in zip(FILES, hashes):
        f = folder / name
        require(
            not f.is_symlink() and f.is_file() and hashlib.sha256(f.read_bytes()).hexdigest() == expected,
            f"mismatched hash: {f}",
        )


def idle(pid):
    proc = Path("/proc") / str(pid)
    if pid:
        require(
            pid > 1 and proc.stat().st_uid == os.getuid() and (proc / "cwd").resolve() == ROOT,
            "Companion PID changed",
        )
        args = (proc / "cmdline").read_bytes().decode().rstrip("\0").split("\0")
        require(
            args[:5] == ["python3", "-B", "./adam-standing.pyz", "--tls", str(ROOT / "tls")]
            and (len(args) == 5 or (len(args) == 7 and args[5] == "--profile" and args[6] in MODES)),
            "PID does not match Standing companion",
        )
        require(
            not any(
                "journalctl" in line
                for line in subprocess.check_output(["ps", "-e", "-o", "ppid=,comm="], text=True).splitlines()
                if line.split()[0] == str(pid)
            ),
            "Session still active",
        )
    else:
        commands = subprocess.check_output(["ps", "-e", "-o", "args="], text=True)
        require("adam-standing.pyz" not in commands, "No matching PID file for companion")
    marker = subprocess.check_output(
        [
            "journalctl",
            "-b",
            "-u",
            "pnd_adam_dds.service",
            "--no-pager",
            "--quiet",
            "-o",
            "cat",
            "--grep=real time retarget|Retarget/teleop session cleared",
            "-n",
            "1",
        ],
        text=True,
    )
    require(
        not marker.strip()
        or "real time retarget end" in marker
        or "Retarget/teleop session cleared" in marker,
        "Vendor exit unconfirmed. No update.",
    )
    sockets = set()
    for f in (proc / "fd").iterdir() if pid else ():
        try:
            sockets.add(os.readlink(f))
        except FileNotFoundError:
            pass
    listening = False
    for line in Path("/proc/net/tcp").read_text().splitlines()[1:]:
        parts = line.split()
        if int(parts[1].split(":")[1], 16) != 46576:
            continue
        if parts[3] == "0A":
            require(pid, "Port 46576 already in use")
            listening = parts[4] == "00000000:00000000" and "socket:[" + parts[9] + "]" in sockets
        else:
            require(parts[3] == "06", "Port 46576 in use. Stop the canvas first.")
    require(not pid or listening, "No idle listener matching PID")
    print("Verified idle companion", pid, "and no active retarget marker", flush=True)


def stop_idle(pid):
    fd = os.pidfd_open(pid)
    try:
        idle(pid)
        poll = select.poll()
        poll.register(fd, select.POLLIN)
        signal.pidfd_send_signal(fd, signal.SIGTERM)
        require(poll.poll(5000), "Old companion did not exit")
    finally:
        os.close(fd)


def start(mode):
    with LOG.open("ab") as log:
        offset = log.tell()
        p = subprocess.Popen(
            ["bash", "run.sh"] + (["--profile", mode] if mode else []),
            cwd=ROOT,
            stdin=subprocess.DEVNULL,
            stdout=log,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )
    try:
        until = time.monotonic() + 15
        with LOG.open("rb") as log:
            log.seek(offset)
            while time.monotonic() < until and p.poll() is None:
                if b'"listening": ["10.10.20.127", 46576]' in log.read():
                    PID.write_text(str(p.pid) + "\n")
                    print("Companion listening:", p.pid, flush=True)
                    return
                time.sleep(0.15)
        raise RuntimeError("No startup confirmation. Inspect server.log")
    except (OSError, RuntimeError):
        if p.poll() is None:
            p.terminate()
            p.wait(timeout=5)
        raise


def install(folder, hashes, mode):
    check(folder, hashes)
    with tempfile.TemporaryDirectory(dir=ROOT) as tmp:
        for name in FILES:
            shutil.copy2(folder / name, Path(tmp) / name)
        check(Path(tmp), hashes)
        for name in FILES:
            os.replace(Path(tmp) / name, ROOT / name)
    check(ROOT, hashes)
    PROFILE.write_text(mode or "baseline")
    start(mode)


def main(action):
    require(ROOT == Path.home() / "adam-standing-canvas", "Unexpected directory")
    require(action in ("check", "rollback", *MODES), "Unknown action")
    os.umask(0o077)
    with (HERE / "lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        require(len(NEW_HASH) == 2, "Malformed digest file")
        check(NEW, NEW_HASH)
        old_mode = PROFILE.read_text().strip() if PROFILE.exists() else "baseline"
        require(old_mode in ("baseline", *MODES), "Unexpected installed profile")
        current = old_mode if old_mode != "baseline" else None
        check(ROOT, NEW_HASH if current else OLD_HASH)
        pid = int(PID.read_text()) if PID.is_file() else 0
        if not (Path("/proc") / str(pid)).is_dir():
            pid = 0
        idle(pid)
        print("Installed:", old_mode, "PID:", pid)
        if action == "check":
            return
        if not current and not BACKUP.exists():
            BACKUP.mkdir()
            for name in FILES:
                shutil.copy2(ROOT / name, BACKUP / name)
        check(BACKUP, OLD_HASH)
        mode = None if action == "rollback" else action
        if mode == current and pid:
            return
        if pid:
            stop_idle(pid)
        try:
            if mode:
                install(NEW, NEW_HASH, mode)
            else:
                install(BACKUP, OLD_HASH, None)
        except (OSError, RuntimeError, subprocess.SubprocessError):
            print("Switch failed. Restoring previous companion.", flush=True)
            if current:
                install(NEW, NEW_HASH, current)
            else:
                install(BACKUP, OLD_HASH, None)
            raise
        print("Live files verified. Original retained at", BACKUP)


if __name__ == "__main__":
    main(sys.argv[1])
