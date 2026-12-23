"""Enable the Q1 SDK playback endpoint when the board refuses TCP 6001."""

from ipaddress import IPv4Address
import os
from pathlib import Path
import shlex
import subprocess


SSH_DIR = Path("/run/q1-speaker-ssh")


def enable_playback(host, source_address, timeout):
    # The SDK uses raw PCM without authentication. Never bind to all interfaces.
    address = IPv4Address(host)
    if address.is_unspecified or address.is_multicast:
        raise OSError("Q1 播放地址必须是单播地址")
    command = [
        "pactl", "load-module", "module-simple-protocol-tcp",
        f"listen={address}", "port=6001", "playback=true", "record=false",
        "format=s16le", "rate=48000", "channels=1",
    ]
    if source_address:
        key, hosts = SSH_DIR / "id_ed25519", SSH_DIR / "known_hosts"
        if not key.is_file() or not hosts.is_file():
            raise OSError("Q1:6001 未开放，请检查 Q1_SPEAKER_SSH_DIR 中的 id_ed25519 和 known_hosts")
        command = [
            "ssh", "-T", "-F", "/dev/null", "-b", source_address[0], "-i", str(key),
            "-o", "BatchMode=yes", "-o", "IdentitiesOnly=yes", "-o", "IdentityAgent=none",
            "-o", "StrictHostKeyChecking=yes", "-o", "GlobalKnownHostsFile=/dev/null",
            "-o", f"UserKnownHostsFile={hosts}", "-o", "UpdateHostKeys=no",
            f"run@{address}", 'export XDG_RUNTIME_DIR=/run/user/$(id -u) && exec ' + shlex.join(command),
        ]
    else:
        # Do not load a module on a remote recording server.
        server = os.getenv("Q1_SPEAKER_PULSE_SERVER") or os.getenv("PULSE_SERVER")
        if server:
            if not server.startswith("unix:/"):
                raise OSError("Q1:6001 自动开启需要本机 Pulse 套接字")
            command.insert(1, "--server=" + server)
    try:
        result = subprocess.run(command, stdin=subprocess.DEVNULL, capture_output=True, timeout=timeout)
    except subprocess.TimeoutExpired as exc:
        raise OSError("Q1:6001 播放模块启动超时") from exc
    if result.returncode == 255 and source_address:
        raise OSError("Q1:6001 SSH 连接失败，请检查有线连接、专用密钥和已验证的主机公钥")
    if result.returncode:
        raise OSError("Q1:6001 播放模块加载失败，请检查板载 PipeWire/PulseAudio 和 pactl")
