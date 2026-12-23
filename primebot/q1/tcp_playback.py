"""Enable the Q1 SDK playback endpoint when the board refuses TCP 6001."""

from ipaddress import IPv4Address
import subprocess

def enable_playback(host, source_address, timeout, *, server):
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
        raise OSError("Q1:6001 未开放，请先在 Q1 板端预配置 module-simple-protocol-tcp，驱动不会在播放请求中通过 SSH 加载模块")
    elif server:
        # Do not load a module on a remote recording server.
        if not server.startswith("unix:/"):
            raise OSError("Q1:6001 自动开启需要本机 Pulse 套接字")
        command.insert(1, "--server=" + server)
    try:
        result = subprocess.run(command, stdin=subprocess.DEVNULL, capture_output=True, timeout=timeout)
    except subprocess.TimeoutExpired as exc:
        raise OSError("Q1:6001 播放模块启动超时") from exc
    if result.returncode:
        raise OSError("Q1:6001 播放模块加载失败，请检查板载 PipeWire/PulseAudio 和 pactl")
