#!/usr/bin/env python3
"""HDU 端透明 TCP 转发。HTTPS 和 WSS 的 TLS 连接由 ADU 上的 PICO 服务终止。"""

import errno
import fcntl
import ipaddress
import os
from pathlib import Path
import socket
import stat
import subprocess
import sys


PORT = 15743
UPSTREAM = ("10.42.10.11", PORT)
STATE_DIR = Path.home() / ".local/state/a3-pico-forward"


# 手动模式的日志由后台进程自己轮转，SSH 启动器退出后仍生效。
MANUAL_LOG = r"""
from logging.handlers import RotatingFileHandler
import os
import sys


class RelayLog(RotatingFileHandler):
    def _open(self):
        def opener(path, flags):
            return os.open(path, flags | os.O_NOFOLLOW | os.O_NONBLOCK, 0o600)
        return open(self.baseFilename, "a", encoding="utf-8", errors="backslashreplace", opener=opener)

    def write(self, text):
        # stdout/stderr can contain long tracebacks. Count encoded bytes and
        # split large writes without breaking a UTF-8 character.
        with self.lock:
            for offset in range(0, len(text), 65536):
                chunk = text[offset:offset + 65536]
                if self.stream.tell() + len(chunk.encode("utf-8", "backslashreplace")) > self.maxBytes:
                    self.doRollover()
                self.stream.write(chunk)
            self.stream.flush()
        return len(text)


sys.stdout = sys.stderr = RelayLog(sys.argv[5], maxBytes=1024 * 1024, backupCount=3)
"""


# SSH 以 python3 - 运行本文件，HDU 上没有可再次打开的源码路径。
# 后台解释器运行固定源码，监听套接字通过 pass_fds 传递，参数不拼入源码。
DAEMON = r"""
import asyncio
from contextlib import suppress
from pathlib import Path
import signal
import socket
import sys

UPSTREAM = (sys.argv[3], int(sys.argv[4]))


async def copy_stream(source, destination):
    while True:
        data = await source.read(65536)
        if not data:
            destination.write_eof()
            return
        destination.write(data)
        await destination.drain()


async def relay(reader, writer):
    upstream = None
    try:
        incoming, upstream = await asyncio.wait_for(asyncio.open_connection(*UPSTREAM), 5)
        await asyncio.gather(copy_stream(reader, upstream), copy_stream(incoming, writer))
    except (OSError, asyncio.TimeoutError):
        pass
    finally:
        for stream in (writer, upstream):
            if stream is not None:
                stream.close()
                with suppress(OSError, asyncio.TimeoutError):
                    await asyncio.wait_for(stream.wait_closed(), 1)


async def serve(listener, control, path):
    stop = asyncio.Event()
    stopped = asyncio.Event()
    acknowledged = asyncio.Event()
    loop = asyncio.get_running_loop()
    for signum in (signal.SIGINT, signal.SIGTERM):
        loop.add_signal_handler(signum, stop.set)

    async def handle_control(reader, writer):
        command = None
        try:
            command = await asyncio.wait_for(reader.readline(), 2)
            if command == b"stop\n":
                stop.set()
                await stopped.wait()
            elif command != b"status\n":
                return
            writer.write(b"OK\n")
            await writer.drain()
        except (OSError, asyncio.TimeoutError):
            pass
        finally:
            writer.close()
            if command == b"stop\n":
                acknowledged.set()

    tcp = await asyncio.start_server(relay, sock=listener)
    commands = await asyncio.start_unix_server(handle_control, sock=control)
    await stop.wait()
    # 先释放两个监听，再回应 stop。长连接由 asyncio.run 退出时取消。
    tcp.close()
    commands.close()
    path.unlink(missing_ok=True)
    stopped.set()
    with suppress(asyncio.TimeoutError):
        await asyncio.wait_for(acknowledged.wait(), 1)


with socket.socket(fileno=int(sys.argv[1])) as listener, socket.socket(fileno=int(sys.argv[2])) as control:
    asyncio.run(serve(listener, control, Path(control.getsockname())))
"""


def control_request(path, command):
    """保留旧版 control.sock 的 status/stop 协议。只清理由本用户管理的失效套接字。"""
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as client:
        client.settimeout(4)
        try:
            entry = path.lstat()
            if not stat.S_ISSOCK(entry.st_mode) or entry.st_uid != os.getuid():
                raise OSError(f"控制路径被其他文件占用，已保留 {path}")
            client.connect(str(path))
        except (FileNotFoundError, ConnectionRefusedError):
            return False
        client.sendall(command + b"\n")
        with client.makefile("rb") as response:
            if response.readline(16) != b"OK\n":
                raise OSError("转发进程未确认操作")
        return True


def start(path, address, *, foreground=False):
    ip = ipaddress.IPv4Address(address)
    if ip.is_unspecified or ip.is_multicast or (str(ip), PORT) == UPSTREAM:
        raise ValueError("请指定 HDU 面向头显的单个 IPv4 地址")
    if control_request(path, b"status"):
        print("HDU 上已有受管转发，保留原监听。")
        return
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as listener:
        listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        listener.bind((str(ip), PORT))
        listener.listen()
        if not foreground:
            with socket.create_connection(UPSTREAM, timeout=4):
                pass
        path.unlink(missing_ok=True)
        with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as control:
            control.bind(str(path))
            control.listen()
            fds = (listener.fileno(), control.fileno())
            source = DAEMON if foreground else MANUAL_LOG + DAEMON
            # execv 不会继承 systemd 启动解释器时指定的隔离和字节码选项。
            flags = ["-I", "-B"] if foreground else []
            command = [sys.executable, *flags, "-c", source, str(fds[0]), str(fds[1]), UPSTREAM[0], str(UPSTREAM[1])]
            if foreground:
                # 原 PID 直接运行中继，保留 systemd 的标准流。启动锁随 exec 释放。
                # 开机时 ADU 可能尚未就绪，由 relay 在每次有客户端连接时再拨号。
                for fd in fds:
                    os.set_inheritable(fd, True)
                os.execv(sys.executable, command)
            child = subprocess.Popen(
                [*command, str(STATE_DIR / "relay.log")],
                pass_fds=fds,
                start_new_session=True,
                stdin=subprocess.DEVNULL,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
            )
    # 先关闭启动器持有的监听副本，避免后台启动失败时仍可连接到空队列。
    try:
        if not control_request(path, b"status"):
            raise OSError("HDU 转发启动未确认")
    except OSError:
        child.kill()
        child.wait()
        raise
    print("已在 HDU 后台启动 PICO 转发。")


def run(action, address=None):
    os.umask(0o077)
    STATE_DIR.mkdir(mode=0o700, parents=True, exist_ok=True)
    entry = STATE_DIR.lstat()
    if not stat.S_ISDIR(entry.st_mode) or entry.st_uid != os.getuid() or entry.st_mode & 0o077:
        raise OSError(f"请检查 {STATE_DIR} 的所有者和权限，要求为当前用户的私有目录")
    path = STATE_DIR / "control.sock"
    with (STATE_DIR / "launch.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        if action in ("start", "serve") and address:
            start(path, address, foreground=action == "serve")
        elif action == "status":
            if not control_request(path, b"status"):
                print("HDU 受管转发未运行。")
                return 3
            print("HDU 受管转发正在运行。")
        elif action == "stop":
            if control_request(path, b"stop"):
                print("已停止 HDU 受管转发。")
            else:
                print("未发现受管转发，其他监听保持原状。")
        else:
            raise ValueError("请指定 start <HDU_IP>、serve <HDU_IP>、status 或 stop")
    return 0


if __name__ == "__main__":
    if socket.gethostname().split(".", 1)[0].lower() != "hdu":
        raise SystemExit("只能在 A3 Ultra 的 HDU 上运行。")
    try:
        raise SystemExit(run(*sys.argv[1:]))
    except OSError as error:
        if error.errno == errno.EADDRINUSE:
            raise SystemExit("HDU 监听地址已被占用，现有服务保持原状。") from error
        raise SystemExit(f"HDU 转发操作失败，{error}") from error
    except (TypeError, ValueError) as error:
        raise SystemExit(str(error)) from error
