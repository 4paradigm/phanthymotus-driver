"""Transfer short generated clips into a dedicated Q1 media directory over SFTP."""
from ipaddress import IPv4Address
import os
from pathlib import Path
import re
import subprocess
import tempfile
import threading
import time
import uuid

if __package__:
    from .screen_video import MAX_VIDEO_BYTES
else:
    from screen_video import MAX_VIDEO_BYTES


AUTH = Path("/run/q1-screen")
PLAYER_DIR = "/home/user/motus_screen"
RETENTION = 120  # Clips play once for at most 10 seconds. Admission is not completion.
MAX_CLIPS = 16
MANAGED = re.compile(r"motus-([0-9]{10})-[a-f0-9]{32}\.(?:part|mp4)")
LIST_FILES = "@ls -ln\n"


class ScreenTransfer:
    """Only deployment settings choose the destination. No shell or canvas paths."""

    def __init__(self):
        self.lock = threading.Lock()
        self.timer = None
        self._closed = threading.Event()

    def _check_open(self):
        if self._closed.is_set():
            raise RuntimeError("临时视频服务已关闭")

    @staticmethod
    def validate_config():
        """Check deployment settings and file metadata without opening keys or connecting."""
        try:
            peer = IPv4Address(os.environ.get("Q1_ROBOT_IP", ""))
        except ValueError:
            raise ValueError("MP4 模式需要配置 Q1_ROBOT_IP") from None
        user = os.environ.get("Q1_SCREEN_SFTP_USER") or "motus_screen"
        # For a chroot, the media directory can have a different SFTP path.
        remote = os.environ.get("Q1_SCREEN_SFTP_DIR") or PLAYER_DIR
        if (not re.fullmatch(r"[a-z_][a-z0-9_-]{0,31}", user)
                or remote in ("/home", "/home/user")
                or not re.fullmatch(r"(/[A-Za-z0-9_-]+)+", remote)):
            raise ValueError("请检查 Q1 屏幕专用 SFTP 账号及目录配置")
        identity = AUTH / "id_ed25519"
        hosts = AUTH / "known_hosts"
        try:
            mounted = identity.is_file() and hosts.is_file()
        except OSError:
            mounted = False
        if not mounted:
            raise RuntimeError("MP4 模式缺少 SFTP 凭证，请检查 Q1_SCREEN_AUTH_DIR 只读挂载到 "
                               "/run/q1-screen 的 id_ed25519 和 known_hosts 文件")
        return peer, user, remote, identity, hosts

    def _batch(self, commands, deadline, cwd=None):
        # A running batch has its own timeout. Do not start the next one
        # (in particular the final rename) if shutdown began during I/O.
        self._check_open()
        peer, user, remote, identity, hosts = self.validate_config()
        cmd = ["sftp", "-q", "-F", "/dev/null", "-b", "-", "-i", str(identity),
               "-oBatchMode=yes", "-oIdentitiesOnly=yes", "-oIdentityAgent=none",
               "-oStrictHostKeyChecking=yes", "-oUpdateHostKeys=no",
               "-oGlobalKnownHostsFile=/dev/null", f"-oUserKnownHostsFile={hosts}",
               "-oConnectTimeout=3", "-oConnectionAttempts=1", f"{user}@{peer}"]
        if cwd is not None:
            # A remote file can change after listing. Bound the download on disk too.
            cmd[:0] = ["prlimit", f"--fsize={MAX_VIDEO_BYTES}", "--"]
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise RuntimeError("屏幕视频准备超时，未发送播放请求")
        try:
            result = subprocess.run(cmd, input=("@cd " + remote + "\n" + commands).encode("ascii"),
                                    cwd=cwd, check=True, timeout=min(5, remaining),
                                    stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        except subprocess.TimeoutExpired:
            raise RuntimeError("屏幕视频传输超时，未发送播放请求") from None
        except (OSError, subprocess.CalledProcessError):
            raise RuntimeError("SFTP 操作失败，请检查主机公钥、专用身份和媒体目录权限") from None
        # OpenSSH can exit successfully even when readdir fails. Never count
        # an incomplete listing as free space or expose remote diagnostics.
        if commands == LIST_FILES and result.stderr:
            raise RuntimeError("无法确认媒体目录内容，请检查 SFTP 读取权限")
        return result.stdout.decode("ascii", "replace")

    def _regular_files(self, deadline):
        # Listing one path would follow symlinks. Inspect directory entries instead.
        for line in self._batch(LIST_FILES, deadline).splitlines():
            fields = line.split(None, 8)
            if len(fields) == 9 and fields[0].startswith("-") and fields[4].isdigit():
                yield fields[8], int(fields[4])

    def _sweep(self, deadline):
        """Never delete a user-supplied MP4, a directory, or a recent generated clip."""
        now = time.time()
        stale, count = [], 0
        for name, _ in self._regular_files(deadline):
            match = MANAGED.fullmatch(name)
            if not match:
                continue
            count += 1
            if now - int(match[1]) >= RETENTION and len(stale) < MAX_CLIPS:
                stale.append(name)
        if stale:
            # Only unlink is best-effort. Count before cleanup is a safe upper
            # bound unless we need to confirm that a slot was actually freed.
            self._batch("".join(f"-@rm {name}\n" for name in stale), deadline)
            if count >= MAX_CLIPS:
                return sum(1 for name, _ in self._regular_files(deadline) if MANAGED.fullmatch(name))
        return count

    def read_picture(self, path, limit, deadline):
        """Only pre-positioned, regular image files directly inside the media area."""
        name = path.removeprefix(PLAYER_DIR + "/")
        if name == path or not re.fullmatch(r"[a-zA-Z0-9_][a-zA-Z0-9_.-]{0,119}\.(?:jpe?g|png|webp|bmp)",
                                             name, re.IGNORECASE | re.ASCII):
            raise ValueError(f"本体图片仅接受 {PLAYER_DIR}/ 下的英文、数字、点、横线及下划线图片文件名")
        sizes = [size for filename, size in self._regular_files(deadline) if filename == name]
        if len(sizes) != 1 or not 0 < sizes[0] <= limit:
            raise ValueError("须为媒体目录下不超过 2 MiB 的普通图片文件")
        try:
            with tempfile.TemporaryDirectory(prefix="q1-picture-") as directory:
                self._batch(f"@get {name} picture\n", deadline, cwd=directory)
                with (Path(directory) / "picture").open("rb") as stream:
                    return stream.read(limit + 1)
        except OSError:
            raise RuntimeError("无法暂存本体图片") from None

    def _on_idle(self):
        with self.lock:
            if self._closed.is_set() or self.timer is not threading.current_thread():
                return
            self.timer = None
            try:
                self._sweep(time.monotonic() + 5)
            except (RuntimeError, ValueError):
                # The next upload also sweeps, including after a driver restart.
                print("[screen_media] idle cleanup failed; deferred until next upload", flush=True)

    def publish(self, data, deadline):
        self._check_open()
        if not data or len(data) > MAX_VIDEO_BYTES:
            raise ValueError("临时视频为空或超过 4 MiB")
        if not self.lock.acquire(timeout=max(0, deadline - time.monotonic())):
            raise RuntimeError("等待媒体目录超时，未发送播放请求")
        try:
            if self._sweep(deadline) >= MAX_CLIPS:
                raise RuntimeError("临时视频数量已达上限，请稍后再试")
            stem = f"motus-{int(time.time())}-{uuid.uuid4().hex}"
            if self.timer:
                self.timer.cancel()
            self.timer = threading.Timer(RETENTION + 15, self._on_idle)
            self.timer.daemon = True
            self._check_open()
            self.timer.start()
            with tempfile.TemporaryDirectory(prefix="q1-upload-") as directory:
                (Path(directory) / "clip.mp4").write_bytes(data)
                self._batch(f"@put clip.mp4 {stem}.part\n@get {stem}.part check.mp4\n",
                            deadline, cwd=directory)
                with (Path(directory) / "check.mp4").open("rb") as check:
                    if check.read(len(data) + 1) != data:
                        raise RuntimeError("本体视频回读校验失败，未发送播放请求")
            # The original player's process may be different from the uploader.
            self._batch(f"@chmod 644 {stem}.part\n@rename {stem}.part {stem}.mp4\n", deadline)
            return f"{PLAYER_DIR}/{stem}.mp4"
        except OSError:
            raise RuntimeError("无法暂存或校验屏幕视频") from None
        finally:
            self.lock.release()

    def stop(self):
        # The transfer lock is held across network I/O. Publish installs the
        # timer before checking this flag, so stop can cancel it without waiting.
        self._closed.set()
        timer = self.timer
        if timer is not None:
            timer.cancel()
