"""仅用本机回环测试转发。启动脚本与权限检查见 test_security.py。"""

from pathlib import Path
import socket
import subprocess
import sys
import tempfile
import time
import unittest


HERE = Path(__file__).resolve().parent
HOST = "127.0.0.1"


def listener():
    server = socket.socket()
    server.settimeout(3)
    server.bind((HOST, 0))
    server.listen()
    return server


class RelayTests(unittest.TestCase):
    def setUp(self):
        # macOS 的 Unix 套接字路径长度有限。
        folder = tempfile.TemporaryDirectory(dir="/tmp")
        self.addCleanup(folder.cleanup)
        self.state = Path(folder.name)
        self.upstream = listener()
        self.addCleanup(self.upstream.close)
        with listener() as candidate:
            self.address = candidate.getsockname()

    def local_source(self, setup=""):
        # 仅在测试副本中替换主机名、端口和状态目录。
        source = (HERE / "hdu_forward.py").read_text()
        entry = source.index('if __name__ == "__main__":')
        local = (
            'socket.gethostname = lambda: "hdu"\n'
            f'STATE_DIR = Path({str(self.state)!r})\n'
            f'PORT = {self.address[1]}\n'
            f'UPSTREAM = {self.upstream.getsockname()!r}\n'
            f'{setup}\n'
        )
        return source[:entry] + local + source[entry:]

    def command(self, action, expected=0, setup=""):
        # 与 SSH 相同，从 stdin 运行。
        args = [action, HOST] if action in ("start", "serve") else [action]
        result = subprocess.run(
            [sys.executable, "-B", "-", *args], input=self.local_source(setup),
            cwd=self.state, capture_output=True, text=True, timeout=8)
        self.assertEqual(result.returncode, expected, result.stdout + result.stderr)
        return result

    def serve(self, setup=""):
        script = self.state / "hdu_forward.py"
        script.write_text(self.local_source(setup))
        process = subprocess.Popen([sys.executable, "-I", "-B", str(script), "serve", HOST], cwd=self.state)
        self.addCleanup(process.wait, timeout=4)
        self.addCleanup(process.kill)
        deadline = time.monotonic() + 4
        while not (self.state / "control.sock").exists():
            self.assertIsNone(process.poll())
            self.assertLess(time.monotonic(), deadline)
            time.sleep(0.02)
        self.command("status")
        self.assertIsNone(process.poll())
        return process

    def test_serve_keeps_systemd_python_flags_after_exec(self):
        probe = (
            "import sys\n"
            "from pathlib import Path\n"
            "Path('flags').write_text(f'{sys.flags.isolated} {sys.flags.dont_write_bytecode}')\n"
        )
        process = self.serve(f"DAEMON = {probe!r} + DAEMON")
        self.assertEqual((self.state / "flags").read_text(), "1 1")
        self.command("stop")
        self.assertEqual(process.wait(timeout=4), 0)

    def test_serve_before_upstream_is_ready_and_manual_stop_exits_cleanly(self):
        with socket.socket() as upstream:
            upstream.settimeout(3)
            upstream.bind((HOST, 0))
            process = self.serve(f"UPSTREAM = {upstream.getsockname()!r}")
            self.command("start")  # 已有受管服务，不接管。
            upstream.listen()
            with socket.create_connection(self.address, timeout=3) as client, upstream.accept()[0] as peer:
                peer.settimeout(3)
                client.sendall(b"x")
                self.assertEqual(peer.recv(1), b"x")
                self.command("stop")
                self.assertEqual(process.wait(timeout=4), 0)
                self.assertEqual(peer.recv(1), b"")
        self.command("status", 3)
        self.assertFalse((self.state / "control.sock").exists())
        self.assertFalse((self.state / "relay.log").exists())

    def test_serve_sigterm_releases_listeners(self):
        process = self.serve()
        process.terminate()
        self.assertEqual(process.wait(timeout=4), 0)
        self.assertFalse((self.state / "control.sock").exists())
        with socket.socket() as replacement:
            replacement.bind(self.address)

    def test_background_session_and_output_are_detached_from_launcher(self):
        self.addCleanup(self.command, "stop")
        probe = (
            "import os, sys\n"
            "assert os.getsid(0) == os.getpid()\n"
            "assert sys.stdin.read() == ''\n"
            "print('daemon stdout', flush=True)\n"
            "print('daemon stderr', file=sys.stderr, flush=True)\n"
        )
        launch = self.command("start", setup=f"DAEMON = {probe!r} + DAEMON")
        self.assertIn("已在 HDU 后台启动", launch.stdout)
        self.assertNotIn("daemon", launch.stdout + launch.stderr)
        log = (self.state / "relay.log").read_text()
        self.assertIn("daemon stdout", log)
        self.assertIn("daemon stderr", log)
        self.command("status")

    def test_failed_daemon_does_not_keep_port_busy(self):
        self.addCleanup(self.command, "stop")
        self.command("start", 1, setup='DAEMON = "raise SystemExit(1)"')
        self.command("status", 3)
        self.command("start")
        self.command("status")

    def test_manual_log_rotates_during_one_run_and_preserves_utf8(self):
        self.addCleanup(self.command, "stop")
        # A single write larger than the active log and all three backups.
        probe = (
            "import sys\n"
            "sys.stdout.write('转发' * (1024 * 1024))\n"
            "print('last error', file=sys.stderr, flush=True)\n"
        )
        self.command("start", setup=f"DAEMON = {probe!r} + DAEMON")
        self.command("status")
        logs = sorted(self.state.glob("relay.log*"))
        self.assertEqual([p.name for p in logs], ["relay.log", "relay.log.1", "relay.log.2", "relay.log.3"])
        for log in logs:
            self.assertLessEqual(log.stat().st_size, 1024 * 1024)
            self.assertEqual(log.stat().st_mode & 0o777, 0o600)
            self.assertIn("转发", log.read_text(encoding="utf-8"))
        self.assertTrue(logs[0].read_text(encoding="utf-8").endswith("last error\n"))

    def test_manual_log_does_not_follow_symlink(self):
        self.addCleanup(self.command, "stop")
        other = self.state / "unrelated"
        other.write_text("keep")
        (self.state / "relay.log").symlink_to(other)
        self.command("start", 1)
        self.assertEqual(other.read_text(), "keep")
        self.command("status", 3)

    def test_round_trip_and_idempotent_controls(self):
        self.command("status", 3)
        self.addCleanup(self.command, "stop")
        self.command("start")
        self.command("start")
        self.command("status")
        with self.upstream.accept()[0] as probe:
            probe.settimeout(3)
            self.assertEqual(probe.recv(1), b"")
        with socket.create_connection(self.address, timeout=3) as client, self.upstream.accept()[0] as peer:
            peer.settimeout(3)
            payload = bytes(range(256)) * 300
            client.sendall(payload)
            client.shutdown(socket.SHUT_WR)
            with peer.makefile("rb") as stream:
                self.assertEqual(stream.read(), payload)
            peer.sendall(b"\x00\xff\x01")
            with client.makefile("rb") as stream:
                self.assertEqual(stream.read(3), b"\x00\xff\x01")
            # WebSocket 一侧仍打开时也能停止。
            self.command("stop")
            self.assertEqual(peer.recv(1), b"")
        self.command("status", 3)
        self.assertFalse((self.state / "control.sock").exists())

    def test_conflicting_listener_is_never_replaced(self):
        with listener() as other:
            self.address = other.getsockname()
            self.command("start", 1)
            self.command("serve", 1)
            self.command("stop")
            with socket.create_connection(self.address, timeout=3) as client, other.accept()[0] as peer:
                peer.settimeout(3)
                client.sendall(b"x")
                self.assertEqual(peer.recv(1), b"x")

    def test_control_file_is_not_removed(self):
        path = self.state / "control.sock"
        path.write_bytes(b"keep")
        self.command("start", 1)
        self.assertEqual(path.read_bytes(), b"keep")


if __name__ == "__main__":
    unittest.main()
