"""仅用本机回环测试转发。SSH 和 curl 由临时的命令替身记录参数。"""

import os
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
        process = subprocess.Popen([sys.executable, "-B", str(script), "serve", HOST], cwd=self.state)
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


class LauncherTests(unittest.TestCase):
    def test_only_python_crosses_ssh_and_ca_stays_local(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            ca = root / "test ca"
            ca.write_text("test placeholder")
            for name, tail in (("ssh", "cat > script"), ("curl", "printf 200")):
                tool = root / name
                tool.write_text(f'#!/bin/bash\nprintf "%s\\n" "$@" > {name}.args\n{tail}\n')
                tool.chmod(0o700)
            env = {"PATH": f"{root}:/bin:/usr/bin", "A3_HDU_SSH": "test-hdu",
                   "A3_HDU_IP": HOST, "A3_PICO_CA": str(ca)}
            subprocess.run(["/bin/bash", str(HERE / "forward.sh"), "start"], cwd=root, env=env,
                           check=True, capture_output=True, timeout=5)
            args = (root / "ssh.args").read_text().splitlines()
            self.assertIn("StrictHostKeyChecking=yes", args)
            self.assertEqual(args[-2:], ["test-hdu", f"/usr/bin/python3 - start {HOST}"])
            self.assertNotIn(str(ca), args)
            self.assertEqual((root / "script").read_bytes(), (HERE / "hdu_forward.py").read_bytes())
            curl = (root / "curl.args").read_text().splitlines()
            self.assertEqual(curl[curl.index("--cacert") + 1], str(ca))
            self.assertEqual(curl[-1], f"https://{HOST}:15743/onboarding")


if __name__ == "__main__":
    unittest.main()
