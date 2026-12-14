"""仅用本机回环测试转发。SSH 和 curl 由临时的命令替身记录参数。"""

import os
from pathlib import Path
import socket
import subprocess
import sys
import tempfile
import unittest


HERE = Path(__file__).resolve().parent
HOST = "127.0.0.1"
# fork 在独立解释器中执行。测试替换两个端口和状态目录，不提供线上绕过主机检查的选项。
LOCAL = """
from pathlib import Path
import sys
import hdu_forward as relay
relay.STATE_DIR = Path(sys.argv[1])
relay.PORT = int(sys.argv[2])
relay.UPSTREAM = ("127.0.0.1", int(sys.argv[3]))
sys.exit(relay.run(sys.argv[4], "127.0.0.1"))
"""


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

    def command(self, action, expected=0):
        result = subprocess.run(
            [sys.executable, "-B", "-c", LOCAL, str(self.state), str(self.address[1]),
             str(self.upstream.getsockname()[1]), action],
            cwd=HERE, capture_output=True, text=True, timeout=8)
        self.assertEqual(result.returncode, expected, result.stdout + result.stderr)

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
