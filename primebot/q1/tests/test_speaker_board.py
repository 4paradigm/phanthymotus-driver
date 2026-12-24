"""Run the board installer and its generated monitor against an isolated audio session."""

import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

Q1 = Path(__file__).resolve().parents[1]


@unittest.skipUnless(shutil.which("bash") and os.name == "posix", "Q1 board runs Linux")
class SpeakerBoardTest(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.home = Path(folder.name)
        self.env = dict(os.environ, HOME=folder.name, PATH=f"{folder.name}:/usr/bin:/bin")
        self.net = self.home / "net" / "eth0"
        (self.net / "device").mkdir(parents=True)
        self.installer = (Q1 / "deploy/install-speaker.sh").read_text().replace(
            "/sys/class/net/", f"{self.home}/net/")
        self.helper = self.home / ".local/lib/motus-q1-speaker"
        self.unit = self.home / ".config/systemd/user/motus-q1-speaker.service"
        self.mock("ip", 'echo "2: eth0 inet 10.1.1.100/24 scope global eth0"')
        self.mock("ss", 'if [ -f "$HOME/socket" ]; then cat "$HOME/socket"; fi')
        self.mock("sleep", "exit 42")  # Run one iteration of the installed watchdog.
        self.mock("loginctl", r"""
            echo "$*" >> "$HOME/login"
            if [ "$1" = enable-linger ]; then touch "$HOME/linger"; fi
            if [ -f "$HOME/linger" ]; then echo yes; else echo no; fi
        """)
        self.mock("systemctl", r'''
            echo "$*" >> "$HOME/system"
            if [ "$2" = restart ]; then
                bash "$HOME/.local/lib/motus-q1-speaker" || test $? = 42
            fi
        ''')
        self.mock("pactl", r'''
            test "$PULSE_SERVER" = "unix:/run/user/$(id -u)/pulse/native"
            case "$1" in
                list) if test -f "$HOME/module"; then cat "$HOME/module"; fi ;;
                load-module)
                    echo "$*" >> "$HOME/loads"
                    shift
                    name=$1
                    shift
                    printf '15\t%s\t%s\t\n' "$name" "$*" > "$HOME/module"
                    echo "LISTEN 0 10 10.1.1.100:6001 0.0.0.0:*" > "$HOME/socket" ;;
                *) exit 2 ;;
            esac
        ''')

    def mock(self, name, body):
        path = self.home / name
        path.write_text("#!/bin/sh\nset -eu\n" + body + "\n")
        path.chmod(0o700)

    def install(self, ok=True):
        result = subprocess.run(["bash", "-s"], input=self.installer, env=self.env,
                                text=True, capture_output=True, timeout=6)
        self.assertEqual(result.returncode == 0, ok, result.stderr)

    def test_boot_recovery_and_repeat_install_do_not_duplicate_modules(self):
        self.install()
        self.install()
        self.assertEqual((self.home / "login").read_text().count("enable-linger"), 1)
        self.assertIn("enable motus-q1-speaker.service", (self.home / "system").read_text())
        self.assertIn("WantedBy=default.target", self.unit.read_text())
        self.assertIn("Restart=always", self.unit.read_text())
        self.assertIn("PULSE_SERVER=unix:%t/pulse/native", self.unit.read_text())
        expected = ("load-module module-simple-protocol-tcp listen=10.1.1.100 port=6001 "
                    "playback=true record=false format=s16le rate=48000 channels=1\n")
        self.assertEqual((self.home / "loads").read_text(), expected)
        # Simulate a board reboot: both Pulse module state and TCP listener are lost.
        (self.home / "module").unlink()
        (self.home / "socket").unlink()
        env = dict(self.env, PULSE_SERVER=f"unix:/run/user/{os.getuid()}/pulse/native")
        for _ in range(2):
            self.assertEqual(subprocess.run(["bash", str(self.helper)], env=env, timeout=5).returncode, 42)
        self.assertEqual((self.home / "loads").read_text(), expected * 2)

    def test_no_install_when_audio_session_is_unavailable(self):
        self.mock("pactl", "exit 1")
        self.install(ok=False)
        self.assertFalse((self.home / "login").exists())
        self.assertFalse(self.unit.exists())

    def test_does_not_touch_foreign_listener_or_wireless_network(self):
        (self.home / "socket").write_text("LISTEN 0 10 0.0.0.0:6001 0.0.0.0:*\n")
        self.install(ok=False)
        (self.home / "socket").unlink()
        (self.net / "wireless").mkdir()
        self.install(ok=False)
        for name in ("login", "system", "loads"):
            self.assertFalse((self.home / name).exists())
        self.assertFalse(self.unit.exists())
