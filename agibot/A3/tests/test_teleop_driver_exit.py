"""Exercise the image's Bash signal handling without ROS, Docker or a robot."""

import json
import signal
import subprocess
import sys
import unittest
from pathlib import Path


FAKE_DRIVER = """
import os, signal, sys, time
def shutdown(*_):
    time.sleep(0.05)
    print('driver_cleanup_done')
    sys.exit(17)

if os.environ['MODE'] == 'stop':
    signal.signal(signal.SIGTERM, shutdown)
    signal.alarm(3)
    print('ready')
    signal.pause()
sys.exit(int(os.environ['MODE']))
"""


class DriverExitTest(unittest.TestCase):
    def run_command(self, mode):
        text = (Path(__file__).resolve().parents[1] / "Dockerfile").read_text()
        command = json.loads(next(line[4:] for line in text.splitlines() if line.startswith("CMD ")))
        # Only run a fake Python child. All ROS setup and preflight imports are no-ops.
        command[2] = """
source() { :; }
bash() { return 1; }
python3() { if [[ $1 == /work/agibot/A3/main.py ]]; then exec "$PYTHON" -u -c "$FAKE_DRIVER"; fi; }
relay() { if [[ $1 == stop ]]; then echo relay_stopped; fi; }
""" + command[2].replace("/work/agibot/A3/jazzy_relay.sh", "relay")
        env = {"A3_JAZZY_RELAY": "1", "PYTHON": sys.executable, "FAKE_DRIVER": FAKE_DRIVER, "MODE": mode}
        with subprocess.Popen(command, env=env, stdout=subprocess.PIPE, text=True) as shell:
            if mode == "stop":
                self.assertEqual(shell.stdout.readline().strip(), "ready")
                shell.send_signal(signal.SIGTERM)
            output, _ = shell.communicate(timeout=5)
            return shell.returncode, output.splitlines()

    def test_termination_waits_for_driver_cleanup_before_stopping_relay(self):
        self.assertEqual(self.run_command("stop"), (17, ["driver_cleanup_done", "relay_stopped"]))

    def test_normal_exit_preserves_driver_status_and_stops_relay_once(self):
        for code in (0, 23):
            with self.subTest(code=code):
                self.assertEqual(self.run_command(str(code)), (code, ["relay_stopped"]))
