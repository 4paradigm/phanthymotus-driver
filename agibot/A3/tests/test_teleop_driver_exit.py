"""Exercise the image's Bash signal handling without ROS, Docker or a robot."""

import signal
import subprocess
import sys
import unittest
from pathlib import Path


START = Path(__file__).resolve().parents[1] / "start.sh"
FAKE_COMMANDS = """
source() { :; }
bash() { return 1; }
python3() {
    if [[ $1 == /work/agibot/A3/main.py ]]; then
        exec "$PYTHON" -B -u -c "$FAKE_DRIVER"
    elif [[ $2 == *main._check_driver_port*main._select_profile* ]]; then
        echo preflight
        return "$PORT_STATUS"
    else
        return "$IMPORT_STATUS"
    fi
}
relay() {
    echo "relay_$1"
    if [[ $1 == start ]]; then return "$RELAY_STATUS"; fi
}
"""

FAKE_DRIVER = """
import os, signal, sys, time
def shutdown(*_):
    time.sleep(0.05)
    print('driver_cleanup_done')
    sys.exit(17)

mode = os.environ['MODE']
if mode == 'stop':
    signal.signal(signal.SIGTERM, shutdown)
    signal.alarm(3)
print('driver_started')
if mode == 'stop':
    signal.pause()
sys.exit(int(mode))
"""


class DriverExitTest(unittest.TestCase):
    def run_command(self, mode="0", *, stop_signal=None, relay="1", port_status="0",
                    relay_status="0", import_status="0"):
        script = FAKE_COMMANDS + START.read_text().replace("/work/agibot/A3/jazzy_relay.sh", "relay")
        env = {"A3_JAZZY_RELAY": relay, "PYTHON": sys.executable, "FAKE_DRIVER": FAKE_DRIVER,
               "MODE": "stop" if stop_signal else mode, "PORT_STATUS": port_status,
               "RELAY_STATUS": relay_status, "IMPORT_STATUS": import_status}
        with subprocess.Popen(["/bin/bash", "-c", script], env=env, stdout=subprocess.PIPE,
                              stderr=subprocess.STDOUT, text=True) as shell:
            if stop_signal:
                for event in ("preflight", "relay_start", "driver_started"):
                    self.assertEqual(shell.stdout.readline().strip(), event)
                shell.send_signal(stop_signal)
            output, _ = shell.communicate(timeout=5)
            return shell.returncode, output.splitlines()

    def test_termination_waits_for_driver_cleanup_before_stopping_relay(self):
        for sig in (signal.SIGTERM, signal.SIGINT):
            with self.subTest(signal=sig):
                self.assertEqual(self.run_command(stop_signal=sig), (17, ["driver_cleanup_done", "relay_stop"]))

    def test_normal_exit_preserves_driver_status_and_stops_relay_once(self):
        for code in (0, 23):
            with self.subTest(code=code):
                self.assertEqual(self.run_command(str(code)),
                                 (code, ["preflight", "relay_start", "driver_started", "relay_stop"]))

    def test_port_conflict_leaves_existing_relay_untouched(self):
        self.assertEqual(self.run_command(port_status="7"), (7, ["preflight"]))

    def test_relay_start_failure_neither_runs_driver_nor_stops_relay(self):
        code, events = self.run_command(relay_status="9")
        self.assertEqual(code, 1)
        self.assertEqual(events[:2], ["preflight", "relay_start"])
        self.assertEqual(len(events), 3)
        self.assertIn("[fatal] host Jazzy relay is required for A3 cameras", events[2])

    def test_optional_import_failures_and_disabled_relay_still_allow_driver(self):
        code, events = self.run_command(relay="0", import_status="1")
        self.assertEqual(code, 0)
        self.assertEqual(events[-1], "driver_started")
        self.assertEqual(len(events), 4)
        self.assertTrue(all(event.startswith("[warn]") for event in events[:-1]))
