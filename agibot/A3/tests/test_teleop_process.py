"""Real coordinator isolation, lifecycle races and parent-only GIL pressure."""
from pathlib import Path
import os
import signal
import subprocess
import sys
import threading
import time
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from agibot.A3.teleop_process import TeleopProcessCard
from agibot.A3.teleop_worker import python_command

FIXTURE = Path(__file__).with_name("teleop_process_fixture.py")


class ProcessCardTests(unittest.TestCase):
    def group_members(self, pgid):
        output = subprocess.check_output(["ps", "-axo", "pid,pgid,stat"], text=True)
        rows = [line.split() for line in output.splitlines()[1:]]
        return [int(row[0]) for row in rows if len(row) >= 3 and row[1] == str(pgid) and not row[2].startswith("Z")]

    def card(self, mode="normal"):
        value = TeleopProcessCard({"enabled": True}, "test_ns", object(),
                                  command=python_command()+[str(FIXTURE), mode])
        self.addCleanup(value.stop)
        return value

    def test_standard_contract_boot_is_inert(self):
        card = self.card()
        self.assertEqual(card.PREFIX, "teleop_control")
        self.assertEqual(card.namespace, "test_ns")
        boot = card.start()
        self.assertEqual(boot["state"], "idle")
        self.assertEqual(boot["topic_in"], [{"port_id": "command", "format": "data/teleop-cmd"}])
        self.assertIsNone(card.process)
        self.assertEqual(card.dispatch("start", {})["state"], "error")
        self.assertIsNone(card.process)

    def test_dedicated_runtime_keeps_installing_while_parent_is_busy(self):
        card = self.card()
        result = card.dispatch("start", {"input_topic": "/teleop/command"})
        self.assertEqual(result["state"], "ready", result)
        self.assertNotEqual(card.process.pid, os.getpid())
        deadline = time.monotonic()+5
        while time.monotonic() < deadline:
            before = card.info()
            if (before.get("session") or {}).get("offline_engaged") and before["reference_executor"]["sent_count"] > 5:
                break
            time.sleep(.03)
        self.assertTrue(before["session"]["offline_engaged"], before)
        count = before["reference_executor"]["sent_count"]
        # No MCP polling or parent coordinator work for 1.5 seconds. Burn parent
        # GIL, like the general driver; the isolated runtime must keep updating.
        until = time.monotonic()+1.5
        while time.monotonic() < until:
            sum(n*n for n in range(30000))
        after = card.info()
        self.assertTrue(after["session"]["offline_engaged"], after)
        self.assertGreater(after["reference_executor"]["sent_count"], count+10)
        self.assertTrue(after["last_installed_result"]["installed_in_reference_executor"])
        self.assertFalse(after["output_active"])
        process = card.process
        card.stop()
        self.assertIsNotNone(process.poll())
        self.assertEqual(self.group_members(process.pid), [])
        self.assertEqual(card.info()["state"], "idle")

    def test_child_crash_fails_closed_and_requires_explicit_start(self):
        card = self.card()
        self.assertEqual(card.dispatch("start", {"input_topic": "/teleop/command"})["state"], "ready")
        process = card.process
        os.killpg(process.pid, signal.SIGKILL)
        process.wait(timeout=2)
        value = card.info()
        self.assertEqual(value["state"], "error")
        self.assertFalse(value["output_active"])
        self.assertIsNone(card.process)
        self.assertEqual(card.info()["state"], "error")

    def test_stop_interrupts_start_and_terminates_whole_group(self):
        card = self.card("slow")
        results = []
        thread = threading.Thread(target=lambda: results.append(card.dispatch(
            "start", {"input_topic": "/teleop/command"})))
        thread.start()
        deadline = time.monotonic()+3
        while card.process is None and time.monotonic() < deadline:
            time.sleep(.01)
        process = card.process
        self.assertIsNotNone(process)
        deadline = time.monotonic()+3
        while len(self.group_members(process.pid)) < 2 and time.monotonic() < deadline:
            time.sleep(.02)
        self.assertGreaterEqual(len(self.group_members(process.pid)), 2)
        started = time.monotonic()
        card.stop()
        thread.join(4)
        self.assertFalse(thread.is_alive())
        self.assertLess(time.monotonic()-started, 4.)
        self.assertIsNotNone(process.poll())
        self.assertIsNone(card.process)
        self.assertFalse(card.info()["output_active"])
        self.assertEqual(self.group_members(process.pid), [])

    def test_repeated_start_reuses_runtime_stop_is_idempotent(self):
        card = self.card()
        args = {"input_topic": "/teleop/command"}
        started = card.dispatch("start", args)
        self.assertEqual(started["state"], "ready")
        self.assertEqual(started["topic_in"], [
            {"port_id": "command", "format": "data/teleop-cmd", "topic": "/teleop/command"}])
        self.assertEqual(card.info()["topic_in"], [
            {"port_id": "command", "format": "data/teleop-cmd", "topic": "/teleop/command"}])
        pid = card.process.pid
        self.assertEqual(card.dispatch("start", args)["state"], "ready")
        self.assertEqual(card.process.pid, pid)
        card.stop()
        card.stop()
        self.assertIsNone(card.process)
        self.assertEqual(card.info()["topic_in"], [{"port_id": "command", "format": "data/teleop-cmd"}])


if __name__ == "__main__":
    unittest.main()
