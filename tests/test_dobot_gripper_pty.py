"""Offline gripper action through real pyserial and a local RTU simulator."""
import os
import select
import struct
import threading
import time

import pytest

if os.name != "posix" or not hasattr(os, "openpty"):
    pytest.skip("requires POSIX pseudo-terminals", allow_module_level=True)
pytest.importorskip("serial")

from dobot.cra.gripper import GripperPlugin
from dobot.cra.ownership import ArmOwnership
from dobot.cra.pgia import PGIA, _crc


@pytest.fixture
def serial_pair():
    master, slave = os.openpty()
    try:
        yield master, os.ttyname(slave)
    finally:
        os.close(slave)
        os.close(master)


def _request(master, deadline):
    frame = b""
    while len(frame) < 8:
        remaining = max(0, deadline - time.monotonic())
        assert select.select([master], [], [], remaining)[0], "timed out waiting for RTU request"
        chunk = os.read(master, 8 - len(frame))
        assert chunk, "unexpected PTY closure"
        frame += chunk
    return frame


def _simulate(master, terminal, deadline):
    # Validate the entire stream, including readbacks before advancing.
    feedback = [(3, address, 1) for address in (0x0200, 0x0202, 0x0201, 0x0205)]
    force_speed = [(6, 0x0101, 30), (3, 0x0101, 1), (6, 0x0104, 50), (3, 0x0104, 1)]
    target = [(6, 0x0103, 500), (3, 0x0103, 1)]
    registers = {0x0200: 1, 0x0202: 100, 0x0201: 1, 0x0205: 0}
    # A grip can stop short of the target and be lost during observation.
    samples = iter([(200, 0), (500, 1), (500, 1)] if terminal == 1
                   else [(200, 0), (350, 2), (350, terminal)])
    for fn, address, value in feedback + force_speed + feedback + target + feedback * 3:
        packet = _request(master, deadline)
        expected = struct.pack(">BBHH", 1, fn, address, value)
        assert packet == expected + _crc(expected)
        if fn == 6:
            registers[address] = value
            reply = packet
        else:
            if address == 0x0200 and 0x0103 in registers:
                registers[0x0202], registers[0x0201] = next(samples)
            data = struct.pack(">BBBH", 1, 3, 2, registers[address])
            reply = data + _crc(data)
        assert os.write(master, reply) == len(reply)


@pytest.mark.parametrize("terminal,status,state,position", [
    (1, "completed", "at_target_empty", 500),
    (2, "completed", "gripped", 350),
    (3, "error", "dropped", 350),
])
def test_gripper_action_over_pty(serial_pair, monkeypatch, terminal, status, state, position):
    master, slave_path = serial_pair
    opened, done = threading.Event(), threading.Event()
    events = []

    def local_transport(path, station, baud, framing, timeout):
        # Replace only the stable device alias. Never open a hardware path.
        opened.set()
        assert path == "/dev/dobot-gripper"
        return PGIA(slave_path, station, baud, framing, timeout)

    def notify(*event):
        events.append(event)
        done.set()

    monkeypatch.setenv("DOBOT_GRIPPER_MOTION_ENABLED", "1")
    ownership = ArmOwnership()
    config = {"gripper": {"motion_timeout_s": 3, "serial_timeout_s": 0.5, "observation_s": 0.01}}
    plugin = GripperPlugin(ownership, config, transport=local_transport, notify=notify)
    try:
        plugin.start()
        plugin.dispatch("config", {"path": "/dev/dobot-gripper", "force": 30, "speed": 50})
        running = plugin.dispatch("set_position", {"position": 500, "confirm_motion": True})
        ticket = running["action_id"]
        assert running["state"] == "running" and ticket.response_mark
        assert ownership.owner == "gripper"
        plugin.response_sent(str(ticket))
        assert not opened.wait(0.05), "only the original response ticket can start IO"
        plugin.response_sent(ticket)
        deadline = time.monotonic() + 4
        _simulate(master, terminal, deadline)
        assert done.wait(max(0, deadline - time.monotonic())), "missing completion"
    finally:
        plugin.stop()

    assert not select.select([master], [], [], 0)[0], "unexpected additional RTU request"
    assert ownership.owner is None
    [(action_id, outcome, result)] = events
    assert (action_id, outcome) == (str(ticket), status)
    assert result["applied"] == {"force": 30, "speed": 50}
    assert result["target_position"] == 500
    assert result["position_write"] == "acknowledged"
    assert result["grip_state"] == state
    assert result["last_sample"]["grip_code"] == terminal
    assert result["last_sample"]["actual_position"] == position
