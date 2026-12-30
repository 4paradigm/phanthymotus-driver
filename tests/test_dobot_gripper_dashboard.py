"""Exercise the pinned Dobot SDK against a loopback-only Dashboard, without hardware."""

import select
import socket
import threading
from contextlib import ExitStack

import pytest

from dobot.cra.control import DashboardConnection, RobotController
from dobot.cra.gripper import GripperPlugin
from test_dobot_joint_move import Feedback, set_mode


def _read(address, value):
    return f'GetHoldRegs(0,{address},1,"U16")', value


def _write(address, value):
    return f"SetSingleHoldReg(0,{address},{value})", ""


def _sample(position, code):
    return [_read(0x0200, 1), _read(0x0202, position), _read(0x0201, code), _read(0x0205, 0)]


PREPARE = [
    ('ModbusRTUCreate(1,115200,"N",8,1)', 0),
    *_sample(100, 1),
    _write(0x0101, 30), _read(0x0101, 30),
    _write(0x0104, 50), _read(0x0104, 50),
    *_sample(100, 1),
]
TARGET = [_write(0x0103, 500), _read(0x0103, 500)]
CLOSE = ("ModbusClose(0)", "")


def _run_action(monkeypatch, script, *, reject=None):
    monkeypatch.setenv("DOBOT_GRIPPER_MOTION_ENABLED", "1")
    feedback = Feedback()
    set_mode(feedback, 5)
    config = {"joint_move": {"connect_timeout_s": 1, "receive_timeout_s": 1},
              "gripper": {"motion_timeout_s": 3, "observation_s": 0.01}}
    connections, events = [], []
    done = threading.Event()

    def notify(*event):
        events.append(event)
        done.set()

    with socket.socket() as listener, ExitStack() as sockets:
        listener.bind(("127.0.0.1", 0))
        listener.listen()
        listener.settimeout(2)

        def factory(address, port):
            connections.append((address, port))
            # The SDK constructor validates supported ports. Redirect only the
            # actual TCP connection to the ephemeral loopback listener.
            link = DashboardConnection("127.0.0.1", 29999)
            link.port = listener.getsockname()[1]
            return link

        control = RobotController(feedback, config, connection_factory=factory)
        plugin = GripperPlugin(control, config, notify=notify)
        try:
            plugin.start()
            plugin.dispatch("config", {"station": 1, "force": 30, "speed": 50})
            running = plugin.dispatch("set_position", {"position": 500, "confirm_motion": True})
            ticket = running["action_id"]
            assert running["state"] == "running" and ticket.response_mark
            assert control.ownership.owner == "gripper"
            plugin.response_sent(str(ticket))
            assert not select.select([listener], [], [], 0.05)[0], "IO before MCP response"
            plugin.response_sent(ticket)
            peer = sockets.enter_context(listener.accept()[0])
            peer.settimeout(2)
            stream = sockets.enter_context(peer.makefile("rb"))
            for command, reply in script:
                assert stream.readline() == (command + "\n").encode("ascii")
                assert not done.is_set(), "completion before Dashboard cleanup"
                if reply is None:
                    # Lose the reply after receiving the command. Keep the
                    # read side open so a repeated write cannot go unnoticed.
                    peer.shutdown(socket.SHUT_WR)
                    break
                code = -1 if command == reject else 0
                peer.sendall(f"{code},{{{reply}}},{command};".encode("ascii"))
            assert done.wait(4), "missing completion"
        finally:
            plugin.stop()
            control.close()
        assert stream.read() == b"", "unexpected additional Dashboard command"
        assert connections == [("127.0.0.1", 29999)]
        assert not select.select([listener], [], [], 0)[0], "unexpected reconnect"

    assert control.ownership.owner is None
    [(action_id, status, result)] = events
    assert action_id == str(ticket)
    assert result["applied"] == {"force": 30, "speed": 50}
    assert result["target_position"] == 500
    return status, result


@pytest.mark.parametrize("terminal,status,state,position", [
    (1, "completed", "at_target_empty", 500),
    (2, "completed", "gripped", 350),
    (3, "error", "dropped", 350),
])
def test_gripper_action_over_dashboard(monkeypatch, terminal, status, state, position):
    # Contact can stop the fingers short of the target. A held object may
    # then drop while the controller is still observing the gripper.
    first_contact = 1 if terminal == 1 else 2
    script = [*PREPARE, *TARGET, *_sample(200, 0), *_sample(position, first_contact),
              *_sample(position, terminal), CLOSE]
    outcome, result = _run_action(monkeypatch, script)
    assert outcome == status
    assert result["position_write"] == "acknowledged"
    assert result["grip_state"] == state
    assert result["last_sample"]["grip_code"] == terminal
    assert result["last_sample"]["actual_position"] == position


def test_dashboard_rejection_closes_master_on_same_connection(monkeypatch):
    # A framed rejection leaves a usable session. Close it without replaying
    # the rejected position command or falling back to a different function.
    outcome, result = _run_action(monkeypatch, [*PREPARE, TARGET[0], CLOSE], reject=TARGET[0][0])
    assert outcome == "error"
    assert "ErrorID=-1" in result["reason"]
    assert result["grip_state"] == "unknown"


@pytest.mark.parametrize("lost_reply,write_state", [
    (0, "uncertain"),
    (1, "acknowledged"),
])
def test_dashboard_disconnect_never_replays_target_or_reuses_modbus_index(monkeypatch, lost_reply, write_state):
    # No ModbusClose(0) on a new connection, even if the write was acknowledged.
    script = [*PREPARE, *TARGET[:lost_reply], (TARGET[lost_reply][0], None)]
    outcome, result = _run_action(monkeypatch, script)
    assert outcome == "error"
    assert result["position_write"] == write_state
    assert result["grip_state"] == "unknown"
