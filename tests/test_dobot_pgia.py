"""Controller RS485 transport, real V4 SDK formatting against a fake Dashboard."""

import pytest

from dobot.cra.gripper import GripperPlugin
from dobot.cra.pgia import PGIA, PGIAError
from test_dobot_joint_move import set_mode, setup_control


def response(command, value="", code=0):
    return f"{code},{{{value}}},{command};"


@pytest.fixture
def cabinet():
    feedback, dashboard, control, calls = setup_control()
    set_mode(feedback, 5)
    dashboard.values = {"ModbusRTUCreate": 0, "GetHoldRegs": 1}
    dashboard.reject = None

    def serve(command):
        dashboard.commands.append(command)
        if dashboard.failure:
            raise dashboard.failure
        if dashboard.reply is not None:
            return dashboard.reply
        name = command.split("(")[0]
        return response(command, dashboard.values.get(name, ""), -1 if name == dashboard.reject else 0)

    dashboard.send_receive_text = serve
    yield feedback, dashboard, control, calls
    control.close()


@pytest.fixture
def master(cabinet):
    control = cabinet[2]
    lease = control.ownership.acquire("gripper")
    link = PGIA(control, 1, 115200, "8N1")
    try:
        yield link
    finally:
        link.close()
        control.ownership.release(lease)


@pytest.mark.parametrize("index,station,baud,parity", [(0, 1, 115200, "N"), (4, 247, 9600, "E"), (2, 7, 57600, "O")])
def test_explicit_port_settings_and_one_controller_socket(cabinet, master, index, station, baud, parity):
    _, dashboard, control, calls = cabinet
    dashboard.values.update(ModbusRTUCreate=index, GetHoldRegs=65535)
    link = PGIA(control, station, baud, f"8{parity}1")
    with pytest.raises(PGIAError, match="closed"):
        link.read(0x0201)
    assert not calls
    for _ in range(2):
        link.open()
        link.open()
        assert link.read(0x0201) == 65535
        link.write(0x0103, 0)
        link.close()
        link.close()
    assert calls == [("127.0.0.1", 29999)]
    assert dashboard.commands == [
        f'ModbusRTUCreate({station},{baud},"{parity}",8,1)',
        f'GetHoldRegs({index},513,1,"U16")',
        f"SetSingleHoldReg({index},259,0)", f"ModbusClose({index})",
    ] * 2
    assert control.snapshot()["dashboard_connected"] and not dashboard.closed


@pytest.mark.parametrize("station,baud,framing", [
    (0, 115200, "8N1"), (True, 115200, "8N1"), (248, 115200, "8N1"),
    (1, 115200.0, "8N1"), (1, 1234, "8N1"), (1, 115200, "8N2"),
])
def test_reject_broadcast_or_unsupported_settings(cabinet, station, baud, framing):
    with pytest.raises(PGIAError):
        PGIA(cabinet[2], station, baud, framing)
    assert not cabinet[3]


def test_register_allowlist_and_limits(cabinet, master):
    master.open()
    for address in (0x0100, 0x0102, 0x0200, 0x0205, 0x0301, 0xFFFF, 259.0, True):
        with pytest.raises(PGIAError):
            master.write(address, 30)
    with pytest.raises(PGIAError):
        master.read(0x0203)
    for address, low, high in ((0x0101, 20, 100), (0x0103, 0, 1000), (0x0104, 1, 100)):
        for value in (low - 1, high + 1, True, False, 30.0, '30', None):
            with pytest.raises(PGIAError):
                master.write(address, value)
        for value in (low, high):
            master.write(address, value)
    assert len(cabinet[1].commands) == 7


@pytest.mark.parametrize("index", ["", "0,1", "-1", "5", "0.5", "true", "0x01"])
def test_unusable_index_is_never_used_or_guessed(cabinet, master, index):
    dashboard = cabinet[1]
    dashboard.values["ModbusRTUCreate"] = index
    with pytest.raises(PGIAError, match="index"):
        master.open()
    with pytest.raises(PGIAError, match="closed"):
        master.write(0x0103, 0)
    master.close()
    assert dashboard.commands == ['ModbusRTUCreate(1,115200,"N",8,1)']
    assert dashboard.closed


@pytest.mark.parametrize("value", ["", "-1", "65536", "1,2", "NaN", "true", "1.0", "1 2"])
def test_single_unsigned_word_only(cabinet, master, value):
    dashboard = cabinet[1]
    dashboard.values["GetHoldRegs"] = value
    master.open()
    with pytest.raises(PGIAError, match="U16"):
        master.read(0x0201)
    master.close()
    assert dashboard.commands[-1] == "ModbusClose(0)"


@pytest.mark.parametrize("reply", [
    '0,{2},GetHoldRegs(0,514,1,"U16");', '0,{2},GetHoldRegs(1,513,1,"U16");',
    '0,{2},GetHoldRegs(0,513,2,"U16");', '0,{2},GetHoldRegs(0,513,1,"U32");',
    '0,{2},GetInRegs(0,513,1,"U16");', '0,{2},GetHoldRegs(0,513,1,"U16")',
    '0,{2},GetHoldRegs(0,513,1,"U16");0,{2},GetHoldRegs(0,513,1,"U16");',
    'Not Tcp Mode', 'malformed',
])
def test_mismatched_or_unframed_response_invalidates_socket_and_index(cabinet, master, reply):
    dashboard = cabinet[1]
    master.open()
    dashboard.reply = reply
    with pytest.raises(PGIAError, match="GetHoldRegs"):
        master.read(0x0201)
    with pytest.raises(PGIAError, match="closed"):
        master.write(0x0103, 1)
    master.close()
    assert dashboard.closed and len(dashboard.commands) == 2


@pytest.mark.parametrize("failure", ["rejected", "wrong_value", "payload", "timeout"])
def test_uncertain_write_never_falls_back_or_retries(cabinet, master, failure):
    dashboard = cabinet[1]
    master.open()
    if failure == "rejected":
        dashboard.reject = "SetSingleHoldReg"
    elif failure == "wrong_value":
        dashboard.reply = response("SetSingleHoldReg(0,259,2)")
    elif failure == "payload":
        dashboard.values["SetSingleHoldReg"] = "1"
    else:
        dashboard.failure = TimeoutError("private device address")
    with pytest.raises(PGIAError) as error:
        master.write(0x0103, 1)
    assert "private" not in str(error.value)
    master.close()
    assert [cmd for cmd in dashboard.commands if cmd.startswith("Set")] == ["SetSingleHoldReg(0,259,1)"]


@pytest.mark.parametrize("name", ["ModbusRTUCreate", "GetHoldRegs", "ModbusClose"])
def test_controller_errors_are_reported_and_lease_released(cabinet, name, monkeypatch):
    monkeypatch.setenv("DOBOT_GRIPPER_READ_ENABLED", "1")
    _, dashboard, control, _ = cabinet
    dashboard.reject = name
    plugin = GripperPlugin(control, {})
    plugin.dispatch("config", {"station": 1})
    info = plugin.dispatch("info", {})
    assert name in info["error"] and "ErrorID=-1" in info["error"]
    assert info["feedback"] == {"grip_state": "unknown"}
    assert control.ownership.owner is None
    assert dashboard.commands.count("ModbusClose(0)") == (0 if name == "ModbusRTUCreate" else 1)
    if name == "ModbusClose":
        assert dashboard.closed and "release unknown" in info["error"]


def test_no_gripper_lease_no_commands(cabinet):
    _, _, control, calls = cabinet
    with pytest.raises(PGIAError):
        PGIA(control, 1, 115200, "8N1").open()
    assert not calls


def test_no_reconnect_with_a_stale_index(cabinet, master):
    _, dashboard, control, calls = cabinet
    master.open()
    control.close()
    with pytest.raises(PGIAError):
        master.read(0x0200)
    master.close()
    assert len(calls) == len(dashboard.commands) == 1


@pytest.mark.parametrize("field,value", [
    ("connected", False), ("stale", True), ("data", None), ("robot_type_code", 114),
    ("controller_ip", "127.0.0.2"),
])
def test_require_correct_fresh_cr3a_feedback_before_creating_master(cabinet, master, field, value):
    feedback, dashboard, _, calls = cabinet
    feedback.sample[field] = value
    with pytest.raises(PGIAError, match="fresh CR3A"):
        master.open()
    assert not calls and not dashboard.commands


@pytest.mark.parametrize("field,value", [
    ("robot_mode", 9), ("robot_mode", 3), ("error_status", True), ("collision_state", True),
    ("running_status", True), ("drag_status", True), ("pause_cmd_flag", True),
    ("arm_approach_state", True), ("brake_released", [True] * 6),
])
def test_interlocks_rechecked_before_each_write(cabinet, master, field, value):
    feedback, dashboard, _, _ = cabinet
    master.open()
    master.write(0x0101, 40)
    feedback.sample["data"][field] = value
    with pytest.raises(PGIAError, match="stationary"):
        master.write(0x0103, 10)
    master.close()
    assert dashboard.commands == ['ModbusRTUCreate(1,115200,"N",8,1)', 'SetSingleHoldReg(0,257,40)',
                                  'ModbusClose(0)']


def test_info_only_uses_cabinet_after_configuration_and_never_writes(cabinet, monkeypatch):
    feedback, dashboard, control, calls = cabinet
    monkeypatch.delenv("DOBOT_GRIPPER_MOTION_ENABLED", raising=False)
    monkeypatch.delenv("DOBOT_GRIPPER_READ_ENABLED", raising=False)
    disabled = GripperPlugin(control, {})
    disabled.dispatch("config", {"station": 2})
    info = disabled.dispatch("info", {})
    assert info["configured"] and not info["read_enabled"] and not calls
    monkeypatch.setenv("DOBOT_GRIPPER_READ_ENABLED", "1")
    plugin = GripperPlugin(control, {})
    plugin.start()
    plugin.get_tools()
    assert not plugin.dispatch("info", {})["configured"]
    plugin.dispatch("config", {"controller_ip": feedback.address, "feedback_port": feedback.port,
                               "station": 2, "speed": 40})
    plugin.dispatch("start", {})
    assert not calls
    info = plugin.dispatch("info", {})
    assert info["configured"] and info["transport"] == "controller_rs485"
    assert info["read_enabled"] and not info["motion_enabled"]
    with pytest.raises(RuntimeError, match="disabled"):
        plugin.dispatch("set_position", {"position": 200, "confirm_motion": True})
    assert info["feedback"]["actual_position"] == 1
    assert control.ownership.owner is None
    assert dashboard.commands == ['ModbusRTUCreate(2,115200,"N",8,1)',
                                  *[f'GetHoldRegs(0,{addr},1,"U16")' for addr in (512, 514, 513, 517)],
                                  "ModbusClose(0)"]
    plugin.dispatch("stop", {})
    assert not plugin.dispatch("info", {})["configured"]
    assert len(dashboard.commands) == 6


def test_alarm_after_position_write_blocks_terminal_confirmation(cabinet, master):
    feedback, dashboard, _, _ = cabinet
    master.open()
    master.write(0x0103, 10)
    feedback.sample["data"]["error_status"] = True
    with pytest.raises(PGIAError, match="stationary"):
        master.read(0x0201)
    master.close()
    assert dashboard.commands[-1] == "ModbusClose(0)"


def test_dashboard_deadline_includes_all_fragments(monkeypatch):
    from unittest.mock import Mock
    from dobot.cra.control import DashboardConnection
    link = DashboardConnection("127.0.0.1", 29999)
    link.set_timeout(1, 1)
    link._connected = True
    link._socket = Mock()
    link._socket.recv.side_effect = [b"0,", b"{}", b",ModbusClose(0);"]
    clock = iter([0.0, 0.1, 0.8, 1.1])
    monkeypatch.setattr("dobot.cra.control.time.monotonic", lambda: next(clock))
    with pytest.raises(TimeoutError, match="deadline"):
        link.send_receive_text("ModbusClose(0)")
    assert link._socket.recv.call_count == 2
    link._socket.settimeout.assert_called_with(pytest.approx(0.2))
