"""PGIA safety, lifecycle and completion contracts, with a scripted RTU slave."""

import io
import json
import threading
from unittest.mock import Mock

import pytest

from common.vendor_runtime import DriverBundle, marked_strings
from dobot.cra.device import DobotSensors
from dobot.cra.gripper import GripperPlugin
from test_dobot_joint_move import setup_control
from dobot.cra.pgia import PGIAError


CONFIG = {"station": 1}
MOVE = {"position": 500, "confirm_motion": True}


class Slave:
    def __init__(self):
        self.before = {0x0200: 1, 0x0202: 950, 0x0201: 1, 0x0205: 0}
        self.after = [(0, 800), (2, 610)]
        self.registers = {}
        self.reads, self.writes = [], []
        self.opens = self.closes = 0
        self.fail_open = False
        self.fail_write = self.mismatch = None
        self.on_read = None

    def open(self):
        self.opens += 1
        if self.fail_open:
            raise PGIAError("controller unavailable")

    def close(self):
        self.closes += 1

    def read(self, address):
        self.reads.append(address)
        if self.on_read:
            self.on_read(address)
        if address in self.registers:
            return self.registers[address] + int(self.mismatch == address)
        if address == 0x0200 and 0x0103 in self.registers:
            if isinstance(self.after[0], Exception):
                raise self.after[0]
            self.before[0x0201], self.before[0x0202] = self.after[0]
            if len(self.after) > 1:
                self.after.pop(0)
        return self.before[address]

    def write(self, address, value):
        self.writes.append((address, value))
        if self.fail_write == address:
            raise PGIAError("missing acknowledgement")
        self.registers[address] = value


@pytest.fixture
def rig(monkeypatch):
    monkeypatch.setenv("DOBOT_GRIPPER_MOTION_ENABLED", "1")
    slave, events = Slave(), []
    driver = GripperPlugin(setup_control()[2], {"gripper": {"motion_timeout_s": .15, "observation_s": .01}},
                           transport=Mock(return_value=slave), notify=lambda *event: events.append(event))
    driver.poll_interval = .002
    driver.response_timeout = .2
    driver.start()
    driver.dispatch("config", CONFIG)
    yield driver, slave, events
    driver.stop()
    assert driver.ownership.owner is None
    assert slave.opens == slave.closes


def run(rig, target=500, *, release=True):
    driver, slave, events = rig
    bundle = DriverBundle([driver])
    result = bundle.dispatch("gripper", {"action": "set_position", "position": target,
                                         "confirm_motion": True, "_trace_id": "offline"})
    assert result["state"] == "running"
    [ticket] = marked_strings(result)
    worker = driver._active["thread"]
    if release:
        bundle.action_response_sent(ticket)
    worker.join(2)
    assert not worker.is_alive()
    assert not driver._jobs and driver.ownership.owner is None
    [(action_id, status, outcome)] = events
    assert action_id == str(ticket) and type(action_id) is str
    assert driver.last_completion["callback"] == "accepted"
    assert not marked_strings(driver.last_completion)
    return status, outcome


@pytest.mark.parametrize("invalid", [None, "", True, False, "1", 1.0, .5, -1, 1001])
def test_position_is_required_integer(rig, invalid):
    driver, slave, _ = rig
    with pytest.raises(ValueError):
        driver.dispatch("set_position", {**MOVE, "position": invalid})
    assert not slave.opens


@pytest.mark.parametrize("args", [{}, {"position": 0}, {"confirm_motion": True},
                                  *[{**MOVE, "confirm_motion": v} for v in (False, 1, "true", None)],
                                  *[{**MOVE, k: v} for k, v in (("force", 30), ("speed", 40), ("path", "x"))]])
def test_only_explicit_confirmed_main_fields(rig, args):
    driver, slave, _ = rig
    with pytest.raises(ValueError):
        driver.dispatch("set_position", args)
    assert not slave.opens


@pytest.mark.parametrize("key,invalid", [
    ("speed", [0, 101, True, 1.2, "10"]), ("force", [19, 101, False, 50.5, "20"]),
    ("station", [0, 248, True, 1.5]), ("baud", [1, 115200.0, "115200"]),
    ("format", ["8N2", None]), ("transport", ["tcp"]),
    ("path", ["/dev/dobot-gripper", ""]), ("feedback_port", [29999, True]),
    ("controller_ip", ["invalid", "127.0.0.1:29999"]),
])
def test_configuration_rejected_without_io_or_reusing_last_device(rig, key, invalid):
    driver, slave, _ = rig
    for value in invalid:
        with pytest.raises(ValueError):
            driver.dispatch("config", {**CONFIG, key: value})
        with pytest.raises(RuntimeError, match="configure"):
            driver.dispatch("set_position", MOVE)
    assert not slave.opens


@pytest.mark.parametrize("target,speed,force", [(0, 1, 20), (1000, 100, 100)])
def test_inclusive_limits_and_verified_settings(rig, target, speed, force):
    driver, slave, _ = rig
    driver.dispatch("config", {"station": 247, "baud": 9600, "format": "8E1",
                               "force": force, "speed": speed, "instance_id": "a"})
    driver.dispatch("start", {"instance_id": "a"})
    assert not slave.opens
    slave.after = [(1, target)]
    status, result = run(rig, target)
    driver._transport.assert_called_once_with(driver.control, 247, 9600, "8E1")
    assert (status, result["grip_state"]) == ("completed", "at_target_empty")
    assert result["applied"] == {"force": force, "speed": speed}
    assert slave.writes == [(0x0101, force), (0x0104, speed), (0x0103, target)]


def test_clear_gear_and_stop_do_not_restore_settings(rig):
    driver, slave, _ = rig
    driver.dispatch("config", {**CONFIG, "speed": 30, "force": 60})
    driver.dispatch("config", {**CONFIG, "speed": ""})
    status, result = run(rig)
    assert (status, result["grip_state"]) == ("completed", "gripped")
    assert result["last_sample"]["actual_position"] == 610 and result["applied"] == {}
    assert slave.writes == [(0x0103, 500)]
    driver.dispatch("stop", {})
    with pytest.raises(RuntimeError, match="configure"):
        driver.dispatch("set_position", MOVE)


def test_opt_in_and_tls_required_before_motion(monkeypatch):
    slave = Slave()
    monkeypatch.delenv("DOBOT_GRIPPER_MOTION_ENABLED", raising=False)
    monkeypatch.delenv("AGENT_CORE_CA_CERT", raising=False)
    monkeypatch.delenv("AGENT_CORE_URL", raising=False)
    for expected in ("disabled", "AGENT_CORE_CA_CERT", "HTTPS"):
        driver = GripperPlugin(setup_control()[2], {}, transport=Mock(return_value=slave))
        driver.dispatch("config", CONFIG)
        with pytest.raises(RuntimeError, match=expected):
            driver.dispatch("set_position", MOVE)
        assert not slave.opens and driver.ownership.owner is None
        monkeypatch.setenv("DOBOT_GRIPPER_MOTION_ENABLED", "1")
        if expected == "AGENT_CORE_CA_CERT":
            monkeypatch.setenv("AGENT_CORE_URL", "http://localhost")
    assert driver.dispatch("info", {})["feedback"]["actual_position"] == 950
    assert not slave.writes


@pytest.mark.parametrize("address,value", [(0x0200, 0), (0x0200, 2), (0x0205, 17),
                                           (0x0201, 0), (0x0201, 3), (0x0201, 9), (0x0202, 1001)])
def test_preflight_fails_before_any_write(rig, address, value):
    driver, slave, _ = rig
    driver.dispatch("config", {**CONFIG, "speed": 30, "force": 60})
    slave.before[address] = value
    status, result = run(rig)
    assert status == "error" and not slave.writes
    assert result["position_write"] == "not_sent"
    assert result["last_sample"]["alarm"] == slave.before[0x0205]
    assert result["grip_state"] == ("dropped" if address == 0x0201 and value == 3 else "unknown")


@pytest.mark.parametrize("failure", ["unavailable", "stale", "silent", "gate"])
def test_no_flow_on_missing_evidence(rig, failure):
    driver, slave, _ = rig
    if failure == "unavailable":
        slave.fail_open = True
    elif failure == "stale":
        driver.stale_after = 0
    elif failure == "silent":
        slave.on_read = Mock(side_effect=PGIAError("link lost"))
    else:
        driver.response_timeout = .01
    status, result = run(rig, release=failure != "gate")
    assert status == "error" and result["grip_state"] == "unknown"
    assert not slave.writes
    if failure == "gate":
        assert not slave.opens


@pytest.mark.parametrize("fault", ["fail_write", "mismatch"])
@pytest.mark.parametrize("address", [0x0101, 0x0104, 0x0103])
def test_unverified_writes_never_repeated_or_followed_by_more_writes(rig, fault, address):
    driver, slave, _ = rig
    driver.dispatch("config", {**CONFIG, "force": 25, "speed": 10})
    setattr(slave, fault, address)
    status, result = run(rig)
    assert status == "error"
    writes = [(0x0101, 25), (0x0104, 10), (0x0103, 500)]
    index = [a for a, _ in writes].index(address)
    assert slave.writes == writes[:index + 1]
    assert result["applied"] == dict([("force", 25), ("speed", 10)][:index])
    if index < 2:
        assert result["unverified_setting"] == ("force", "speed")[index]
        assert result["position_write"] == "not_sent"
    else:
        assert result["position_write"] == ("uncertain" if fault == "fail_write" else "acknowledged")


@pytest.mark.parametrize("before,after", [((2, 610), [(2, 610)]), ((1, 500), [(1, 500)]),
                                          ((1, 900), [(0, 700), (1, 650)]), ((1, 900), [(0, 600)]),
                                          ((1, 900), [(2, 605), PGIAError("disconnected")])])
def test_old_inconsistent_or_incomplete_feedback_never_proves_success(rig, before, after):
    driver, slave, _ = rig
    slave.before[0x0201], slave.before[0x0202] = before
    slave.after = after
    driver.timeout = .04
    status, result = run(rig)
    assert status == "error" and result["grip_state"] == "unknown"
    assert slave.writes == [(0x0103, 500)]


def test_read_only_info_is_live_and_history_separate(rig):
    driver, slave, _ = rig
    run(rig)
    assert "已夹住" in driver.dispatch("info", {})["description"]
    slave.after = [(3, 583)]
    info = driver.dispatch("info", {})
    assert info["feedback"]["grip_state"] == "dropped" and "物体掉落" in info["description"]
    assert info["last_completion"]["result"]["grip_state"] == "gripped"
    slave.fail_open = True
    info = driver.dispatch("info", {})
    assert info["feedback"] == {"grip_state": "unknown"} and info["error"]
    assert "已夹住" not in info["description"]
    assert slave.writes == [(0x0103, 500)]


@pytest.mark.parametrize("owner", ["joint_move", "teach"])
def test_arm_busy_is_not_preempted(rig, owner):
    driver, slave, _ = rig
    token = driver.ownership.acquire(owner)
    try:
        with pytest.raises(RuntimeError, match=owner):
            driver.dispatch("set_position", MOVE)
        info = driver.dispatch("info", {})
        assert owner in info["error"] and info["feedback"]["grip_state"] == "unknown"
        driver.dispatch("stop", {})
        assert driver.ownership.owner == owner and not slave.opens
    finally:
        driver.ownership.release(token)


def test_no_duplicate_job_reconfiguration_or_cross_card_stop(rig):
    driver, slave, events = rig
    sensors = DobotSensors({}, client=driver.control.feedback, controller=driver.control)
    sensors.completion._notify = Mock()
    sensors.teach._notify = Mock()
    ticket = driver.dispatch("set_position", MOVE)["action_id"]
    assert driver.dispatch("config", CONFIG)["state"] == "configured"
    with pytest.raises(ValueError, match="busy"):
        driver.dispatch("config", {**CONFIG, "speed": 5})
    with pytest.raises(RuntimeError, match="busy"):
        driver.dispatch("set_position", MOVE)
    for card in ("joint_move", "teach"):
        with pytest.raises(RuntimeError, match="occupied"):
            sensors.dispatch("stop_motion", {"_tool_name": card, "confirm_move": True})
        with pytest.raises(RuntimeError, match="active arm"):
            sensors.dispatch("stop", {"_tool_name": card})
    with pytest.raises(RuntimeError, match="active arm"):
        sensors.dispatch("config", {"_tool_name": "joints", "controller_ip": "127.0.0.2"})
    info = driver.dispatch("info", {})
    assert info["state"] == "running" and not marked_strings(info)
    assert not slave.opens and not events
    assert driver.dispatch("stop", {})["state"] == "stopping"
    worker = driver._active["thread"]
    driver.response_sent(ticket)
    worker.join(1)
    assert events[0][1] == "cancelled" and not slave.opens


@pytest.mark.parametrize("when,terminal", [("setting", 2), ("monitor", 2), ("monitor", 3)])
def test_stop_blocks_future_writes_and_fault_wins_over_cancel(rig, when, terminal):
    driver, slave, events = rig
    driver.dispatch("config", {**CONFIG, "force": 35})
    entered, release = threading.Event(), threading.Event()

    def pause(address):
        if address == (0x0101 if when == "setting" else 0x0103):
            entered.set()
            release.wait(1)

    slave.on_read = pause
    slave.after = [(0, 770), (2, 640), (terminal, 640)]
    ticket = driver.dispatch("set_position", MOVE)["action_id"]
    worker = driver._active["thread"]
    driver.response_sent(ticket)
    try:
        assert entered.wait(1)
        assert driver.dispatch("stop", {}) == {"state": "stopping", "physical_stop_confirmed": False}
        assert driver.ownership.owner == "gripper"
        assert driver.dispatch("info", {})["state"] == "stopping"
        assert slave.opens == 1
    finally:
        release.set()
        worker.join(2)
    [(_, status, result)] = events
    assert result["physical_stop_confirmed"] is False
    assert slave.writes == [(0x0101, 35)] + ([(0x0103, 500)] if when == "monitor" else [])
    if terminal == 3:
        assert status == "error" and result["grip_state"] == "dropped"
        assert driver.dispatch("info", {})["state"] == "error"
    else:
        assert status == "cancelled"


def test_failed_acp_ack_retries_delivery_only(rig, monkeypatch):
    driver, slave, _ = rig
    driver._notify = None
    monkeypatch.setenv("AGENT_CORE_URL", "https://localhost:15678")
    context = object()
    driver._callback_context = lambda: context
    posts = []

    def post(request, **kwargs):
        assert request.full_url == "https://localhost:15678/api/acp/complete"
        assert kwargs["context"] is context and kwargs["timeout"] > 0
        posts.append(json.loads(request.data))
        return io.BytesIO(b'{"ok":true,"action_id":"different"}')

    monkeypatch.setattr("dobot.cra.completion.urlopen", post)
    ticket = driver.dispatch("set_position", MOVE)["action_id"]
    worker = driver._active["thread"]
    driver.response_sent(ticket)
    worker.join(2)
    assert len(posts) == 3
    assert all(p["tool"] == "gripper" and p["action_id"] == ticket and p["status"] == "completed" for p in posts)
    assert driver.last_completion["callback"] == "failed"
    assert slave.writes == [(0x0103, 500)]


def test_worker_start_failure_releases_only_its_lease(rig, monkeypatch):
    driver, slave, _ = rig
    monkeypatch.setattr(threading.Thread, "start", Mock(side_effect=RuntimeError("thread unavailable")))
    with pytest.raises(RuntimeError, match="thread unavailable"):
        driver.dispatch("set_position", MOVE)
    assert not slave.opens and driver.ownership.owner is None and not driver._jobs


def test_mcp_handler_releases_worker_and_returns_matching_action_id(rig):
    from common.vendor_runtime import make_handler

    driver, slave, events = rig
    bundle = DriverBundle([driver])
    handler = make_handler(lambda: bundle, "dobot-cra", "dobot-cra-driver")
    payload = json.dumps({"jsonrpc": "2.0", "id": 1, "method": "tools/call",
                          "params": {"name": "gripper", "arguments": {
                              "action": "set_position", **MOVE, "_trace_id": "test",
                          }}}).encode()
    request, response = Mock(), io.BytesIO()
    headers = f"POST /mcp HTTP/1.0\r\nContent-Type: application/json\r\nContent-Length: {len(payload)}\r\n\r\n"
    request.makefile.return_value = io.BytesIO(headers.encode() + payload)
    request.sendall.side_effect = response.write
    finished = threading.Event()
    driver._notify = lambda *event: (events.append(event), finished.set())
    handler(request, ("127.0.0.1", 0), None)
    body = json.loads(response.getvalue().split(b"\r\n\r\n", 1)[1])
    running = json.loads(body["result"]["content"][0]["text"])
    assert finished.wait(1)
    [(ticket, status, result)] = events
    assert running == {"state": "running", "action_id": ticket}
    assert status == "completed" and result["grip_state"] == "gripped"
    assert slave.writes == [(0x0103, 500)]


def test_alarm_after_settings_prevents_position_trigger(rig):
    driver, slave, _ = rig
    driver.dispatch("config", {**CONFIG, "force": 42})

    def alarm_on_readback(address):
        if address == 0x0101:
            slave.before[0x0205] = 0x0410

    slave.on_read = alarm_on_readback
    status, result = run(rig)
    assert status == "error" and result["last_sample"]["alarm"] == 0x0410
    assert result["applied"] == {"force": 42} and slave.writes == [(0x0101, 42)]


def test_drop_code_is_not_hidden_by_invalid_position(rig):
    _, slave, _ = rig
    slave.after = [(2, 610), (3, 65535)]
    status, result = run(rig)
    assert status == "error" and result["grip_state"] == "dropped"
    assert result["last_sample"]["actual_position"] is None


def test_interrupt_hook_preserves_config_and_shutdown_prevents_new_work(rig):
    driver, slave, _ = rig
    hook = driver.get_tools()[0]["inputSchema"]["x-hooks"]["on_interrupt_motion"]
    driver.dispatch(hook["action"], hook["params"])
    assert driver.dispatch("info", {})["configured"]
    driver.stop()
    with pytest.raises(RuntimeError, match="shutting down"):
        driver.dispatch("set_position", MOVE)
    assert not slave.writes


@pytest.mark.parametrize("address,port", [("127.0.0.2", 30004), ("127.0.0.1", 30005)])
def test_other_card_endpoint_change_invalidates_saved_gripper(rig, address, port):
    driver, slave, _ = rig
    old = driver._cfg["endpoint"]
    driver.control.reconfigure(address, port)
    assert driver.dispatch("start", {}) == {"state": "unconfigured"}
    assert not driver.dispatch("info", {})["configured"]
    with pytest.raises(RuntimeError, match="configure"):
        driver.dispatch("set_position", MOVE)
    with pytest.raises(RuntimeError, match="changed"):
        driver.control.reserve_gripper(old)
    assert not slave.opens
    driver.dispatch("config", {"station": 2})
    assert driver.dispatch("info", {})["configured"]


def test_uncertain_target_requires_fresh_terminal_feedback_from_same_device(rig):
    driver, slave, _ = rig
    slave.fail_write = 0x0103
    status, result = run(rig)
    assert status == "error" and result["verification_required"]
    driver.dispatch("stop", {})
    for wrong in ({"station": 2}, {"station": 1, "controller_ip": "127.0.0.2"}):
        driver.dispatch("config", wrong)
        assert "verify" in driver.dispatch("info", {})["error"]
    assert slave.opens == 1
    driver.dispatch("config", {"station": 1, "controller_ip": "127.0.0.1"})
    for code in (0, 3, 9):
        slave.before[0x0201] = code
        assert driver.dispatch("info", {})["state"] == "error"
        with pytest.raises(RuntimeError, match="verify"):
            driver.dispatch("set_position", MOVE)
        for owner in ("joint_move", "teach"):
            with pytest.raises(RuntimeError, match="verify"):
                driver.ownership.acquire(owner)
            lease = driver.ownership.acquire(owner, stopping=True)
            driver.ownership.release(lease)
    slave.before[0x0201] = 2
    assert driver.dispatch("info", {})["state"] == "idle"
    for owner in ("joint_move", "teach", "gripper"):
        driver.ownership.release(driver.ownership.acquire(owner))
    assert slave.writes == [(0x0103, 500)]


def test_slow_master_close_invalidates_info(rig, monkeypatch):
    driver, slave, _ = rig
    now = [1.0]
    monkeypatch.setattr("dobot.cra.gripper.time.monotonic", lambda: now[0])
    close = slave.close

    def delayed_close():
        close()
        now[0] += driver.stale_after

    slave.close = delayed_close
    info = driver.dispatch("info", {})
    assert "stale" in info["error"] and info["feedback"] == {"grip_state": "unknown"}


def test_blocked_local_interlock_does_not_claim_a_target_was_transmitted(rig):
    from dobot.cra.pgia import PGIAWriteBlocked
    driver, slave, _ = rig
    slave.write = Mock(side_effect=PGIAWriteBlocked("not stationary"))
    status, result = run(rig)
    assert status == "error" and result["position_write"] == "not_sent"
    assert "verification_required" not in result
    driver.ownership.release(driver.ownership.acquire("teach"))
