"""Real card and LocoPlugin with synthetic SDK and DDS feedback."""
from pathlib import Path
from queue import Queue
import runpy
import threading
import time
from types import SimpleNamespace

import pytest


BUMI = Path(__file__).resolve().parents[1] / "noetix/bumi"
RUN = {"angle_deg": 10, "confirm": "10=3"}
RESET = {"angle_deg": 888, "confirm": "reset"}


class Rig:
    def __init__(self, mp):
        load = runpy.run_path(str(BUMI / "tests/test_loco_destination.py"))["_load_device"]
        device, _ = load(mp)
        device._ControlCmd = SimpleNamespace(PLAYTEACH="play", WALK="exit", DEFAULT="neutral")
        import waist_control
        import waist_check
        self.mode, self.frames = 2, []
        self.commands = []
        self.fail_on = None
        self.modify = lambda report: None
        self.events = Queue()
        self.loco = device.LocoPlugin({}, "test", None, self)
        self.card = waist_control.WaistControlPlugin({}, "test", None, self, loco=self.loco)
        self.card._notify = lambda *args: self.events.put(args)
        mp.setattr(waist_check, "capture", self.capture)

    def bind(self, slots="10=3", **kwargs):
        return self.card.dispatch("config", {"instance_id": "A", "teach_slots": slots, **kwargs})

    def get_mode(self):
        return self.mode

    def publish_cmd(self, x, y, z, cmd, index):
        self.commands.append((x, y, z, cmd, index))
        if self.fail_on == cmd:
            raise RuntimeError("uncertain write")
        if cmd == "play":
            self.mode = 23
        if cmd == "exit":
            self.mode = 2

    def capture(self, cancel):
        angle = 10 if self.mode == 23 else 0
        start = 100 * (1 + len(self.frames))
        report = dict(state="sampled", steady=True, workmodes=[self.mode], writer_id="a"*32,
                      first_stamp=start, last_stamp=start+99, message="sample",
                      standing_screen=dict(passed=self.mode == 2, last_arrival_ns=time.monotonic_ns()),
                      waist_range_deg=[angle-.01, angle+.01], last_waist_deg_right_positive=angle)
        self.modify(report)
        self.frames.append(report)
        return report

    def execute(self, action="run", args=RUN):
        queued = self.card.dispatch(action, args)
        assert queued["state"] == "queued", queued
        return self.ack(queued)

    def ack(self, queued):
        self.card.response_sent(queued["action_id"])
        aid, status, result, tool = self.events.get(timeout=3)
        assert aid == queued["action_id"] == result["action_id"]
        assert tool == "waist_control"
        if result["action"] == "check":
            assert status == "completed" and result["state"] == "sampled"
        else:
            assert status == result["state"]
        return result


@pytest.fixture
def rig(monkeypatch):
    return Rig(monkeypatch)


def test_default_canvas_with_controller_never_authorizes_motion(rig):
    schema = rig.card.get_tool()["inputSchema"]
    assert schema["x-action-params"]["check"]["params"] == ["angle_deg"]
    assert "未绑定示教" in schema["properties"]["angle_deg"]["description"]
    assert rig.execute("check", RUN)["delta_from_sample_deg"] == 10
    assert not rig.commands
    for name, args, target in [("run", RUN, 10), ("reset", RESET, 0)]:
        denied = rig.card.dispatch(name, args)
        assert denied["state"] == "error" and not denied["hardware_command"]
        assert denied["target_deg"] == target and not rig.commands
    for angle in [91, -91, False, float("nan"), 10**400]:
        assert "target_deg" not in rig.card.dispatch("run", {"angle_deg": angle})
    assert not rig.commands and not rig.loco.is_moving()


def test_zero_velocity_edges_and_exit(rig):
    assert rig.card.dispatch("run", RUN)["state"] == "error"
    assert rig.bind()["backend"] == "teach"
    assert rig.card.dispatch("reset", RESET)["state"] == "error"
    done = rig.execute()
    assert done["angle_verified"] and done["hardware_command"] and done["reset_required"]
    assert done["measured_deg"] == 10 and not done["feet_verified"]
    assert rig.loco.is_moving()
    assert rig.loco.dispatch("move", {"_tool_name": "loco", "vx": .2})["state"] == "error"
    assert rig.loco.dispatch("play_recording", {"_tool_name": "action_recording"})["state"] == "error"
    assert rig.card.dispatch("run", RUN)["state"] == "error"
    assert rig.card.dispatch("reset", RUN)["state"] == "error"
    rig.loco.publish_velocity(.1, 0, .2)
    rig.loco.publish_velocity(0, 0, 0)  # final brake must still reach the SDK
    returned = rig.execute("reset", RESET)
    assert returned["angle_verified"] and returned["measured_deg"] == 0
    assert not rig.loco.is_moving() and not returned["reset_required"]
    neutral = (0, 0, 0, "neutral", 0)
    assert rig.commands == [(0, 0, 0, "play", 3), neutral, neutral, (0, 0, 0, "exit", 0), neutral]


@pytest.mark.parametrize("value", [True, None, "0=7", "91=1", "2=65536", "10=1,10=2",
                                   "10=1,-10=1", "10=-4", "2=1,", "NaN=2"])
def test_invalid_binding_disarms(rig, value):
    assert rig.bind("10=3，-10.5=4")["state"] == "configured"
    assert rig.bind(value)["state"] == "error"
    assert rig.card.dispatch("run", RUN)["state"] == "error"
    assert not rig.commands and not rig.loco._waist_slots


def test_binding_conflicts_and_stale_confirmations(rig):
    assert rig.bind(simulation=True)["state"] == "error"
    rig.bind("10=4")
    for overrides in ({}, {"confirm": True}, {"confirm": "reset"}, {"angle_deg": 0},
                      {"confirm": "10=4", "angle_deg": True}, {"confirm": "10=4", "recording_id": 4},
                      {"confirm": "10=4", "instance_id": "B"}, {"confirm": "10=4", "_trace_id": "a"}):
        assert rig.card.dispatch("run", {**RUN, **overrides})["state"] == "error"
    rig.mode = 11
    args = {"_tool_name": "action_recording", "recording_id": 4}
    assert "绑定" in rig.loco.dispatch("finish_and_save_recording", args)["error"]
    assert not rig.frames and not rig.commands
    rig.bind("")
    assert not rig.loco._waist_slots


@pytest.mark.parametrize("bad", [{"steady": False}, {"workmodes": [23]}, {"state": "attention"},
                                 {"waist_range_deg": [0, 2.01]}, {"writer_id": ""},
                                 {"standing_screen": {"last_arrival_ns": 1, "passed": True}}])
def test_refuse_before_write(rig, bad):
    rig.bind()
    rig.modify = lambda report: report.update(bad)
    result = rig.execute()
    assert result["state"] == "error" and not result["hardware_command"]
    assert not rig.loco.is_moving() and not rig.commands


@pytest.mark.parametrize("bad", [{"writer_id": "b"*32}, {"first_stamp": 199},
                                 {"waist_range_deg": [7.999, 10]}, {"workmodes": [2]},
                                 {"steady": False}])
def test_unverified_pose_holds_interlock_until_rechecked(rig, bad):
    rig.bind()
    rig.modify = lambda report: report.update(bad) if rig.mode == 23 else None
    result = rig.execute()
    assert result["state"] == "error" and not result["angle_verified"]
    assert rig.loco.is_moving() and result["hardware_command"]
    rig.modify = lambda report: None
    assert rig.execute("reset", RESET)["angle_verified"]
    assert not rig.loco.is_moving()


def test_removal_before_ack_cannot_arm_next_instance(rig):
    rig.bind()
    queued = rig.card.dispatch("run", RUN)
    rig.card.response_sent("wrong")
    rig.card.dispatch("stop", {"instance_id": "A"})
    assert rig.ack(queued)["state"] == "cancelled"
    rig.card.dispatch("start", {"instance_id": "B"})
    assert rig.card.dispatch("run", RUN)["state"] == "error"
    assert not rig.frames and not rig.commands and not rig.loco._waist_slots


def test_stop_while_controller_reading_mode(rig):
    rig.bind()
    blocked, unblock = threading.Event(), threading.Event()
    reads = []

    def mode():
        reads.append(None)
        if len(reads) == 2:
            blocked.set()
            assert unblock.wait(2)
        return rig.mode

    rig.get_mode = mode
    queued = rig.card.dispatch("run", RUN)
    rig.card.response_sent(queued["action_id"])
    assert blocked.wait(2)
    rig.card.dispatch("stop", {})
    unblock.set()
    assert rig.events.get(timeout=2)[1] == "cancelled"
    assert not rig.commands and not rig.loco.is_moving()


def test_stale_after_slow_mode_read(rig):
    rig.bind()

    def stale():
        rig.frames[-1]["standing_screen"]["last_arrival_ns"] = 1
        return rig.mode

    rig.get_mode = stale
    assert rig.execute()["state"] == "error"
    assert not rig.commands and not rig.loco.is_moving()


def test_chassis_busy_cannot_be_preempted(rig):
    rig.bind()
    rig.loco._body_action = "other"
    assert rig.execute()["state"] == "error" and rig.loco._body_action == "other"
    rig.loco._body_action = None
    rig.loco.attach_servo(SimpleNamespace(is_active=lambda: True))
    assert rig.execute()["state"] == "error"
    assert not rig.commands and not rig.loco.is_moving()


def test_uncertain_playback_never_interrupts_another_task(rig):
    rig.bind()
    rig.fail_on = "neutral"
    assert rig.execute()["reset_required"]
    assert rig.execute("reset", RESET)["state"] == "error"
    assert rig.loco.is_moving() and len(rig.commands) == 2
    rig.card.dispatch("stop", {"instance_id": "A"})
    rig.mode = 2  # independently returned to center
    result = rig.execute("reset", RESET)
    assert result["angle_verified"] and not result["hardware_command"]
    assert not rig.loco.is_moving() and not rig.loco._waist_slots
    assert rig.card.dispatch("run", RUN)["state"] == "error"


def test_small_angle_requires_actual_return_after_exit(rig):
    rig.bind("1=3")
    rig.modify = lambda report: report.update(waist_range_deg=[1, 1],
                                              last_waist_deg_right_positive=1) if rig.frames else None
    assert rig.execute("run", {"angle_deg": 1, "confirm": "1=3"})["angle_verified"]
    for _ in range(2):
        result = rig.execute("reset", RESET)
        assert not result["angle_verified"] and rig.loco.is_moving()
    rig.modify = lambda report: None
    assert rig.execute("reset", RESET)["angle_verified"]
    assert not rig.loco.is_moving()
