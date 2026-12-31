"""Offline contract & safety tests for RobotEra Q5 ``loco_servo``.

Covers the Q5 differential wheeled twist descriptor, ControlSink safety chain,
zero-priority bounded inbox, Q5 readiness gating, live config safety rules,
Domain 42 bridge contract, and bidirectional arbitration with ``base_drive``.

Run:
    PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest tests/test_q5_loco_servo.py -q
"""

from __future__ import annotations

import json
import math
import sys
import threading
import time
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]
Q5_DIR = ROOT / "robotera" / "q5_bundle"
for p in (str(ROOT), str(Q5_DIR)):
    if p not in sys.path:
        sys.path.insert(0, p)

import base_command  # noqa: E402
import base_drive  # noqa: E402
import loco_servo  # noqa: E402
import q5_media_bridge  # noqa: E402
from common.control import parse_descriptor  # noqa: E402
from common.odom import AXES as ODOM_AXES  # noqa: E402


class FakeSubprocDriver:
    """In-memory replacement for BaseTransport's CycloneDDS subprocess."""

    def __init__(self, *, ready: bool = True, stop_ok: bool = True, move_ok: bool = True):
        self.ready = ready
        self.stop_ok = stop_ok
        self.move_ok = move_ok
        self.starts = 0
        self.moves: list[tuple[float, float, float]] = []
        self.stops = 0

    def start(self) -> bool:
        self.starts += 1
        return self.ready

    def move(self, linear_x: float, angular_z: float, duration_s: float) -> bool:
        if not self.ready or not self.move_ok:
            return False
        self.moves.append((linear_x, angular_z, duration_s))
        return True

    def stop(self) -> bool:
        if not self.ready or not self.stop_ok:
            return False
        self.stops += 1
        return True

    def get_status(self) -> dict:
        return {
            "subproc_alive": self.ready,
            "subproc_pid": 12345 if self.ready else None,
            "publisher_ready": self.ready,
        }


class FakeQ5Client:
    """In-memory Q5SdkClient + Domain 42 velocity bridge facade."""

    def __init__(
        self,
        *,
        lifecycle: str = "active",
        lifecycle_age_s: float = 0.2,
        fsm_state: int = 4,
        fsm_fresh: bool = True,
        joint_fresh: bool = True,
        with_bridge: bool = True,
    ):
        self.lifecycle = lifecycle
        self.lifecycle_age_s = lifecycle_age_s
        self.fsm_state = fsm_state
        self.fsm_fresh = fsm_fresh
        self.joint_fresh = joint_fresh
        self._lock = threading.Lock()
        self._vel_queue: list[tuple[int, str]] = []
        self.subscribed: list[tuple[str, int]] = []
        self.cleared = 0
        if with_bridge:
            self.configure_velocity_input = self._configure_velocity_input
            self.clear_velocity_input = self._clear_velocity_input
            self.pop_velocity_commands = self._pop_velocity_commands

    def get_lifecycle_state(self, *, max_age_s: float | None = None) -> str:
        if max_age_s is not None and self.lifecycle_age_s > max_age_s:
            return "unknown"
        return self.lifecycle

    def sensor_snapshot(self, name: str) -> dict:
        if name != "robot_status":
            return {}
        return {
            "available": True,
            "fresh": self.fsm_fresh,
            "state": self.fsm_state,
        }

    def snapshot(self) -> dict:
        return {"fresh": self.joint_fresh}

    def _configure_velocity_input(self, topic: str, generation: int = 0) -> None:
        with self._lock:
            self._vel_queue.clear()
            self.subscribed.append((topic, generation))

    def _clear_velocity_input(self) -> None:
        with self._lock:
            self._vel_queue.clear()
            self.cleared += 1

    def _pop_velocity_commands(self) -> list:
        with self._lock:
            items = list(self._vel_queue)
            self._vel_queue.clear()
            return items

    def push_velocity(self, payload: dict | str, generation: int | None = None) -> None:
        raw = payload if isinstance(payload, str) else json.dumps(payload)
        with self._lock:
            gen = generation if generation is not None else (self.subscribed[-1][1] if self.subscribed else 0)
            self._vel_queue.append((gen, raw))


def _twist_msg(
    values,
    *,
    seq: int = 1,
    stamp_ms: int = 1_700_000_000_000,
    obs_stamp_ms: int | None = None,
    ttl_ms: int = 200,
    source: str = "actucore/navi",
    priority: int = 50,
) -> dict:
    return {
        "schema": "motus.control/1",
        "seq": seq,
        "stamp_ms": stamp_ms,
        "obs_stamp_ms": stamp_ms if obs_stamp_ms is None else obs_stamp_ms,
        "ttl_ms": ttl_ms,
        "source": source,
        "priority": priority,
        "mode": "twist",
        "dof": 6,
        "values": list(values),
    }


def _wait_until(predicate, timeout_s: float = 1.0) -> bool:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(0.01)
    return predicate()


def _make_card(
    *,
    client: FakeQ5Client | None = None,
    driver: FakeSubprocDriver | None = None,
    mono_ms: list[int] | None = None,
    wall_ms: list[int] | None = None,
    **cfg,
):
    client = client or FakeQ5Client()
    driver = driver or FakeSubprocDriver()
    router = base_command.create_base_router(None, driver=driver)
    mono = mono_ms if mono_ms is not None else [10_000]
    wall = wall_ms if wall_ms is not None else [1_700_000_000_000]
    card = loco_servo.Plugin(
        cfg,
        "q5",
        executor=None,
        client=client,
        router=router,
        clock=lambda: mono[0],
        wall_clock=lambda: wall[0],
    )
    return card, client, driver, router, mono, wall


# ── Descriptor & schema contracts ────────────────────────────────────────────

def test_descriptor_matches_q5_differential_wheeled_contract():
    raw = loco_servo.build_descriptor()
    parsed = parse_descriptor(raw)
    assert parsed.mode == "twist"
    assert parsed.dof == 6
    assert parsed.joint_names == ODOM_AXES
    assert parsed.zero_immediate is True
    assert parsed.force_torque is None
    assert "max_velocity" not in raw["limits"]
    # Differential base: vy, vz, wx, wy are strictly pinned to [0, 0].
    for idx in (1, 2, 3, 4):
        assert raw["limits"]["lower"][idx] == 0.0
        assert raw["limits"]["upper"][idx] == 0.0
    assert raw["limits"]["upper"][0] == pytest.approx(0.15)
    assert raw["limits"]["upper"][5] == pytest.approx(math.radians(45.0))
    assert raw["footprint"]["source"] == "vendor-spec"
    assert raw["footprint"]["half_width"] == pytest.approx(0.260)
    assert raw["footprint"]["half_length"] == pytest.approx(0.291)
    assert raw["footprint"]["front"] == pytest.approx(0.291)
    assert raw["footprint"]["rear"] == pytest.approx(0.291)
    assert raw["footprint"]["turn_radius_m"] == pytest.approx(0.30)
    assert raw["footprint"]["height"] == pytest.approx(1.65)
    assert raw["rate"]["watchdog_ms"] == 500
    assert raw["rate"]["max_obs_age_ms"] == 600


def test_footprint_turn_radius_validation_and_optional_omission():
    raw_box = loco_servo.build_descriptor(footprint_turn_radius_m=None)
    assert "turn_radius_m" not in raw_box["footprint"]
    assert raw_box["footprint"]["half_length"] == pytest.approx(0.291)

    with pytest.raises(ValueError, match="footprint_turn_radius_m"):
        loco_servo.build_descriptor(
            footprint_half_width=0.260,
            footprint_half_length=0.291,
            footprint_turn_radius_m=0.28,
        )

    card, *_ = _make_card(
        footprint_half_width=0.265,
        footprint_half_length=0.295,
        footprint_turn_radius_m=0.34,
    )
    fp = card.dispatch("info", {})["control_interface"]["footprint"]
    assert fp["half_width"] == pytest.approx(0.265)
    assert fp["half_length"] == pytest.approx(0.295)
    assert fp["turn_radius_m"] == pytest.approx(0.34)


def test_tool_schema_follows_r1_llm_and_hook_contract():
    card, *_ = _make_card()
    tool = card.get_tool()
    assert tool["name"] == "loco_servo"
    assert tool["type"] == "actuator"
    assert tool["multiInstance"] is False
    schema = tool["inputSchema"]
    # Expose pause/resume in the canvas action box while keeping start/stop/config
    # lifecycle- and configSchema-driven.
    assert set(schema["x-action-params"]) == {"pause", "resume"}
    assert schema["properties"]["action"]["enum"] == ["start", "stop", "pause", "resume", "info"]
    assert set(schema["properties"]) == {"action", "input_topic"}
    assert schema["x-resource"] == "base"
    assert schema["x-is-dangerous"] is True
    assert schema["x-hooks"] == {
        "on_interrupt_motion": {"action": "pause", "params": {"reason": "interrupt"}},
        "on_interrupt_all": {"action": "pause", "params": {"reason": "interrupt"}},
    }
    assert tool["topic_in"][0]["format"] == "control/velocity"
    assert set(tool["configSchema"]["properties"]) == {
        "dry_run", "rotate_only", "speed_preset", "require_fsm_ready"
    }
    assert tool["configSchema"]["properties"]["dry_run"]["default"] is True


def test_bundle_start_is_strictly_inert():
    card, client, driver, *_ = _make_card(dry_run=False)
    card.start()
    info = card.dispatch("info", {})
    assert info["state"] == "idle"
    assert client.subscribed == []
    assert driver.starts == 0
    assert driver.moves == []


# ── Inbox zero-priority & generation isolation ───────────────────────────────

def test_inbox_prioritizes_zero_and_drops_stale_generations():
    inbox = loco_servo._LatestControlInbox()
    inbox.activate(generation=2, active=True)
    assert inbox.put(json.dumps(_twist_msg([0.1, 0, 0, 0, 0, 0])), generation=1) is False
    assert inbox.put(json.dumps(_twist_msg([0.1, 0, 0, 0, 0, 0], seq=1)), generation=2) is True
    assert inbox.put(json.dumps(_twist_msg([0.2, 0, 0, 0, 0, 0], seq=2)), generation=2) is True
    assert inbox.put(json.dumps(_twist_msg([0.0, 0, 0, 0, 0, 0], seq=3)), generation=2) is True
    raw = inbox.take()
    assert json.loads(raw)["values"] == [0.0, 0, 0, 0, 0, 0]
    assert inbox.take() is None
    assert inbox.info()["coalesced"] == 2


# ── ControlSink safety chain, dry_run, rotate_only, watchdog ─────────────────

def test_dry_run_default_validates_without_touching_hardware():
    card, client, driver, _, mono, wall = _make_card(dry_run=True)
    try:
        res = card.dispatch("start", {"input_topic": "/actucore/navi/cmd"})
        assert res["state"] == "running"
        assert res["control_interface"]["dry_run"] is True

        client.push_velocity(_twist_msg([0.02, 0, 0, 0, 0, 0.1], seq=1, stamp_ms=wall[0]))
        assert _wait_until(lambda: card.dispatch("info", {})["applied"] == 1)
        assert driver.moves == []
        assert driver.stops == 0
    finally:
        card.dispatch("stop", {})


def test_dry_run_works_on_bench_even_when_q5_fsm_not_ready():
    """Dry run must not require physical robot readiness (matches configSchema)."""
    client = FakeQ5Client(lifecycle="inactive", fsm_state=2, joint_fresh=False)
    card, _, driver, _, mono, wall = _make_card(client=client, dry_run=True, require_fsm_ready=True)
    try:
        assert card.dispatch("start", {"input_topic": "/actucore/navi/cmd"})["state"] == "running"
        client.push_velocity(_twist_msg([0.02, 0, 0, 0, 0, 0.1], seq=1, stamp_ms=wall[0]))
        assert _wait_until(lambda: card.dispatch("info", {})["applied"] == 1)
        info = card.dispatch("info", {})
        assert info["refused"] == 0
        assert driver.moves == []
    finally:
        card.dispatch("stop", {})


def test_live_motion_rejects_lateral_vy_and_sends_bounded_lease():
    card, client, driver, _, mono, wall = _make_card(dry_run=False)
    try:
        res = card.dispatch("start", {"input_topic": "/actucore/navi/cmd"})
        assert res["state"] == "running"

        # Non-zero vy must be loudly rejected on Q5's differential base.
        client.push_velocity(_twist_msg([0.02, 0.05, 0, 0, 0, 0], seq=1, stamp_ms=wall[0]))
        assert _wait_until(lambda: (card.dispatch("info", {})["last"] or {}).get("verdict") == "rejected")
        assert driver.moves == []

        # Valid differential command reaches transport with bounded lease_s.
        client.push_velocity(_twist_msg([0.03, 0, 0, 0, 0, -0.12], seq=2, stamp_ms=wall[0]))
        assert _wait_until(lambda: len(driver.moves) == 1)
        vx, wz, lease = driver.moves[0]
        assert vx == pytest.approx(0.03)
        assert wz == pytest.approx(-0.12)
        assert lease == pytest.approx(loco_servo.DEFAULT_COMMAND_LEASE_S)
        assert lease != -1.0

        # Explicit zero bypasses acceleration ramp and issues stop burst immediately.
        mono[0] += 100
        wall[0] += 100
        client.push_velocity(_twist_msg([0, 0, 0, 0, 0, 0], seq=3, stamp_ms=wall[0]))
        assert _wait_until(lambda: driver.stops >= 1)
    finally:
        card.dispatch("stop", {})


def test_rotate_only_zeros_vx_and_preserves_wz():
    card, client, driver, _, mono, wall = _make_card(dry_run=False, rotate_only=True)
    try:
        res = card.dispatch("start", {"input_topic": "/actucore/navi/cmd"})
        assert res["control_interface"]["rotate_only"] is True
        client.push_velocity(_twist_msg([0.03, 0, 0, 0, 0, 0.14], seq=1, stamp_ms=wall[0]))
        assert _wait_until(lambda: len(driver.moves) == 1)
        assert driver.moves[0][0] == 0.0
        assert driver.moves[0][1] == pytest.approx(0.14)
        assert card.dispatch("info", {})["suppressed_translations"] == 1

        # Turning off rotate_only mid-run ramps vx smoothly from 0 instead of jumping.
        assert card.dispatch("config", {"rotate_only": False})["ok"] is True
        mono[0] += 100
        wall[0] += 100
        client.push_velocity(_twist_msg([0.15, 0, 0, 0, 0, 0.14], seq=2, stamp_ms=wall[0]))
        assert _wait_until(lambda: len(driver.moves) == 2)
        assert driver.moves[1][0] == pytest.approx(0.03)
    finally:
        card.dispatch("stop", {})


def test_aged_valid_observation_ramps_smoothly_without_micro_holds():
    """Regression test for Q5 #010 stutter with ~450 ms Orin perception latency on slow preset."""
    card, client, driver, _, mono, wall = _make_card(dry_run=False, speed_preset="slow")
    try:
        card.dispatch("start", {"input_topic": "/actucore/navi/cmd"})
        for seq in range(1, 11):
            client.push_velocity(
                _twist_msg(
                    [0.15, 0, 0, 0, 0, 0.12],
                    seq=seq,
                    stamp_ms=wall[0],
                    obs_stamp_ms=wall[0] - 450,
                    ttl_ms=300,
                )
            )
            assert _wait_until(lambda n=seq: len(driver.moves) == n)
            mono[0] += 100
            wall[0] += 100
        info = card.dispatch("info", {})
        assert info["holds"] == 0
        assert driver.stops == 0
        # 5 ticks * 0.03 m/s per tick reaches the 0.15 m/s slow ceiling smoothly and holds steady.
        assert driver.moves[-1][0] == pytest.approx(0.15)
        assert driver.moves[-1][1] == pytest.approx(0.12)
    finally:
        card.dispatch("stop", {})


def test_watchdog_stops_chassis_and_stale_frames_are_dropped():
    card, client, driver, _, mono, wall = _make_card(dry_run=False)
    try:
        card.dispatch("start", {"input_topic": "/actucore/navi/cmd"})

        # Stale observation (> MAX_OBS_AGE_MS) must be dropped.
        client.push_velocity(
            _twist_msg([0.02, 0, 0, 0, 0, 0], seq=1, stamp_ms=wall[0], obs_stamp_ms=wall[0] - 800)
        )
        assert _wait_until(lambda: (card.dispatch("info", {})["last"] or {}).get("verdict") == "dropped")
        assert driver.moves == []

        # Valid command starts motion; advancing monotonic clock triggers watchdog hold.
        client.push_velocity(_twist_msg([0.02, 0, 0, 0, 0, 0], seq=2, stamp_ms=wall[0]))
        assert _wait_until(lambda: len(driver.moves) == 1)
        stops_before = driver.stops
        mono[0] += loco_servo.WATCHDOG_MS + 50
        wall[0] += loco_servo.WATCHDOG_MS + 50
        assert _wait_until(lambda: driver.stops > stops_before)
    finally:
        card.dispatch("stop", {})


# ── Q5 readiness gate ────────────────────────────────────────────────────────

def test_readiness_gate_checked_per_command_not_at_start():
    client = FakeQ5Client(fsm_state=2)  # IDLE (not READY/ACTIVE)
    card, _, driver, _, mono, wall = _make_card(client=client, dry_run=False)
    try:
        # Canvas start succeeds even while Q5 is still in IDLE.
        res = card.dispatch("start", {"input_topic": "/actucore/navi/cmd"})
        assert res["state"] == "running"

        client.push_velocity(_twist_msg([0.02, 0, 0, 0, 0, 0], seq=1, stamp_ms=wall[0]))
        assert _wait_until(lambda: card.dispatch("info", {})["refused"] >= 1)
        assert driver.moves == []
        assert "READY/ACTIVE" in card.dispatch("info", {})["readiness_problem"]

        # Once Q5 enters ACTIVE(4), commands flow immediately.
        client.fsm_state = 4
        mono[0] += 100
        wall[0] += 100
        client.push_velocity(_twist_msg([0.02, 0, 0, 0, 0, 0], seq=2, stamp_ms=wall[0]))
        assert _wait_until(lambda: len(driver.moves) == 1)

        # If /xbot_state drops to E_STOP(7) mid-stream, wheels brake immediately.
        stops_before = driver.stops
        client.fsm_state = 7
        mono[0] += 100
        wall[0] += 100
        client.push_velocity(_twist_msg([0.02, 0, 0, 0, 0, 0], seq=3, stamp_ms=wall[0]))
        assert _wait_until(lambda: driver.stops > stops_before)
    finally:
        card.dispatch("stop", {})


# ── Hot config safety rules ──────────────────────────────────────────────────

def test_config_disabling_dry_run_pauses_instead_of_moving_silently():
    card, client, driver, _, mono, wall = _make_card(dry_run=True)
    try:
        card.dispatch("start", {"input_topic": "/actucore/navi/cmd"})
        cfg_res = card.dispatch("config", {"dry_run": False})
        assert cfg_res["ok"] is True
        assert cfg_res["state"] == "paused"
        assert cfg_res["dry_run"] is False

        # Frames arriving while paused do not move the robot.
        client.push_velocity(_twist_msg([0.02, 0, 0, 0, 0, 0], seq=1, stamp_ms=wall[0]))
        time.sleep(0.06)
        assert driver.moves == []

        # Explicit resume allows only frames stamped at/after resume time.
        wall[0] += 500
        mono[0] += 500
        assert card.dispatch("resume", {})["state"] == "running"
        client.push_velocity(_twist_msg([0.02, 0, 0, 0, 0, 0], seq=2, stamp_ms=wall[0] - 100))
        assert _wait_until(lambda: (card.dispatch("info", {})["last"] or {}).get("verdict") == "rejected")
        assert "predates" in card.dispatch("info", {})["last"]["reason"]
        assert driver.moves == []

        client.push_velocity(_twist_msg([0.02, 0, 0, 0, 0, 0], seq=3, stamp_ms=wall[0]))
        assert _wait_until(lambda: len(driver.moves) == 1)

        # Flipping dry_run back to True brakes immediately.
        stops_before = driver.stops
        assert card.dispatch("config", {"dry_run": True})["ok"] is True
        assert driver.stops > stops_before
    finally:
        card.dispatch("stop", {})


def test_pause_does_not_stall_behind_blocking_subproc_move():
    """Subprocess publish I/O runs outside self._lock so pause/interrupt never stalls."""
    entered = threading.Event()
    release = threading.Event()

    class BlockingDriver(FakeSubprocDriver):
        def move(self, linear_x: float, angular_z: float, duration_s: float) -> bool:
            entered.set()
            release.wait(timeout=2.0)
            return super().move(linear_x, angular_z, duration_s)

    driver = BlockingDriver()
    card, client, _, _, mono, wall = _make_card(dry_run=False, driver=driver)
    try:
        assert card.dispatch("start", {"input_topic": "/actucore/navi/cmd"})["state"] == "running"
        client.push_velocity(_twist_msg([0.03, 0, 0, 0, 0, 0], seq=1, stamp_ms=wall[0]))
        assert entered.wait(timeout=1.0)

        # While the worker thread is blocked inside driver.move(), pause must
        # acquire self._lock and return immediately rather than stalling.
        t0 = time.monotonic()
        paused = card.dispatch("pause", {})
        elapsed = time.monotonic() - t0
        assert paused["state"] == "paused"
        assert elapsed < 0.25
        stops_before_release = driver.stops

        # Once the blocked move finishes, loco_servo must issue a follow-up stop
        # so the late move cannot leave the chassis coasting while paused.
        release.set()
        assert _wait_until(lambda: driver.stops > stops_before_release)
        assert card.dispatch("info", {})["state"] == "paused"
    finally:
        release.set()
        card.dispatch("stop", {})


def test_stale_lifecycle_refuses_physical_output_and_brakes():
    """Cached lifecycle='active' older than LIFECYCLE_MAX_AGE_S must fail closed."""
    card, client, driver, _, mono, wall = _make_card(dry_run=False)
    try:
        card.dispatch("start", {"input_topic": "/actucore/navi/cmd"})
        client.push_velocity(_twist_msg([0.03, 0, 0, 0, 0, 0], seq=1, stamp_ms=wall[0]))
        assert _wait_until(lambda: len(driver.moves) == 1)

        # Simulate /motion_manager/get_state going silent past LIFECYCLE_MAX_AGE_S.
        client.lifecycle_age_s = loco_servo.LIFECYCLE_MAX_AGE_S + 1.0
        stops_before = driver.stops
        mono[0] += 100
        wall[0] += 100
        client.push_velocity(_twist_msg([0.06, 0, 0, 0, 0, 0], seq=2, stamp_ms=wall[0]))
        assert _wait_until(lambda: card.dispatch("info", {})["refused"] >= 1)
        assert driver.stops > stops_before
        assert "lifecycle=unknown" in card.dispatch("info", {})["readiness_problem"]
    finally:
        card.dispatch("stop", {})


def test_speed_preset_updates_descriptor_and_caps_velocity():
    card, client, driver, _, mono, wall = _make_card(dry_run=False, speed_preset="slow")
    assert card.dispatch("info", {})["vx_limit"] == pytest.approx(0.15)
    assert card.dispatch("info", {})["control_interface"]["rate"]["max_obs_age_ms"] == 600

    normal = card.dispatch("config", {"speed_preset": "normal"})
    assert normal["ok"] is True
    assert normal["control_interface"]["limits"]["upper"][0] == pytest.approx(0.30)
    assert normal["control_interface"]["rate"]["max_obs_age_ms"] == 400
    assert normal["control_interface"]["rate"]["watchdog_ms"] == 400
    assert "400ms" in card.get_tool()["description"]
    assert card.dispatch("info", {})["command_lease_s"] == pytest.approx(0.50)

    fast = card.dispatch("config", {"speed_preset": "fast"})
    assert fast["ok"] is True
    assert fast["control_interface"]["limits"]["upper"][0] == pytest.approx(0.50)
    assert fast["control_interface"]["rate"]["max_obs_age_ms"] == 250
    assert fast["control_interface"]["rate"]["watchdog_ms"] == 250
    assert "250ms" in card.get_tool()["description"]
    assert card.dispatch("info", {})["command_lease_s"] == pytest.approx(0.35)

    # Pin both the normal-path stale-travel bound v * (obs + watchdog) and the
    # process-crash backstop v * command_lease_s <= MAX_STALE_TRAVEL_M.
    for preset, vx in loco_servo.SPEED_PRESETS.items():
        obs_ms = loco_servo.PRESET_MAX_OBS_AGE_MS[preset]
        wd_ms = loco_servo.PRESET_WATCHDOG_MS[preset]
        lease_s = loco_servo.PRESET_COMMAND_LEASE_S[preset]
        assert lease_s > wd_ms / 1000.0
        assert vx * (obs_ms + wd_ms) / 1000.0 <= loco_servo.MAX_STALE_TRAVEL_M + 1e-9
        assert vx * lease_s <= loco_servo.MAX_STALE_TRAVEL_M + 1e-9

    # At fast (max_obs_age_ms=250), a 450 ms old observation must be dropped.
    try:
        card.dispatch("start", {"input_topic": "/actucore/navi/cmd"})
        client.push_velocity(
            _twist_msg([0.03, 0, 0, 0, 0, 0], seq=1, stamp_ms=wall[0], obs_stamp_ms=wall[0] - 450)
        )
        assert _wait_until(lambda: (card.dispatch("info", {})["last"] or {}).get("verdict") == "dropped")
        assert driver.moves == []
    finally:
        card.dispatch("stop", {})

    bad = card.dispatch("config", {"speed_preset": "turbo"})
    assert bad["ok"] is False


# ── Arbitration with base_drive ──────────────────────────────────────────────

def test_base_drive_preempts_loco_servo_and_blocks_restart_while_moving():
    card, client, driver, router, mono, wall = _make_card(dry_run=False)
    drive = base_drive.Plugin({}, "q5", executor=None, client=client, router=router)
    assert drive._router is router
    try:
        card.dispatch("start", {"input_topic": "/actucore/navi/cmd"})
        client.push_velocity(_twist_msg([0.03, 0, 0, 0, 0, 0], seq=1, stamp_ms=wall[0]))
        assert _wait_until(lambda: len(driver.moves) == 1)

        # Explicit base_drive move preempts and pauses loco_servo directly
        # without queueing a redundant stop burst ahead of the new move.
        stops_before = driver.stops
        res = drive.dispatch("forward", {"speed_mps": 0.2, "duration_s": 2.0})
        assert res["ok"] is True
        assert card.dispatch("info", {})["state"] == "paused"
        assert driver.stops == stops_before
        assert driver.moves[-1] == pytest.approx((0.2, 0.0, 2.0))

        # loco_servo refuses to resume while base_drive is moving.
        denied = card.dispatch("resume", {})
        assert denied["state"] == "error"

        # Canceling base_drive stops the chassis and frees it for loco_servo again.
        drive.dispatch("cancel", {})
        assert driver.stops > stops_before
        assert drive.is_moving() is False
        assert card.dispatch("resume", {})["state"] == "running"
    finally:
        drive.dispatch("cancel", {})
        card.dispatch("stop", {})


def test_auto_resume_after_idle_base_drive_and_blocks_unfinished_navi_stream():
    """After base_drive finishes, idle navi resumes immediately; unfinished navi stays blocked."""
    card, client, driver, router, mono, wall = _make_card(dry_run=False)
    drive = base_drive.Plugin({}, "q5", executor=None, client=client, router=router)
    try:
        assert card.dispatch("start", {"input_topic": "/actucore/navi/cmd"})["state"] == "running"

        # 1. Idle navi -> base_drive runs and finishes -> next fresh navi command
        # auto-resumes immediately (no manual resume action needed).
        assert drive.dispatch("forward", {"speed_mps": 0.2, "duration_s": 2.0})["ok"] is True
        assert card.dispatch("info", {})["state"] == "paused"
        assert card.dispatch("info", {})["auto_resume_armed"] is True
        drive.dispatch("cancel", {})
        assert drive.is_moving() is False
        moves_after_cancel = len(driver.moves)

        mono[0] += 50
        wall[0] += 50
        client.push_velocity(_twist_msg([0.03, 0, 0, 0, 0, 0], seq=1, stamp_ms=wall[0]))
        assert _wait_until(lambda: len(driver.moves) == moves_after_cancel + 1)
        assert card.dispatch("info", {})["state"] == "running"

        # 2. Active unfinished navi -> base_drive truncates it and takes control.
        assert drive.dispatch("backward", {"speed_mps": 0.2, "duration_s": 2.0})["ok"] is True
        assert card.dispatch("info", {})["state"] == "paused"
        # Old navi keeps streaming at 10 Hz while base_drive is active.
        for seq in (2, 3):
            mono[0] += 100
            wall[0] += 100
            client.push_velocity(_twist_msg([0.03, 0, 0, 0, 0, 0], seq=seq, stamp_ms=wall[0]))
            card.poll_once()
        drive.dispatch("cancel", {})
        moves_after_second = len(driver.moves)

        # Continuing 10 Hz frames (< AUTO_RESUME_QUIET_S) must NEVER snap back.
        for seq in range(4, 16):
            mono[0] += 100
            wall[0] += 100
            client.push_velocity(_twist_msg([0.03, 0, 0, 0, 0, 0], seq=seq, stamp_ms=wall[0]))
            card.poll_once()
        assert card.dispatch("info", {})["state"] == "paused"
        assert len(driver.moves) == moves_after_second

        # 3. Once the old stream is silent >= AUTO_RESUME_QUIET_S, a brand-new
        # navi command auto-resumes loco_servo cleanly.
        quiet_ms = int(loco_servo.AUTO_RESUME_QUIET_S * 1000) + 100
        mono[0] += quiet_ms
        wall[0] += quiet_ms
        client.push_velocity(_twist_msg([0.03, 0, 0, 0, 0, 0], seq=1, stamp_ms=wall[0]))
        assert _wait_until(lambda: len(driver.moves) == moves_after_second + 1)
        assert card.dispatch("info", {})["state"] == "running"
    finally:
        drive.dispatch("cancel", {})
        card.dispatch("stop", {})


def test_interrupt_pause_auto_resumes_after_quiet_while_manual_pause_and_live_switch_stay_locked():
    """Interrupt hook pause recovers after quiet window; manual pause & live dry_run switch lock until resume."""
    card, client, driver, _, mono, wall = _make_card(dry_run=False)
    try:
        assert card.dispatch("start", {"input_topic": "/actucore/navi/cmd"})["state"] == "running"
        client.push_velocity(_twist_msg([0.03, 0, 0, 0, 0, 0], seq=1, stamp_ms=wall[0]))
        assert _wait_until(lambda: len(driver.moves) == 1)

        # on_interrupt_motion -> pause(reason="interrupt") blocks within quiet window then auto-resumes.
        assert card.dispatch("pause", {"reason": "interrupt"})["state"] == "paused"
        assert card.dispatch("info", {})["auto_resume_armed"] is True
        for seq in (2, 3, 4):
            mono[0] += 200
            wall[0] += 200
            client.push_velocity(_twist_msg([0.03, 0, 0, 0, 0, 0], seq=seq, stamp_ms=wall[0]))
            card.poll_once()
        assert card.dispatch("info", {})["state"] == "paused"
        assert len(driver.moves) == 1

        # After >= AUTO_RESUME_QUIET_S silence, a fresh navi run auto-resumes.
        quiet_ms = int(loco_servo.AUTO_RESUME_QUIET_S * 1000) + 100
        mono[0] += quiet_ms
        wall[0] += quiet_ms
        client.push_velocity(_twist_msg([0.03, 0, 0, 0, 0, 0], seq=1, stamp_ms=wall[0]))
        assert _wait_until(lambda: len(driver.moves) == 2)
        assert card.dispatch("info", {})["state"] == "running"

        # Manual card pause explicitly yields control and stays locked until manual resume.
        assert card.dispatch("pause", {})["state"] == "paused"
        info_manual = card.dispatch("info", {})
        assert info_manual["auto_resume_armed"] is False
        assert info_manual["pause_reason"] == "manual_pause"
        mono[0] += quiet_ms + 1000
        wall[0] += quiet_ms + 1000
        client.push_velocity(_twist_msg([0.03, 0, 0, 0, 0, 0], seq=1, stamp_ms=wall[0]))
        card.poll_once()
        assert card.dispatch("info", {})["state"] == "paused"
        assert len(driver.moves) == 2

        # Manual resume restores control immediately.
        assert card.dispatch("resume", {})["state"] == "running"
        mono[0] += 100
        wall[0] += 100
        client.push_velocity(_twist_msg([0.03, 0, 0, 0, 0, 0], seq=2, stamp_ms=wall[0]))
        assert _wait_until(lambda: len(driver.moves) == 3)

        # Flipping dry_run True -> False while streaming must lock paused (no auto-resume).
        assert card.dispatch("config", {"dry_run": True})["ok"] is True
        assert card.dispatch("config", {"dry_run": False})["state"] == "paused"
        assert card.dispatch("info", {})["auto_resume_armed"] is False
        mono[0] += quiet_ms + 1000
        wall[0] += quiet_ms + 1000
        client.push_velocity(_twist_msg([0.03, 0, 0, 0, 0, 0], seq=1, stamp_ms=wall[0]))
        card.poll_once()
        assert card.dispatch("info", {})["state"] == "paused"
        assert len(driver.moves) == 3
    finally:
        card.dispatch("stop", {})


def test_apply_preemption_yields_without_cancelling_inflight_base_drive():
    """Defensive preemption in _apply must yield without queueing a stop on base_drive's move."""
    card, client, driver, router, mono, wall = _make_card(dry_run=False)
    drive = base_drive.Plugin({}, "q5", executor=None, client=client, router=router)
    try:
        assert card.dispatch("start", {"input_topic": "/actucore/navi/cmd"})["state"] == "running"
        client.push_velocity(_twist_msg([0.03, 0, 0, 0, 0, 0], seq=1, stamp_ms=wall[0]))
        assert _wait_until(lambda: len(driver.moves) == 1)

        # Simulate the narrow race where an explicit base card already holds the
        # shared router and queued its move while loco_servo is still unpaused.
        assert router.move(0.20, 0.0, 2.0) is True
        with router._lock:
            router._owner = "base_drive"
        stops_before = driver.stops
        last_move_before = driver.moves[-1]

        mono[0] += 100
        wall[0] += 100
        client.push_velocity(_twist_msg([0.06, 0, 0, 0, 0, 0], seq=2, stamp_ms=wall[0]))
        assert _wait_until(lambda: card.dispatch("info", {})["state"] == "paused")
        # Crucial: no stop was queued onto the shared subprocess, and base_drive's
        # in-flight move remains the latest command on the chassis.
        assert driver.stops == stops_before
        assert driver.moves[-1] == last_move_before
    finally:
        router.release("base_drive")
        drive.dispatch("cancel", {})
        card.dispatch("stop", {})


def test_stop_while_preempted_does_not_cancel_inflight_base_drive():
    """Stopping a paused loco_servo card must not cancel an active base_drive move."""
    card, client, driver, router, mono, wall = _make_card(dry_run=False)
    drive = base_drive.Plugin({}, "q5", executor=None, client=client, router=router)
    try:
        assert card.dispatch("start", {"input_topic": "/actucore/navi/cmd"})["state"] == "running"
        client.push_velocity(_twist_msg([0.03, 0, 0, 0, 0, 0], seq=1, stamp_ms=wall[0]))
        assert _wait_until(lambda: len(driver.moves) == 1)

        res = drive.dispatch("forward", {"speed_mps": 0.2, "duration_s": 5.0})
        assert res["ok"] is True
        assert card.dispatch("info", {})["state"] == "paused"
        stops_after_preempt = driver.stops
        last_move = driver.moves[-1]

        # Operator stops the paused loco_servo card while base_drive is mid-move.
        assert card.dispatch("stop", {}) == {"state": "idle"}
        assert driver.stops == stops_after_preempt
        assert driver.moves[-1] == last_move
        assert drive.is_moving() is True
    finally:
        drive.dispatch("cancel", {})
        card.dispatch("stop", {})


def test_pause_and_config_while_preempted_do_not_cancel_inflight_base_drive():
    """Calling pause or config on a preempted loco_servo must not stop base_drive."""
    card, client, driver, router, mono, wall = _make_card(dry_run=False)
    drive = base_drive.Plugin({}, "q5", executor=None, client=client, router=router)
    try:
        assert card.dispatch("start", {"input_topic": "/actucore/navi/cmd"})["state"] == "running"
        client.push_velocity(_twist_msg([0.03, 0, 0, 0, 0, 0], seq=1, stamp_ms=wall[0]))
        assert _wait_until(lambda: len(driver.moves) == 1)

        res = drive.dispatch("forward", {"speed_mps": 0.2, "duration_s": 5.0})
        assert res["ok"] is True
        assert card.dispatch("info", {})["state"] == "paused"
        stops_after_preempt = driver.stops
        last_move = driver.moves[-1]

        # on_interrupt_motion -> pause, plus speed_preset/dry_run config edits
        # while base_drive owns the chassis must never queue a stop.
        assert card.dispatch("pause", {})["state"] == "paused"
        assert card.dispatch("config", {"speed_preset": "normal"})["ok"] is True
        assert card.dispatch("config", {"dry_run": True})["ok"] is True
        assert driver.stops == stops_after_preempt
        assert driver.moves[-1] == last_move
        assert drive.is_moving() is True
    finally:
        drive.dispatch("cancel", {})
        card.dispatch("stop", {})


def test_shared_router_is_independent_of_plugin_order_and_preempts_for_relative_move():
    """Bundle-level BaseCommandRouter shares settings across all base cards."""
    client = FakeQ5Client()
    driver = FakeSubprocDriver()
    router = base_command.create_base_router(
        None,
        publish_rate=12.0,
        stop_repetitions=4,
        frame_id="base_link_custom",
        max_linear_x_mps=0.40,
        max_angular_z_radps=0.60,
        driver=driver,
    )
    # Even when loco_servo is constructed alone (base_drive disabled), it receives
    # the bundle router settings and inherits the shared deployment ceilings.
    card = loco_servo.Plugin({"dry_run": False}, "q5", executor=None, client=client, router=router)
    try:
        assert card._router is router
        assert router.frame_id == "base_link_custom"
        assert router.publish_rate == pytest.approx(12.0)
        assert router.stop_repetitions == 4
        assert card._max_vx_ceiling == pytest.approx(0.40)
        assert card._max_wz == pytest.approx(0.60)

        # Acquiring router for loco_relative_move pauses running loco_servo & blocks resume.
        assert card.dispatch("start", {"input_topic": "/actucore/navi/cmd"})["state"] == "running"
        ok, owner = router.acquire("loco_relative_move")
        assert ok is True and owner is None
        assert card.dispatch("info", {})["state"] == "paused"
        assert card.dispatch("resume", {})["state"] == "error"
        router.release("loco_relative_move")
        assert card.dispatch("resume", {})["state"] == "running"
    finally:
        router.release("loco_relative_move")
        card.dispatch("stop", {})


def test_concurrent_speed_preset_config_info_and_poll_no_deadlock():
    """Concurrent config(speed_preset=...), info(), and poll_once() must never deadlock."""
    card, client, driver, _, mono, wall = _make_card(dry_run=False)
    errors: list[Exception] = []
    done = threading.Event()
    try:
        assert card.dispatch("start", {"input_topic": "/actucore/navi/cmd"})["state"] == "running"

        def _spam_config():
            presets = ("slow", "normal", "fast")
            try:
                for i in range(60):
                    res = card.dispatch("config", {"speed_preset": presets[i % 3]})
                    assert res["ok"] is True
                    info = card.dispatch("info", {})
                    assert "sink" in info
            except Exception as exc:
                errors.append(exc)
            finally:
                done.set()

        t = threading.Thread(target=_spam_config, daemon=True)
        t.start()
        seq = 1
        while not done.is_set() and seq <= 120:
            client.push_velocity(_twist_msg([0.03, 0, 0, 0, 0, 0.05], seq=seq, stamp_ms=wall[0]))
            card.poll_once()
            seq += 1
            mono[0] += 50
            wall[0] += 50
            time.sleep(0.002)
        t.join(timeout=3.0)
        assert not t.is_alive(), "Deadlock detected between config(speed_preset) and poll_once"
        assert errors == []
    finally:
        card.dispatch("stop", {})


def test_base_drive_supports_minimal_fake_driver_without_pause_servo():
    """Preserve compatibility with test_basic_sensors.py's 3-method fake Driver."""
    class _MinimalDriver:
        def move(self, *args):
            return True

        def stop(self):
            return True

        def get_status(self):
            return {"subproc_alive": True, "publisher_ready": True}

    client = FakeQ5Client()
    drive = base_drive.Plugin({}, "q5", executor=None, client=client)
    drive._driver = _MinimalDriver()
    queued = drive.dispatch("forward", {"speed_mps": 0.2, "duration_s": -1})
    assert queued["state"] == "queued"
    stopped = drive.dispatch("cancel", {})
    assert stopped["state"] == "idle"
    assert drive.stop() == {"state": "idle"}


def test_base_command_declares_verified_q5_dds_contract():
    """Mirror test_basic_sensors.py transport source checks."""
    drive_src = Path(base_drive.__file__).read_text(encoding="utf-8")
    transport_src = Path(base_command.__file__).read_text(encoding="utf-8")
    assert "reliability=ReliabilityPolicy.RELIABLE" in transport_src
    assert 'os.environ["RMW_IMPLEMENTATION"] = "rmw_cyclonedds_cpp"' in transport_src
    assert 'plugin_config.get("publish_rate_hz", 10.0)' in drive_src
    assert 'plugin_config.get("frame_id", "")' in drive_src
    assert "msg.header.stamp =" not in drive_src
    assert "msg.header.stamp =" not in transport_src


def test_stop_returns_clean_idle_without_historical_error():
    card, client, *_ = _make_card(dry_run=True)
    card.dispatch("start", {"input_topic": "/actucore/navi/cmd"})
    card._last_error = "previous transient issue"
    stopped = card.dispatch("stop", {})
    assert stopped == {"state": "idle"}
    assert client.cleared >= 1


def test_sdk_client_lifecycle_poll_recovers_from_dropped_reply():
    import q5_sdk_client

    class _PendingFuture:
        def __init__(self, label=None):
            self._label = label
            self._done = label is not None

        def done(self):
            return self._done

        def cancelled(self):
            return False

        def result(self):
            state = type("State", (), {"label": self._label})()
            return type("Response", (), {"current_state": state})()

        def add_done_callback(self, callback):
            if self._done:
                callback(self)

    class _FlakyLifecycleService:
        def __init__(self):
            self.calls = 0
            self.removed = []

        def service_is_ready(self):
            return True

        def call_async(self, request):
            self.calls += 1
            return _PendingFuture(label=None if self.calls == 1 else "active")

        def remove_pending_request(self, future):
            self.removed.append(future)

    sdk = q5_sdk_client.Q5SdkClient()
    svc = _FlakyLifecycleService()
    sdk._lifecycle_client = svc
    sdk._lifecycle_request_type = object

    sdk._refresh_lifecycle_state()
    assert svc.calls == 1
    assert sdk._lifecycle_request_pending is True
    assert sdk.get_lifecycle_state(max_age_s=2.5) == "unknown"

    # Still within timeout -> does not duplicate in-flight request.
    sdk._refresh_lifecycle_state()
    assert svc.calls == 1

    # Past timeout -> removes wedged future and immediately retries -> recovers.
    sdk._lifecycle_request_sent_at -= q5_sdk_client.LIFECYCLE_REQUEST_TIMEOUT_S + 0.1
    sdk._refresh_lifecycle_state()
    assert svc.calls == 2
    assert len(svc.removed) == 1
    assert sdk._lifecycle_request_pending is False
    assert sdk.get_lifecycle_state(max_age_s=2.5) == "active"


# ── Packaging & Domain 42 bridge integration checks ──────────────────────────

def test_media_bridge_declares_bounded_velocity_queue_and_best_effort_sub():
    src = Path(q5_media_bridge.__file__).read_text(encoding="utf-8")
    assert "self._velocity_q = self._ctx.Queue(maxsize=4)" in src
    assert 'cmd.get("kind") == "velocity_config"' in src
    assert 'cmd.get("kind") == "velocity_clear"' in src
    assert "String, str(cmd[\"topic\"]), _on_velocity, QOS_SENSOR" in src


def test_q5_bundle_packaging_includes_loco_servo_and_base_command():
    config = yaml.safe_load((Q5_DIR / "config.yaml").read_text(encoding="utf-8"))
    driver_yaml = yaml.safe_load((Q5_DIR / "driver.yaml").read_text(encoding="utf-8"))
    dockerfile = (Q5_DIR / "Dockerfile").read_text(encoding="utf-8")

    assert config["plugins"]["loco_servo"]["enabled"] is True
    assert config["plugins"]["loco_servo"]["dry_run"] is True
    assert {"name": "loco_servo", "type": "actuator"} in driver_yaml["cards"]
    assert "COPY base_command.py /work/base_command.py" in dockerfile
    assert "COPY loco_servo.py /work/loco_servo.py" in dockerfile

    # Mirror Q5's strict Dockerfile runtime-module set-equality check.
    import re
    copied_modules = set(
        re.findall(r"^COPY ([A-Za-z0-9_]+\.py) /work/", dockerfile, flags=re.MULTILINE)
    )
    runtime_modules = {
        path.name for path in Q5_DIR.glob("*.py") if not path.name.startswith("test_")
    }
    assert copied_modules == runtime_modules
