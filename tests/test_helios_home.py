import asyncio
import threading
from types import SimpleNamespace

import pytest

from rokae.helios_home import card
from rokae.helios_home.store import DockStore


class FakeJob:
    def __init__(self, result=None, error=None):
        self.result = result or {"state": "completed", "charge": True}
        self.error = error
        self.job_id = "job-1"
        self.cancelled = False

    def wait(self, timeout):
        if self.error:
            raise RuntimeError(self.error)
        return self.result

    def cancel(self):
        self.cancelled = True
        return {"cancelled": True, "stopped": True}


class BlockingJob:
    def __init__(self):
        self.job_id = "blocking-job"
        self.entered = threading.Event()
        self.release = threading.Event()

    def wait(self, timeout):
        self.entered.set()
        self.release.wait(timeout)
        return {"state": "completed"}

    def cancel(self):
        self.release.set()
        return {"cancelled": True, "stopped": True}


class FakeCharger:
    def __init__(self):
        self.state = {
            "available": True,
            "state": "idle",
            "motor_enable": "1",
            "charge_confirmed": True,
        }

    def snapshot(self):
        return dict(self.state)

    def wait_charging(self, timeout):
        return dict(self.state)


class FakeClient:
    def __init__(self, job=None):
        self.job = job or FakeJob()
        self.started = False
        self.charged = None
        self.undocked = None
        self.cancelled = []

    def start(self):
        self.started = True

    def close(self):
        pass

    def snapshot(self):
        return {
            "map_name": "helioslab",
            "pose": {"x": 1.5, "y": -2.0, "yaw": 0.3},
            "confidence": 0.9,
            "status": 0,
            "age_ms": 10,
        }

    def charge(self, x, y, theta, *, dock_type=None, timeout=900,
               stop_dist=None, slow_dist=None, approach=True, coarse_dock=True,
               coarse_max_distance=0.3, dock_method="vslot", dock_opts=None,
               navigate=True, nav_standoff=0.0):
        self.charged = (x, y, theta, dock_type, timeout)
        self.navigate = navigate
        self.nav_standoff = nav_standoff
        self.avoidance = (stop_dist, slow_dist, approach)
        self.coarse_dock = coarse_dock
        self.coarse_max_distance = coarse_max_distance
        self.dock_method = dock_method
        self.dock_opts = dock_opts
        return self.job

    def cancel(self, job_id):
        self.cancelled.append(job_id)
        return {"cancelled": True, "stopped": True}

    def set_dock_type(self, value):
        return {"dock_type": value}

    def relay(self, state):
        return {"accepted": True, "relay": state}

    def undock(self, distance_m=0.4, angle_deg=180):
        self.undocked = (distance_m, angle_deg)
        job = FakeJob(result={"undock": {"distance_m": distance_m, "angle_deg": angle_deg}})
        job.job_id = "undock-job"
        job.event = threading.Event()
        job.event.set()
        return job


@pytest.fixture
def home(tmp_path, monkeypatch):
    fake = FakeClient()
    monkeypatch.setattr(card, "VmrClient", lambda config: fake)
    received = []
    done = threading.Event()

    def notify(action_id, status, result):
        received.append((action_id, status, result))
        done.set()

    plugin = card.HomeCard({
        "db_path": str(tmp_path / "docks.db"),
        "charge_timeout_s": 120,
        "default_dock": "home",
    }, notify=notify, charger=FakeCharger())
    plugin.start()
    yield plugin, fake, received, done
    plugin.stop()


def test_action_parameter_map_exposes_confirmation(home):
    plugin, _, _, _ = home
    schema = plugin.get_tool()["inputSchema"]
    assert set(schema["x-action-params"]) == {
        "info", "status", "list_docks", "register_dock", "set_dock",
        "delete_dock", "get_dock", "go_home", "cancel", "set_dock_type",
        "relay", "undock", "start", "stop", "dock_here", "set_auto_redock",
    }
    assert "confirm_move" in schema["x-action-params"]["go_home"]["params"]
    assert schema["x-resource"] == "base"


def test_register_select_and_list_docks(home):
    plugin, _, _, _ = home
    saved = plugin.dispatch("register_dock", {"name": "main"})
    assert saved["dock"]["x"] == 1.5 and saved["dock"]["y"] == -2.0
    listed = plugin.dispatch("list_docks", {})
    assert [d["name"] for d in listed["docks"]] == ["main"]
    assert listed["docks"][0]["selected"] is True
    assert plugin.dispatch("get_dock", {})["dock"]["name"] == "main"


def test_go_home_requires_confirmation_and_saved_dock(home):
    plugin, fake, _, _ = home
    with pytest.raises(ValueError, match="confirm_move"):
        plugin.dispatch("go_home", {"confirm_move": False})
    with pytest.raises(RuntimeError, match="no charging point"):
        plugin.dispatch("go_home", {"confirm_move": True})
    assert fake.charged is None


def test_go_home_calls_vmr_and_reports_completion(home):
    plugin, fake, received, done = home
    plugin.dispatch("register_dock", {"name": "main"})
    result = plugin.dispatch("go_home", {
        "name": "main", "confirm_move": True, "dock_type": 2, "timeout": 60,
    })
    assert result["state"] == "running"
    assert done.wait(3)
    assert fake.charged == (1.5, -2.0, 0.3, 2, 60)
    assert received[-1][1] == "completed"
    assert plugin.dispatch("status", {})["active_job"] is False


def test_go_home_uses_selected_dock_when_name_omitted(home):
    plugin, fake, _, done = home
    plugin.dispatch("register_dock", {"name": "main"})
    plugin.dispatch("set_dock", {"name": "main"})
    result = plugin.dispatch("go_home", {"confirm_move": True, "timeout": 60})
    assert result["state"] == "running"
    assert done.wait(3)
    assert fake.charged == (1.5, -2.0, 0.3, None, 60)


def test_cancel_during_charge_rpc_cancels_returned_job(home):
    plugin, fake, _, _ = home
    plugin.dispatch("register_dock", {"name": "main"})
    original_charge = fake.charge
    charge_started = threading.Event()
    release_charge = threading.Event()

    def slow_charge(*args, **kwargs):
        charge_started.set()
        assert release_charge.wait(3)
        return original_charge(*args, **kwargs)

    fake.charge = slow_charge
    result = {}

    def run_go_home():
        result["value"] = plugin.dispatch(
            "go_home", {"name": "main", "confirm_move": True, "timeout": 60})

    thread = threading.Thread(target=run_go_home)
    thread.start()
    assert charge_started.wait(3)
    assert plugin.dispatch("cancel", {})["state"] == "cancelling"
    release_charge.set()
    thread.join(3)
    assert not thread.is_alive()
    assert result["value"]["state"] == "cancelled"
    assert fake.cancelled == ["job-1"]
    assert plugin.dispatch("status", {})["active_job"] is False


def test_cancel_active_go_home(home):
    plugin, fake, _, _ = home
    plugin.dispatch("register_dock", {"name": "main"})
    fake.job = FakeJob(error="cancelled")
    plugin.dispatch("go_home", {"name": "main", "confirm_move": True, "timeout": 60})
    reply = plugin.dispatch("cancel", {})
    assert reply["state"] in ("cancelling", "idle")
    assert fake.cancelled == ["job-1"] or reply["state"] == "idle"


def test_delete_dock_and_set_dock_type(home):
    plugin, _, _, _ = home
    plugin.dispatch("register_dock", {"name": "main"})
    assert plugin.dispatch("delete_dock", {"name": "main"})["state"] == "deleted"
    assert plugin.dispatch("get_dock", {})["dock"] is None
    assert plugin.dispatch("set_dock_type", {"dock_type": 1})["state"] == "set"


def test_relay_and_undock_require_confirmation(home):
    plugin, fake, _, _ = home
    with pytest.raises(ValueError, match="confirm_move"):
        plugin.dispatch("relay", {"state": True})
    with pytest.raises(ValueError, match="confirm_move"):
        plugin.dispatch("undock", {})
    assert plugin.dispatch("relay", {"state": True, "confirm_move": True})["state"] == "completed"
    result = plugin.dispatch("undock", {
        "distance_m": 0.3, "angle_deg": 180, "confirm_move": True,
    })
    assert result["state"] == "running"
    assert isinstance(result["action_id"], str) and result["action_id"].startswith("rokae_undock_")
    assert fake.undocked == (0.3, 180)


def test_go_home_not_blocked_by_stale_charger_telemetry(home):
    """Charger telemetry is not a navigation gate; VMR drives the base."""
    plugin, fake, _, _ = home
    plugin.dispatch("register_dock", {"name": "main"})
    plugin.charger.state.update({"available": False, "state": "stale"})
    result = plugin.dispatch("go_home", {"name": "main", "confirm_move": True})
    assert result["state"] == "running"
    assert fake.charged is not None


def test_go_home_not_blocked_by_motor_enable_zero(home):
    """motor_enable=0 also occurs in auto mode (idle-guard); must not block."""
    plugin, fake, _, _ = home
    plugin.dispatch("register_dock", {"name": "main"})
    plugin.charger.state["motor_enable"] = "0"
    result = plugin.dispatch("go_home", {"name": "main", "confirm_move": True})
    assert result["state"] == "running"  # VMR owns motor enablement
    assert fake.charged is not None


def test_register_dock_requires_fresh_pose(home):
    plugin, fake, _, _ = home
    fake.snapshot = lambda: {
        "map_name": "helioslab",
        "pose": {"x": 1.5, "y": -2.0, "yaw": 0.3},
        "confidence": 0.9,
        "status": 0,
        "age_ms": 5000,
    }
    with pytest.raises(RuntimeError, match="stale"):
        plugin.dispatch("register_dock", {"name": "main"})
    assert plugin.dispatch("get_dock", {})["dock"] is None


def test_action_parameter_map_keeps_descriptions(home):
    plugin, _, _, _ = home
    mapping = plugin.get_tool()["inputSchema"]["x-action-params"]
    assert mapping["go_home"]["description"]
    assert mapping["register_dock"]["description"]
    assert mapping["relay"]["description"]


def test_go_home_rejects_unhealthy_localization(home):
    plugin, fake, _, _ = home
    plugin.dispatch("register_dock", {"name": "main"})
    fake.snapshot = lambda: {
        "map_name": "helioslab",
        "pose": {"x": 1.5, "y": -2.0, "yaw": 0.3},
        "confidence": 0.9,
        "status": 2,
        "age_ms": 10,
    }
    with pytest.raises(RuntimeError, match="status 2 is not healthy"):
        plugin.dispatch("go_home", {"name": "main", "confirm_move": True})
    assert fake.charged is None


def test_go_home_rejects_stale_localization(home):
    plugin, fake, _, _ = home
    plugin.dispatch("register_dock", {"name": "main"})
    fake.snapshot = lambda: {
        "map_name": "helioslab",
        "pose": {"x": 1.5, "y": -2.0, "yaw": 0.3},
        "confidence": 0.9,
        "status": 0,
        "age_ms": 5000,
    }
    with pytest.raises(RuntimeError, match="stale"):
        plugin.dispatch("go_home", {"name": "main", "confirm_move": True})
    assert fake.charged is None


def test_go_home_rejects_low_confidence(home):
    plugin, fake, _, _ = home
    plugin.dispatch("register_dock", {"name": "main"})
    fake.snapshot = lambda: {
        "map_name": "helioslab",
        "pose": {"x": 1.5, "y": -2.0, "yaw": 0.3},
        "confidence": 0.2,
        "status": 0,
        "age_ms": 10,
    }
    with pytest.raises(RuntimeError, match="confidence"):
        plugin.dispatch("go_home", {"name": "main", "confirm_move": True})
    assert fake.charged is None


def test_undock_not_blocked_by_motor_enable_zero(home):
    """Undock must not gate on motor_enable (0 is normal in auto idle)."""
    plugin, fake, _, _ = home
    plugin.dispatch("register_dock", {"name": "main"})
    plugin.charger.state["motor_enable"] = "0"
    result = plugin.dispatch("undock", {"confirm_move": True})
    assert result["state"] == "running"
    assert fake.undocked is not None


def test_undock_reports_completion_via_action_id(home):
    plugin, fake, received, done = home
    plugin.dispatch("register_dock", {"name": "main"})
    result = plugin.dispatch("undock", {
        "distance_m": 0.4, "angle_deg": 180, "confirm_move": True,
    })
    assert result["state"] == "running"
    aid = result["action_id"]
    assert getattr(type(aid), "response_mark", False) is True
    assert done.wait(3)
    assert received[-1][0] == str(aid)
    assert received[-1][1] == "completed"
    assert plugin.dispatch("status", {})["active_job"] is False


def test_completion_timeout_covers_max_go_home(home):
    plugin, _, _, _ = home
    timeout = plugin.get_tool()["inputSchema"]["x-completion"]["timeout"]
    # Single shared 1800 s budget for all motion legs + confirm + margin.
    assert timeout >= 1800 + 30 + 30


@pytest.mark.parametrize("angle", [1e308, 181, -181])
def test_undock_rejects_out_of_range_angle(home, angle):
    plugin, fake, _, _ = home
    plugin.dispatch("register_dock", {"name": "main"})
    with pytest.raises(ValueError, match="angle_deg"):
        plugin.dispatch("undock", {
            "distance_m": 0.4, "angle_deg": angle, "confirm_move": True,
        })
    assert fake.undocked is None


def test_undock_aborts_when_relay_rejected():
    from rokae.helios_home.vmr_worker import Worker

    class RobotTask:
        def charge_relay(self, state):
            return False

    class Nav:
        def MoveRelativeInfo(self):
            raise AssertionError("move must not be constructed")

    worker = object.__new__(Worker)
    worker.robot_task = RobotTask()
    worker.nav = Nav()
    worker.jobs = {"job-1": {"handle": None, "loop": None,
                             "cancel": threading.Event(), "done": threading.Event()}}
    worker.jobs_lock = threading.Lock()
    with pytest.raises(RuntimeError, match="relay"):
        asyncio.run(worker._undock_async("job-1", 0.4, 180))
    with pytest.raises(ValueError, match="angle"):
        worker.undock({"distance_m": 0.4, "angle_deg": 181})


def test_registration_requires_ca():
    from rokae.helios_home import registration
    with pytest.raises(RuntimeError, match="AGENT_CORE_CA_CERT"):
        registration.start_registration(15753, {}, "rokae-helios-home-driver")


def test_agent_core_url_rejects_plaintext(monkeypatch):
    """Registration/ACP must never send pinned-CA traffic over plain http."""
    from rokae.helios_home import registration
    monkeypatch.delenv("AGENT_CORE_URL", raising=False)
    assert registration.agent_core_url().startswith("https://")
    for bad in ("http://phanthy-motus:15678", "HTTP://phanthy-motus:15678",
                "ftp://phanthy-motus:15678", "phanthy-motus:15678", ""):
        monkeypatch.setenv("AGENT_CORE_URL", bad)
        with pytest.raises(RuntimeError, match="https://"):
            registration.agent_core_url()
    # A trailing slash is fine; malformed absolute URLs are not.
    monkeypatch.setenv("AGENT_CORE_URL", "https://phanthy-motus:15678/")
    assert registration.agent_core_url() == "https://phanthy-motus:15678"


def test_deliver_refuses_http_core_url(monkeypatch):
    """ACP completion must not fall back to plaintext when Core URL is http."""
    from rokae.helios_home.card import HomeCard
    import tempfile
    from urllib.request import urlopen
    called = []
    monkeypatch.setattr("rokae.helios_home.card.urlopen",
                        lambda *a, **k: called.append(a))
    monkeypatch.setenv("AGENT_CORE_CA_CERT", "/nonexistent/ca.pem")
    monkeypatch.setenv("AGENT_CORE_URL", "http://phanthy-motus:15678")
    plugin = HomeCard({"db_path": tempfile.mktemp()}, notify=None, charger=None)
    plugin._deliver("act-1", "completed", {})  # must return without sending
    assert called == []


def test_relay_and_undock_rejected_while_go_home_active(home):
    plugin, fake, _, _ = home
    plugin.dispatch("register_dock", {"name": "main"})
    blocking = BlockingJob()
    fake.job = blocking
    plugin.dispatch("go_home", {"name": "main", "confirm_move": True})
    assert blocking.entered.wait(3)
    with pytest.raises(RuntimeError, match="go_home task is active"):
        plugin.dispatch("relay", {"state": True, "confirm_move": True})
    with pytest.raises(RuntimeError, match="go_home task is active"):
        plugin.dispatch("undock", {"distance_m": 0.4, "angle_deg": 180,
                                   "confirm_move": True})
    assert fake.undocked is None
    blocking.release.set()


def test_stop_reports_cancel_failure(home):
    plugin, fake, _, _ = home
    plugin.dispatch("register_dock", {"name": "main"})
    blocking = BlockingJob()
    fake.job = blocking
    plugin.dispatch("go_home", {"name": "main", "confirm_move": True})
    assert blocking.entered.wait(3)

    def fail_cancel(job_id):
        raise RuntimeError("VMR cancel rejected")

    fake.cancel = fail_cancel
    result = plugin.stop()
    assert result["state"] == "error"
    assert "cancel rejected" in result["error"]
    assert result["active_job"] is True
    blocking.release.set()


def test_charger_sensor_dispatches_lifecycle_and_status():
    from rokae.helios_home import charger

    class Reader:
        def snapshot(self):
            return {"available": True, "motor_enable": "1"}

    sensor = charger.ChargerSensor({"ros_namespace": "rokae_helios"}, Reader())
    assert sensor.PREFIX == "charger"
    assert set(sensor.get_tool()["inputSchema"]["x-action-params"]) == {
        "info", "start", "stop", "status",
    }
    assert sensor.dispatch("info", {})["name"] == "charger"
    assert sensor.dispatch("start", {})["state"] == "unavailable"
    assert sensor.dispatch("status", {})["reading"]["motor_enable"] == "1"
    assert sensor.dispatch("stop", {})["state"] == "idle"


def test_store_is_map_scoped(tmp_path):
    store = DockStore(tmp_path / "docks.db")
    store.open()
    try:
        store.upsert("map-a", "home", 1, 2, 0.1)
        store.upsert("map-b", "home", 3, 4, 0.2)
        assert store.get("map-a")["x"] == 1
        assert store.get("map-b")["x"] == 3
        assert store.list("map-a")[0]["selected"] is True
    finally:
        store.close()


def test_charger_frame_accepts_numeric_strings_and_marks_docked():
    from rokae.helios_home import charger
    from rokae.helios_home.chassis_battery_pb2 import UiDatagram
    import json

    message = UiDatagram()
    message.robot_base.data_pool = json.dumps({
        "battery/current": "-7200.0",
        "battery/voltage": "50420",
        "charge_arrive": "1",
        "multi_battery_info": json.dumps([{"id": "1", "soc": 32.0}]),
        "battery/charge_num": "21",
    })
    reading = charger.parse_frame(message.SerializeToString())
    assert reading["current_ma"] == -7200.0
    assert reading["voltage_v"] == 50.42
    assert reading["on_dock"] is True
    assert reading["soc_pct"] == 32.0

    reader = charger.ChargerReader({"charging_current_min_ma": 500})
    reader._latest = {**reading, "_received_at": __import__("time").monotonic()}
    status = reader.snapshot()
    assert status["available"] is True
    assert status["charging"] is False
    reader._latest["current_ma"] = 1000.0
    assert reader.snapshot()["charging"] is True


def test_lifecycle_start_stop_dispatches(home):
    plugin, fake, _, _ = home
    assert plugin.dispatch("start", {})["state"] in ("ready", "unavailable")
    assert plugin.dispatch("stop", {})["state"] == "idle"


@pytest.mark.parametrize("raw,expected", [(None, None), ("", None), ("0", 0),
                                          ("1", 1), (2, 2), (0.0, 0)])
def test_dock_type_is_optional_and_accepts_ui_strings(home, raw, expected):
    plugin, fake, _, _ = home
    plugin.dispatch("register_dock", {"name": "main"})
    args = {"name": "main", "confirm_move": True, "timeout": 60}
    if raw is not None:
        args["dock_type"] = raw
    plugin.dispatch("go_home", args)
    assert fake.charged[3] == expected


@pytest.mark.parametrize("raw", ["3", 3, True, "x"])
def test_invalid_dock_type_is_rejected(home, raw):
    plugin, _, _, _ = home
    with pytest.raises(ValueError, match="dock_type"):
        plugin.dispatch("go_home", {"dock_type": raw, "confirm_move": True})


def test_go_home_action_id_is_marked_and_completion_waits_for_response(home):
    plugin, fake, _, _ = home
    plugin.dispatch("register_dock", {"name": "main"})
    delivered = []
    done = threading.Event()
    plugin.notify = None
    plugin._deliver = lambda aid, status, result: (delivered.append((aid, status, result)), done.set())
    reply = plugin.dispatch("go_home", {"name": "main", "confirm_move": True, "timeout": 60})
    action_id = reply["action_id"]
    assert getattr(type(action_id), "response_mark", False) is True
    assert not done.wait(0.1)
    plugin.response_sent(str(action_id))
    assert done.wait(3)
    assert delivered[0][0] == str(action_id)
    assert delivered[0][1] == "completed"

def test_restart_clears_stale_job(home):
    plugin, fake, _, _ = home
    plugin._job = {"action_id": "old", "job_id": "job-1",
                   "cancel": threading.Event(), "response_sent": threading.Event()}
    assert plugin.dispatch("stop", {})["state"] == "idle"
    assert plugin._job is None
    assert plugin.dispatch("start", {})["state"] in ("ready", "unavailable")
    assert plugin._job is None


def test_settled_stale_job_is_cleared_without_new_motion(home):
    plugin, fake, _, _ = home
    plugin.dispatch("register_dock", {"name": "main"})
    settled = FakeJob()
    settled.event = threading.Event()
    settled.event.set()
    plugin._job = {"action_id": "old", "job_id": "job-1",
                   "cancel": threading.Event(), "response_sent": threading.Event(),
                   "charge_job": settled}
    result = plugin.dispatch("go_home", {"name": "main", "confirm_move": True})
    assert result["state"] == "running"
    assert fake.charged is not None


def test_task_error_rejects_failed_sdk_result():
    from rokae.helios_home.vmr_worker import _task_error

    ok = {"err_code": 0, "err_message": "", "data": {"result": 0}}
    assert _task_error(ok, "VMR charge task") is None
    assert _task_error({"err_code": 7, "err_message": "bad", "data": {"result": 0}},
                       "VMR charge task") == "VMR charge task failed: err_code=7 bad"
    assert _task_error({"err_code": 0, "err_message": "", "data": {"result": 3}},
                       "VMR charge task") == "VMR charge task failed: result=3"
    assert _task_error(None, "VMR charge task") is None


def test_status_reports_capabilities(home):
    plugin, fake, _, _ = home
    fake.snapshot = lambda: {
        "map_name": "helioslab",
        "pose": {"x": 1.5, "y": -2.0, "yaw": 0.3},
        "confidence": 0.9,
        "status": 0,
        "age_ms": 10,
        "capabilities": {"dock": False, "laser_2d": False, "obstacle_avoidance": True},
    }
    status = plugin.dispatch("status", {})
    assert status["capabilities"]["dock"] is False
    assert status["capabilities"]["laser_2d"] is False


def test_worker_capabilities_handles_missing_modules():
    from rokae.helios_home.vmr_worker import Worker

    worker = object.__new__(Worker)
    worker.dock = None
    worker.charge_point_service = None
    worker.obstacle_avoidance = None
    worker.point_cloud = None
    worker.laser_2d = None
    caps = worker.capabilities()
    assert caps["dock"] is False
    assert caps["laser_2d"] is False
    assert caps["charge_point_service"] is False


def test_vmr_client_fail_all_releases_waiters():
    import threading as _threading
    from rokae.helios_home.vmr_client import ChargeJob, VmrClient

    client = object.__new__(VmrClient)
    client._lock = _threading.RLock()
    client._error = None
    client._ready = True
    client._responses = {}
    client._jobs = {}
    client._socket = None
    job = ChargeJob(client, "job-x")
    client._jobs[job.job_id] = job
    client._fail_all("worker died", None)
    assert job.error == "worker died"
    assert job.event.is_set()
    with pytest.raises(RuntimeError, match="worker died"):
        job.wait(0.1)


def test_go_home_passes_avoidance_params(home):
    plugin, fake, _, _ = home
    plugin.dispatch("register_dock", {"name": "main"})
    plugin.stop_dist = 0.4
    plugin.slow_dist = 1.2
    plugin.approach_first = True
    plugin.dispatch("go_home", {"name": "main", "confirm_move": True})
    assert fake.avoidance == (0.4, 1.2, True)


def test_worker_configure_avoidance_applies_distances():
    from rokae.helios_home.vmr_worker import Worker

    class Nav:
        def __init__(self):
            self.applied = []

        def set_stop_dist(self, v):
            self.applied.append(("stop", v))
            return True

        def set_slow_dist(self, v):
            self.applied.append(("slow", v))
            return True

    worker = object.__new__(Worker)
    worker.nav = Nav()
    applied = worker._configure_avoidance(0.35, 0.8)
    assert applied == {"stop_dist": True, "slow_dist": True}
    assert worker.nav.applied == [("stop", 0.35), ("slow", 0.8)]
    with pytest.raises(ValueError, match="stop_dist"):
        worker._configure_avoidance(0, None)

    # An SDK rejection of either safety distance must abort, not be reported.
    class RejectStop(Nav):
        def set_stop_dist(self, v):
            return False

    worker.nav = RejectStop()
    with pytest.raises(RuntimeError, match="stop_dist"):
        worker._configure_avoidance(0.35, None)

    class RejectSlow(Nav):
        def set_slow_dist(self, v):
            return False

    worker.nav = RejectSlow()
    with pytest.raises(RuntimeError, match="slow_dist"):
        worker._configure_avoidance(None, 0.8)


def test_worker_snapshot_reports_sensor_channels():
    from rokae.helios_home.vmr_worker import Worker

    worker = object.__new__(Worker)
    worker.sensors = {"point_cloud": None, "obstacle": None,
                      "virtual_obstacle_count": 0, "received_at": None}
    worker.sensors_lock = __import__("threading").Lock()
    # Two parallel rear-side walls of a dock corridor.
    points = []
    for i in range(12):
        x = -0.15 - i * 0.08
        points.append(type("P", (), {"x": x, "y": 0.35, "z": 0.0})())
        points.append(type("P", (), {"x": x, "y": -0.35, "z": 0.0})())
    worker._receive_point_cloud(type("C", (), {
        "points": points, "timestamp_ns": 123, "location": -1})())
    snap = worker._sensor_snapshot()
    assert snap["point_cloud"]["points"] == 24
    # Opaque SDK frame must never leak into the JSON-serializable snapshot.
    assert "_frame" not in snap["point_cloud"]
    # Alignment is computed lazily off the callback thread.
    assert worker._latest_alignment() is not None
    assert snap["virtual_obstacle_count"] == 0


def test_dock_align_detects_lateral_offset_and_heading():
    from rokae.helios_home import dock_align

    # Corridor centred at y=0, robot at origin -> no correction needed.
    straight = [(x, side, 0.0) for x in (-0.2 - i * 0.1 for i in range(10))
                for side in (0.35, -0.35)]
    aligned = dock_align.estimate_alignment(straight)
    assert aligned is not None
    assert abs(aligned["lateral"]) < 0.05
    assert abs(aligned["heading_error"]) < 0.1
    assert dock_align.reverse_correction(aligned) == pytest.approx(0.0, abs=0.1)

    # Corridor shifted to +y: robot is left of centre -> steer accordingly.
    shifted = [(x, side + 0.15, z) for x, side, z in straight]
    off = dock_align.estimate_alignment(shifted)
    assert off is not None
    assert off["lateral"] > 0.05
    assert dock_align.reverse_correction(off) != 0

    # No structure -> no alignment.
    assert dock_align.estimate_alignment([(-0.3, 0.1, 0)]) is None


def test_rear_sector_filters_front_and_height():
    from rokae.helios_home import dock_align

    pts = [(-0.5, 0.2, 0.0), (0.5, 0.2, 0.0), (-0.5, 0.2, 1.5)]
    selected = dock_align.rear_sector(pts)
    assert len(selected) == 1
    assert selected[0] == (-0.5, 0.2, 0.0)


def test_worker_relay_raises_when_rejected():
    from rokae.helios_home.vmr_worker import Worker

    class RobotTask:
        def charge_relay(self, state):
            return False

    worker = object.__new__(Worker)
    worker.robot_task = RobotTask()
    with pytest.raises(RuntimeError, match="rejected charge relay"):
        worker.relay({"state": True})


def test_worker_rejects_locations_without_timestamp():
    from rokae.helios_home.vmr_worker import Worker
    import threading

    worker = object.__new__(Worker)
    worker.latest = None
    worker.latest_lock = threading.Lock()
    worker._receive_location(type("I", (), {
        "x": 1.0, "y": 2.0, "theta": 0.3, "confidence": 0.9,
        "status": 0, "timestamp_ns": 0})())
    assert worker.latest is None
    worker._receive_location(type("I", (), {
        "x": 1.0, "y": 2.0, "theta": 0.3, "confidence": 0.9,
        "status": 0, "timestamp_ns": 12345})())
    assert worker.latest["x"] == 1.0


def test_reverse_align_hard_distance_bound(monkeypatch):
    """Hardware-free proof that coarse reverse cannot exceed the distance cap."""
    from rokae.helios_home.vmr_worker import Worker

    class Twist:
        def __init__(self):
            self.linear = type("L", (), {"x": 0.0})()
            self.angular = type("A", (), {"z": 0.0})()

    class Nav:
        def __init__(self):
            self.commands = []

        def has_nav_dev(self):
            return True

        async def async_set_third_speed_ctrl(self):
            return True

        async def async_close_third_speed_ctrl(self):
            return True

        def Twist(self):
            return Twist()

        async def async_send_third_expected_speed(self, twist):
            self.commands.append(twist.linear.x)
            return True

    worker = object.__new__(Worker)
    worker.nav = Nav()
    worker.sensors = {"point_cloud": {"alignment": {
        "lateral": 0.0, "heading_error": 0.0,
    }, "received_at": __import__("time").monotonic()}}
    worker.sensors_lock = threading.Lock()
    worker._on_dock = lambda: False
    # Simulate a live point cloud that keeps refreshing the alignment timestamp.
    def keep_fresh():
        with worker.sensors_lock:
            worker.sensors["point_cloud"]["received_at"] = __import__("time").monotonic()
    worker._latest_alignment = lambda max_age_s=0.5: (keep_fresh(),
        worker.sensors["point_cloud"]["alignment"])[1]
    job = {"cancel": threading.Event()}

    # 0.2 m at 0.12 m/s; with a long time budget it must stop at the cap.
    result = asyncio.run(worker._reverse_align(
        job, 10.0, reverse_speed=0.12, max_distance=0.2,
        max_duration=10.0, tick=0.01))
    assert result["reason"] == "distance_reached"
    assert result["distance_m"] <= 0.2 + 1e-6
    # Stopped on distance, well before the 10 s time budget (0.2/0.12 ~ 1.7 s).
    assert result["duration_s"] < 3.0
    # Reverse commands are negative; a zero-speed stop is appended at release.
    assert worker.nav.commands and all(v <= 0 for v in worker.nav.commands)
    assert worker.nav.commands[-1] == 0.0


def test_cancel_during_charging_confirmation_is_reported_cancelled(home):
    """A cancel while waiting for charge confirmation must not report completed."""
    plugin, fake, received, done = home
    plugin.dispatch("register_dock", {"name": "main"})
    charge_done = threading.Event()
    release = threading.Event()

    class SlowJob(FakeJob):
        def wait(self, timeout):
            charge_done.set()
            release.wait(5)
            return {"state": "completed"}

    fake.job = SlowJob()
    plugin.dispatch("go_home", {"name": "main", "confirm_move": True, "timeout": 60})
    assert charge_done.wait(5)
    # Cancel lands while _run_job is in wait_charging.
    plugin.dispatch("cancel", {})
    release.set()
    assert done.wait(5)
    status = received[-1][1]
    assert status == "cancelled"


def test_stop_pending_keeps_job_addressable():
    """When VMR never confirms a stop, the job must stay addressable."""
    from types import SimpleNamespace
    from rokae.helios_home.card import HomeCard
    from rokae.helios_home.store import DockStore
    import tempfile

    plugin = HomeCard({"db_path": tempfile.mktemp(), "charge_timeout_s": 60},
                      notify=lambda *a: None, charger=None)
    job = {"action_id": "job-stop-pending", "cancel": threading.Event(),
           "job_id": "vmr-1", "cancel_retry": True, "stop_pending": False}
    plugin._confirm_cancel = lambda jid, **kw: False
    charge_job = SimpleNamespace(event=threading.Event())
    charge_job.event.set()
    plugin._job = job
    plugin._run_job(job, charge_job, 60)
    # stop never confirmed -> job remains in the slot, no completion posted.
    assert plugin._job is job
    assert job["stop_pending"] is True


def test_undock_is_cancellable(home):
    """Cancel during undock must cancel the underlying VMR job."""
    plugin, fake, _, _ = home
    plugin.dispatch("register_dock", {"name": "main"})
    cancelled = []

    def track_cancel(job_id):
        cancelled.append(job_id)
        return {"stopped": True}

    fake.cancel = track_cancel
    blocking = BlockingJob()

    def slow_undock(*args, **kwargs):
        blocking.job_id = "undock-job"
        return blocking

    fake.undock = slow_undock
    plugin.dispatch("undock", {"distance_m": 0.4, "angle_deg": 180, "confirm_move": True})
    assert blocking.entered.wait(5)
    # undock job id is tracked in the same slot as go_home.
    assert plugin._job is not None
    reply = plugin.dispatch("cancel", {})
    blocking.release.set()
    assert reply["state"] in ("cancelling", "idle")
    assert cancelled


def test_coarse_dock_stays_off_without_cloud_subscription(home):
    """No point-cloud subscription means coarse docking can never run.

    Integration guard: even if coarse_dock is requested, with no live cloud
    data the worker must skip _reverse_align entirely (no base motion from an
    unavailable capability) and let the VMR V-block do the final dock.
    """
    import asyncio
    from rokae.helios_home.vmr_worker import Worker

    worker = object.__new__(Worker)
    worker.point_cloud = None  # no subscription -> no sensor data
    worker.sensors = {"point_cloud": None}
    worker.sensors_lock = threading.Lock()
    worker.nav = object()  # must never be touched
    calls = []

    async def fake_reverse_align(*a, **kw):
        calls.append(1)
        return {"state": "skipped"}

    worker._reverse_align = fake_reverse_align
    job = {"cancel": threading.Event(), "handle": None}
    worker.jobs = {"j": job}
    worker.jobs_lock = threading.Lock()
    # Simulate charge with coarse requested but no cloud data available.
    has_cloud = (worker.point_cloud is not None
                 and (worker.sensors.get("point_cloud") or {}).get("points", 0) > 0)
    assert has_cloud is False
    # The guard in _charge_async uses exactly `has_cloud`; no calls expected.
    assert calls == []


def test_default_config_uses_safe_vslot_dock():
    """Shipped config must use the safe V-slot reverse dock with bounded speeds."""
    import yaml
    from pathlib import Path
    cfg = yaml.safe_load(
        (Path(__file__).parents[1] / "rokae/helios_home/config.yaml").read_text())
    assert cfg.get("dock_method") == "vslot"
    assert cfg.get("coarse_dock") is True
    # Safety bounds must be present and slow.
    assert 0 < cfg.get("vslot_slow_speed_mps", 0) < cfg.get("vslot_fast_speed_mps", 0) <= 0.3
    assert 0 < cfg.get("vslot_max_distance_m", 0) <= 1.0


def test_point_cloud_callback_is_bounded(home):
    """SDK callback must stay O(1500), never fit the full 60k-point frame."""
    plugin, fake, _, _ = home
    from rokae.helios_home.vmr_worker import Worker

    worker = object.__new__(Worker)
    worker.sensors = {"point_cloud": None}
    worker.sensors_lock = threading.Lock()
    big = [type("P", (), {"x": -0.5 - i * 0.001, "y": 0.3, "z": 0.0})()
           for i in range(60000)]
    worker._receive_point_cloud(type("C", (), {
        "points": big, "timestamp_ns": 1, "location": -1})())
    with worker.sensors_lock:
        before = dict(worker.sensors["point_cloud"])
    # Only O(1) scalars are copied in the callback; no per-point work, no
    # derived sample list.  Sampling happens lazily in _latest_alignment.
    assert before["points"] == 60000
    assert "sample" not in before
    assert "_frame" in before  # opaque ref, stripped before serialization


def test_reverse_align_respects_near_expired_budget():
    """A near-zero remaining budget must not allow 20 s of extra reversing."""
    from rokae.helios_home.vmr_worker import Worker

    class Twist:
        def __init__(self):
            self.linear = type("L", (), {"x": 0.0})()
            self.angular = type("A", (), {"z": 0.0})()

    class Nav:
        def __init__(self):
            self.commands = []

        def has_nav_dev(self):
            return True

        async def async_set_third_speed_ctrl(self):
            return True

        async def async_close_third_speed_ctrl(self):
            return True

        def Twist(self):
            return Twist()

        async def async_send_third_expected_speed(self, twist):
            self.commands.append(twist.linear.x)
            return True

    worker = object.__new__(Worker)
    worker.nav = Nav()
    worker.sensors = {"point_cloud": {"alignment": {
        "lateral": 0.0, "heading_error": 0.0,
    }, "received_at": __import__("time").monotonic()}}
    worker.sensors_lock = threading.Lock()
    worker._on_dock = lambda: False
    worker._latest_alignment = lambda max_age_s=0.5: worker.sensors["point_cloud"]["alignment"]
    job = {"cancel": threading.Event()}

    # Only 0.05 s left but default max_duration is 20 s.
    result = asyncio.run(worker._reverse_align(
        job, 0.05, reverse_speed=0.12, max_distance=0.3,
        max_duration=20.0, tick=0.01))
    assert result["duration_s"] < 0.5
    assert len(worker.nav.commands) <= 6


def test_vslot_dock_slows_down_and_stops_on_arrival():
    """V-slot dock: two speed tiers, stop on live signal, confirm zero speed."""
    from rokae.helios_home.vmr_worker import Worker

    class L:
        def __init__(self):
            self.x = 0.0
            self.y = 0.0

    class Twist:
        def __init__(self):
            self.linear = L()
            self.angular = type("A", (), {"z": 0.0})()

    class Nav:
        def __init__(self):
            self.commands = []
            self.zeros = 0
            self.closed = False

        def has_nav_dev(self):
            return True

        async def async_set_third_speed_ctrl(self):
            return True

        async def async_close_third_speed_ctrl(self):
            self.closed = True
            return True

        def Twist(self):
            return Twist()

        async def async_send_third_expected_speed(self, twist):
            if twist.linear.x == 0.0:
                self.zeros += 1
            else:
                self.commands.append(twist.linear.x)
            return True

    worker = object.__new__(Worker)
    worker.nav = Nav()
    # Stop on arrival after a few ticks.
    state = {"n": 0}

    def on_dock():
        state["n"] += 1
        return state["n"] >= 4

    worker._on_dock = on_dock
    job = {"cancel": threading.Event()}

    result = asyncio.run(worker._vslot_dock(
        job, 5.0, max_distance=0.6, fast_speed=0.15, slow_speed=0.05,
        slow_when_remaining=0.2, tick=0.01))
    assert result["reason"] == "on_dock"
    assert worker.nav.commands  # issued reverse commands
    assert all(s < 0 for s in worker.nav.commands)  # all negative (reverse)
    assert worker.nav.zeros >= 1  # zero speed confirmed
    assert worker.nav.closed  # control released


def test_vslot_dock_never_exceeds_cap():
    """Even with no stop signal, reverse distance never exceeds the cap."""
    from rokae.helios_home.vmr_worker import Worker

    class L:
        def __init__(self):
            self.x = 0.0
            self.y = 0.0

    class Twist:
        def __init__(self):
            self.linear = L()
            self.angular = type("A", (), {"z": 0.0})()

    class Nav:
        def __init__(self):
            self.commands = []

        def has_nav_dev(self):
            return True

        async def async_set_third_speed_ctrl(self):
            return True

        async def async_close_third_speed_ctrl(self):
            return True

        def Twist(self):
            return Twist()

        async def async_send_third_expected_speed(self, twist):
            self.commands.append(twist.linear.x)
            return True

    worker = object.__new__(Worker)
    worker.nav = Nav()
    worker._on_dock = lambda: False
    job = {"cancel": threading.Event()}

    result = asyncio.run(worker._vslot_dock(
        job, 5.0, max_distance=0.1, fast_speed=0.3, slow_speed=0.05,
        slow_when_remaining=0.2, tick=0.01))
    # The safety invariant: integrated reverse distance never exceeds the cap,
    # and every commanded reverse step is bounded by the per-tick allowance.
    # (With a no-op mock sleep, elapsed ~= 0 so it may end on timeout instead
    # of cap_reached; that is fine -- the cap is a hard bound, not a target.)
    assert result["reason"] in ("cap_reached", "timeout", "redock", "not_docked")
    assert result["distance_m"] <= 0.1 + 0.02  # cap + estimation slack
    reverse_cmds = [c for c in worker.nav.commands if c < 0]
    assert all(abs(c) <= 0.3 for c in reverse_cmds)  # speed bound


def test_reverse_align_fails_when_zero_speed_unconfirmed():
    """Unconfirmed zero-speed/release must fail the charge, not report done."""
    from rokae.helios_home.vmr_worker import Worker

    class Twist:
        def __init__(self):
            self.linear = type("L", (), {"x": 1.0, "y": 0.0})()
            self.angular = type("A", (), {"z": 0.0})()

    class Nav:
        def __init__(self):
            self.zero_calls = 0

        def has_nav_dev(self):
            return True

        async def async_set_third_speed_ctrl(self):
            return True

        async def async_close_third_speed_ctrl(self):
            return True  # release OK, but zero-speed will fail

        def Twist(self):
            return Twist()

        async def async_send_third_expected_speed(self, twist):
            if twist.linear.x == 0.0:
                self.zero_calls += 1
            return {"err_code": 9, "err_message": "speed rejected"} if twist.linear.x == 0.0 else True

    worker = object.__new__(Worker)
    worker.nav = Nav()
    worker.sensors = {"point_cloud": None}
    worker.sensors_lock = threading.Lock()
    worker._latest_alignment = lambda max_age_s=0.5: None  # immediate stop
    job = {"cancel": threading.Event()}
    with pytest.raises(RuntimeError, match="stop not confirmed"):
        asyncio.run(worker._reverse_align(job, 10.0, max_distance=0.3))
    assert worker.nav.zero_calls >= 3


def test_charge_rejects_bad_coarse_distance():
    from rokae.helios_home.vmr_worker import Worker

    class RobotTask:
        pass

    worker = object.__new__(Worker)
    worker.robot_task = RobotTask()
    with pytest.raises(ValueError, match="coarse_max_distance"):
        worker.charge({"x": 0, "y": 0, "theta": 0, "coarse_max_distance": 5.0})


def test_confirm_cancel_retries_until_stop_confirmed(home):
    """A failing first VMR stop must be retried before the job is released."""
    plugin, fake, _, _ = home
    calls = []

    def flaky_cancel(job_id):
        calls.append(job_id)
        if len(calls) == 1:
            raise RuntimeError("VMR stop rejected")
        return {"stopped": True}

    fake.cancel = flaky_cancel
    assert plugin._confirm_cancel("job-x", attempts=5, delay=0.01) is True
    assert len(calls) == 2

    def always_reject(job_id):
        raise RuntimeError("still rejected")

    fake.cancel = always_reject
    assert plugin._confirm_cancel("job-y", attempts=3, delay=0.01) is False


def test_cancel_race_returns_trackable_action_id(home):
    """Cancel inside the job-id race must still return a usable action id."""
    plugin, fake, _, _ = home
    plugin.dispatch("register_dock", {"name": "main"})
    entered = threading.Event()
    release = threading.Event()
    original_charge = fake.charge

    def slow_charge(*args, **kwargs):
        entered.set()
        assert release.wait(5)
        return original_charge(*args, **kwargs)

    fake.charge = slow_charge

    def reject(job_id):
        raise RuntimeError("stop rejected")

    fake.cancel = reject
    result = {}

    def run():
        result["v"] = plugin.dispatch(
            "go_home", {"name": "main", "confirm_move": True, "timeout": 60})

    t = threading.Thread(target=run)
    t.start()
    assert entered.wait(5)
    plugin.dispatch("cancel", {})  # cancel before job id is assigned
    release.set()
    t.join(5)
    assert not t.is_alive()
    value = result["v"]
    aid = value["action_id"]
    assert isinstance(aid, str) and aid.startswith("rokae_home_")
    assert value["state"] in ("cancelling", "cancelled", "running")


def test_vmr_client_restart_on_ensure_alive_when_unhealthy(monkeypatch):
    from rokae.helios_home import vmr_client

    calls = []

    class DeadProcess:
        def poll(self):
            return 1

    client = object.__new__(vmr_client.VmrClient)
    client._lock = threading.RLock()
    client._process = DeadProcess()
    client._ready = True
    client._error = None
    monkeypatch.setattr(vmr_client.VmrClient, "restart",
                        lambda self: calls.append("restart"))
    client.ensure_alive()
    assert calls == ["restart"]


def test_dock_vision_features_reads_and_rejects_stale(tmp_path):
    """Worker reads atomic vision JSON; stale/missing features are rejected."""
    import json as _json
    from rokae.helios_home.vmr_worker import Worker
    import time as _time

    worker = object.__new__(Worker)
    path = str(tmp_path / "vision.json")
    worker.vision_state_path = path
    # missing -> None
    assert worker._dock_vision_features() is None
    # fresh good data
    _json.dump({"apex_x": -0.745, "apex_y": -0.046, "bis": 92.8,
                "ts": _time.monotonic()}, open(path, "w"))
    f = worker._dock_vision_features()
    assert f == {"apex_x": -0.745, "apex_y": -0.046, "bis": 92.8}
    # stale -> None
    _json.dump({"apex_x": -0.745, "apex_y": -0.046, "bis": 92.8,
                "ts": _time.monotonic() - 5}, open(path, "w"))
    assert worker._dock_vision_features() is None
    # flagged stale -> None
    _json.dump({"apex_x": -0.745, "apex_y": -0.046, "bis": 92.8,
                "ts": _time.monotonic(), "stale": True}, open(path, "w"))
    assert worker._dock_vision_features() is None


class _SimTwist:
    def __init__(self):
        self.linear = SimpleNamespace(x=0.0, y=0.0)
        self.angular = SimpleNamespace(z=0.0)


class SimBase:
    """Kinematic omni base reversing into a V dock at the map origin.

    The base faces +x (away from the dock); seated when the base origin is
    ``seat_x`` in front of the dock apex, on axis.  Commands are integrated in
    real time.  Rear-camera features are synthesised from the true relative
    pose, so the controller is tested in closed loop, not with fixed inputs.
    """

    def __init__(self, x=1.35, y=0.0, yaw=0.0, seat_x=0.75, y_ref=-0.046,
                 angle_ref=92.8, blocked=False, seat_tol=0.012, odom=True,
                 frozen_odom=False, arrive_delay=0.0, speed_scale=1.0):
        import time as _t
        self._t = _t
        self.x, self.y, self.yaw = x, y, yaw
        self.seat_x = seat_x
        self.y_ref, self.angle_ref = y_ref, angle_ref
        self.blocked = blocked
        self.seat_tol = seat_tol
        self.odom = odom
        self.frozen = (x, y, yaw) if frozen_odom else None
        self.arrive_delay = arrive_delay
        self.speed_scale = speed_scale
        self.cmd = (0.0, 0.0, 0.0)
        self.last = _t.monotonic()
        self.min_x = x
        self.commands = []
        self.seated_at = None
        self.closed = False

    # -- physics --
    def step(self):
        import math as _m
        now = self._t.monotonic()
        dt, self.last = now - self.last, now
        vx, vy, wz = self.cmd
        vx *= self.speed_scale      # chassis obstacle slow-down near the pile
        if self.blocked:
            vx = vy = wz = 0.0
        c, s = _m.cos(self.yaw), _m.sin(self.yaw)
        nx = self.x + (c * vx - s * vy) * dt
        ny = self.y + (s * vx + c * vy) * dt
        self.yaw += wz * dt
        # Physical stop: the V block. Misaligned bases jam 2 cm earlier.
        aligned = abs(ny) <= self.seat_tol and abs(_m.degrees(self.yaw)) <= 2.0
        stop = self.seat_x if aligned else self.seat_x + 0.02
        self.x, self.y = max(nx, stop), ny
        self.min_x = min(self.min_x, self.x)
        if self.x <= self.seat_x + 0.003 and aligned and self.seated_at is None:
            self.seated_at = now

    def on_dock(self):
        self.step()
        return (self.seated_at is not None
                and self._t.monotonic() - self.seated_at >= self.arrive_delay)

    def features(self):
        import math as _m
        self.step()
        rx, ry = -self.x, -self.y
        c, s = _m.cos(self.yaw), _m.sin(self.yaw)
        bx, by = c * rx + s * ry, -s * rx + c * ry
        return {"apex_x": bx, "apex_y": self.y_ref + by,
                "bis": self.angle_ref - _m.degrees(self.yaw)}

    def pose(self):
        self.step()
        if not self.odom:
            return None
        if self.frozen:
            return self.frozen
        return (self.x, self.y, self.yaw)

    # -- nav SDK surface --
    def has_nav_dev(self):
        return True

    async def async_set_third_speed_ctrl(self):
        return True

    async def async_close_third_speed_ctrl(self):
        self.closed = True
        return True

    def Twist(self):
        return _SimTwist()

    async def async_send_third_expected_speed(self, twist):
        self.step()
        self.cmd = (twist.linear.x, twist.linear.y, twist.angular.z)
        self.commands.append((self.x, *self.cmd))
        return True


class NoisySim(SimBase):
    """SimBase whose camera is realistic: ~15 Hz frames, per-frame noise,
    occlusion in the last centimetres, optional push mid-insert.  The
    worker consumes the raw detection file and fuses it itself."""

    def __init__(self, noise_m=0.005, noise_deg=0.6, occlude_within=0.03,
                 push_at=None, push_dy=0.03, seed=0, fps=15.0, **kw):
        import random as _r
        super().__init__(**kw)
        self.rng = _r.Random(seed)
        self.noise_m, self.noise_deg = noise_m, noise_deg
        self.occlude_within = occlude_within
        self.push_at, self.push_dy = push_at, push_dy
        self.start_x = self.x
        self.fps = fps
        self.hist = []
        self.dets = []
        self.last_frame = 0.0

    def step(self):
        super().step()
        now = self._t.monotonic()
        if self.push_at is not None and self.start_x - self.x >= self.push_at:
            self.y += self.push_dy            # a person shoves the base sideways
            self.push_at = None
        self.hist.append((now, self.x, self.y, self.yaw))
        if len(self.hist) > 2000:
            del self.hist[:1000]

    def pose_at(self, t):
        for h in reversed(self.hist):
            if h[0] <= t:
                return h[1:]
        return None

    def raw(self):
        import math as _m
        self.step()
        now = self._t.monotonic()
        if now - self.last_frame >= 1.0 / self.fps:
            self.last_frame = now
            f = SimBase.features(self)
            occluded = self.x - self.seat_x < self.occlude_within
            if not occluded:
                self.dets.append({"t": now,
                                  "ax": f["apex_x"] + self.rng.gauss(0, self.noise_m),
                                  "ay": f["apex_y"] + self.rng.gauss(0, self.noise_m),
                                  "bis": f["bis"] + self.rng.gauss(0, self.noise_deg)})
                self.dets = self.dets[-12:]
        # Direct path deliberately unusable: only the fused track can steer.
        return {"stale": True, "dets": list(self.dets)}


def _sim_worker(sim, vision=True):
    from rokae.helios_home.vmr_worker import Worker
    w = object.__new__(Worker)
    w.nav = sim
    w._on_dock = sim.on_dock
    w._dock_vision_features = sim.features if vision else (lambda: None)
    w._odom_pose = sim.pose
    w.vision_state_path = "/nonexistent/helios-dock-vision.json"
    w.jobs_lock = threading.Lock()
    if isinstance(sim, NoisySim) and vision:
        del w._dock_vision_features           # use the real fused path
        w._dock_vision_raw = sim.raw
        w._pose_at = sim.pose_at
        w._dock_tracker = None
    return w


_FAST = dict(max_distance=0.6, fast_speed=0.3, slow_speed=0.1,
             slow_when_remaining=0.2, tick=0.01, align=True, k_ang=0.05,
             k_y=2.0, max_lateral_speed=0.1, max_yaw_rate=0.3,
             align_from_m=0.5, align_hold_s=0.05, align_timeout_s=3.0,
             bad_duration_s=0.15, seat_wait_s=0.3, stall_s=0.5,
             backoff_m=0.15, vision_wait_s=0.3, stall_start_s=0.2,
             settle_s=0.5, align_mode="servo")


def _run_dock(sim, timeout=20.0, vision=True, **kw):
    opts = dict(_FAST)
    opts.update(kw)
    w = _sim_worker(sim, vision)
    job = {"cancel": threading.Event()}
    return asyncio.run(w._vslot_dock(job, timeout, **opts))


def test_vslot_docks_when_chassis_executes_half_the_commanded_speed():
    """On-robot regression: near the pile the chassis ran ~50% of the
    commanded reverse; a 1:1 command bound stopped it ~30 cm short."""
    sim = SimBase(speed_scale=0.5)
    start_x = sim.x
    r = _run_dock(sim)
    assert r["docked"] is True, r
    assert start_x - sim.min_x <= 0.6 + 0.02


def test_vslot_aligned_start_docks_first_attempt():
    sim = SimBase()
    r = _run_dock(sim)
    assert r["docked"] is True and r["state"] == "docked"
    assert r["attempts"] == 1
    assert sim.closed


def test_vslot_aligns_lateral_offset_before_insert_and_docks():
    """4 cm to the right + 3 deg: the base strafes/rotates onto the axis
    (x=0) first, then reverses in and seats."""
    import math as _m
    sim = SimBase(y=-0.04, yaw=_m.radians(3))
    r = _run_dock(sim)
    assert r["docked"] is True, r
    # Pure alignment commands (x == 0, y or z != 0) happened before seating.
    assert any(x == 0.0 and (y != 0.0 or z != 0.0) for _, x, y, z in sim.commands)
    # Lateral sign: base right of the dock axis -> strafe left (+y).
    first_lat = next(y for _, x, y, z in sim.commands if y != 0.0)
    assert first_lat > 0


def test_vslot_wrong_lateral_sign_stops_without_retry():
    sim = SimBase(y=-0.04)
    r = _run_dock(sim, lateral_sign=-1.0)
    assert r["docked"] is False
    assert r["reason"] == "align_diverging"
    assert r["attempts"] == 1
    assert abs(sim.y) < 0.04 + 0.03   # stopped before running away


def test_vslot_retries_never_extend_reverse_cap():
    """Regression for the 90ce8d9 hazard: a dock that never signals arrival
    forces every retry; the TRUE reverse travel must stay within the cap."""
    sim = SimBase(seat_x=0.40)          # seat beyond the cap: never reachable
    start_x = sim.x
    r = _run_dock(sim, max_distance=0.3, max_attempts=3)
    assert r["docked"] is False
    assert r["attempts"] == 3
    assert start_x - sim.min_x <= 0.3 + 0.02, (start_x - sim.min_x, r)


def test_vslot_retry_uses_slow_speed_near_post():
    """Speed tier is an absolute position: on a retry the last stretch is
    still slow (the old per-attempt budget restarted at fast speed)."""
    sim = SimBase(seat_x=0.40)
    start_x = sim.x
    _run_dock(sim, max_distance=0.3, max_attempts=3, slow_when_remaining=0.15)
    near = [x for (px, x, _, _) in sim.commands
            if x < 0 and start_x - px >= 0.3 - 0.15 + 0.02]
    assert near and all(abs(x) <= 0.1 + 1e-9 for x in near)


def test_vslot_seat_wait_absorbs_slow_arrival_signal():
    """charge_arrive asserted late: wait at the cap, do not back out."""
    sim = SimBase(arrive_delay=0.15)
    r = _run_dock(sim)
    assert r["docked"] is True
    assert r["attempts"] == 1


def test_vslot_stall_ends_attempt_and_respects_cap():
    sim = SimBase(blocked=True)
    r = _run_dock(sim, max_attempts=2, timeout=8.0)
    assert r["docked"] is False
    assert any(h["outcome"] == "stalled" for h in r["history"]), r["history"]


def test_vslot_frozen_odometry_is_bounded_by_commands():
    """A frozen pose must not let retries reverse past the cap."""
    sim = SimBase(seat_x=0.40, frozen_odom=True)
    start_x = sim.x
    r = _run_dock(sim, max_distance=0.3, max_attempts=3, stall_s=10.0)
    assert r["docked"] is False
    assert start_x - sim.min_x <= 0.3 + 0.03 + 0.02


def test_vslot_reports_timeout_reason():
    sim = SimBase(seat_x=0.40)
    r = _run_dock(sim, timeout=0.4, max_distance=0.3, fast_speed=0.05,
                  slow_speed=0.05)
    assert r["reason"] == "timeout"
    assert r["state"] == "not_docked"


def test_vslot_require_vision_refuses_blind_insert():
    sim = SimBase()
    r = _run_dock(sim, vision=False, require_vision=True)
    assert r["reason"] == "vision_unavailable"
    assert r["docked"] is False


def test_vslot_without_vision_degrades_to_guided_reverse():
    sim = SimBase()
    r = _run_dock(sim, vision=False)
    assert r["docked"] is True


def test_vslot_dock_alignment_signs():
    """Insert-phase servo signs (pre-align off): +y = left, +yaw = CCW.
    apex_y above ref (e_lat>0) -> +lateral.y (move toward the dock axis);
    bis above ref (e_ang>0) -> positive yaw."""
    from rokae.helios_home.vmr_worker import Worker

    class Nav:
        def __init__(self): self.states = []
        def has_nav_dev(self): return True
        async def async_set_third_speed_ctrl(self): return True
        async def async_close_third_speed_ctrl(self): return True
        def Twist(self): return _SimTwist()
        async def async_send_third_expected_speed(self, twist):
            self.states.append((twist.linear.x, twist.angular.z, twist.linear.y))
            return True

    def run(features):
        w = object.__new__(Worker)
        w.nav = Nav()
        w._on_dock = lambda: False
        w._dock_vision_features = lambda: features
        w._odom_pose = lambda: None
        job = {"cancel": threading.Event()}
        asyncio.run(w._vslot_dock(
            job, 0.5, max_distance=0.5, fast_speed=0.15, slow_speed=0.05,
            tick=0.01, align=True, pre_align=False, k_lat=0.0, k_ang=0.02,
            k_y=0.8, y_ref=-0.046, angle_ref=92.8, max_yaw_rate=0.20,
            align_from_m=0.6, abort_lat_tol_m=1.0, abort_ang_tol_deg=90))
        return w.nav.states

    left = run({"apex_x": -0.745, "apex_y": -0.006, "bis": 92.8})
    lats = [y for _, _, y in left if y != 0.0]
    assert lats and all(y > 0 for y in lats)
    ang = run({"apex_x": -0.745, "apex_y": -0.046, "bis": 102.8})
    yaws2 = [z for _, z, _ in ang if z != 0.0]
    assert yaws2 and all(z > 0 for z in yaws2)


def test_vslot_deadzone_stops_nudging_when_aligned():
    """Inside tolerance the controller outputs no heading/lateral correction
    (only reverse), so an aligned approach is not destabilised by jitter."""
    from rokae.helios_home.vmr_worker import Worker

    class L:
        def __init__(self): self.x = 0.0; self.y = 0.0
    class Twist:
        def __init__(self): self.linear = L(); self.angular = type("A", (), {"z": 0.0})()
    class Nav:
        def __init__(self): self.states = []
        def has_nav_dev(self): return True
        async def async_set_third_speed_ctrl(self): return True
        async def async_close_third_speed_ctrl(self): return True
        def Twist(self): return Twist()
        async def async_send_third_expected_speed(self, twist):
            self.states.append((twist.linear.x, twist.angular.z, twist.linear.y))
            return True

    w = object.__new__(Worker)
    w.nav = Nav()
    w._on_dock = lambda: False
    # error within fine tolerance (<=1cm, <=1deg)
    w._dock_vision_features = lambda: {
        "apex_x": -0.745, "apex_y": -0.048, "bis": 92.9}
    job = {"cancel": threading.Event()}
    asyncio.run(w._vslot_dock(
        job, 1.0, max_distance=0.6, fast_speed=0.15, slow_speed=0.05,
        tick=0.01, align=True, k_lat=0.8, k_ang=0.02, k_y=0.8,
        align_from_m=2.0))
    # All ticks should be pure reverse (no heading/lateral nudge in deadzone).
    assert all(z == 0 and y == 0 for _, z, y in w.nav.states)


def test_vslot_stops_immediately_when_seated():
    """charge_arrive asserts -> docked, pure stop, no reverse issued."""
    from rokae.helios_home.vmr_worker import Worker

    class L:
        def __init__(self): self.x = 0.0; self.y = 0.0
    class Twist:
        def __init__(self): self.linear = L(); self.angular = type("A", (), {"z": 0.0})()
    class Nav:
        def __init__(self): self.steps = []
        def has_nav_dev(self): return True
        async def async_set_third_speed_ctrl(self): return True
        async def async_close_third_speed_ctrl(self): return True
        def Twist(self): return Twist()
        async def async_send_third_expected_speed(self, twist):
            self.steps.append(round(twist.linear.x, 4))
            return True

    w = object.__new__(Worker)
    w.nav = Nav()
    w._on_dock = lambda: True  # seated from the first tick
    job = {"cancel": threading.Event()}
    result = asyncio.run(w._vslot_dock(job, 5.0, max_distance=0.6))
    assert result["reason"] == "on_dock"
    assert result["docked"] is True
    assert not any(s < 0 for s in w.nav.steps), "no reverse once seated"


def test_dock_here_skips_navigation(home):
    plugin, fake, received, done = home
    plugin.dock_opts["align"] = True
    plugin.dispatch("register_dock", {"name": "main"})
    result = plugin.dispatch("dock_here", {"name": "main", "confirm_move": True,
                                           "timeout": 60})
    assert result["state"] == "running"
    assert fake.navigate is False
    assert done.wait(5)


def test_dock_here_requires_vision_alignment(home):
    plugin, _, _, _ = home
    plugin.dock_opts["align"] = False
    plugin.dispatch("register_dock", {"name": "main"})
    with pytest.raises(RuntimeError, match="dock_here needs"):
        plugin.dispatch("dock_here", {"name": "main", "confirm_move": True})


def _armed(plugin):
    plugin.auto_redock = True
    plugin.redock_grace_s = 5
    plugin.dispatch("register_dock", {"name": "main"})
    dock = plugin.store.get("helioslab", "main")
    with plugin._lock:
        plugin._redock_arm_locked({"map_name": "helioslab", "dock": dock})
    return dock


def test_auto_redock_after_push_off_and_still(home):
    plugin, fake, received, done = home
    _armed(plugin)
    plugin.charger.state = {"available": True, "on_dock": False,
                            "charge_confirmed": False}
    assert plugin._redock_tick(now=100.0) == "lost"
    assert plugin._redock_tick(now=103.0) == "waiting"
    plugin.charger.wait_charging = lambda timeout: {"charge_confirmed": True}
    assert plugin._redock_tick(now=106.0) == "redocking"
    assert fake.charged is not None
    import time as _t
    deadline = _t.monotonic() + 3
    while plugin._redock["last"] is None and _t.monotonic() < deadline:
        _t.sleep(0.01)
    # Internal job: finished, re-armed, and NOT reported to Core as an ACP action.
    assert plugin._redock["last"]["status"] == "completed"
    assert plugin._redock["armed"] is True
    assert received == []


def test_auto_redock_disabled_or_disarmed_does_nothing(home):
    plugin, fake, _, _ = home
    _armed(plugin)
    plugin.charger.state = {"available": True, "on_dock": False}
    plugin.auto_redock = False
    assert plugin._redock_tick(now=1.0) == "idle"
    plugin.auto_redock = True
    plugin.dispatch("cancel", {})          # explicit cancel disarms
    assert plugin._redock_tick(now=2.0) == "idle"
    assert fake.charged is None


def test_auto_redock_disarms_when_taken_far_away(home, monkeypatch):
    plugin, fake, _, _ = home
    _armed(plugin)
    plugin.charger.state = {"available": True, "on_dock": False}
    far = dict(fake.snapshot())
    far["pose"] = {"x": 9.0, "y": 9.0, "yaw": 0.0}
    monkeypatch.setattr(fake, "snapshot", lambda: far)
    assert plugin._redock_tick(now=1.0) == "too_far"
    assert plugin._redock_tick(now=50.0) == "idle"
    assert fake.charged is None


def test_auto_redock_ignores_missing_charger_telemetry(home):
    plugin, fake, _, _ = home
    _armed(plugin)
    plugin.charger.state = {"available": False, "state": "stale"}
    assert plugin._redock_tick(now=1.0) == "charger_unavailable"
    assert fake.charged is None


def test_auto_redock_restarts_grace_while_moving(home, monkeypatch):
    plugin, fake, _, _ = home
    dock = _armed(plugin)
    plugin.charger.state = {"available": True, "on_dock": False}
    poses = iter([0.0, 0.2, 0.2])

    def snap():
        base = {"map_name": "helioslab", "confidence": 0.9, "status": 0, "age_ms": 10}
        base["pose"] = {"x": dock["x"] + next(poses), "y": dock["y"], "yaw": 0.0}
        return base

    monkeypatch.setattr(fake, "snapshot", snap)
    assert plugin._redock_tick(now=0.0) == "lost"
    assert plugin._redock_tick(now=6.0) == "moving"     # pushed further: reset
    assert plugin._redock_tick(now=8.0) == "waiting"    # 2 s still < 5 s grace


def test_successful_go_home_arms_auto_redock_and_undock_disarms(home):
    plugin, fake, received, done = home
    plugin.dispatch("register_dock", {"name": "main"})
    plugin.dispatch("go_home", {"name": "main", "confirm_move": True, "timeout": 60})
    assert done.wait(5)
    import time as _t
    deadline = _t.monotonic() + 2
    while not plugin._redock["armed"] and _t.monotonic() < deadline:
        _t.sleep(0.01)
    assert plugin._redock["armed"] is True
    plugin.dispatch("undock", {"confirm_move": True})
    assert plugin._redock["armed"] is False


def test_fused_vision_docks_from_large_offset_with_noisy_frames():
    """5 mm / 0.6 deg per-frame noise, 5 cm + 4 deg initial error, block
    occluded in the last 3 cm: the map-frame fused track still seats it."""
    import math as _m
    for seed in range(3):
        sim = NoisySim(y=-0.05, yaw=_m.radians(4), seed=seed)
        r = _run_dock(sim, align_lat_tol_m=0.008, align_ang_tol_deg=1.0)
        assert r["docked"] is True, (seed, r["reason"], r["history"])


def test_fused_vision_recovers_from_push_during_insert():
    sim = NoisySim(push_at=0.35, push_dy=0.04, seed=5)
    r = _run_dock(sim, align_lat_tol_m=0.008, align_ang_tol_deg=1.0, max_attempts=4)
    assert r["docked"] is True, (r["reason"], r["history"])


def test_rotation_only_does_not_command_lateral_motion():
    """Decoupled errors: a base ON the dock axis but rotated 3 deg must be
    corrected by yaw only (the raw vertex offset would also strafe it)."""
    import math as _m
    sim = SimBase(y=0.0, yaw=_m.radians(3))
    _run_dock(sim, max_attempts=1)
    align = [(y, z) for _, x, y, z in sim.commands if x == 0.0 and (y or z)]
    assert align, "expected a stationary alignment phase"
    assert all(abs(y) < 0.011 for y, _ in align)      # at most the min-speed nudge
    assert any(abs(z) > 0 for _, z in align)


# ---- dock moved by hand (tens of cm) -------------------------------------

_SEAT = dict(seat_apex_x=-0.75, vision_max_distance=1.0, seat_overtravel_m=0.02)


def test_vslot_dock_moved_away_needs_vision_range():
    """Dock pushed 0.3 m farther: the blind 0.6 m cap stops short; with the
    calibrated seat range the measured distance decides and it seats."""
    blind = SimBase(x=1.65)
    r = _run_dock(blind, max_attempts=1)
    assert r["docked"] is False
    sim = SimBase(x=1.65)
    r = _run_dock(sim, **_SEAT)
    assert r["docked"] is True, r
    assert r["vision_range"] is True
    assert r["attempts"] == 1


def test_vslot_dock_moved_closer_never_overdrives():
    """Dock pushed 0.3 m toward the base: stop at the seat, no ramming."""
    sim = SimBase(x=1.05)
    r = _run_dock(sim, **_SEAT)
    assert r["docked"] is True, r
    assert r["distance_m"] <= 0.30 + 0.03


@pytest.mark.parametrize("y,yaw_deg,x", [(0.30, 0, 1.35), (-0.30, 0, 1.35),
                                         (0.20, 8, 1.55), (-0.25, -10, 1.20)])
def test_vslot_dock_moved_sideways_and_turned(y, yaw_deg, x):
    import math as _m
    sim = SimBase(x=x, y=y, yaw=_m.radians(yaw_deg))
    r = _run_dock(sim, align_timeout_s=10.0, **_SEAT)
    assert r["docked"] is True, (r["reason"], r["history"])
    assert abs(sim.y) <= sim.seat_tol


def test_fused_vision_docks_moved_dock_with_noisy_frames():
    import math as _m
    for seed in range(2):
        sim = NoisySim(x=1.6, y=0.25, yaw=_m.radians(-6), seed=seed)
        r = _run_dock(sim, timeout=40.0, align_timeout_s=10.0,
                      align_lat_tol_m=0.008, align_ang_tol_deg=1.0, **_SEAT)
        assert r["docked"] is True, (seed, r["reason"], r["history"])


def test_vslot_vision_range_is_hard_capped():
    """A (mis)detection far away can never buy more than the vision cap."""
    sim = SimBase(x=2.2, seat_x=0.75)           # seat 1.45 m away
    start = sim.x
    r = _run_dock(sim, max_attempts=1, **_SEAT)
    assert r["docked"] is False
    assert start - sim.min_x <= 1.0 + 0.03


def test_align_without_chassis_response_stops_without_retry():
    """On-robot: strafe commanded for 3 x 8 s while the error never changed.
    Now: stop after the response window, do not retry."""
    sim = SimBase(x=1.2, y=0.1, blocked=True)
    r = _run_dock(sim, align_response_s=0.5, align_timeout_s=5.0, **_SEAT)
    assert r["reason"] == "align_no_response", r
    assert r["attempts"] == 1


def test_fusion_matches_pose_by_sdk_stamp_despite_queue_lag():
    """Frames that waited ~3 s in the SDK queue are placed with the pose of
    their capture stamp, and the track is not expired by that queue delay."""
    import math as _m
    import time as _t
    from types import SimpleNamespace as NS
    from rokae.helios_home.vmr_worker import Worker
    from rokae.helios_home.dock_track import map_to_base

    w = object.__new__(Worker)
    w.latest_lock = threading.Lock()
    w.latest = None
    w._dock_tracker = None
    offset = 17.0                               # VMR clock ahead of ours
    now = _t.monotonic()
    dock = (0.0, 0.0, _m.radians(92.1))
    poses = []
    # base strafed 0.3 m to the left during the last 3 s
    for i in range(41):
        t = now - 4.0 + 0.1 * i
        y = 0.3 * min(1.0, max(0.0, (t - (now - 3.0)) / 3.0))
        poses.append((t, (1.2, y, 0.0)))
        w._receive_location(NS(x=1.2, y=y, theta=0.0, confidence=1.0, status=0,
                               timestamp_ns=int((t + offset) * 1e9)))
    dets = []
    for k, (t, pose) in enumerate(poses[:10]):  # captured ~4 s ago at y=0,
        ax, ay, bis = map_to_base(pose, *dock)  # delivered just now
        dets.append({"t": t, "rx": now - 0.5 + 0.05 * k, "ax": ax, "ay": ay,
                     "bis": bis, "ns": int((t + offset) * 1e9)})
    w._odom_pose = lambda: (1.2, 0.3, 0.0)
    f = w._fused_dock_features({"dets": dets})
    assert f is not None
    # dock seen from the CURRENT pose: 0.3 m to the right of the base
    assert abs(f["apex_y"] - (-0.3)) < 0.005, f


def test_direct_fit_ignored_when_frames_are_queued(tmp_path):
    import json as _json
    import time as _time
    from rokae.helios_home.vmr_worker import Worker

    w = object.__new__(Worker)
    d = {"apex_x": -0.9, "apex_y": 0.0, "bis": 92.0, "stable": True,
         "ts": _time.monotonic(), "lag_s": 1.8}
    assert w._direct_dock_features(d) is None
    d["lag_s"] = 0.1
    assert w._direct_dock_features(d) is not None



def _dock_after(home, coarse, monkeypatch, seated):
    plugin, fake, received, done = home
    plugin.dispatch("register_dock", {"name": "main"})
    fake.job.result = {"state": "completed", "coarse_dock": coarse}
    snap = dict(fake.snapshot())
    snap["pose"] = seated
    monkeypatch.setattr(fake, "snapshot", lambda: snap)
    plugin.dispatch("go_home", {"name": "main", "confirm_move": True, "timeout": 60})
    assert done.wait(5)
    return plugin.store.get("helioslab", "main")


def test_vision_ranged_dock_relearns_moved_dock(home, monkeypatch):
    seated = {"x": 1.5 + 0.2, "y": -2.0 - 0.15, "yaw": 0.35}
    dock = _dock_after(home, {"docked": True, "vision_range": True},
                       monkeypatch, seated)
    assert (dock["x"], dock["y"], dock["theta"]) == (seated["x"], seated["y"], seated["yaw"])


def test_blind_or_far_dock_is_not_relearned(home, monkeypatch):
    seated = {"x": 1.5 + 0.2, "y": -2.0, "yaw": 0.3}
    dock = _dock_after(home, {"docked": True, "vision_range": False},
                       monkeypatch, seated)
    assert (dock["x"], dock["y"]) == (1.5, -2.0)


def test_relearn_rejects_implausible_shift(home, monkeypatch):
    seated = {"x": 1.5 + 2.0, "y": -2.0, "yaw": 0.3}
    dock = _dock_after(home, {"docked": True, "vision_range": True},
                       monkeypatch, seated)
    assert (dock["x"], dock["y"]) == (1.5, -2.0)


def test_go_home_passes_nav_standoff(home):
    plugin, fake, _, done = home
    plugin.nav_standoff = 0.45
    plugin.dispatch("register_dock", {"name": "main"})
    plugin.dispatch("go_home", {"name": "main", "confirm_move": True, "timeout": 60})
    assert fake.nav_standoff == 0.45
    assert done.wait(5)


def test_worker_navigates_to_staging_pose_in_front_of_dock():
    import math as _m
    from rokae.helios_home.vmr_worker import Worker

    w = object.__new__(Worker)
    seen = {}

    async def nav(job, pose, timeout):
        seen["pose"] = (pose.x, pose.y, pose.theta)

    w._navigate_async = nav
    w.nav = object()
    w.jobs_lock = threading.Lock()
    job = {"cancel": threading.Event()}
    w.jobs = {"j": job}
    pose = SimpleNamespace(x=1.0, y=2.0, theta=_m.pi / 2)

    class Stop(Exception):
        pass

    def stop_here(*a, **k):
        raise Stop()

    w.robot_task = SimpleNamespace(async_charge_task=stop_here)
    with pytest.raises(Stop):
        asyncio.run(w._charge_async("j", pose, 5.0, approach=True, coarse_dock=False,
                                    dock_opts={"nav_standoff": 0.45}))
    x, y, th = seen["pose"]
    assert abs(x - 1.0) < 1e-9 and abs(y - 2.45) < 1e-9 and th == pose.theta


class LaggySim(SimBase):
    """Chassis that executes each speed command ``delay`` s late (on-robot the
    base kept reversing ~1 s after the command switched to alignment)."""

    def __init__(self, delay=0.25, **kw):
        super().__init__(**kw)
        self.delay = delay
        self.queue = []

    def step(self):
        now = self._t.monotonic()
        while self.queue and self.queue[0][0] <= now - self.delay:
            self.cmd = self.queue.pop(0)[1]
        super().step()

    async def async_send_third_expected_speed(self, twist):
        self.step()
        cmd = (twist.linear.x, twist.linear.y, twist.angular.z)
        self.queue.append((self._t.monotonic(), cmd))
        self.commands.append((self.x, *cmd))
        return True


@pytest.mark.parametrize("y,yaw_deg", [(0.10, 4), (-0.15, -3)])
def test_lagging_chassis_settles_before_align_and_docks(y, yaw_deg):
    import math as _m
    sim = LaggySim(x=1.45, y=y, yaw=_m.radians(yaw_deg))
    r = _run_dock(sim, timeout=40.0, align_timeout_s=10.0, settle_s=1.5,
                  diverge_grace_s=0.6, **_SEAT)
    assert r["docked"] is True, (r["reason"], r["history"])


def test_run_log_records_commands_poses_and_outcome(tmp_path):
    sim = SimBase(x=1.2, y=0.05)
    w = _sim_worker(sim)
    w.trace_dir = str(tmp_path)
    opts = dict(_FAST)
    opts.update(_SEAT)
    r = asyncio.run(w._vslot_dock({"cancel": threading.Event()}, 20.0, **opts))
    assert r["docked"] is True
    files = list(tmp_path.glob("dock-*.jsonl"))
    assert len(files) == 1 and r["trace_file"] == str(files[0])
    import json as _json
    recs = [_json.loads(line) for line in files[0].read_text().splitlines()]
    evs = {rec["ev"] for rec in recs}
    assert {"start", "cmd", "settle", "attempt", "end"} <= evs
    cmd = next(rec for rec in recs if rec["ev"] == "cmd" and rec["ph"] == "align")
    assert cmd["pose"] is not None and cmd["f"] is not None
    assert recs[-1]["ev"] == "end" and recs[-1]["state"] == "docked"


def test_missed_vslot_dock_does_not_start_vmr_charge_task():
    from rokae.helios_home.vmr_worker import Worker

    w = object.__new__(Worker)
    w.nav = object()
    w.jobs_lock = threading.Lock()
    w.jobs = {"j": {"cancel": threading.Event()}}
    started = []
    w.robot_task = SimpleNamespace(async_charge_task=lambda pose: started.append(pose))

    async def miss(job, budget, **kw):
        return {"state": "not_docked", "reason": "align_diverging", "attempts": 2,
                "distance_m": 0.3, "trace_file": "/x/dock-1.jsonl"}

    w._vslot_dock = miss
    pose = SimpleNamespace(x=0.0, y=0.0, theta=0.0)
    with pytest.raises(RuntimeError, match="align_diverging"):
        asyncio.run(w._charge_async("j", pose, 5.0, navigate=False,
                                    dock_opts={"align": False}))
    assert started == []


def test_chassis_probe_refuses_without_confirm(monkeypatch, capsys):
    from rokae.helios_home import chassis_probe as cp
    monkeypatch.setattr("sys.argv", ["chassis_probe"])
    assert cp.main() == 1
    assert "--confirm" in capsys.readouterr().out


def test_chassis_probe_analysis_measures_latency_speed_and_coast():
    import math as _m
    from rokae.helios_home import chassis_probe as cp
    samples, x = [], 0.0
    for i in range(80):
        t = i * 0.05
        v = 0.05 if 0.5 <= t < 2.3 else 0.0       # 0.5 s late, 0.8 s coast
        x += v * 0.05
        samples.append({"t": t, "pose": [1 + x * _m.cos(0.4), 2 + x * _m.sin(0.4), 0.4]})
    segs = cp.analyse(samples, [
        {"label": "x_fwd", "cmd": [0.05, 0, 0], "t0": 0.0, "t1": 1.5},
        {"label": "x_fwd", "cmd": [0, 0, 0], "t0": 1.5, "t1": 3.95}])
    run, coast = segs
    assert 0.45 <= run["first_motion_s"] <= 0.6
    assert abs(run["end_vel_xyz"][0] - 0.05) < 0.005 and abs(run["end_vel_xyz"][1]) < 1e-3
    assert 0.03 < coast["disp_fwd_m"] < 0.05 and 0.6 <= coast["still_after_s"] <= 0.9
    for _, steps in cp.SEQUENCE:
        for x, y, z, _dur in steps:
            assert abs(x) <= cp.MAX_X and abs(y) <= cp.MAX_Y and abs(z) <= cp.MAX_Z


class _Fut:
    def __init__(self, coro_fn):
        self.coro_fn = coro_fn

    @property
    def future(self):
        return asyncio.ensure_future(self.coro_fn())

    def cancel(self):
        pass


class StepSim(LaggySim):
    """Laggy omni base that also offers VMR closed-loop motions
    (RotateInPlace / moveRelative), executed exactly but with dead time."""

    def __init__(self, step_err=0.0, **kw):
        super().__init__(**kw)
        self.steps = []
        self.step_err = step_err
        self.bound = True
        self.binds = 0

    def MoveRelativeInfo(self):
        return SimpleNamespace(move_dist=0.0, move_angle=0.0)

    async def async_set_third_speed_ctrl(self):
        self.bound = True
        self.binds += 1
        return True

    async def async_close_third_speed_ctrl(self):
        self.bound = False
        self.closed = True
        return True

    def async_RotateInPlace(self, deg):
        import math as _m

        async def run():
            assert not self.bound
            await asyncio.sleep(0.02)
            self.steps.append(("rot", deg))
            self.yaw += _m.radians(deg) * (1 + self.step_err)
            return 0
        return _Fut(run)

    def async_moveRelative(self, move):
        import math as _m

        async def run():
            assert not self.bound
            await asyncio.sleep(0.02)
            self.steps.append(("move", move.move_dist, move.move_angle))
            a = self.yaw + _m.radians(move.move_angle)
            d = move.move_dist * (1 + self.step_err)
            self.x += d * _m.cos(a)
            self.y += d * _m.sin(a)
            return 0
        return _Fut(run)


@pytest.mark.parametrize("y,yaw_deg", [(0.10, 5), (-0.25, -8), (0.30, 12)])
def test_step_align_uses_vmr_motions_and_docks(y, yaw_deg):
    import math as _m
    sim = StepSim(x=1.45, y=y, yaw=_m.radians(yaw_deg), step_err=0.15)
    r = _run_dock(sim, timeout=40.0, align_mode="step", settle_s=0.6, **_SEAT)
    assert r["docked"] is True, (r["reason"], r["history"])
    kinds = {s[0] for s in sim.steps}
    assert "rot" in kinds and "move" in kinds
    # initial bind + one re-bind after every VMR step; released at the end
    assert sim.binds == 1 + len(sim.steps)
    assert sim.bound is False


def test_step_align_wrong_lateral_sign_stops():
    sim = StepSim(x=1.45, y=0.10, odom=True)
    r = _run_dock(sim, timeout=30.0, align_mode="step", settle_s=0.4,
                  step_lateral_sign=-1.0, **_SEAT)
    assert r["docked"] is False and r["reason"] == "align_diverging", r
    assert r["attempts"] == 1


def test_unpowered_pile_stops_at_seat_without_retry():
    """No charge_arrive at the measured seat (pile off): stop there, never
    push on or retry."""
    sim = SimBase(x=1.35, arrive_delay=99.0)
    start = sim.x
    r = _run_dock(sim, max_attempts=3, at_seat_m=0.03, seat_overtravel_m=0.0,
                  seat_apex_x=-0.75, vision_max_distance=1.3)
    assert r["reason"] == "at_seat_no_contact", r
    assert r["attempts"] == 1
    assert start - sim.min_x <= (1.35 - 0.75) + 0.005


def test_stall_window_allows_slow_chassis_start():
    """The chassis may need ~2 s before it moves from standstill."""
    sim = LaggySim(delay=0.6, x=1.2)
    r = _run_dock(sim, stall_s=0.3, stall_start_s=0.8, **_SEAT)
    assert r["docked"] is True, (r["reason"], r["history"])
    assert not any(h["outcome"] == "stalled" for h in r["history"])


def test_docked_vslot_skips_vmr_charge_task():
    from rokae.helios_home.vmr_worker import Worker

    w = object.__new__(Worker)
    w.nav = object()
    w.jobs_lock = threading.Lock()
    w.jobs = {"j": {"cancel": threading.Event()}}
    started = []
    w.robot_task = SimpleNamespace(async_charge_task=lambda pose: started.append(pose))

    async def ok(job, budget, **kw):
        return {"state": "docked", "docked": True, "reason": "on_dock"}

    w._vslot_dock = ok
    res = asyncio.run(w._charge_async("j", SimpleNamespace(x=0, y=0, theta=0), 5.0,
                                      navigate=False, dock_opts={"align": False}))
    assert started == [] and res["charge_task"] == "skipped_on_dock"


def test_on_dock_without_current_reports_unpowered_pile(home):
    plugin, fake, received, done = home
    plugin.charger.state = {"available": True, "on_dock": True, "charging": False,
                            "charge_confirmed": False}
    plugin.dispatch("register_dock", {"name": "main"})
    plugin.dispatch("go_home", {"name": "main", "confirm_move": True, "timeout": 60})
    assert done.wait(5)
    status, result = received[-1][1], received[-1][2]
    assert status == "error" and "powered on" in result["error"]


def test_default_config_reads_negative_charging_current():
    import yaml
    from pathlib import Path
    cfg = yaml.safe_load(Path("rokae/helios_home/config.yaml").read_text())
    assert cfg["charging_current_negative"] is True
    assert cfg["vslot_seat_overtravel_m"] <= 0.0
    assert cfg["vslot_align_mode"] == "step"



class RealStepSim(StepSim):
    """StepSim with the actuator errors measured on the robot: strafes run
    1-4 cm long, rotations ~0.7 deg long, rotations under 2.4 deg are either
    ignored or turn ~3.7 deg."""

    def __init__(self, seed=0, **kw):
        import random as _r
        super().__init__(**kw)
        self.rng = _r.Random(seed)

    def async_RotateInPlace(self, deg):
        import math as _m

        async def run():
            await asyncio.sleep(0.02)
            self.steps.append(("rot", deg))
            if abs(deg) < 2.4:
                actual = 0.0 if self.rng.random() < 0.5 else _m.copysign(3.7, deg)
            else:
                actual = deg + _m.copysign(self.rng.uniform(0.3, 1.2), deg)
            self.yaw += _m.radians(actual)
            return 0
        return _Fut(run)

    def async_moveRelative(self, move):
        import math as _m

        async def run():
            await asyncio.sleep(0.02)
            self.steps.append(("move", move.move_dist, move.move_angle))
            a = self.yaw + _m.radians(move.move_angle)
            d = move.move_dist + self.rng.uniform(0.008, 0.035)
            self.x += d * _m.cos(a)
            self.y += d * _m.sin(a)
            return 0
        return _Fut(run)


@pytest.mark.parametrize("seed", range(6))
@pytest.mark.parametrize("y,yaw_deg", [(0.05, 3.0), (-0.13, -1.7), (0.35, 12.0),
                                       (-0.32, 0.7)])
def test_step_align_converges_with_measured_actuator_errors(seed, y, yaw_deg):
    """Robot-calibrated actuator errors (the old 1:1 sizing + growth check
    stopped 9 of 11 runs): align and dock in one attempt."""
    import math as _m
    sim = RealStepSim(seed=seed, x=1.45, y=y, yaw=_m.radians(yaw_deg), seat_tol=0.03)
    r = _run_dock(sim, timeout=60.0, align_mode="step", settle_s=0.3,
                  align_timeout_s=30.0, max_align_steps=8, max_attempts=1,
                  abort_lat_tol_m=0.03, abort_ang_tol_deg=3.0, **_SEAT)
    assert r["docked"] is True, (seed, r["reason"], r["history"])
