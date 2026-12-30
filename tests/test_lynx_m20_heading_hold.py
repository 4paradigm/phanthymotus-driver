import math
from pathlib import Path
import sys
import threading
from types import SimpleNamespace as NS

import pytest

DRIVER = Path(__file__).resolve().parents[1] / "deep_robotics" / "lynx_m20"
sys.path.insert(0, str(DRIVER))
try:
    from heading_hold import HeadingHold
    from device import M20ChargePlugin, M20HibernatePlugin, M20MotionPlugin, M20Nodes
    from heading_hold_plugin import HeadingHoldPlugin
    from common.vendor_runtime import DriverBundle
    import device
finally:
    sys.path.remove(str(DRIVER))


def config():
    return {"enabled": True, "left_indices": [0, 2], "right_indices": [1, 3],
            "wheel_directions": [1, 1, 1, 1], "wheel_radius_m": 0.1,
            "track_width_m": 0.5, "nav_yaw_scale": 1.0}


def feed(hold, now, yaw=0, gyro=0, right=0, skip=""):
    stamp = NS(sec=100 + int(now), nanosec=int(now % 1 * 1e9))
    imu = NS(header=NS(stamp=stamp), orientation=NS(x=0, y=0, z=math.sin(yaw / 2),
             w=math.cos(yaw / 2)), orientation_covariance=[0], angular_velocity=NS(y=0, z=gyro),
             angular_velocity_covariance=[0])
    joints = NS(header=NS(stamp=stamp), data=NS(joints_data=[
        NS(velocity=right if i in (1, 3) else 0) for i in range(16)]))
    samples = dict(imu=imu, joints=joints, hard_estop=NS(value=0),
                   charge_status=NS(state=0, error_code=0),
                   motion_info=NS(data=NS(motion_state=NS(state=17))))
    for key, msg in samples.items():
        if key != skip:
            hold.observe(key, msg, now)


def enabled(yaw=0, target=0, timeout=30):
    hold = HeadingHold(config())
    feed(hold, 0, yaw)
    hold.enable(0, target_yaw_deg=target, max_corr_rate=0.25, timeout_s=timeout)
    return hold


@pytest.mark.parametrize("drift", [0, 0.04])
def test_simulated_yaw_converges_with_optional_slope_drift(drift):
    yaw = math.radians(-12)
    hold = enabled(yaw)
    rate = 0
    for i in range(1, 150):
        now = i / 10
        feed(hold, now, yaw, rate, rate * 5)
        assert hold.tick(now, 100 + now) is None
        rate = hold.state(now)["correction"] + drift
        yaw += rate * 0.1
    assert abs(math.degrees(yaw)) < 2


def test_simulated_single_side_slip_and_rate_limits():
    hold = enabled(target=20)
    feed(hold, 0.1, right=8)
    assert hold.tick(0.1, 100.1) is None
    state = hold.state(0.1)
    assert state["slip_flag"]
    assert 0 < state["correction"] <= 0.1
    for i in range(2, 12):
        now = i / 10
        feed(hold, now, right=8)
        assert hold.tick(now, 100 + now) is None
        assert abs(hold.state(now)["correction"]) <= 0.25


@pytest.mark.parametrize("key", ["imu", "joints"])
def test_stale_sensor_stops(key):
    hold = enabled()
    feed(hold, 0.4, skip=key)
    assert hold.tick(0.4, 100.4) == f"{key}_stale"


def test_timeout_and_default_off():
    with pytest.raises(ValueError, match="disabled"):
        HeadingHold({}).enable(0, target_yaw_deg=0, max_corr_rate=0.2)
    hold = enabled(timeout=0.1)
    assert hold.tick(0.1, 100.1) == "timeout"


@pytest.fixture
def driver(monkeypatch):
    now = [100.0]
    monkeypatch.setattr(device, "time", NS(monotonic=lambda: now[0], time=lambda: now[0]))
    nodes = object.__new__(M20Nodes)
    nodes.config = {"topics": {"nav_cmd": "/NAV_CMD"}}
    nodes._motion_condition = threading.Condition()
    nodes._motion_shutdown = False
    nodes._motion_command = None
    nodes._active_motion = None
    nodes._chassis_requests = 0
    nodes.chassis_command_lock = threading.Lock()
    nodes.sleep_state_known = True
    nodes.sleep_interlock = False
    nodes.heading_hold_topic = "/lynx_m20/heading_hold/state"
    nodes.heading_hold = HeadingHold(config())
    endpoints = [NS(node_name="driver", node_namespace="/")]
    logger = NS(info=lambda msg: None, error=lambda msg: None)
    nodes.robot = NS(get_publishers_info_by_topic=lambda _: endpoints,
                     count_publishers=lambda _: len(endpoints), get_name=lambda: "driver",
                     get_namespace=lambda: "/", get_logger=lambda: logger)
    nodes.nav_cmd_pub = NS(topic_name="/NAV_CMD")
    frames, states, requests = [], [], []
    nodes._publish_nav_cmd = frames.append
    nodes._publish_heading_hold_state = lambda: (
        states.append(nodes.heading_hold.state(now[0])) or states[-1]
    )
    nodes.publish_motion_event = lambda *args, **kwargs: None
    nodes.native = NS(request=lambda *args: requests.append(args) or {"state": "sent"})
    feed(nodes.heading_hold, now[0])
    bundle = DriverBundle([HeadingHoldPlugin(nodes), M20MotionPlugin(nodes)])
    return nodes, bundle, now, endpoints, frames, states, requests


def enable(bundle, **options):
    return bundle.dispatch("heading_hold_enable", {"target_yaw_deg": 10, "max_corr_rate": 0.2, **options})


def tick(nodes):
    with nodes._motion_condition:
        nodes._run_heading_hold_locked(0.5)


@pytest.mark.parametrize("name,started", [
    ("heading_hold_enable", "ready"),
    ("heading_hold_disable", "ready"),
    ("heading_hold_state", "running"),
])
def test_canvas_lifecycle_does_not_start_heading_hold(driver, name, started):
    nodes, bundle, _, _, frames, _, requests = driver
    info = {"state": "ready"}
    if name == "heading_hold_state":
        info["topic_out"] = [{"topic": nodes.heading_hold_topic, "format": "data/json"}]
    assert bundle.dispatch(name, {"action": "info"}) == info
    assert bundle.dispatch(name, {"action": "start", "target_yaw_deg": 10,
                                  "max_corr_rate": 0.2}) == {"state": started}
    assert bundle.dispatch(name, {"action": "stop"}) == {"state": "idle"}
    assert not nodes.heading_hold.active
    assert frames == requests == []


def test_canvas_stopping_enable_releases_heading_hold(driver):
    nodes, bundle, _, _, frames, states, _ = driver
    assert enable(bundle)["active"]
    for name in ("heading_hold_state", "heading_hold_disable"):
        assert bundle.dispatch(name, {"action": "stop"}) == {"state": "idle"}
        assert nodes.heading_hold.active
    assert bundle.dispatch("heading_hold_state", {"action": "query"})["active"]
    assert frames == []
    assert bundle.dispatch("heading_hold_enable", {"action": "stop"}) == {"state": "idle"}
    assert frames == [(0, 0, 0)] * 3
    assert not states[-1]["active"]
    assert bundle.dispatch("heading_hold_enable", {"action": "stop"}) == {"state": "idle"}
    assert len(frames) == 3


def test_charging_lifecycle_is_inert_and_actual_charge_is_arbitrated(driver):
    nodes, bundle, _, _, frames, _, requests = driver
    bundle.plugins.append(M20ChargePlugin(nodes))
    assert enable(bundle)["active"]
    assert bundle.dispatch("charging", {"action": "start"}) == {"state": "ready"}
    assert bundle.dispatch("charging", {"action": "stop"}) == {"state": "idle"}
    with pytest.raises(ValueError, match="chassis busy: heading_hold"):
        bundle.dispatch("charging", {"action": "start_charging"})
    assert requests == frames == []
    bundle.dispatch("heading_hold_disable", {})
    bundle.dispatch("charging", {"action": "start_charging"})
    assert requests == [(2, 24, {"Charge": 1})]


def test_heading_hold_obeys_upstream_sleep_lock(driver):
    nodes, bundle, _, _, frames, _, requests = driver
    with nodes.chassis_command_lock:
        result = enable(bundle)
        assert result["reason"] == "chassis_busy"
    nodes.sleep_interlock = True
    nodes.refresh_sleep_interlock = lambda: False
    result = enable(bundle)
    assert result["reason"] == "sleep_not_cleared"
    assert not nodes.heading_hold.active and frames == requests == []
    nodes.sleep_interlock = False
    nodes.sleep_state_known = False
    with pytest.raises(ValueError, match="confirmed awake state"):
        enable(bundle)
    assert not nodes.heading_hold.active and frames == requests == []


def test_heading_hold_is_active_motion_for_hibernation(driver):
    nodes, bundle, _, _, frames, _, requests = driver
    nodes.native.enabled = True
    nodes.native.read_report = lambda *a, **kw: {"PatrolDevice": {"Items": {"ControlUsageMode": 0}}}
    nodes.motion_summary = lambda: {"state": 4, "age_s": 0.1, "vel_x": 0.0,
                                    "vel_y": 0.0, "vel_yaw": 0.0}
    nodes.is_pro = False
    bundle.plugins.append(M20HibernatePlugin(nodes))
    assert enable(bundle)["active"]
    assert nodes.motion_active()
    result = bundle.dispatch("hibernation", {"action": "hibernate"})
    assert result["state"] == "precondition_failed" and result["reason"] == "chassis_motion_active"
    result = bundle.dispatch("hibernation", {"action": "wake"})
    assert result["state"] == "precondition_failed" and result["reason"] == "chassis_busy"
    assert nodes.heading_hold.active and frames == requests == []
    bundle.dispatch("heading_hold_disable", {})
    assert not nodes.motion_active()


def test_mcp_rejects_other_nav_publisher(driver):
    _, bundle, _, endpoints, frames, _, _ = driver
    endpoints.append(NS(node_name="planner", node_namespace="/"))
    with pytest.raises(ValueError, match="other NAV_CMD publishers detected"):
        enable(bundle)
    assert frames == []


def test_mcp_waits_for_local_nav_publisher_discovery(driver):
    nodes, bundle, _, endpoints, frames, _, _ = driver
    local_endpoint = endpoints.pop()
    with pytest.raises(ValueError, match="driver NAV_CMD publisher not yet discovered"):
        enable(bundle)
    assert not nodes.heading_hold.active and frames == []
    endpoints.append(local_endpoint)
    assert enable(bundle)["active"]


def test_nav_heartbeat_repeats_latest_correction_until_sensor_expiry(driver):
    nodes, bundle, now, _, frames, states, _ = driver
    enable(bundle)
    now[0] = 100.1
    feed(nodes.heading_hold, now[0])
    tick(nodes)
    latest = frames[-1]
    assert latest[2] > 0
    now[0] = 100.15
    tick(nodes)
    assert frames == [latest]
    now[0] = 100.21
    tick(nodes)
    assert frames == [latest, latest]
    assert bundle.dispatch("heading_hold_state", {})["last_update_ts"] == 100.1
    now[0] = 100.41
    tick(nodes)
    assert frames[-3:] == [(0, 0, 0)] * 3
    assert not states[-1]["active"]


def test_nav_heartbeat_respects_short_watchdog_without_resetting_it(driver):
    nodes, bundle, now, _, frames, states, _ = driver
    enable(bundle)
    for time_point in (100.061, 100.1, 100.121):
        now[0] = time_point
        with nodes._motion_condition:
            nodes._run_heading_hold_locked(0.12)
    assert frames == [(0, 0, 0)] * 4
    assert not states[-1]["active"]


def test_mcp_arbitration_and_release(driver):
    nodes, bundle, now, _, frames, states, _ = driver
    nodes.set_ros_velocity(0.1, 0, 0)
    with pytest.raises(ValueError, match="chassis busy"):
        enable(bundle)
    nodes.stop_velocity()
    assert enable(bundle)["active"]
    with pytest.raises(ValueError, match="chassis busy: heading_hold"):
        nodes.set_ros_velocity(0.1, 0, 0)
    with pytest.raises(ValueError, match="chassis busy: heading_hold"):
        nodes.set_native_velocity(25, {"X": 0.1})
    now[0] += 0.1
    feed(nodes.heading_hold, now[0])
    tick(nodes)
    assert frames[-1][2] > 0 and frames[-1][:2] == (0, 0)
    assert bundle.dispatch("heading_hold_state", {}) == states[-1]
    assert not bundle.dispatch("heading_hold_disable", {})["active"]
    assert frames[-3:] == [(0, 0, 0)] * 3
    nodes.set_ros_velocity(0.1, 0, 0)
    assert frames[-1] == (0.1, 0, 0)


@pytest.mark.parametrize("stop", ["hard_estop", "soft_estop", "timeout", "imu", "joints", "watchdog"])
def test_driver_stops_and_sends_zero_frames(driver, stop):
    nodes, bundle, now, _, frames, states, requests = driver
    enable(bundle, timeout_s=0.15 if stop == "timeout" else 30)
    now[0] += 0.1
    feed(nodes.heading_hold, now[0])
    tick(nodes)
    assert frames[-1][2] > 0
    if stop == "hard_estop":
        nodes._observe_heading_hold("hard_estop", NS(value=1))
    elif stop == "soft_estop":
        bundle.dispatch("motion", {"action": "soft_estop"})
        assert requests[-1] == (2, 22, {"MotionParam": 2})
    else:
        now[0] += 0.6 if stop == "watchdog" else 0.31
        feed(nodes.heading_hold, now[0], skip=stop)
        tick(nodes)
    assert frames[-3:] == [(0, 0, 0)] * 3
    assert not states[-1]["active"]


@pytest.mark.parametrize("key,msg", [
    ("hard_estop", NS(value=1)),
    ("motion_info", NS(data=NS(motion_state=NS(state=2)))),
    ("charge_status", NS(state=1, error_code=0)),
])
def test_mcp_rejects_unsafe_vehicle_state(driver, key, msg):
    nodes, bundle, now, _, frames, _, _ = driver
    nodes.heading_hold.observe(key, msg, now[0])
    with pytest.raises(ValueError, match=key):
        enable(bundle)
    assert frames == []


def test_duplicate_sensor_stamp_does_not_refresh(driver):
    nodes, bundle, now, _, frames, _, _ = driver
    enable(bundle)
    feed(nodes.heading_hold, now[0] + 0.01)
    now[0] += 0.1
    tick(nodes)
    assert len(frames) == 1
    feed(nodes.heading_hold, 100.01)
    now[0] += 0.25
    tick(nodes)
    assert not nodes.heading_hold.active
    assert frames[-3:] == [(0, 0, 0)] * 3


def test_delayed_source_sample_expires_at_source_deadline():
    hold = enabled()
    stamp = NS(sec=100, nanosec=100_000_000)
    joints = NS(header=NS(stamp=stamp), data=NS(joints_data=[NS(velocity=0)] * 16))
    hold.observe("joints", joints, 0.29, source_now=100_290_000_000)
    feed(hold, 0.41, skip="joints")
    assert hold.tick(0.41, 100.41) == "joints_stale"


def test_cumulative_correction_budget_stops_with_zero_frames(driver):
    nodes, bundle, now, _, frames, _, _ = driver
    enable(bundle, target_yaw_deg=20)
    for i in range(1, 60):
        now[0] = 100 + i / 10
        feed(nodes.heading_hold, now[0])
        tick(nodes)
        if not nodes.heading_hold.active:
            break
    assert i < 59
    assert 0 < nodes.heading_hold.travel < nodes.heading_hold.MAX_TRAVEL
    assert frames[-3:] == [(0, 0, 0)] * 3


def test_driver_thread_uses_new_paired_samples(driver):
    nodes, bundle, now, _, frames, _, _ = driver
    sent = threading.Event()

    def capture(frame):
        frames.append(frame)
        sent.set()

    nodes._publish_nav_cmd = capture
    worker = threading.Thread(target=nodes._motion_stream_loop, daemon=True)
    worker.start()
    try:
        enable(bundle)
        with nodes._motion_condition:
            now[0] += 0.1
            feed(nodes.heading_hold, now[0])
            nodes._motion_condition.notify_all()
        assert sent.wait(timeout=1)
        assert len(frames) == 1 and frames[0][2] > 0
    finally:
        bundle.dispatch("heading_hold_disable", {})
        with nodes._motion_condition:
            nodes._motion_shutdown = True
            nodes._motion_condition.notify_all()
        worker.join(timeout=1)
        assert not worker.is_alive()
