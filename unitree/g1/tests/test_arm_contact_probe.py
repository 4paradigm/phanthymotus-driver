"""Offline right-arm observation. No ROS, SDK, sockets or motor publisher."""
import ast
import json
from pathlib import Path
import sys
from types import SimpleNamespace as NS

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from arm_contact_probe import ArmContactProbe, Capture, Window, residual
from low_state import LowStateSample


def sample(ms, *, q=0., dq=0., tau=0., mode=1, status=0):
    motor = NS(q=q, dq=dq, tau_est=tau, mode=mode, motorstate=status)
    state = NS(motor_state=[None]*22 + [motor]*5)
    return LowStateSample(state, ms & 0xffffffff, ms*10**6, ms*10**6)


class Replay:
    gaps = 0
    ms = 0
    tau = 0.
    q = 0.

    def snapshot(self):
        self.ms += 10
        return sample(self.ms, tau=self.tau, q=self.q)


def run(card, action, seconds=1):
    # Replay advances the fake clock on each read. Do not mix it with OS timer
    # granularity. Separate shutdown/cancellation tests retain the real wait.
    with pytest.MonkeyPatch.context() as patch:
        patch.setattr(card._cancel, "wait", lambda _: card._cancel.is_set())
        reply = card.dispatch(action, {"seconds": seconds})
        assert reply["state"] == "recording"
        card._thread.join(timeout=3)
        assert not card._thread.is_alive()
    return card.dispatch("status", {})


def test_bundle_registration_is_opt_in_and_uses_existing_source():
    cfg = yaml.safe_load((ROOT/"config.yaml").read_text(encoding="utf8"))
    assert cfg["plugins"]["arm_contact_probe"]["enabled"] is False
    assert "COPY arm_contact_probe.py" in (ROOT/"Dockerfile").read_text(encoding="utf8")
    tree = ast.parse((ROOT/"main.py").read_text(encoding="utf8"))
    cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == "G1DeviceBundle")
    ns = {k: object for k in ("AudioClient", "RpcProxy", "G1ArmActionClient", "SlamClient")}
    ns["_lifecycle"] = NS(LIFECYCLE_ACTIONS=())
    exec(compile(ast.Module(body=[cls], type_ignores=[]), "main.py", "exec"), ns)
    config = {"plugins": {"smart_motion": {"enabled": False}}}
    def bundle():
        return ns["G1DeviceBundle"](config, "offline", None, None, None, None, None)
    assert bundle()._low_state is None
    config["plugins"]["arm_contact_probe"] = {"enabled": True}
    driver = bundle()
    assert driver._plugins[0]._source is driver._low_state
    tool, = driver.get_all_tools()
    assert (tool["name"], tool["type"]) == ("arm_contact_probe", "actuator")
    assert driver.dispatch(tool["name"], {"action": "status"})["contact"] is None
    assert driver.dispatch(tool["name"], {"action": "probe"})["error"] == "unsupported_action"


def test_compare_reports_residual_and_never_confirms_contact():
    src = Replay()
    card = ArmContactProbe(src, lambda: src.ms*10**6)
    assert card.dispatch("observe", {})["error"] == "reference_required"
    assert run(card, "reference")["reference_windows"] == 10
    src.tau = -.5
    result = run(card, "observe")
    assert result["contact"] is None and result["peak_nm"] == .5
    assert result["matched"] == result["windows"] == 10
    assert card.dispatch("trace", {"run_id": 1})["error"] == "unknown_run"
    rows = card.dispatch("trace", {"run_id": 2})["rows"]
    assert rows[0]["residual_nm"] == (-.5,) * 5
    json.dumps(rows, allow_nan=False)
    src.q = 1.
    result = run(card, "observe")
    assert result["state"] == "inconclusive" and result["matched"] == 0
    assert "peak_nm" not in result


def test_cancellation_and_invalid_recapture_keep_previous_reference():
    src = Replay()
    card = ArmContactProbe(src, lambda: src.ms*10**6)
    run(card, "reference")
    assert card.dispatch("reference", {"seconds": 8})["state"] == "recording"
    assert card.dispatch("observe", {})["error"] == "busy"
    card.dispatch("cancel", {})
    card._thread.join(1)
    assert card.dispatch("status", {})["state"] == "cancelled"
    src.tau = float("nan")
    result = run(card, "reference")
    assert result["state"] == "failed" and result["reference_windows"] == 10
    card.stop()
    assert card.dispatch("observe", {})["error"] == "shutdown"


@pytest.mark.parametrize("value", [True, 0, 2.5, 61, "10"])
def test_invalid_duration(value):
    assert ArmContactProbe(None).dispatch("reference", {"seconds": value}) == {"error": "invalid_seconds"}


@pytest.mark.parametrize("args", [{"q": float("nan")}, {"tau": float("inf")}, {"dq": float("nan")},
                                  {"mode": 0}, {"status": 1}])
def test_invalid_reading(args):
    with pytest.raises(ValueError):
        Capture(1).feed(sample(0, **args))


def test_stale_or_missing_source():
    for value in [sample(1), None]:
        card = ArmContactProbe(NS(gaps=0, snapshot=lambda: value), lambda: 200_000_000)
        assert run(card, "reference")["error"] == "stale_feedback"


def test_duplicate_wrap_gap_sparse_and_reorder():
    cap = Capture(1)
    for ms in range(-50, 51, 10):
        assert not cap.feed(sample(ms))
        assert not cap.feed(sample(ms, tau=100))
    assert cap.windows[0].count == 10 and cap.windows[0].tau == (0.,)*5
    with pytest.raises(ValueError, match="feedback_reordered"):
        cap.feed(sample(49))
    with pytest.raises(ValueError, match="feedback_gap"):
        cap.feed(sample(160))
    cap = Capture(1)
    cap.feed(sample(0))
    cap.feed(sample(50))
    with pytest.raises(ValueError, match="sparse_feedback"):
        cap.feed(sample(100))


def test_match_does_not_select_by_observed_torque():
    ref = Window(1, 10, (0.,)*5, (0.,)*5, (.25,)*5)
    obs = ref._replace(tau=(0.,)*5)
    assert residual(obs, [ref, obs._replace(q=(.01,)*5)]) == (-.25,)*5
    assert residual(obs._replace(dq=(1.,)*5), [ref]) is None


def test_gap_during_sampling_is_not_a_valid_reference():
    class Broken(Replay):
        def snapshot(self):
            sample = super().snapshot()
            if self.ms == 150:
                self.gaps += 1
            return sample

    src = Broken()
    card = ArmContactProbe(src, lambda: src.ms*10**6)
    result = run(card, "reference")
    assert result["error"] == "feedback_gap"
    assert result["windows"] == 1 and result["reference_id"] is None


def test_stop_joins_capture_and_restart_is_idle():
    src = Replay()
    card = ArmContactProbe(src, lambda: src.ms*10**6)
    assert card.dispatch("reference", {})["state"] == "recording"
    assert card.dispatch("stop", {})["state"] == "idle"
    assert not card._thread.is_alive()
    assert card.dispatch("status", {})["state"] == "cancelled"
    assert card.dispatch("start", {})["state"] == "running"
    assert card.dispatch("observe", {})["error"] == "reference_required"


def test_result_paging_is_bounded():
    src = Replay()
    card = ArmContactProbe(src, lambda: src.ms*10**6)
    result = run(card, "reference", seconds=3)
    args = {"run_id": result["run_id"]}
    assert len(card.dispatch("trace", args)["rows"]) == 20
    assert len(card.dispatch("trace", dict(args, offset=20))["rows"]) == 10
    assert card.dispatch("trace", dict(args, offset=-1))["error"] == "invalid_offset"
