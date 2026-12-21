"""Regression tests for timeout and lease cleanup; no hardware commands."""

import asyncio
from pathlib import Path
import threading
from types import SimpleNamespace
from unittest.mock import AsyncMock, MagicMock

import pytest
import yaml

from rokae.helios_waist import card, controller


def test_timeout_waits_for_coroutine_finally_before_returning():
    backend = controller.InexWaistController({"state_url": "ws://localhost/ws"})
    backend._start_loop()
    started = threading.Event()
    finished = threading.Event()

    async def operation():
        started.set()
        try:
            await asyncio.sleep(30)
        finally:
            await asyncio.sleep(0.02)
            finished.set()

    try:
        with pytest.raises(TimeoutError, match="task cancelled"):
            backend._wait(operation(), 0.05)
        assert started.is_set()
        assert finished.is_set()
        assert backend._wait(asyncio.sleep(0, result="still usable"), 1) == "still usable"
    finally:
        backend.release()
    assert backend._loop is None


def test_close_cleans_transports_even_when_release_lock_is_stuck(monkeypatch):
    monkeypatch.setattr(controller, "LEASE_RELEASE_TIMEOUT_S", 0.02)

    async def run():
        session = controller.InexWaistSession()
        websocket = SimpleNamespace(close=AsyncMock())
        client = SimpleNamespace(close=AsyncMock())
        session.socket, session.client, session.owned = websocket, client, True
        session.rpc = AsyncMock()
        await session.lock.acquire()
        try:
            with pytest.raises(RuntimeError, match="release/cleanup failed"):
                await asyncio.wait_for(session.close(), 1)
            websocket.close.assert_awaited_once()
            client.close.assert_awaited_once()
            assert session.socket is None and session.client is None
            assert not session.owned
            session.rpc.assert_not_awaited()
        finally:
            session.lock.release()

    asyncio.run(run())


def test_close_reaps_worker_even_if_its_first_wait_fails():
    async def run():
        session = controller.InexWaistSession()
        websocket = SimpleNamespace(close=AsyncMock())
        client = SimpleNamespace(close=AsyncMock())
        worker = SimpleNamespace(
            wait=AsyncMock(side_effect=[RuntimeError("SDK wait failed"), 0]),
            kill=MagicMock(),
        )
        session.socket, session.client, session.native = websocket, client, worker
        session.native_writer = SimpleNamespace(close=MagicMock())
        await session.close()
        websocket.close.assert_awaited_once()
        client.close.assert_awaited_once()
        worker.kill.assert_called_once()
        assert worker.wait.await_count == 2
        assert session.native is None and session.socket is None

    asyncio.run(run())


def test_release_reports_failure_after_closing_all_resources(monkeypatch):
    monkeypatch.setattr(controller, "LEASE_RELEASE_TIMEOUT_S", 0.02)
    backend = controller.InexWaistController({"state_url": "ws://localhost/ws"})
    backend._start_loop()

    async def prepare():
        session = backend._session = controller.InexWaistSession()
        session.socket = SimpleNamespace(close=AsyncMock())
        session.client = SimpleNamespace(close=AsyncMock())
        session.owned = True

        async def stalled_rpc(*args, **kwargs):
            await asyncio.sleep(30)

        session.rpc = stalled_rpc
        return session

    session = backend._wait(prepare(), 1)
    with pytest.raises(RuntimeError, match="release/cleanup failed"):
        backend.release()
    assert session.socket is None and session.client is None
    assert backend._session is None and backend._loop is None
    assert backend.cleanup_error is not None


def test_release_marks_wrapped_release_timeout_benign(monkeypatch):
    """The vendor server may not ack session/release. InexWaistSession.close()
    re-raises the bare TimeoutError as RuntimeError('...cleanup failed') `from`
    the original. That wrapped form must still be recognised as benign so a
    successful action is not turned into an error on the robot.
    """
    backend = controller.InexWaistController({"state_url": "ws://localhost/ws"})
    backend._start_loop()

    async def prepare():
        session = backend._session = controller.InexWaistSession()
        session.socket = SimpleNamespace(close=AsyncMock())
        session.client = SimpleNamespace(close=AsyncMock())

        async def close_wrapped_timeout():
            # A real close() drops every local resource even when the server
            # fails to ack session/release.
            session.socket = session.client = None
            raise RuntimeError("iNex session release/cleanup failed: TimeoutError") from TimeoutError()

        session.close = close_wrapped_timeout
        return session

    session = backend._wait(prepare(), 1)
    with pytest.raises(RuntimeError, match="release/cleanup failed"):
        backend.release()
    assert backend.cleanup_benign is True
    assert backend.cleanup_error == "iNex session release/cleanup failed: TimeoutError"
    assert session.socket is None and session.client is None
    assert backend._session is None and backend._loop is None


def test_read_only_open_failure_also_closes_partial_session(monkeypatch):
    closed = threading.Event()

    class PartialSession:
        async def open(self, *args, **kwargs):
            raise RuntimeError("feedback startup failed")

        async def close(self):
            closed.set()

    monkeypatch.setattr(controller, "InexWaistSession", PartialSession)
    backend = controller.InexWaistController({"state_url": "ws://localhost/ws"})
    with pytest.raises(RuntimeError, match="feedback startup failed"):
        backend.status()
    assert closed.is_set()


@pytest.mark.parametrize("case", ["timeout", "read_failure", "close_failure"])
def test_status_reader_cleanup(monkeypatch, case):
    sample = SimpleNamespace(state="ready", powered=True, robot_mode=3, system_state=1,
                             planner_state=0, global_active=0, estop=0, not_ready=None,
                             angles_deg=(1, 2, 3, 4), speeds_deg_s=(0,) * 4)
    session = SimpleNamespace(open=AsyncMock(), sample=AsyncMock(return_value=sample),
                              session_owner=AsyncMock(return_value=None),
                              soft_limits=AsyncMock(return_value=None),
                              close=AsyncMock(side_effect=TimeoutError()))
    monkeypatch.setattr(controller, "InexWaistSession", lambda: session)
    backend = controller.InexWaistController({"state_url": "ws://localhost/ws"})
    if case == "read_failure":
        session.sample.side_effect = RuntimeError("feedback failed")
        with pytest.raises(RuntimeError, match="feedback failed"):
            backend.status()
    elif case == "close_failure":
        session.close.side_effect = RuntimeError("socket close failed")
        with pytest.raises(RuntimeError, match="socket close failed"):
            backend.status()
    else:
        result = backend.status()
        assert result["angles_deg"] == [1, 2, 3, 4]
        assert result["warnings"] == ["status cleanup: TimeoutError"]
        assert result["cleanup_error"] is None
    assert session.open.await_args.kwargs["acquire"] is False
    session.close.assert_awaited_once()


def test_repeated_timeout_and_release_do_not_leave_threads():
    baseline = {thread.ident for thread in threading.enumerate()}
    backend = controller.InexWaistController({"state_url": "ws://localhost/ws"})
    for _ in range(5):
        backend._start_loop()
        with pytest.raises(TimeoutError):
            backend._wait(asyncio.sleep(30), 0.01)
        backend.release()
    assert not [thread for thread in threading.enumerate()
                if thread.name == "helios-waist" and thread.ident not in baseline]


def test_incomplete_cleanup_keeps_session_reachable_for_retry():
    backend = controller.InexWaistController({"state_url": "ws://localhost/ws"})
    backend._start_loop()
    session = SimpleNamespace(socket=object(), client=None, native=None, close=AsyncMock())
    backend._session = session
    try:
        with pytest.raises(RuntimeError, match="resources remain open"):
            backend.release()
        assert backend._session is session
        assert backend._thread.is_alive()
        session.socket = None
        backend.release()
        assert backend._loop is None
        assert backend.cleanup_error is None
    finally:
        if backend._loop is not None:
            session.socket = None
            backend.release()


def test_successful_acquire_clears_stale_cleanup_error(monkeypatch):
    backend = controller.InexWaistController({"state_url": "ws://localhost/ws"})
    backend.cleanup_error = "iNex session release/cleanup failed: TimeoutError"

    # acquire() starts a loop then runs open_session() on it via _wait. Stub
    # both so no real event loop / iNex session is needed; open_session just
    # marks the session as established.
    monkeypatch.setattr(backend, "_start_loop", lambda: None)
    def run_wait(coro, timeout):
        asyncio.run(coro)  # execute open_session(), which sets _session
    monkeypatch.setattr(backend, "_wait", run_wait)
    async def fake_open(*args, **kwargs):
        backend._session = object()
    monkeypatch.setattr(controller, "InexWaistSession",
                        lambda: SimpleNamespace(open=AsyncMock(side_effect=fake_open)))

    backend.acquire()
    assert backend._session is not None
    assert backend.cleanup_error is None


def test_acquire_failure_closes_partial_session(monkeypatch):
    closed = threading.Event()

    class PartialSession:
        async def open(self, *args, **kwargs):
            raise RuntimeError("SDK startup failed")

        async def close(self):
            closed.set()

    monkeypatch.setattr(controller, "InexWaistSession", PartialSession)
    backend = controller.InexWaistController({"state_url": "ws://localhost/ws"})
    with pytest.raises(RuntimeError, match="SDK startup failed"):
        backend.acquire()
    assert closed.is_set()
    assert backend._session is None and backend._loop is None


def test_lease_loss_after_start_halts_motion():
    async def run():
        session = controller.InexWaistSession()
        session.sample = AsyncMock(return_value=SimpleNamespace(not_ready=None))
        session.rpc = AsyncMock(return_value={})
        session._native_command = AsyncMock(return_value={})
        session.renew_lease = AsyncMock(side_effect=RuntimeError("lease lost"))
        session.safe_stop = AsyncMock()
        with pytest.raises(RuntimeError, match="lease lost"):
            await session.move([0, 0, 0, 3], 5, threading.Event(), timeout=10,
                               start_timeout=2, tolerance=1)
        assert session._native_command.await_args.args == ("start",)
        session.safe_stop.assert_awaited_once()

    asyncio.run(run())


def test_cancelled_motion_coroutine_runs_safe_stop():
    async def run():
        session = controller.InexWaistSession()
        monitoring = asyncio.Event()
        first_sample = True

        async def sample():
            nonlocal first_sample
            if first_sample:
                first_sample = False
                return SimpleNamespace(not_ready=None)
            monitoring.set()
            await asyncio.sleep(30)

        session.sample = sample
        session.rpc = AsyncMock(return_value={})
        session.renew_lease = AsyncMock()
        session._native_command = AsyncMock(return_value={})
        session.safe_stop = AsyncMock()
        task = asyncio.create_task(session.move(
            [0, 0, 0, 3], 5, threading.Event(), timeout=10,
            start_timeout=2, tolerance=1,
        ))
        await asyncio.wait_for(monitoring.wait(), 1)
        task.cancel()
        with pytest.raises(asyncio.CancelledError):
            await task
        session.safe_stop.assert_awaited_once()

    asyncio.run(run())


def test_card_status_exposes_cleanup_fault(monkeypatch):
    backend = MagicMock()
    backend.cleanup_benign = False
    backend.status.return_value = {
        "state": "ready", "cleanup_error": "iNex resources remain open",
    }
    monkeypatch.setattr(card, "InexWaistController", lambda config: backend)
    plugin = card.WaistCard({"state_url": "ws://localhost/ws"})
    status = plugin.dispatch("status", {})
    assert status["state"] == "error"
    assert status["not_ready"] == "iNex resources remain open"


def test_card_status_downgrades_benign_cleanup_to_warning(monkeypatch):
    backend = MagicMock()
    backend.cleanup_benign = True
    backend.status.return_value = {
        "state": "ready",
        "cleanup_error": "iNex session release/cleanup failed: TimeoutError",
    }
    monkeypatch.setattr(card, "InexWaistController", lambda config: backend)
    plugin = card.WaistCard({"state_url": "ws://localhost/ws"})
    status = plugin.dispatch("status", {})
    assert status["state"] == "ready"
    assert "not_ready" not in status
    assert any("TimeoutError" in w for w in status.get("warnings", []))


@pytest.mark.parametrize("failure,expected", [
    (RuntimeError("waist halt failed; queue state is unverified"), "error"),
    (controller.WaistMotionCancelled("motion cancelled"), "cancelled"),
])
def test_cancel_event_does_not_hide_stop_failure(monkeypatch, failure, expected):
    backend = MagicMock()
    backend.feedback.return_value = SimpleNamespace(
        powered=True, angles_deg=(1.0, 2.0, 3.0, 4.0),
    )
    backend.soft_limits.return_value = ((-70, 5), (-90, 140), (-90, 90), (-180, 90))

    def move(target, speed, cancel):
        cancel.set()
        raise failure

    backend.move.side_effect = move
    monkeypatch.setattr(card, "InexWaistController", lambda config: backend)
    completions = []
    done = threading.Event()

    def notify(action_id, status, result):
        completions.append(status)
        done.set()

    plugin = card.WaistCard({"state_url": "ws://localhost/ws"}, notify=notify)
    try:
        plugin.start()
        plugin.dispatch("move_waist_relative", {"j4": 3, "confirm_move": True})
        assert done.wait(2)
        assert completions == [expected]
    finally:
        plugin.stop()


def test_deployment_guards_ca_and_power_cleanup_deadline():
    root = Path(__file__).resolve().parents[1]
    service = yaml.safe_load(
        (root / "rokae/helios_waist/deploy/service.yml").read_text()
    )["rokae-helios-waist"]
    volumes = service["volumes"]
    endpoints = [v for v in service["environment"] if v.startswith("HELIOS_STATE_URL=")]
    assert len(endpoints) == 1 and endpoints[0].startswith("HELIOS_STATE_URL=${HELIOS_STATE_URL:?")
    ca_mounts = [
        volume for volume in volumes
        if isinstance(volume, dict)
        and volume.get("target") == "/run/helios-core-ca/cert.pem"
    ]
    assert len(ca_mounts) == 1
    ca = ca_mounts[0]
    assert ca["type"] == "bind"
    assert ca["read_only"] is True
    assert ca["bind"]["create_host_path"] is False
    assert ca["source"] == (
        "${HELIOS_CORE_CA_FILE:-/opt/phanthy-motus/data/certs/cert.pem}"
    )
    machine_mounts = [
        volume for volume in volumes
        if isinstance(volume, dict)
        and volume.get("target") == "/opt/helios-inex-config/machine_id"
    ]
    assert len(machine_mounts) == 1
    machine = machine_mounts[0]
    assert f"HELIOS_MACHINE_ID_FILE={machine['target']}" in service["environment"]
    assert machine["type"] == "bind"
    assert machine["read_only"] is True
    assert machine["bind"]["create_host_path"] is False
    assert service["stop_grace_period"] == "240s"


def test_power_wait_renews_lease():
    async def run():
        session = controller.InexWaistSession()
        sample = SimpleNamespace(
            estop=0, system_state=1, robot_mode=3, planner_state=0,
            global_active=0, speeds_deg_s=(0, 0, 0, 0), powered=False,
        )
        session.sample = AsyncMock(return_value=sample)
        session._native_command = AsyncMock(return_value={})
        session.renew_lease = AsyncMock()
        with pytest.raises(TimeoutError):
            await session.power(True, timeout=0.05)
        session.renew_lease.assert_awaited()

    asyncio.run(run())
