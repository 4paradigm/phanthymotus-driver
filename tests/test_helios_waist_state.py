"""Hardware-free tests for the read-only waist state sensor."""

from types import SimpleNamespace
from unittest.mock import MagicMock

from rokae.helios_waist.card import WaistCard
from rokae.helios_waist.state import WaistStateSensor


def test_state_sensor_is_not_an_actuator_resource():
    backend = MagicMock()
    backend.status.return_value = {"angles_deg": [1, 2, 3, 4], "state": "ready"}
    card = WaistCard({"state_url": "ws://localhost/ws"}, control=backend)
    sensor = WaistStateSensor({}, card)
    schema = sensor.get_tool()
    assert schema["type"] == "sensor"
    assert schema["name"] == "waist_state"
    assert "x-resource" not in schema["inputSchema"]
    assert sensor.dispatch("info", {})["name"] == "waist_state"


def test_state_sensor_reads_status_and_lifecycle():
    backend = MagicMock()
    backend.status.return_value = {
        "angles_deg": [1, 2, 3, 4], "state": "ready", "cleanup_error": None,
    }
    card = WaistCard({"state_url": "ws://localhost/ws"}, control=backend)
    sensor = WaistStateSensor({}, card)
    status = sensor.dispatch("status", {})
    assert status["angles_deg"] == [1, 2, 3, 4]
    assert status["accepting"] is True
    assert status["active_job"] is False
    assert sensor.dispatch("start", {}) == {"state": "running"}
    assert sensor.dispatch("stop", {}) == {"state": "idle"}
    assert sensor.dispatch("unknown", {}) is None
