"""Hardware-free tests for the separate waist rotation card."""

from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest

from rokae.helios_waist.rotation import WaistRotationCard


@pytest.fixture
def rotation():
    backend = MagicMock()
    backend.feedback.return_value = SimpleNamespace(
        powered=True, angles_deg=(1.0, 2.0, 3.0, 4.0),
    )
    backend.soft_limits.return_value = ((-70, 5), (-90, 140), (-90, 90), (-180, 90))
    backend.move.return_value = {"state": "completed", "max_error_deg": 0.1}
    backend.power.side_effect = lambda on: SimpleNamespace(
        powered=on, angles_deg=(1.0, 2.0, 3.0, 4.0),
    )
    return WaistRotationCard(
        {"state_url": "ws://localhost/ws", "async_actions": False},
        control=backend,
    ), backend


def test_rotation_schema_exposes_actions_and_100_percent_speed(rotation):
    plugin, _ = rotation
    schema = plugin.get_tool()["inputSchema"]
    assert {"rotate", "rotate_relative", "set_zero"} <= set(schema["x-action-params"])
    assert schema["properties"]["speed"]["maximum"] == 100
    assert schema["x-resource"] == "waist_rotation"


def test_rotate_absolute_holds_other_axes(rotation):
    plugin, backend = rotation
    result = plugin.dispatch("rotate", {
        "angle": 10, "speed": 100, "confirm_move": True,
    })
    target, speed, cancel = backend.move.call_args.args
    assert target == pytest.approx([1.0, 2.0, 3.0, 10.0])
    assert speed == 100 and not cancel.is_set()
    assert result["state"] == "completed"


def test_rotate_relative_uses_current_yaw(rotation):
    plugin, backend = rotation
    result = plugin.dispatch("rotate_relative", {
        "angle": 5, "speed": 100, "confirm_move": True,
    })
    target, speed, _ = backend.move.call_args.args
    assert target == pytest.approx([1.0, 2.0, 3.0, 9.0])
    assert speed == 100
    assert result["state"] == "completed"


def test_set_zero_moves_yaw_to_zero(rotation):
    plugin, backend = rotation
    result = plugin.dispatch("set_zero", {"speed": 100, "confirm_move": True})
    target, speed, _ = backend.move.call_args.args
    assert target == pytest.approx([1.0, 2.0, 3.0, 0.0])
    assert speed == 100
    assert result["state"] == "completed"


@pytest.mark.parametrize("speed", [4, 101, True, 5.0])
def test_rotation_rejects_invalid_speed(rotation, speed):
    plugin, backend = rotation
    with pytest.raises(ValueError, match="speed"):
        plugin.dispatch("rotate", {"angle": 10, "speed": speed, "confirm_move": True})
    backend.move.assert_not_called()


@pytest.mark.parametrize("angle", [float("nan"), float("inf"), "10", True])
def test_rotation_rejects_invalid_angle(rotation, angle):
    plugin, backend = rotation
    with pytest.raises(ValueError, match="angle"):
        plugin.dispatch("rotate", {"angle": angle, "confirm_move": True})
    backend.move.assert_not_called()


def test_rotation_rejects_out_of_soft_limits(rotation):
    plugin, backend = rotation
    with pytest.raises(ValueError, match="outside soft limits"):
        plugin.dispatch("rotate", {"angle": 100, "confirm_move": True})
    backend.move.assert_not_called()


def test_rotation_requires_confirmation(rotation):
    plugin, backend = rotation
    with pytest.raises(ValueError, match="confirm_move=true"):
        plugin.dispatch("rotate_relative", {"angle": 1})
    backend.acquire.assert_not_called()
