"""Offline PiPER gamepad wire and input tests; no device or CAN access."""
import copy
import json
import struct
from unittest.mock import Mock

import pytest

from agilex.piper import gamepad
from agilex.piper.gamepad_input import (
    GAMEPAD_AXES, GAMEPAD_BUTTONS, MAX_GAMEPAD_AGE_NS, build_gamepad_input, validate_gamepad_input,
)

NOW = 1_000_000_000
OPTIONS = dict(instance_id="pico_1", clock_id="boot-test", now_ns=NOW)


def gamepad_args():
    return dict(
        instance_id="pico_1", device_id="controller", clock_id="boot-test",
        sequence=1, connection_epoch=1, received_monotonic_ns=NOW, last_event_monotonic_ns=NOW,
        active=False, connected=True, deadman_left=False, deadman_right=False, boost=False,
        axes=dict.fromkeys(GAMEPAD_AXES, 0), buttons=dict.fromkeys(GAMEPAD_BUTTONS, False))


def test_gamepad_builder_requires_controls_and_preserves_extensions():
    args = gamepad_args()
    args["axes"]["touchpad_x"] = 0.25
    args["buttons"]["mute"] = True
    frame = build_gamepad_input(**args)
    assert frame["controls"]["buttons"]["mute"]["pressed"] is True
    assert frame["controls"]["axes"]["touchpad_x"]["value"] == [0.25]
    assert validate_gamepad_input(frame, **OPTIONS) == frame
    for group, name, bad in (("buttons", "l1", None), ("buttons", "ps", 0),
                             ("axes", "r2", -0.1), ("axes", "dpad_x", 0.5)):
        broken = copy.deepcopy(args)
        broken[group][name] = bad
        with pytest.raises(ValueError):
            build_gamepad_input(**broken)
        del broken[group][name]
        with pytest.raises(ValueError):
            build_gamepad_input(**broken)


def test_gamepad_wire_contract():
    frame = build_gamepad_input(**gamepad_args())
    wire = json.loads(json.dumps(frame))
    snapshot = validate_gamepad_input(wire, **OPTIONS)
    assert snapshot == frame
    assert MAX_GAMEPAD_AGE_NS == 150_000_000
    for key, value in (("clock_id", "other"), ("instance_id", "other"), ("connected", 1),
                       ("received_monotonic_ns", NOW + 1),
                       ("received_monotonic_ns", NOW - MAX_GAMEPAD_AGE_NS - 1)):
        with pytest.raises(ValueError):
            validate_gamepad_input({**frame, key: value}, **OPTIONS)
    for group, name, bad in (("axes", "dpad_y", [0.5]), ("axes", "l2", [-0.1]),
                             ("axes", "lx", [0, 0]), ("buttons", "ps", 1)):
        broken = copy.deepcopy(frame)
        broken["controls"][group][name]["value" if group == "axes" else "pressed"] = bad
        with pytest.raises(ValueError):
            validate_gamepad_input(broken, **OPTIONS)
        del broken["controls"][group][name]
        with pytest.raises(ValueError):
            validate_gamepad_input(broken, **OPTIONS)
    wire["controls"]["axes"]["ly"]["value"][0] = 1
    assert snapshot == frame


@pytest.fixture
def usb(monkeypatch):
    # Kernel replies for the wired hid-generic layout, independent of the driver maps.
    data = {2: struct.pack('=4H', 3, 0x054c, 0x0ce6, 1),
            0x21: sum(1 << i for i in range(0x130, 0x13f)).to_bytes(96, 'little'),
            0x18: bytes(96)}
    for axis in (0, 1, 2, 3, 4, 5, 16, 17):
        bounds = (-1, 1) if axis >= 16 else (0, 255)
        data[0x40 + axis] = struct.pack('=6i', 128 if axis in (0, 1, 2, 5) else 0, *bounds, 0, 0, 0)
    monkeypatch.setattr(gamepad, '_read_ioctl', lambda fd, nr, size: data[nr])
    os = Mock(O_RDONLY=0, O_NONBLOCK=1, O_NOFOLLOW=2)
    os.fstat.return_value.st_mode = 0o020000
    os.open.return_value = 10
    os.read.side_effect = BlockingIOError
    monkeypatch.setattr(gamepad, 'os', os)
    monkeypatch.setattr(gamepad, '_open_reports', lambda event_fd: 11)
    monkeypatch.setattr(gamepad, '_report_sequence', lambda fd, prev: (prev + 1) % 256 if prev is not None else 0)
    monkeypatch.setattr(gamepad, 'RosPublisher', Mock())
    clock = Mock(return_value=NOW)
    monkeypatch.setattr(gamepad, 'monotonic_ns', clock)
    card = gamepad.PiperGamepad(None, '/dev/input/event8')
    return card, data, os, clock


def test_sensor_to_consumer_and_disconnect(usb, monkeypatch):
    from agilex.piper import teleop_control

    card, data, os, clock = usb
    monkeypatch.setattr(teleop_control, 'monotonic_ns', clock)
    receiver = teleop_control.TeleopControl(None, {})
    receiver.node = object()
    out = card.get_tool()['topic_out'][0]
    assert out['format'] == receiver.get_tool()['topic_in'][0]['format']
    card.start()
    os.open.assert_not_called()
    assert card.dispatch('start', {})['state'] == 'running'
    tick = gamepad.RosPublisher.call_args.args[-1]
    published = card.publisher.publish

    def frame():
        clock.return_value += 20_000_000
        tick()
        fmt, payload = published.call_args.args
        assert fmt == out['format']
        receiver._receive(receiver.node, json.dumps(payload))
        return payload

    frame()
    assert receiver.input_state == 'ready'
    data[0x18] = (1 << 0x134).to_bytes(96, 'little')
    data[0x41] = struct.pack('=6i', 0, 0, 255, 0, 0, 0)
    active = frame()
    assert active['deadman_left'] and not active['deadman_right']
    assert receiver.input_state == 'active' and receiver.twist[0] > 0
    os.read.side_effect = OSError('unplugged')
    lost = frame()
    assert not lost['connected'] and not lost['active']
    assert receiver.input_state == 'disconnected'
    assert card.dispatch('info', {})['state'] == 'error'
    tick()
    assert published.call_count == 3
    assert [call.args[0] for call in os.close.call_args_list] == [10, 11]
    assert card.dispatch('stop', {})['state'] == 'idle'


def test_reject_other_layout_and_held_start(usb):
    card, data, os, _ = usb
    bits = data[0x21]
    data[0x21] = bytes(96)
    with pytest.raises(ValueError, match='hid-generic'):
        card.dispatch('start', {})
    data[0x21] = bits
    data[0x18] = (1 << 0x135).to_bytes(96, 'little')
    with pytest.raises(RuntimeError, match='Release'):
        card.dispatch('start', {})
    assert os.close.call_count == 2
    gamepad.RosPublisher.assert_not_called()


def test_right_trigger_and_direction_mapping(usb):
    card, data, _, _ = usb
    card.dispatch('start', {})
    data[0x18] = (1 << 0x135).to_bytes(96, 'little')
    data[0x44] = struct.pack('=6i', 255, 0, 255, 0, 0, 0)
    data[0x45] = struct.pack('=6i', 0, 0, 255, 0, 0, 0)
    data[0x50] = struct.pack('=6i', -1, -1, 1, 0, 0, 0)
    gamepad.RosPublisher.call_args.args[-1]()
    frame = card.publisher.publish.call_args.args[1]
    assert frame['active'] and frame['deadman_right'] and not frame['deadman_left']
    axes = frame['controls']['axes']
    assert axes['r2']['value'] == axes['ry']['value'] == [1.0]
    assert axes['dpad_x']['value'] == [-1]
    assert axes['l2']['value'] == [0.0]
    card.stop()
    disconnected = gamepad.RosPublisher.return_value.publish.call_args.args[1]
    assert not disconnected['connected'] and not disconnected['active']


def test_report_drain_wrap_and_bad_packets(monkeypatch):
    def report(seq):
        return bytes([1]) + bytes(6) + bytes([seq]) + bytes(56)

    read = Mock(side_effect=[report(255), report(0), BlockingIOError, BlockingIOError,
                             report(0), BlockingIOError, b'', bytes(64)])
    monkeypatch.setattr(gamepad, 'os', Mock(read=read))
    assert gamepad._report_sequence(11, 254) == 0
    assert gamepad._report_sequence(11, 0) == 0
    assert gamepad._report_sequence(11, 0) == 0
    for _ in range(2):
        with pytest.raises(RuntimeError, match='USB report'):
            gamepad._report_sequence(11, 0)


@pytest.mark.parametrize('button,axis,value', [(0x134, 1, 0), (0x135, 4, 255)])
def test_steady_motion_needs_reports_not_evdev_changes(usb, button, axis, value):
    card, data, _, clock = usb
    card.dispatch('start', {})
    tick = gamepad.RosPublisher.call_args.args[-1]
    data[0x18] = (1 << button).to_bytes(96, 'little')
    data[0x40 + axis] = struct.pack('=6i', value, 0, 255, 0, 0, 0)
    for i in range(300):
        clock.return_value += 20_000_000
        tick()
        frame = card.publisher.publish.call_args.args[1]
        assert frame['active'] and frame['sequence'] == i + 1
        assert frame['last_event_monotonic_ns'] == NOW
        assert frame['received_monotonic_ns'] == clock.return_value
    data[0x18] = bytes(96)
    clock.return_value += 20_000_000
    tick()
    assert not card.publisher.publish.call_args.args[1]['active']
    card.stop()


def test_frozen_motion_and_lost_events_fail_closed(usb, monkeypatch):
    card, data, os, clock = usb
    card.dispatch('start', {})
    tick = gamepad.RosPublisher.call_args.args[-1]
    data[0x18] = (1 << 0x135).to_bytes(96, 'little')
    data[0x44] = struct.pack('=6i', 255, 0, 255, 0, 0, 0)
    tick()
    assert card.publisher.publish.call_args.args[1]['active']
    monkeypatch.setattr(gamepad, '_report_sequence', lambda fd, prev: prev)
    for _ in range(7):
        clock.return_value += 20_000_000
        tick()
    assert card.publisher.publish.call_count == 1
    clock.return_value += 20_000_000
    tick()
    assert 'USB report timeout' in card.error
    assert not card.publisher.publish.call_args.args[1]['connected']
    os.read.side_effect = None
    os.read.return_value = gamepad.EVENT.pack(0, 0, 0, 3, 0)
    with pytest.raises(RuntimeError, match='event loss'):
        gamepad._sample(1)
    os.read.return_value = gamepad.EVENT.pack(0, 0, 1, 0x135, 0)
    with pytest.raises(RuntimeError, match='re-pressed'):
        gamepad._sample(1)
    card.stop()


def test_no_stale_restart_and_short_ps_press(usb):
    card, data, os, clock = usb
    card.dispatch('start', {})
    old_tick = gamepad.RosPublisher.call_args.args[-1]
    os.read.side_effect = None
    os.read.return_value = gamepad.EVENT.pack(0, 0, 1, 0x13c, 1)
    old_tick()
    assert card.publisher.publish.call_args.args[1]['controls']['buttons']['ps']['pressed']
    clock.return_value += MAX_GAMEPAD_AGE_NS + 1
    old_tick()
    assert not card.publisher.publish.call_args.args[1]['connected']
    card.stop()
    os.read.side_effect = BlockingIOError
    card.dispatch('start', {})
    calls = card.publisher.publish.call_count
    old_tick()
    assert card.publisher.publish.call_count == calls
    card.stop()
