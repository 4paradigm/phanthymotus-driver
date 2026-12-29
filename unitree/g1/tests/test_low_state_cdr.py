"""The accelerated path must decode *all* LowState fields like the installed IDL."""
from pathlib import Path
from random import Random
import sys

import pytest


def _types():
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    try:
        from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_, _low_state_cdr
        return LowState_, _low_state_cdr
    finally:
        sys.path.pop(0)


def test_lowstate_full_wire_equivalence():
    cls, wire = _types()
    assert wire._compatible(cls)
    rng = Random(437)
    for _ in range(40):
        # Vary every byte, including the first motor's unusual alignment,
        # signed temperatures, the last reserve, the remote and CRC.
        raw = bytearray(rng.randbytes(wire._SIZE))
        raw[:4] = wire._HEADER
        for i in range(7, len(raw), 4):
            if raw[i] & 127 == 127:
                raw[i] ^= 8  # Exclude NaN from dataclass equality.
        packet = bytes(raw)
        reference = cls.__idl__.deserialize(packet)
        assert wire.decode_if_compatible(cls, packet) == reference
        got = cls.deserialize(packet)
        assert got == reference
        assert got.serialize() == reference.serialize()
        assert got.motor_state[0] is not got.motor_state[-1]
        got.motor_state[-1].temperature[0] += 1
        assert cls.deserialize(packet) == reference


def test_layout_mismatch_warns_once_without_discarding_feedback(monkeypatch, caplog):
    cls, wire = _types()
    packet = wire._HEADER + bytes(wire._SIZE - 4)
    reference = cls.__idl__.deserialize(packet)
    monkeypatch.setattr(wire, '_warned_layout', False, raising=False)
    monkeypatch.setattr(wire, '_compatible', lambda _: False)
    other = reference.serialize(use_version_2=True)
    assert cls.deserialize(other) == reference
    assert wire.decode_if_compatible(cls, packet[:-1]) is None
    assert 'low_state_cdr_layout_mismatch' not in caplog.text
    for _ in range(5):
        assert cls.deserialize(packet) == reference
    assert caplog.text.count('low_state_cdr_layout_mismatch') == 1


def test_other_formats_and_errors_use_the_generated_decoder(monkeypatch):
    cls, wire = _types()
    packet = wire._HEADER + bytes(wire._SIZE - 4)
    reference = cls.__idl__.deserialize(packet)
    other = reference.serialize(use_version_2=True)
    assert wire.decode_if_compatible(cls, other) is None
    assert cls.deserialize(other) == reference
    assert cls.deserialize(packet[4:], has_header=False, use_version_2=False) == reference
    for data in (packet[:-1], packet+b'x', b'\x00\x00\x00\x00'+packet[4:]):
        assert wire.decode_if_compatible(cls, data) is None
        try:
            expected = cls.__idl__.deserialize(data)
        except Exception as exc:
            with pytest.raises(type(exc)):
                cls.deserialize(data)
        else:
            assert cls.deserialize(data) == expected
    monkeypatch.setattr(wire, '_compatible', lambda _: False)
    assert wire.decode_if_compatible(cls, packet) is None
    assert cls.deserialize(packet) == reference


def test_header_and_explicit_version_conflict_is_preserved():
    cls, wire = _types()
    packet = wire._HEADER + bytes(wire._SIZE - 4)
    with pytest.raises(Exception, match="header"):
        cls.deserialize(packet, use_version_2=True)


def test_decoder_probes_finish_before_first_measurement():
    cls, wire = _types()
    wire._compatible.cache_clear()
    cls.prepare_decoder()
    prepared = wire._compatible.cache_info()
    assert prepared.misses == 1 and prepared.currsize == 1
    packet = wire._HEADER + bytes(wire._SIZE - 4)
    assert cls.deserialize(packet) == cls.__idl__.deserialize(packet)
    after = wire._compatible.cache_info()
    assert after.misses == 1 and after.hits == prepared.hits + 1
