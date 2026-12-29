"""Fast path for one fixed G1 LowState CDR representation.

The IDL reader remains authoritative. Verify each field and array position
against it once before selecting this path. Never cache a measurement.
"""
from functools import lru_cache
import logging
from struct import Struct
from threading import Lock

from ._IMUState_ import IMUState_
from ._MotorState_ import MotorState_


# CDR1 little endian, including the encapsulation header. After the IMU's
# int16 temperature the first uint8 mode has one pad byte before q. Later
# motors begin on a four-byte boundary and have three bytes of padding.
_HEADER = b'\x00\x01\x00\x00'
_FRONT = Struct('<4x2IBB2xI13fh')
_FIRST = Struct('<Bx4f2hf2II4I')
_MOTOR = Struct('<B3x4f2hf2II4I')
_TAIL = Struct('<40s4II')
_REST = _FRONT.size + _FIRST.size
_END = _REST + 34 * _MOTOR.size
_SIZE = _END + _TAIL.size
_warning_lock = Lock()
_warned_layout = False


def _motor(row):
    return MotorState_(*row[:5], list(row[5:7]), row[7], list(row[8:10]),
                       row[10], list(row[11:]))


def _decode(cls, data):
    prefix = _FRONT.unpack_from(data)
    imu = IMUState_(list(prefix[5:9]), list(prefix[9:12]), list(prefix[12:15]),
                    list(prefix[15:18]), prefix[18])
    motors = [_motor(_FIRST.unpack_from(data, _FRONT.size))]
    motors.extend(_motor(row) for row in _MOTOR.iter_unpack(memoryview(data)[_REST:_END]))
    tail = _TAIL.unpack_from(data, _END)
    return cls(list(prefix[:2]), *prefix[2:5], imu, motors, tail[0],
               list(tail[1:5]), tail[5])


@lru_cache(maxsize=1)
def _compatible(cls):
    # Complementary probes cover both signs in every integer field.
    # Neither 0x7f nor 0xff can occur, so no float will compare as NaN.
    try:
        from random import Random
        rng = Random(1087)
        body = bytes(rng.randrange(1, 127) for _ in range(_SIZE - 4))
        for mask in (0, 0x80):
            probe = _HEADER + bytes(v | mask for v in body)
            if _decode(cls, probe) != cls.__idl__.deserialize(probe):
                return False
        return True
    except Exception:
        return False  # A regenerated schema must use its own decoder.


def decode_if_compatible(cls, data):
    global _warned_layout
    if type(data) is not bytes or len(data) != _SIZE or data[:4] != _HEADER:
        return None
    if _compatible(cls):
        return _decode(cls, data)
    if not _warned_layout:
        with _warning_lock:
            if _warned_layout:
                return None
            _warned_layout = True
        logging.getLogger(__name__).warning(
            "low_state_cdr_layout_mismatch: G1 LowState 批量解码自检未通过，已切回 SDK 的 IDL 解码器，请复核反馈时延")
    return None
