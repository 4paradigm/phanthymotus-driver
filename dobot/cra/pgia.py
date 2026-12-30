"""Direct RS-485 transport for the DH PGIA-140-80-W (manual V3.4).

Each call issues a single Modbus RTU request. FC06 acknowledges a register
write only. Motion completion must be established from fresh feedback.
"""

import math
import struct
import threading
import time


_WRITE_LIMITS = {0x0101: (20, 100), 0x0103: (0, 1000), 0x0104: (1, 100)}
_READABLE = set(_WRITE_LIMITS) | {0x0200, 0x0201, 0x0202, 0x0205, 0x0301}


class PGIAError(RuntimeError):
    """A protocol or transport failure safe to report without serial paths."""


def _crc(data):
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ (0xA001 if crc & 1 else 0)
    return crc.to_bytes(2, 'little')


class PGIA:
    """One explicitly opened serial link. No scanning, initialization or retry."""

    def __init__(self, port, station, baud, framing, timeout):
        if type(station) is not int or not 1 <= station <= 247:
            raise PGIAError("invalid PGIA station")
        if (type(baud) is not int or baud <= 0 or framing not in ('8N1', '8E1', '8O1')
                or type(timeout) not in (int, float) or not math.isfinite(timeout) or timeout <= 0):
            raise PGIAError("invalid PGIA serial settings")
        self._port = port
        self._station = station
        self._baud = baud
        self._parity = framing[1]
        self._timeout = timeout
        # Allow 3.5 character times (conservatively 11 bits) between frames.
        self._gap = 0.00175 if baud > 19200 else 3.5 * 11 / baud
        self._lock = threading.RLock()
        self._serial = None

    def open(self):
        with self._lock:
            if self._serial is not None:
                return
            try:
                import serial
            except ImportError:
                raise PGIAError("PGIA requires pyserial") from None
            try:
                self._serial = serial.Serial(
                    port=self._port, baudrate=self._baud, bytesize=8, parity=self._parity,
                    stopbits=1, timeout=self._timeout, write_timeout=self._timeout, exclusive=True,
                )
            except Exception:
                raise PGIAError("cannot open PGIA serial port exclusively") from None

    def close(self):
        with self._lock:
            link, self._serial = self._serial, None
            if link is not None:
                try:
                    link.close()
                except Exception:
                    raise PGIAError("cannot close PGIA serial port") from None

    def read(self, address):
        if type(address) is not int or address not in _READABLE:
            raise PGIAError("unsupported PGIA read address")
        reply = self._exchange(0x03, address, 1)
        return int.from_bytes(reply[3:5], 'big')

    def write(self, address, value):
        if type(address) is not int or address not in _WRITE_LIMITS:
            raise PGIAError("unsupported PGIA write address")
        low, high = _WRITE_LIMITS[address]
        if type(value) is not int or not low <= value <= high:
            raise PGIAError(f"invalid PGIA value for register 0x{address:04X}")
        self._exchange(0x06, address, value)

    def _exchange(self, function, address, value):
        body = struct.pack('>BBHH', self._station, function, address, value)
        request = body + _crc(body)
        with self._lock:
            link = self._serial
            if link is None:
                raise PGIAError("PGIA serial port is closed")
            try:
                time.sleep(self._gap)
                if link.in_waiting:
                    raise PGIAError("unexpected data on PGIA bus before request")
                if link.write(request) != len(request):
                    raise PGIAError("incomplete PGIA request write")
                return self._response(link, request)
            except Exception as error:
                # An interrupted exchange may leave stale bytes on the wire.
                # The caller must explicitly open a new link to proceed.
                try:
                    self.close()
                except PGIAError:
                    pass
                if isinstance(error, PGIAError):
                    raise
                raise PGIAError("PGIA serial communication failed") from None

    def _response(self, link, request):
        deadline = time.monotonic() + self._timeout

        def receive(size):
            data = bytearray()
            while len(data) < size:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise PGIAError("PGIA response timeout")
                link.timeout = remaining
                chunk = link.read(size - len(data))
                if not chunk or time.monotonic() > deadline:
                    raise PGIAError("PGIA response timeout or incomplete frame")
                data.extend(chunk)
            return bytes(data)

        header = receive(2)
        if header[0] != self._station:
            raise PGIAError("wrong PGIA response station")
        function = request[1]
        if header[1] not in (function, function | 0x80):
            raise PGIAError("wrong PGIA response function")
        exception = header[1] != function
        size = 5 if exception else (7 if function == 0x03 else 8)
        frame = header + receive(size - 2)
        time.sleep(self._gap)
        if len(frame) != size or link.in_waiting:
            raise PGIAError("invalid PGIA response length")
        if _crc(frame[:-2]) != frame[-2:]:
            raise PGIAError("invalid PGIA response CRC")
        if exception:
            raise PGIAError(f"PGIA Modbus exception 0x{frame[2]:02X}")
        if function == 0x03 and frame[2] != 2:
            raise PGIAError("invalid PGIA register byte count")
        if function == 0x06 and frame != request:
            raise PGIAError("invalid PGIA write acknowledgement")
        return frame
