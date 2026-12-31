"""Dabai DC1 wrist streams. Enumerate passively, open only in the camera child."""
from contextlib import ExitStack, contextmanager
import ctypes as c
from pathlib import Path
import time

import numpy as np

PREFIX = "dabai://"
SDK = "/opt/piper-openni/libOpenNI2.so"
FPS = 15


def devices(root=Path("/sys/class/video4linux")):
    """Match the two USB functions under one DC1 hub, never by enumeration order."""
    found = {}
    for node in root.glob("video*"):
        try:
            rgb = (node / "device").resolve().parent
            if (node / "index").read_text().strip() != "0" or _vidpid(rgb) != "2bc5/0557":
                continue
            serial = (rgb / "serial").read_text().strip()
            siblings = [p for p in rgb.parent.glob("*") if _vidpid(p) == "2bc5/0657"]
            if not serial.isalnum() or len(siblings) != 1:
                continue
            depth = siblings[0]
            bus, addr = (int((depth / key).read_text()) for key in ("busnum", "devnum"))
            pair = ("/dev/" + node.name, f"2bc5/0657@{bus}/{addr}".encode())
            found[serial] = None if serial in found else pair
        except (OSError, ValueError):
            continue
    return {sn: pair for sn, pair in found.items() if pair}


def _vidpid(path):
    try:
        return "/".join((path / key).read_text().strip().lower() for key in ("idVendor", "idProduct"))
    except OSError:
        return ""


# Orbbec OpenNI2 OniCTypes.h. Avoid stock OpenNI's incompatible OniDeviceInfo layout.
class _Frame(c.Structure):
    _fields_ = [
        ("size", c.c_int), ("data", c.c_void_p), ("sensor", c.c_int),
        ("timestamp", c.c_uint64), ("index", c.c_int), ("width", c.c_int),
        ("height", c.c_int), ("mode", c.c_int * 4), ("crop", c.c_int * 3),
        ("stride", c.c_int),
    ]


def _check(status):
    if status:
        raise RuntimeError(f"Dabai OpenNI error {status}")


@contextmanager
def depth_stream(uri, serial, library=SDK, *, calibration=None):
    sdk = c.CDLL(library)
    device, stream = c.c_void_p(), c.c_void_p()
    with ExitStack() as stack:
        _check(sdk.oniInitialize(2002))
        stack.callback(sdk.oniShutdown)
        _check(sdk.oniDeviceOpen(uri, c.byref(device)))
        stack.callback(sdk.oniDeviceClose, device)
        sn = c.create_string_buffer(128)
        _check(sdk.oniDeviceGetProperty(device, 3, sn, c.byref(c.c_int(len(sn)))))
        if sn.value != serial.encode():
            raise RuntimeError("Dabai RGB/depth serial mismatch")
        if calibration is not None:
            # Orbbec DC1 OBEXTENSION_ID_CAM_PARAMS, OBCameraParams in OniCTypes.h.
            params = (c.c_float * 30)()
            size = c.c_int(c.sizeof(params))
            if sdk.oniDeviceGetProperty(device, 14, params, c.byref(size)) == 0 and size.value == c.sizeof(params):
                calibration.extend(params)
        _check(sdk.oniDeviceCreateStream(device, 3, c.byref(stream)))  # ONI_SENSOR_DEPTH
        stack.callback(sdk.oniStreamDestroy, stream)
        mode = (c.c_int * 4)(100, 640, 400, FPS)  # ONI_PIXEL_FORMAT_DEPTH_1_MM
        _check(sdk.oniStreamSetProperty(stream, 3, mode, c.sizeof(mode)))
        _check(sdk.oniStreamSetProperty(stream, 7, c.byref(c.c_int(0)), 4))  # no mirror
        _check(sdk.oniStreamStart(stream))
        stack.callback(sdk.oniStreamStop, stream)
        yield sdk, stream


def read_depth(sdk, stream):
    frame = c.POINTER(_Frame)()
    _check(sdk.oniWaitForAnyStream(c.byref(stream), 1, c.byref(c.c_int()), 2000))
    _check(sdk.oniStreamReadFrame(stream, c.byref(frame)))
    try:
        f = frame.contents
        if (f.width, f.height, f.stride, f.mode[0]) != (640, 400, 1280, 100) or not f.data or f.size < 512000:
            raise RuntimeError("Unexpected Dabai depth layout")
        raw = (c.c_uint16 * (640 * 400)).from_address(f.data)
        # Canvas requires 640x480. Preserve pixels and mark margins invalid.
        return np.pad(np.ctypeslib.as_array(raw).reshape(400, 640), ((40, 40), (0, 0)))
    finally:
        sdk.oniFrameRelease(frame)


@contextmanager
def capture(serial):
    import cv2

    pair = devices().get(serial)
    if not pair:
        raise RuntimeError("Dabai camera missing or ambiguous")
    path, uri = pair
    camera = cv2.VideoCapture(path, cv2.CAP_V4L2)
    try:
        if not camera.isOpened() or devices().get(serial) != pair:
            raise RuntimeError("Dabai RGB unavailable or device changed")
        camera.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        camera.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        camera.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
        camera.set(cv2.CAP_PROP_FPS, FPS)
        camera.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        calibration = []
        with depth_stream(uri, serial, calibration=calibration) as depth:
            def read():
                ok, rgb = camera.read()
                if not ok or rgb.shape != (480, 640, 3):
                    raise RuntimeError("Dabai RGB frame unavailable")
                rgb_ns = time.time_ns()
                mm = read_depth(*depth)
                return rgb, mm, calibration, rgb_ns, time.time_ns()
            yield read
    finally:
        camera.release()
