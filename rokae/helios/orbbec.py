"""Capture Gemini 335Lg depth frames with Orbbec SDK 2.9.3."""

from contextlib import ExitStack
import ctypes as C
from functools import lru_cache
import math
import os
import sys
import time
from pathlib import Path

from deflate import zlib_compress
import numpy as np

WIDTH, HEIGHT, DEPTH_FPS = 640, 480, 30
DEPTH_FORMAT = "16UC1; compressedDepth zlib"
SDK_DIR = Path("/opt/orbbec-sdk")
# Orbbec SDK 2.9.3 ObTypes.h.
SENSOR_DEPTH = 3
FORMAT_Y16 = 8
PTR, ENUM, UINT = C.c_void_p, C.c_int, C.c_uint32


class Intrinsic(C.Structure):
    _fields_ = [(axis, C.c_float) for axis in ("fx", "fy", "cx", "cy")] + [
        ("width", C.c_int16), ("height", C.c_int16)]


class SDK:
    def __init__(self, directory):
        self.lib = C.CDLL(str(directory / "libOrbbecSDK.so.2.9.3"))
        self.lib.ob_error_get_message.argtypes = [PTR]
        self.lib.ob_error_get_message.restype = C.c_char_p
        self.lib.ob_delete_error.argtypes = [PTR]
        self.lib.ob_delete_error.restype = None

    def bind(self, name, result, *arguments):
        fn = getattr(self.lib, "ob_" + name)
        fn.argtypes = [*arguments, C.POINTER(PTR)]
        fn.restype = result

        def call(*values):
            err = PTR()
            value = fn(*values, C.byref(err))
            if err.value:
                message = self.lib.ob_error_get_message(err)
                self.lib.ob_delete_error(err)
                raise RuntimeError(f"{name}: {(message or b'unknown SDK error').decode(errors='replace')}")
            return value

        return call

    def own(self, stack, value, release):
        if not value:
            raise RuntimeError(f"SDK returned a null handle for {release}")
        stack.callback(self.bind(release, None, PTR), value)
        return value

    def device(self, stack, directory, uid):
        create = self.bind("create_context_with_config", PTR, C.c_char_p)
        ctx = self.own(stack, create(os.fsencode(directory / "OrbbecSDKConfig.xml")), "delete_context")
        self.bind("enable_net_device_enumeration", None, PTR, C.c_bool)(ctx, False)
        devices = self.own(stack, self.bind("query_device_list", PTR, PTR)(ctx), "delete_device_list")
        count = self.bind("device_list_get_count", UINT, PTR)(devices)
        name_for = self.bind("device_list_get_device_name", C.c_char_p, PTR, UINT)
        uid_for = self.bind("device_list_get_device_uid", C.c_char_p, PTR, UINT)
        for i in range(count):
            if uid_for(devices, i) == uid.encode("ascii"):
                if name_for(devices, i) not in (b"Gemini 335Lg", b"Orbbec Gemini 335Lg"):
                    raise RuntimeError(f"the camera on GMSL2 link {uid} is not a Gemini 335Lg")
                return self.own(stack, self.bind("device_list_get_device", PTR, PTR, UINT)(
                    devices, i), "delete_device")
        raise RuntimeError(f"Gemini 335Lg is not available at GMSL2 link {uid}")

    def depth_profile(self, stack, device):
        sensor = self.own(stack, self.bind("device_get_sensor", PTR, PTR, ENUM)(
            device, SENSOR_DEPTH), "delete_sensor")
        profiles = self.own(stack, self.bind("sensor_get_stream_profile_list", PTR, PTR)(
            sensor), "delete_stream_profile_list")
        get_count = self.bind("stream_profile_list_get_count", UINT, PTR)
        get_profile = self.bind("stream_profile_list_get_profile", PTR, PTR, ENUM)
        fields = [self.bind("video_stream_profile_get_" + name, UINT, PTR)
                  for name in ("width", "height", "fps")]
        field_format = self.bind("stream_profile_get_format", ENUM, PTR)

        for i in range(get_count(profiles)):
            profile = self.own(stack, get_profile(profiles, i), "delete_stream_profile")
            if field_format(profile) == FORMAT_Y16 and tuple(
                    field(profile) for field in fields) == (WIDTH, HEIGHT, DEPTH_FPS):
                return profile
        raise RuntimeError("the selected camera does not support the required depth profile")


def encode_depth(raw, scale_mm):
    if len(raw) != WIDTH * HEIGHT * 2 or not math.isfinite(scale_mm) or not 0 < scale_mm <= 100:
        raise ValueError("invalid native depth frame or scale")
    if scale_mm != 1.0 or sys.byteorder != "little":
        pixels = np.frombuffer(raw, dtype=np.uint16)
        if scale_mm != 1.0:
            pixels = depth_scale_table(scale_mm)[pixels]
        raw = pixels.astype("<u2", copy=False).tobytes()
    return zlib_compress(raw, 4)


@lru_cache(maxsize=4)
def depth_scale_table(scale_mm):
    values = np.arange(65536, dtype=np.float64) * scale_mm
    values[(values < 1) | (values > 65535)] = 0
    return np.rint(values).astype("<u2")


def get_intrinsic(sdk, profile):
    try:
        i = sdk.bind("video_stream_profile_get_intrinsic", Intrinsic, PTR)(profile)
    except RuntimeError:
        return None
    if (i.width, i.height) == (WIDTH, HEIGHT) and i.fx > 0 and i.fy > 0 and all(
            math.isfinite(value) for value in (i.fx, i.fy, i.cx, i.cy)):
        return [i.fx, 0.0, i.cx, 0.0, i.fy, i.cy, 0.0, 0.0, 1.0]
    return None


def depth_reader(sdk):
    get = sdk.bind("frameset_get_depth_frame", PTR, PTR)
    width = sdk.bind("video_frame_get_width", UINT, PTR)
    height = sdk.bind("video_frame_get_height", UINT, PTR)
    fmt = sdk.bind("frame_get_format", ENUM, PTR)
    size = sdk.bind("frame_get_data_size", UINT, PTR)
    data = sdk.bind("frame_get_data", PTR, PTR)
    scale = sdk.bind("depth_frame_get_value_scale", C.c_float, PTR)
    stamp = sdk.bind("frame_get_timestamp_us", C.c_uint64, PTR)
    count = WIDTH * HEIGHT * 2

    def read(stack, frameset):
        frame = get(frameset)
        if not frame:
            return None
        sdk.own(stack, frame, "delete_frame")
        if (width(frame), height(frame), fmt(frame), size(frame)) != (WIDTH, HEIGHT, FORMAT_Y16, count):
            raise ValueError("unexpected Y16 frame layout")
        address = data(frame)
        if not address:
            raise ValueError("empty depth buffer")
        return stamp(frame), encode_depth(C.string_at(address, count), scale(frame))

    return read


def capture(uid, stop, publish_frame, publish_fps):
    """Own one SDK depth stream for the lifetime of its capture thread."""
    sdk = SDK(SDK_DIR)
    with ExitStack() as stack:
        device = sdk.device(stack, SDK_DIR, uid)
        pipe = sdk.own(stack, sdk.bind("create_pipeline_with_device", PTR, PTR)(
            device), "delete_pipeline")
        config = sdk.own(stack, sdk.bind("create_config", PTR)(), "delete_config")
        enable = sdk.bind("config_enable_stream_with_stream_profile", None, PTR, PTR)
        profile = sdk.depth_profile(stack, device)
        enable(config, profile)
        geometry = get_intrinsic(sdk, profile)
        read = depth_reader(sdk)
        if stop.is_set():
            return
        sdk.bind("pipeline_start_with_config", None, PTR, PTR)(pipe, config)
        stack.callback(sdk.bind("pipeline_stop", None, PTR), pipe)
        wait = sdk.bind("pipeline_wait_for_frameset", PTR, PTR, UINT)
        previous = 0
        interval = 1 / publish_fps
        tolerance = 1 / (4 * DEPTH_FPS)
        next_publish = 0.0
        deadline = time.monotonic() + 6
        while not stop.is_set():
            if time.monotonic() > deadline:
                raise TimeoutError("no fresh depth frames")
            with ExitStack() as frames:
                frame_set = wait(pipe, 500)
                if not frame_set:
                    continue
                sdk.own(frames, frame_set, "delete_frame")
                captured = time.monotonic()
                if captured + tolerance < next_publish:
                    continue
                sample = read(frames, frame_set)
            if sample is None or sample[0] <= previous:
                continue
            previous, data = sample
            # Allow frame-arrival jitter, but re-anchor after a stall instead of
            # sending queued frames in a catch-up burst.
            next_publish = max(next_publish, captured - tolerance) + interval
            deadline = time.monotonic() + 6
            publish_frame(captured, previous, data, geometry)
