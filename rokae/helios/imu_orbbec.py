"""Read synchronized acceleration and angular velocity from one Gemini 335Lg."""

from contextlib import ExitStack
import ctypes as C
import math
import os
from pathlib import Path
import queue
import time

from common import logsafe

from .imu_orientation import OrientationFilter


IMU_HZ = 50
# Orbbec SDK v2.9.3 OBSensorType, used by ob_device_get_sensor:
# https://github.com/orbbec/OrbbecSDK_v2/blob/v2.9.3/include/libobsensor/h/ObTypes.h#L167-L182
SENSOR_ACCEL, SENSOR_GYRO = 4, 5
# Orbbec SDK v2.9.3 OBFrameType, used by ob_frameset_get_frame:
# https://github.com/orbbec/OrbbecSDK_v2/blob/v2.9.3/include/libobsensor/h/ObTypes.h#L208-L226
# Depth is 3, accelerometer is 4, gyroscope is 7, left IR is 8.
FRAME_ACCEL, FRAME_GYRO = 4, 7
RATE_50_HZ = 6  # OBSampleRate
PTR, ENUM, UINT = C.c_void_p, C.c_int, C.c_uint32


class XYZ(C.Structure):
    _fields_ = [(axis, C.c_float) for axis in "xyz"]

    def values(self):
        return self.x, self.y, self.z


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

    def device(self, stack, directory, serial, uid):
        create = self.bind("create_context_with_config", PTR, C.c_char_p)
        ctx = self.own(stack, create(os.fsencode(directory / "OrbbecSDKConfig.xml")), "delete_context")
        self.bind("enable_net_device_enumeration", None, PTR, C.c_bool)(ctx, False)
        devices = self.own(stack, self.bind("query_device_list", PTR, PTR)(ctx), "delete_device_list")
        count = self.bind("device_list_get_count", UINT, PTR)(devices)
        name_for = self.bind("device_list_get_device_name", C.c_char_p, PTR, UINT)
        id_field = "serial_number" if serial else "uid"
        wanted = (serial or uid).encode("ascii")
        id_for = self.bind(f"device_list_get_device_{id_field}", C.c_char_p, PTR, UINT)
        for i in range(count):
            if id_for(devices, i) == wanted:
                if name_for(devices, i) not in (b"Gemini 335Lg", b"Orbbec Gemini 335Lg"):
                    raise RuntimeError(f"configured camera {id_field} is not a Gemini 335Lg")
                return self.own(stack, self.bind("device_list_get_device", PTR, PTR, UINT)(
                    devices, i), "delete_device")
        location = "configured serial" if serial else f"GMSL2 link {uid}"
        raise RuntimeError(f"Gemini 335Lg is not available at {location}")

    def imu_profile(self, stack, device, kind, sensor_type):
        sensor = self.own(stack, self.bind("device_get_sensor", PTR, PTR, ENUM)(
            device, sensor_type), "delete_sensor")
        profiles = self.own(stack, self.bind("sensor_get_stream_profile_list", PTR, PTR)(
            sensor), "delete_stream_profile_list")
        count = self.bind("stream_profile_list_get_count", UINT, PTR)(profiles)
        get_profile = self.bind("stream_profile_list_get_profile", PTR, PTR, ENUM)
        rate = self.bind(kind + "_stream_profile_get_sample_rate", ENUM, PTR)
        for index in range(count):
            profile = self.own(stack, get_profile(profiles, index), "delete_stream_profile")
            if rate(profile) == RATE_50_HZ:
                return profile
        raise RuntimeError(f"the selected camera does not support the required {kind} profile")


def imu_reader(sdk):
    get = sdk.bind("frameset_get_frame", PTR, PTR, ENUM)
    stamp = sdk.bind("frame_get_timestamp_us", C.c_uint64, PTR)
    accel_values = sdk.bind("accel_frame_get_value", XYZ, PTR)
    gyro_values = sdk.bind("gyro_frame_get_value", XYZ, PTR)
    orientation = OrientationFilter()

    def read(stack, frameset):
        accel, gyro = get(frameset, FRAME_ACCEL), get(frameset, FRAME_GYRO)
        if accel:
            sdk.own(stack, accel, "delete_frame")
        if gyro:
            sdk.own(stack, gyro, "delete_frame")
        if not (accel and gyro):
            return None
        timestamp = stamp(accel)
        if not timestamp or timestamp != stamp(gyro):
            return None
        a, g = accel_values(accel).values(), gyro_values(gyro).values()
        if not all(math.isfinite(value) for value in a + g):
            return None
        # Update from every paired sample before the queue can drop a frame.
        return timestamp, (a, g, orientation.update(timestamp, a, g))

    return read


def capture(directory, serial, uid, stop, output):
    """A child process owns the camera. It returns only data and status."""
    logsafe.install(check_fd=False)
    # If the parent must terminate capture, a full queue must not hang child teardown.
    output.cancel_join_thread()
    try:
        directory = Path(directory)
        sdk = SDK(directory)
        sdk.bind("set_logger_severity", None, ENUM)(6)  # OB_LOG_SEVERITY_OFF
        with ExitStack() as stack:
            device = sdk.device(stack, directory, serial, uid)
            pipe = sdk.own(stack, sdk.bind("create_pipeline_with_device", PTR, PTR)(
                device), "delete_pipeline")
            config = sdk.own(stack, sdk.bind("create_config", PTR)(), "delete_config")
            enable = sdk.bind("config_enable_stream_with_stream_profile", None, PTR, PTR)
            enable(config, sdk.imu_profile(stack, device, "accel", SENSOR_ACCEL))
            enable(config, sdk.imu_profile(stack, device, "gyro", SENSOR_GYRO))
            read = imu_reader(sdk)
            sdk.bind("pipeline_start_with_config", None, PTR, PTR)(pipe, config)
            stack.callback(sdk.bind("pipeline_stop", None, PTR), pipe)
            wait = sdk.bind("pipeline_wait_for_frameset", PTR, PTR, UINT)
            previous = 0
            deadline = time.monotonic() + 6
            while not stop.is_set():
                if time.monotonic() > deadline:
                    raise RuntimeError("no fresh sensor frames")
                with ExitStack() as frames:
                    frame_set = wait(pipe, 500)
                    if not frame_set:
                        continue
                    sdk.own(frames, frame_set, "delete_frame")
                    captured = time.monotonic()
                    sample = read(frames, frame_set)
                    if sample is None or sample[0] <= previous:
                        continue
                    previous, data = sample
                    deadline = time.monotonic() + 6
                    try:
                        output.put_nowait(("frame", captured, previous, data))
                    except queue.Full:
                        pass
    except (OSError, RuntimeError, ValueError) as exc:
        try:
            output.put(("error", " ".join(str(exc).split())[:300]), timeout=.4)
            # Give the queue feeder a moment to flush before exiting.
            stop.wait(.1)
        except queue.Full:
            pass
