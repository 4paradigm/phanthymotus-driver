"""Read chassis-frame XYZ point clouds in the vendor SDK's Python runtime."""

import math
import os
import sys
import struct
import threading
from array import array

SOURCES = {-4: "left_front", -8: "right_rear"}
MAX_POINTS = 150_000
XYZ = struct.Struct("<fff")
HEADER = struct.Struct("<4siQI")
MAGIC = b"HLC1"
MAX_STAMP_NS = (1 << 31) * 1_000_000_000 - 1


def pack_points(points):
    """Return finite XYZ as little-endian float32 with no per-point metadata."""
    if len(points) > MAX_POINTS:
        return array("f")
    data = array("f")
    for point in points:
        x, y, z = point.x, point.y, point.z
        if math.isfinite(x) and math.isfinite(y) and math.isfinite(z):
            data.extend((x, y, z))
    if sys.byteorder != "little":
        data.byteswap()
    return data


def main(host, port, data_fd):
    import point_cloud
    import py_client_common as rpc

    config = rpc.ClientConfig()
    config.ip = host
    config.port = int(port)
    config.connect_timeout_ms = config.call_timeout_ms = 3000
    if not rpc.init_client(config) or not point_cloud.has_point_cloud_dev():
        return 1

    # The callback only keeps the newest frame per lidar. Packing runs on this
    # thread, and a frame that arrives while it is busy replaces the unsent one,
    # so a slow pack drops frames instead of queueing them in the SDK.
    latest = {}
    ready = threading.Condition()

    def receive(frame):
        location, stamp = frame.location, frame.timestamp_ns
        if location in SOURCES and 0 < stamp <= MAX_STAMP_NS:
            with ready:
                latest[location] = (stamp, frame.points)
                ready.notify()

    point_cloud.point_cloud_pub(receive)
    with os.fdopen(int(data_fd), "wb") as output:
        while True:
            with ready:
                while not latest:
                    ready.wait()
                location, (stamp, points) = latest.popitem()
            data = pack_points(points)
            if data:
                output.write(HEADER.pack(MAGIC, location, stamp, len(data) // 3))
                output.write(data)
                output.flush()


if __name__ == "__main__":
    from common import logsafe

    logsafe.install()
    raise SystemExit(main(*sys.argv[1:]))
