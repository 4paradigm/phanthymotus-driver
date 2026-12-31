"""XYZ encoding shared by the M20 lidar previews and planar scan."""

import struct


def pack_xyz(xyz, *, max_points=None):
    """Pack little-endian sensor/pointcloud records, optionally sampling a preview."""
    if max_points is not None and len(xyz) > max_points:
        import numpy as np

        xyz = xyz[np.arange(max_points) * len(xyz) // max_points]
    return struct.pack("<II", 12, len(xyz)) + xyz.astype("<f4", copy=False).tobytes(), len(xyz)
