"""One optional registered image pair from the existing RealSense worker."""

import cv2
import numpy as np


def aligned_pair(frames, aligner, scale, stream, received, stamp_ns):
    color, depth = frames.get_color_frame(), frames.get_depth_frame()
    skew = abs(color.get_timestamp() - depth.get_timestamp())
    if color.get_frame_timestamp_domain() != depth.get_frame_timestamp_domain() or not skew <= 50:
        raise ValueError("UNSYNCED_FRAMES")
    registered = aligner.process(frames).get_depth_frame()
    mm = np.rint(np.asanyarray(registered.get_data()) * (scale * 1000))
    rgb = cv2.cvtColor(np.asanyarray(color.get_data()), cv2.COLOR_BGR2RGB)
    if mm.shape != rgb.shape[:2] or not np.all((mm >= 0) & (mm <= 65535)):
        raise ValueError("INVALID_REGISTRATION")
    intr = color.profile.as_video_stream_profile().get_intrinsics()
    k = np.array([[intr.fx, 0, intr.ppx], [0, intr.fy, intr.ppy], [0, 0, 1]], float)
    mm = mm.astype(np.uint16)
    if any(intr.coeffs):
        if str(intr.model).split(".")[-1] != "brown_conrady":
            raise ValueError("UNSUPPORTED_DISTORTION")
        maps = cv2.initUndistortRectifyMap(
            k, np.array(intr.coeffs), None, k, mm.shape[::-1], cv2.CV_32FC1
        )
        rgb = cv2.remap(rgb, *maps, cv2.INTER_LINEAR)
        mm = cv2.remap(mm, *maps, cv2.INTER_NEAREST)
    return {
        "rgb": rgb,
        "depth_mm": mm,
        "K": k,
        "stream": stream,
        "received": received,
        "stamp_ns": stamp_ns,
        "frames": (color.get_frame_number(), depth.get_frame_number()),
        "skew_ms": skew,
    }
