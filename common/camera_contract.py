"""Camera identity and data semantics; no ROS, image or device SDK imports.

Shared by every RealSense `ext_camera` card (franka/fr3, agilex/piper) so the
same channel reports the same frame id and the same `info` fields on every
robot. It used to be copied per driver, and the copies had started to differ.

`ENCODINGS` is the layout of the *decoded* image (what a consumer gets after
decompressing the topic payload), not the wire format: the topic itself is
`image/jpeg` for rgb/infrared and `image/depth-zlib` for depth.
"""

ENCODINGS = {"rgb": "bgr8", "depth": "16UC1", "infrared": "mono8"}
UNITS = {"rgb": "color", "depth": "mm", "infrared": "intensity"}
STREAM_INDEX = {"rgb": 0, "depth": 0, "infrared": 1}


def optical_frame_id(namespace, serial, channel):
    if channel not in ("rgb", "depth", "infrared"):
        raise ValueError("Unsupported camera channel")
    if not serial:
        return None
    # Distinct encodings prevent punctuation-normalization collisions.
    identity = "serial_" + serial if serial.isascii() and serial.isalnum() else "hex_" + serial.encode("utf-8").hex()
    return f"{namespace}_{identity}_{channel}_optical"


def stream_semantics(namespace, serial, channel):
    result = {
        "frame_id": optical_frame_id(namespace, serial, channel),
        "encoding": ENCODINGS[channel],
        "unit": UNITS[channel],
        "stream_index": STREAM_INDEX[channel],
        "timestamp_source": "publication_clock",
        "hardware_capture_timestamp_available": False,
        "image_semantics": {
            "rgb": "color", "depth": "native_depth_distance",
            "infrared": "left_near_infrared_intensity_not_temperature",
        }[channel],
    }
    if channel == "depth":
        result.update(depth_aligned_to_rgb=False, depth_unit="mm", invalid_depth_value=0)
    return result
