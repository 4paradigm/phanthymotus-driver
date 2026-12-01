"""A3 Ultra camera inventory and optics declarations, as data.

The one place the A3 camera set is written down. `device.py` derives
`CAMERA_TOPICS` from it and the `multi_camera` card offers its streams.
`jazzy_relay.py` keeps its own literal copy, because the relay is copied onto
the host and run with the host's Jazzy Python, where this module is not
importable. `tests/test_cameras.py` checks that the two lists agree.

Separate from `device.py` for the same reason as `unitree/r1/camera_specs.py`:
that module imports `rclpy`, and these numbers must be testable on a laptop.

**What is known and what is not.** No intrinsics, distortion coefficients or
native resolutions of any A3 camera are recorded anywhere in this repository,
and the HAL publishes no `camera_info` topic. So, per README_dev § Camera
Parameters:

* `K` and `D` are null for every stream.
* RGB `width`/`height` are what this driver has *observed* on the published
  topic (the relay resizes RGB to a 384 px long side), and null until a frame
  has been seen. Depth is always 640x480: both encoders stretch it to the
  `image/depth-zlib` contract.
* The native size of each raw frame is reported by the relay (or read from the
  raw message without it) and carried as `vendor.source_size`.
* `half_fov_rad` is filled only for the two RealSense units, from Intel's
  datasheet (`source: vendor-spec`), and only while the native frame has an
  aspect ratio the datasheet value applies to. A D4xx in a different mode crops
  the sensor, and the datasheet angle would then be the wrong number.
  Fisheye lenses have no published spec and stay `unknown`.
* The head cameras are matched to URDF links by name. The armpit, chest and
  waist cameras have no link in `resource/a3_ultra.urdf`.

Replace any of these with measured values (`phanthymotus/actucore/tools/
measure_fov.py`) and change `source` to `measured` when a lens is measured on
the robot.
"""
from __future__ import annotations

import math
import struct

VENDOR_ID = "agibot/a3"

# Physical cameras. `lens` decides the distortion model; `datasheet` holds the
# vendor's full horizontal FOV, per channel, and the aspect ratios it is valid at.
#
# Intel RealSense D400 series datasheet:
#   D415: depth 65 x 40 deg at 1280x720 (16:9); RGB 69 x 42 deg at 1920x1080 (16:9).
#   D457 (D450 optics, same as D455): depth 87 x 58 deg at 1280x720 (16:9);
#         RGB 90 x 65 deg at 1280x800 (16:10).
# The aspect check is a guard, not a proof. A frame scaled down by the HAL or
# the relay keeps the angle. A centre crop with the same aspect would not, and
# nothing in the frame can show that. Measure before relying on these.
PHYSICAL = {
    "head_left_fisheye": {
        "title": "头部左鱼眼", "lens": "fisheye", "model": None,
        "urdf_link": "ultra_head_fisheye_camera_left_Link",
    },
    "head_right_fisheye": {
        "title": "头部右鱼眼", "lens": "fisheye", "model": None,
        "urdf_link": "ultra_head_fisheye_camera_right_Link",
    },
    "head_rear_fisheye": {
        "title": "头部后鱼眼", "lens": "fisheye", "model": None,
        "urdf_link": "ultra_head_fisheye_camera_back_Link",
    },
    # Both stereo sensors sit in one module, and the URDF has one link for the
    # whole module. The baseline between the two lenses is not recorded.
    "head_stereo_left_fisheye": {
        "title": "头部双目左", "lens": "fisheye", "model": None,
        "urdf_link": "ultra_head_stereo_camera_Link",
    },
    "head_stereo_right_fisheye": {
        "title": "头部双目右", "lens": "fisheye", "model": None,
        "urdf_link": "ultra_head_stereo_camera_Link",
    },
    "armpit_right_fisheye": {
        "title": "右腋下鱼眼", "lens": "fisheye", "model": None, "urdf_link": None,
    },
    "chest_front_d457": {
        "title": "胸前 D457", "lens": "realsense", "model": "Intel RealSense D457",
        "urdf_link": None,
        "datasheet": {"rgb": {"hfov_deg": 90.0, "aspects": [(16, 10)]},
                      "depth": {"hfov_deg": 87.0, "aspects": [(16, 9)]}},
    },
    "waist_front_d415": {
        "title": "腰前 D415", "lens": "realsense", "model": "Intel RealSense D415",
        "urdf_link": None,
        "datasheet": {"rgb": {"hfov_deg": 69.0, "aspects": [(16, 9)]},
                      "depth": {"hfov_deg": 65.0, "aspects": [(16, 9)]}},
    },
}

_FORMATS = {"rgb": "image/jpeg", "depth": "image/depth-zlib"}


def _stream(camera, channel, robot_topic, title):
    return {"camera": camera, "channel": channel, "robot_topic": robot_topic,
            "format": _FORMATS[channel], "title": title}


# Streams, keyed by the names config.yaml `plugins.camera.streams`, the relay
# and the published topics `/<ns>/camera_<key>` already use.
# The wrist D405 pair is advertised by the HAL but emits no frames on the
# inspected unit (README.md), so it is intentionally absent.
STREAMS = {
    "head_left_fisheye": _stream(
        "head_left_fisheye", "rgb", "/hal/head_left_fisheye_camera/rgb", "头部左鱼眼相机 RGB"),
    "head_right_fisheye": _stream(
        "head_right_fisheye", "rgb", "/hal/head_right_fisheye_camera/rgb", "头部右鱼眼相机 RGB"),
    "head_rear_fisheye": _stream(
        "head_rear_fisheye", "rgb", "/hal/head_rear_fisheye_camera/rgb", "头部后鱼眼相机 RGB"),
    "head_stereo_left_fisheye": _stream(
        "head_stereo_left_fisheye", "rgb", "/hal/head_stereo_left_fisheye_camera/rgb",
        "头部双目交互左相机 RGB"),
    "head_stereo_right_fisheye": _stream(
        "head_stereo_right_fisheye", "rgb", "/hal/head_stereo_right_fisheye_camera/rgb",
        "头部双目交互右相机 RGB"),
    "armpit_right_fisheye": _stream(
        "armpit_right_fisheye", "rgb", "/hal/armpit_right_fisheye_camera/rgb", "右腋下鱼眼相机 RGB"),
    "chest_front_d457_rgb": _stream(
        "chest_front_d457", "rgb", "/hal/chest_front_d457_camera/rgb", "胸前 D457 相机 RGB"),
    "chest_front_d457_depth": _stream(
        "chest_front_d457", "depth", "/hal/chest_front_d457_camera/depth", "胸前 D457 相机深度"),
    "waist_front_d415_rgb": _stream(
        "waist_front_d415", "rgb", "/hal/waist_front_d415_camera/rgb", "腰前 D415 相机 RGB"),
    "waist_front_d415_depth": _stream(
        "waist_front_d415", "depth", "/hal/waist_front_d415_camera/depth", "腰前 D415 相机深度"),
}

# README_dev § Depth Rendering: image/depth-zlib is a fixed 640x480 contract.
# Both encoders (jazzy_relay._depth_to_contract and depth_to_contract below)
# stretch every depth frame to this size before compression.
DEPTH_CONTRACT = (640, 480)


def depth_to_contract(depth):
    """Resize a (height, width) uint16 depth image to DEPTH_CONTRACT.

    Same algorithm as jazzy_relay._depth_to_contract, which cannot import this
    module. Nearest neighbour, never interpolation: averaging two depths across
    an object edge invents a surface between them. The whole frame is
    stretched, not cropped, so the horizontal field of view is unchanged.
    """
    import numpy as np
    height, width = depth.shape
    out_w, out_h = DEPTH_CONTRACT
    if (width, height) == (out_w, out_h):
        return depth
    rows = (np.arange(out_h) * height) // out_h
    cols = (np.arange(out_w) * width) // out_w
    return depth[rows[:, None], cols]


def stream_id(key: str) -> str:
    """Stable `<vendor>/<model>/<port>` id: same on every A3 Ultra and every boot."""
    spec = STREAMS[key]
    return f"{VENDOR_ID}/{spec['camera']}/{spec['channel']}"


def jpeg_size(data) -> tuple | None:
    """(width, height) from a JPEG's SOF marker, or None if not found."""
    data = bytes(data)
    if len(data) < 4 or data[:2] != b"\xff\xd8":
        return None
    i = 2
    while i + 4 <= len(data):
        if data[i] != 0xFF:
            i += 1
            continue
        marker = data[i + 1]
        if marker in (0xD8, 0x01) or 0xD0 <= marker <= 0xD7 or marker == 0xFF:
            i += 1 if marker == 0xFF else 2
            continue
        (length,) = struct.unpack(">H", data[i + 2:i + 4])
        # SOF0..SOF15, minus DHT (C4), JPG (C8) and DAC (CC).
        if 0xC0 <= marker <= 0xCF and marker not in (0xC4, 0xC8, 0xCC):
            if i + 9 > len(data):
                return None
            height, width = struct.unpack(">HH", data[i + 5:i + 9])
            return (width, height) if width and height else None
        i += 2 + length
    return None


def _matches_aspect(size, aspects, tolerance=0.01) -> bool:
    width, height = size
    ratio = width / float(height)
    return any(abs(ratio - a / float(b)) <= tolerance * (a / float(b)) for a, b in aspects)


def declare(key: str, topic: str, observed: tuple | None = None,
            source_size: tuple | None = None, pipeline_extra=()) -> list:
    """The `motus.camera/1` declaration for one stream's published topic.

    `observed` is the (width, height) this driver has seen on `topic`, or None
    before the first frame. `source_size` is the native size of the raw HAL
    frame, or None while unknown. Neither changes the optics; they only decide
    which of the fixed facts above can be stated.

    Depth is always published at DEPTH_CONTRACT: both encoders stretch the
    whole frame to it, so that is its size whatever was observed.
    """
    from common.camera_info import build

    spec = STREAMS[key]
    camera = PHYSICAL[spec["camera"]]
    channel = spec["channel"]
    ident = stream_id(key)
    if channel == "depth":
        observed = DEPTH_CONTRACT
    width, height = observed if observed else (None, None)
    # Which aspect the datasheet angle is checked against: the native frame
    # when known. Depth is stretched to 4:3, so its published aspect says
    # nothing about the lens. RGB is scaled with its aspect kept, so the
    # published frame is a fallback for it.
    aspect_size = source_size or (observed if channel == "rgb" else None)

    half_fov = None
    source = "unknown"
    vendor = {
        "camera": camera["title"],
        "stream": key,
        "robot_topic": spec["robot_topic"],
        "mounting": {"urdf_link": camera["urdf_link"],
                     "note": ("matched to the URDF link by name; extrinsics come from "
                              "resource/a3_ultra.urdf") if camera["urdf_link"] else
                             "no link for this camera in resource/a3_ultra.urdf"},
        "size": ("fixed by the image/depth-zlib contract" if channel == "depth" else
                 "observed on the published topic" if observed else "no frame observed yet"),
        "source_size": list(source_size) if source_size else None,
    }
    if camera["model"]:
        vendor["model"] = camera["model"]
    if channel == "depth" and source_size and tuple(source_size) != DEPTH_CONTRACT:
        vendor["resized"] = (
            f"native {source_size[0]}x{source_size[1]} stretched to "
            f"{DEPTH_CONTRACT[0]}x{DEPTH_CONTRACT[1]} (nearest neighbour, no crop): "
            "horizontal FOV is unchanged, pixels are no longer square")

    datasheet = (camera.get("datasheet") or {}).get(channel)
    if datasheet:
        vendor["datasheet_hfov_deg"] = datasheet["hfov_deg"]
        if aspect_size and _matches_aspect(aspect_size, datasheet["aspects"]):
            half_fov = math.radians(datasheet["hfov_deg"] / 2.0)
            source = "vendor-spec"
        else:
            vendor["note"] = (
                "datasheet FOV not applied: it is valid at aspect "
                + " or ".join(f"{a}:{b}" for a, b in datasheet["aspects"])
                + (f", the native frame is {aspect_size[0]}x{aspect_size[1]}" if aspect_size
                   else ", and the native frame size is not known yet")
                + ". Measure the lens on the robot before relying on it")
    else:
        vendor["note"] = ("fisheye lens without a published spec; FOV and distortion "
                          "coefficients have to be measured on the robot")

    # A D4xx depth image is computed from rectified stereo, so it is pinhole.
    # The D4xx colour sensor has a small Brown-Conrady distortion whose
    # coefficients are not known here, so it is not declared as pinhole.
    if camera["lens"] == "fisheye":
        distortion = "fisheye"
    elif channel == "depth":
        distortion = "pinhole"
    else:
        distortion = "unknown"
    pipeline = [ident, *pipeline_extra]
    if "resized" in vendor:
        pipeline.append(f"{VENDOR_ID}/depth_to_{DEPTH_CONTRACT[0]}x{DEPTH_CONTRACT[1]}")
    return [build(topic=topic, format=spec["format"], id=ident,
                  width=width, height=height,
                  distortion_model=distortion,
                  half_fov_rad=half_fov, source=source,
                  pipeline=pipeline,
                  vendor=vendor)]
