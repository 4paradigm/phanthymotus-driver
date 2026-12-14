"""A3 cache/VOP adapter. Reads existing frames; never starts camera or ROS nodes."""
import base64
import hashlib
import math
import time
from copy import deepcopy
from uuid import uuid4

try:
    from .. import cameras
except ImportError:  # A3's flat module layout inside its driver image
    import cameras


class CachedInputs:
    def __init__(self, nodes, rgb="chest_front_d457_rgb", depth="chest_front_d457_depth", *, clock=time.time):
        self.nodes, self.rgb, self.depth, self.clock = nodes, rgb, depth, clock
        a, b = cameras.STREAMS[rgb], cameras.STREAMS[depth]
        if a["camera"] != b["camera"] or a["channel"] != "rgb" or b["channel"] != "depth":
            raise ValueError("RGB and depth must be channels of the same A3 physical camera")
        nodes.latest_frames.register("camera_" + rgb, jpeg=True)
        nodes.latest_frames.register("camera_" + depth, jpeg=False)

    def read(self, vop, provenance, profile):
        """Provenance is a recorded sidecar, not guessed from cache arrival age."""
        now = self.clock()
        rgb = self.nodes.latest_frames.get("camera_" + self.rgb, max_age_s=.5)
        depth = self.nodes.latest_frames.get("camera_" + self.depth, max_age_s=.5)
        if rgb is None or depth is None:
            raise ValueError("A3 cache frames unavailable or stale; start ext_camera separately")
        size = cameras.jpeg_size(rgb.data)
        if size is None:
            raise ValueError("RGB JPEG has no valid dimensions")
        if provenance.get("clock_domain") != "unix" or provenance.get("rectified") is not True:
            raise ValueError("recorded Unix capture times and rectified declaration required")
        if provenance.get("vop_camera_id") != cameras.stream_id(self.rgb):
            raise ValueError("VOP result belongs to another or unknown camera")
        if provenance.get("depth_registered_to") != self.rgb:
            raise ValueError("depth must be registered to this RGB optical view")
        if provenance.get("rgb_sha256") != hashlib.sha256(rgb.data).hexdigest():
            raise ValueError("RGB sidecar does not describe this cached frame")
        if provenance.get("depth_sha256") != hashlib.sha256(depth.data).hexdigest():
            raise ValueError("depth sidecar does not describe this cached frame")
        stamps = [provenance["rgb_capture_s"], provenance["depth_capture_s"], vop["image_stamp"]]
        if any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) for v in stamps):
            raise ValueError("invalid capture time")
        if any(not 0 <= now - t <= .5 for t in stamps) or max(stamps) - min(stamps) > .03:
            raise ValueError("capture frames are stale or not synchronized within 30ms replay bound")
        if provenance["calibration_id"] != profile["calibration_id"]:
            raise ValueError("calibration mismatch")
        width, height = cameras.DEPTH_CONTRACT
        if profile["image_size"] != [width, height]:
            raise ValueError("profile K must describe A3 depth contract resolution")
        objects = vop["objects"]
        if not isinstance(objects, list) or len(objects) > 100:
            raise ValueError("invalid VOP object list")
        converted = []
        for index, obj in enumerate(objects):
            box = obj.get("bbox")
            if not isinstance(box, list) or len(box) != 4:
                raise ValueError("VOP publish_bbox=true is required; center-only detections are insufficient")
            if any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) for v in box):
                raise ValueError("invalid bbox")
            x0, y0, x1, y1 = box
            if not (0 <= x0 < x1 <= size[0] and 0 <= y0 < y1 <= size[1]):
                raise ValueError("VOP bbox is outside the associated RGB frame")
            confidence = obj.get("confidence")
            if not isinstance(confidence, (int, float)) or isinstance(confidence, bool) or not 0 <= confidence <= 1:
                raise ValueError("invalid VOP confidence")
            converted.append({"id": str(index), "label": obj["name"], "confidence": confidence,
                              "bbox_xyxy": [math.floor(x0 * width / size[0]), math.floor(y0 * height / size[1]),
                                            math.ceil(x1 * width / size[0]), math.ceil(y1 * height / size[1])]})
        observation = {"id": uuid4().hex, "captured_at_s": min(stamps), "calibration_id": profile["calibration_id"],
                       "width": width, "height": height, "rectified": True, "rgb_depth_registered": True,
                       "depth_zlib_base64": base64.b64encode(depth.data).decode(), "objects": converted}
        declarations = cameras.declare(self.rgb, "replay/rgb", observed=size)
        declarations += cameras.declare(self.depth, "replay/depth")
        return {"observation": observation, "profile": deepcopy(profile), "camera_info": declarations,
                "verification_level": "cached_bytes_with_recorded_provenance",
                "source_capture_metadata_native": False}
