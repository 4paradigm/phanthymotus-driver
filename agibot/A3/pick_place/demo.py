"""Run from repository root: python -m agibot.A3.pick_place.demo"""
import base64
import json
import struct
import time
import zlib

from . import PickPlacePlugin


def fixture(now):
    """Synthetic geometry only. NOT a calibration or a real object profile."""
    observation = {"id": "synthetic-frame", "captured_at_s": now, "calibration_id": "synthetic",
                   "width": 3, "height": 3, "rectified": True, "rgb_depth_registered": True,
                   "depth_zlib_base64": base64.b64encode(zlib.compress(struct.pack("<9H", *([1000] * 9)))).decode(),
                   "objects": [{"id": "object-1", "label": "fixture", "bbox_xyxy": [0, 0, 3, 3]}]}
    profile = {"calibration_id": "synthetic", "image_size": [3, 3],
               "K": [10, 0, 1, 0, 10, 1, 0, 0, 1], "depth_scale_m": .001,
               "T_base_camera": [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]],
               "surface_to_grasp_m": [0, 0, 0], "supported_labels": ["fixture"],
               "orientation_xyzw": [0, 0, 0, 1], "lift_m": .05,
               "places": {"tray": [.1, .1, 1]}, "workspace_bounds_m": [[-2, 2], [-2, 2], [0, 2]]}
    return {"observation": observation, "profile": profile, "target_id": "object-1", "place_id": "tray"}


def main():
    plugin = PickPlacePlugin()
    preview = plugin.dispatch("preview", fixture(time.time()))
    print(json.dumps(preview, indent=2))
    assert preview["ok"]
    accepted = plugin.dispatch("simulate", {"plan_id": preview["plan_id"], "request_id": "demo",
                                           "startup_id": plugin.startup_id})
    assert "task_id" in accepted
    plugin.worker.join(3)
    result = plugin.dispatch("status", {})
    print(json.dumps(result, indent=2))
    assert result["state"] == "simulation_completed"
    assert result["hardware_commands_sent"] == 0
    plugin.stop()


if __name__ == "__main__":
    main()
