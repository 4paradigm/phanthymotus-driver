"""Offline sample recording/replay. No sockets, ROS nodes, publishers or Git writes."""
import argparse
import hashlib
import io
import json
import math
from pathlib import Path
import tempfile
import time
import zlib
from types import SimpleNamespace

from .inputs import CachedInputs
from .planning import build_preview
from .joints import normalize_joints
from .model import A3Model

try:
    from ..latest_frames import LatestFrameCache
    from ..cameras import stream_id
except ImportError:
    from latest_frames import LatestFrameCache
    from cameras import stream_id

REQUIRED = {"rgb.jpg", "depth.zlib", "vop.json", "provenance.json", "profile.json", "joints.json"}
ALLOWED = REQUIRED | {"scene.json"}


def decode(data):
    def invalid(value):
        raise ValueError("nonfinite JSON number: " + value)
    result = json.loads(data.decode("utf-8-sig"), parse_constant=invalid)
    if not isinstance(result, dict):
        raise ValueError("sample JSON files must contain objects")
    return result


def encode(value):
    return (json.dumps(value, ensure_ascii=True, indent=2, allow_nan=False) + "\n").encode()


def model_identity():
    model = A3Model()
    package = Path(__file__).resolve().parent
    files = [package / name for name in ("joints.py", "model.py", "inputs.py", "planning.py", "geometry.py", "collision.py", "trajectory.py", "executor.py", "pipeline.py")]
    files += [package.parent / "joint_model.py"]
    return {"schema": "A3_ULTRA_O10_merged/1", "merged_urdf_sha256": hashlib.sha256(model.xml.encode()).hexdigest(),
            "code": {path.name: hashlib.sha256(path.read_bytes()).hexdigest() for path in files}}


def validate_files(files):
    if not REQUIRED <= set(files) <= ALLOWED:
        raise ValueError("sample must contain only the declared input files")
    for name, data in files.items():
        if not isinstance(data, bytes) or len(data) > 16 * 1024 * 1024:
            raise ValueError("sample file exceeds 16 MiB or is not bytes")
        if name.endswith(".json"):
            decode(data)


def record_sample(output, files, *, origin="recorded_unverified"):
    """Keep raw inputs, including invalid semantic samples useful for debugging."""
    validate_files(files)
    if origin not in {"recorded_unverified", "synthetic"}:
        raise ValueError("invalid sample origin")
    output = Path(output).resolve()
    if output.exists():
        raise ValueError("sample output exists; never overwrite a recording")
    output.parent.mkdir(parents=True, exist_ok=True)
    manifest = {"schema": "a3.grasp.sample/1", "origin": origin, "hardware_execution": False,
                "semantic_validation": "not_run", "model_identity": model_identity(), "files": {
                    name: {"bytes": len(data), "sha256": hashlib.sha256(data).hexdigest()}
                    for name, data in files.items()}}
    with tempfile.TemporaryDirectory(prefix="a3-record-", dir=output.parent) as folder:
        pending = Path(folder) / "sample"
        pending.mkdir()
        for name, data in files.items():
            (pending / name).write_bytes(data)
        (pending / "manifest.json").write_bytes(encode(manifest))
        # Windows rename refuses an existing destination; never silently replace a sample.
        if output.exists():
            raise ValueError("sample destination appeared while recording")
        pending.rename(output)
    return manifest


def read_files(folder):
    folder = Path(folder).resolve()
    files = {}
    for name in ALLOWED:
        path = folder / name
        if not path.exists():
            continue
        if path.is_symlink() or not path.resolve().is_relative_to(folder) or not path.is_file():
            raise ValueError("sample assets must be regular files within their directory")
        if path.stat().st_size > 16 * 1024 * 1024:
            raise ValueError("sample asset too large")
        files[name] = path.read_bytes()
    validate_files(files)
    return files


def load_sample(folder):
    folder = Path(folder).resolve()
    path = folder / "manifest.json"
    if path.is_symlink() or path.stat().st_size > 1024 * 1024:
        raise ValueError("invalid manifest file")
    manifest = decode(path.read_bytes())
    if manifest.get("schema") != "a3.grasp.sample/1" or manifest.get("origin") not in {"synthetic", "recorded_unverified"}:
        raise ValueError("unknown sample manifest")
    if not REQUIRED <= set(manifest["files"]) <= ALLOWED:
        raise ValueError("manifest contains missing or unsafe asset names")
    files = read_files(folder)
    if set(files) != set(manifest["files"]):
        raise ValueError("sample asset list differs from manifest")
    for name, data in files.items():
        expected = manifest["files"][name]
        if expected["bytes"] != len(data) or expected["sha256"] != hashlib.sha256(data).hexdigest():
            raise ValueError("sample hash mismatch: " + name)
    return files, manifest


def replay_sample(folder, *, target_id="0", target_label=None, place_id="tray", check_motion=False, side="right"):
    files, manifest = load_sample(folder)
    if manifest.get("model_identity") != model_identity():
        raise ValueError("model or mapping code changed; retain original sample and inspect before re-recording")
    vop, meta, profile, joints = (decode(files[name]) for name in
                                ("vop.json", "provenance.json", "profile.json", "joints.json"))
    times = [meta["rgb_capture_s"], meta["depth_capture_s"], vop["image_stamp"]]
    times += [group["captured_at_s"] for group in joints["groups"].values()]
    if any(isinstance(t, bool) or not isinstance(t, (int, float)) or not math.isfinite(t) for t in times):
        raise ValueError("invalid sample capture time")
    replay_time = max(times)
    # Arrival clock is deliberately virtual. Original capture times are not rewritten.
    cache = LatestFrameCache(clock=lambda: 0.)
    nodes = SimpleNamespace(latest_frames=cache)
    adapter = CachedInputs(nodes, clock=lambda: replay_time)
    cache.put("camera_chest_front_d457_rgb", files["rgb.jpg"])
    cache.put("camera_chest_front_d457_depth", files["depth.zlib"])
    adapted = adapter.read(vop, meta, profile)
    if target_label is not None:
        from .planning import select_target
        selected = select_target(adapted["observation"]["objects"], target_label, target_id)
        if not selected["ok"]:
            return selected
        target_id = selected["target_id"]
    normalized = normalize_joints(joints, now=replay_time)
    preview = build_preview(adapted["observation"], profile, target_id, place_id, replay_time)
    result = {"ok": True, "sample_origin": manifest["origin"], "replay_time_s": replay_time,
              "arrival_clock": "virtual_replay", "hash_integrity_verified": True,
              "preview": preview, "normalized_joints": normalized, "motion_ready": False,
              "hardware_commands_sent": 0}
    if check_motion:
        from .collision import check_plan
        if "scene.json" not in files:
            raise ValueError("scene.json is required for offline motion checks")
        model = A3Model(side)
        if profile.get("root_frame") != model.root or profile.get("tip_link") != model.tip:
            raise ValueError("explicit merged A3 root/tool frame calibration required")
        result["checks"] = check_plan(preview, normalized["joint_state"], decode(files["scene.json"]),
                                      side=side, backend="numpy_reference", root_frame=model.root, tip_link=model.tip)
    return result


def record_cached(output, nodes, vop, provenance, profile, joints, *, scene=None, clock=time.time):
    """Host integration hook: record existing cache bytes, never start subscriptions."""
    CachedInputs(nodes, clock=clock).read(vop, provenance, profile)
    rgb = nodes.latest_frames.get("camera_chest_front_d457_rgb", max_age_s=.5)
    depth = nodes.latest_frames.get("camera_chest_front_d457_depth", max_age_s=.5)
    if rgb is None or depth is None:
        raise ValueError("cache changed or expired during recording")
    if any(hashlib.sha256(data).hexdigest() != provenance[key] for data, key in
           ((rgb.data, "rgb_sha256"), (depth.data, "depth_sha256"))):
        raise ValueError("cache changed during recording")
    files = {"rgb.jpg": rgb.data, "depth.zlib": depth.data,
             **{name + ".json": encode(value) for name, value in
                (("vop", vop), ("provenance", provenance), ("profile", profile), ("joints", joints))}}
    if scene is not None:
        files["scene.json"] = encode(scene)
    return record_sample(output, files)


def synthetic_files():
    from PIL import Image
    import numpy as np
    import zlib
    from .demo import fixture
    model = A3Model()
    body = {n: float(np.clip(0., lo, hi)) for n, (lo, hi) in model.limits.items()
            if n not in model.mimics and n not in model.hand_names}
    groups = {}
    for name, selected in {"arm": lambda n: any(s in n for s in ("shoulder", "elbow", "wrist")),
                           "neck": lambda n: n.startswith("head_"), "waist": lambda n: n.startswith("waist_"),
                           "leg": lambda n: any(s in n for s in ("hip_", "knee", "ankle"))}.items():
        names = [n for n in body if selected(n)]
        groups[name] = {"unit": "rad", "captured_at_s": 100.,
                        "message": {"name": names, "position": [body[n] for n in names]}}
    groups["hand"] = {"unit": "count_4096", "layout": "left10_right10", "captured_at_s": 100.,
                      "message": {"header": {"frame_id": "O10Hand"},
                                  "name": [f"hand_joint_{i}" for i in range(20)], "position": [2048] * 20}}
    stream = io.BytesIO()
    Image.new("RGB", (320, 240)).save(stream, "JPEG")
    rgb = stream.getvalue()
    depth = zlib.compress(np.full((480, 640), 1000, dtype="<u2").tobytes())
    meta = {"clock_domain": "unix", "rgb_capture_s": 100., "depth_capture_s": 100., "rectified": True,
            "vop_camera_id": stream_id("chest_front_d457_rgb"), "depth_registered_to": "chest_front_d457_rgb",
            "rgb_sha256": hashlib.sha256(rgb).hexdigest(), "depth_sha256": hashlib.sha256(depth).hexdigest(),
            "calibration_id": "synthetic"}
    profile = fixture(100.)["profile"]
    profile.update(image_size=[640, 480], K=[500, 0, 320, 0, 500, 240, 0, 0, 1])
    vop = {"image_stamp": 100., "objects": [{"name": "fixture", "confidence": .9, "bbox": [100, 80, 160, 120]}]}
    return {"rgb.jpg": rgb, "depth.zlib": depth,
            **{name + ".json": encode(value) for name, value in
               (("vop", vop), ("provenance", meta), ("profile", profile),
                ("joints", {"schema": "a3.joints/1", "clock_domain": "unix", "groups": groups}))}}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)
    record = sub.add_parser("record")
    record.add_argument("--source", type=Path, required=True)
    record.add_argument("--output", type=Path, required=True)
    demo = sub.add_parser("make-demo")
    demo.add_argument("--output", type=Path, required=True)
    replay = sub.add_parser("replay")
    replay.add_argument("sample", type=Path)
    replay.add_argument("--target", default="0")
    replay.add_argument("--place", default="tray")
    replay.add_argument("--check-motion", action="store_true")
    replay.add_argument("--side", choices=["left", "right"], default="right")
    args = parser.parse_args()
    try:
        if args.command == "record":
            result = record_sample(args.output, read_files(args.source))
        elif args.command == "make-demo":
            result = record_sample(args.output, synthetic_files(), origin="synthetic")
        else:
            result = replay_sample(args.sample, target_id=args.target, place_id=args.place,
                                   check_motion=args.check_motion, side=args.side)
        print(json.dumps(result, indent=2, allow_nan=False))
        return 2 if "checks" in result and not result["checks"]["checks_passed"] else 0
    except (ValueError, KeyError, TypeError, OSError, zlib.error) as error:
        print(json.dumps({"ok": False, "error": str(error), "hardware_commands_sent": 0}))
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
