"""Assemble an observation from a captured frame and its motion context."""

import copy


def make_observation(photo, observation_id, config, feedback, frames, *, endpoint):
    metadata = {key: value for key, value in photo.items() if key not in ("jpeg", "depth_zlib", "request_id")}
    metadata.update(observation_id=observation_id, arm_endpoint=endpoint,
                    joint_degree=feedback["joints"], pose=feedback["pose"], frames=frames,
                    config=config, depth_encoding="zlib/uint16-le",
                    depth_aligned_to="color", pose_units={"position": "m", "angle": "rad"})
    result = {"ok": True, "media_type": "photo", "observation_id": observation_id,
              "captured_at": photo["captured_at"], "width": photo["width"], "height": photo["height"],
              "pose": list(feedback["pose"]),
              "objects": photo.get("objects", []), "count": len(photo.get("objects", [])),
              "objects_timestamp": photo.get("objects_timestamp"),
              "input_identity": photo["input_identity"],
              "synchronization": photo.get("synchronization", {})}
    return copy.deepcopy({"result": result, "metadata": metadata,
                          "jpeg": bytes(photo["jpeg"]), "depth_zlib": bytes(photo["depth_zlib"])})
