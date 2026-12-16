"""M20 encoder calibration and canvas model."""

from functools import cache
from math import radians
from pathlib import Path


LEGS = ("fl", "fr", "hl", "hr")
AXES = ("hipx", "hipy", "knee", "wheel")
JOINT_NAMES = tuple(f"{leg}_{axis}_joint" for leg in LEGS for axis in AXES)
_SHORT_NAMES = tuple(leg + axis for leg in LEGS for axis in ("hx", "hy", "kn", "wh"))
_JOINT_INDEX = {alias: i for i, name in enumerate(JOINT_NAMES)
                for alias in (str(i), name.removesuffix("_joint").replace("_", ""), _SHORT_NAMES[i])}

# Invert pub_pos = (q - POS_OFFSET_RAD) * JOINT_DIR from DeepRoboticsLab/sdk_deploy
# at aebe93a7db39ecfec01af40ba269b8456b733d94, M20 mujoco_simulation_ros2.py.
JOINT_DIRECTIONS = (1, 1, -1, 1, 1, -1, 1, -1, -1, 1, -1, 1, -1, -1, 1, -1)
JOINT_OFFSETS = tuple(map(radians, (-25, 229, 160, 0, 25, -131, -200, 0,
                                   -25, -229, -160, 0, 25, 131, 200, 0)))


def _joint_index(name):
    if isinstance(name, (list, tuple)):
        try:
            name = bytes(name).split(b"\0", 1)[0].decode("ascii")
        except (TypeError, ValueError):
            return None
    return _JOINT_INDEX.get(str(name).strip().lower().removesuffix("_joint").replace("_", ""))


def ordered_joints(entries):
    """Use named motors first. Only the SDK's complete blank frame is positional."""
    count = len(JOINT_NAMES)
    records = [entry if isinstance(entry, dict) else {} for entry in entries]
    if len(records) == count and all(r.get("name") == [32] * 4 for r in records):
        return records
    ids = [r.get("data_id", r.get("DataId")) for r in records]
    motor_ids = {i for i in ids if type(i) is int}
    offset = 1 if len(ids) == count and motor_ids == set(range(1, count + 1)) else 0
    named, fallback = {}, {}
    for record, data_id in zip(records, ids):
        index = _joint_index(record.get("name", record.get("Name")))
        if index is not None:
            named[index] = record if index not in named else {}
        elif type(data_id) is int and 0 <= data_id - offset < count:
            index = data_id - offset
            fallback[index] = record if index not in fallback else {}
    return [named.get(i, fallback.get(i, {})) for i in range(count)]


@cache
def kinematic_urdf():
    return (Path(__file__).parent / "resource" / "M20.urdf").read_text(encoding="utf-8")
