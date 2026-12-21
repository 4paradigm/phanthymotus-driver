"""JointData names and controller order shared by the wheeled Lynx models."""

LEGS = ("fl", "fr", "hl", "hr")
_CODES = {"hipx": "hx", "hipy": "hy", "knee": "kn", "wheel": "wh"}
AXES = tuple(_CODES)
_SLOTS = tuple((leg, axis) for leg in LEGS for axis in AXES)
JOINT_KEYS = tuple(f"{leg}_{axis}" for leg, axis in _SLOTS)
JOINT_NAMES = tuple(f"{key}_joint" for key in JOINT_KEYS)

_INDEX = {name: i for i, name in enumerate(JOINT_NAMES)}
_INDEX.update({leg + _CODES[axis]: i for i, (leg, axis) in enumerate(_SLOTS)})


def joint_name(row):
    """Decode the controller's NUL-padded ASCII name. Keep malformed names distinct from blanks."""
    if not isinstance(row, dict):
        return None
    value = row.get("name", row.get("Name", ""))
    if isinstance(value, (list, tuple)):
        try:
            value = bytes(value).split(b"\0", 1)[0].decode("ascii")
        except (TypeError, ValueError):
            return None
    return value.strip().lower() if isinstance(value, str) else None


def joint_index(name):
    if not name:
        return None
    if len(name) <= 4 and name.isascii() and name.isdecimal():
        index = int(name)
        return index if index < len(JOINT_KEYS) else None
    if name in _INDEX:
        return _INDEX[name]
    return _INDEX.get(name.removesuffix("_joint").replace("_", ""))


def one_based_indices(rows):
    """Only a full permutation distinguishes 1-based IDs from a partial 0-based frame."""
    if len(rows) != len(JOINT_KEYS):
        return None
    ids = [row.get("data_id", row.get("DataId")) for row in rows if isinstance(row, dict)]
    if not all(type(i) is int or (isinstance(i, str) and i.isdecimal() and len(i) <= 2) for i in ids):
        return None
    indices = [int(i) - 1 for i in ids]
    return indices if set(indices) == set(range(len(JOINT_KEYS))) else None
