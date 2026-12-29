"""Station-specific head RGB-D extrinsic & pose configuration loaded from station.json."""

from __future__ import annotations

from dataclasses import dataclass
import json
import math
from pathlib import Path
from typing import Any, Optional, Tuple

import numpy as np

from ..base import ToolError

STATION_MISSING_MSG = "工位标定文件 station.json 未配置或无效"


@dataclass(frozen=True)
class StationConfig:
    robot_serial: str
    camera_serial: str
    head_pose_deg: Tuple[float, float]
    head_pose_tol_deg: float
    head_r: np.ndarray
    head_t: np.ndarray


def _invalid() -> ToolError:
    return ToolError(STATION_MISSING_MSG, code="rgbd_unavailable", http_status=409)


def _is_finite_number(val: Any) -> bool:
    return not isinstance(val, bool) and isinstance(val, (int, float)) and math.isfinite(val)


def parse_station_config(data: Any) -> StationConfig:
    """Validate and parse a station.json object into a typed StationConfig."""
    if not isinstance(data, dict):
        raise _invalid()

    robot_serial = data.get("robot_serial")
    camera_serial = data.get("camera_serial")
    if not isinstance(robot_serial, str) or not robot_serial.strip():
        raise _invalid()
    if not isinstance(camera_serial, str) or not camera_serial.strip():
        raise _invalid()

    raw_pose = data.get("head_pose_deg")
    if (
        not isinstance(raw_pose, (list, tuple))
        or len(raw_pose) != 2
        or not all(_is_finite_number(v) for v in raw_pose)
    ):
        raise _invalid()
    head_pose_deg = (float(raw_pose[0]), float(raw_pose[1]))

    raw_tol = data.get("head_pose_tol_deg", 0.25)
    if not _is_finite_number(raw_tol) or float(raw_tol) <= 0.0:
        raise _invalid()
    head_pose_tol_deg = float(raw_tol)

    raw_r = data.get("head_r")
    raw_t = data.get("head_t")
    if not isinstance(raw_r, (list, tuple)) or len(raw_r) != 3:
        raise _invalid()
    if any(
        not isinstance(row, (list, tuple))
        or len(row) != 3
        or not all(_is_finite_number(v) for v in row)
        for row in raw_r
    ):
        raise _invalid()
    if (
        not isinstance(raw_t, (list, tuple))
        or len(raw_t) != 3
        or not all(_is_finite_number(v) for v in raw_t)
    ):
        raise _invalid()

    head_r = np.asarray(raw_r, dtype=float)
    head_t = np.asarray(raw_t, dtype=float)
    if head_r.shape != (3, 3) or head_t.shape != (3,):
        raise _invalid()
    if not np.allclose(head_r.T @ head_r, np.eye(3), atol=1e-2) or float(np.linalg.det(head_r)) <= 0.9:
        raise _invalid()

    return StationConfig(
        robot_serial=robot_serial.strip(),
        camera_serial=camera_serial.strip(),
        head_pose_deg=head_pose_deg,
        head_pose_tol_deg=head_pose_tol_deg,
        head_r=head_r,
        head_t=head_t,
    )


def load_station(path: Optional[str | Path]) -> StationConfig:
    """Load and validate `<robot_data_dir>/station.json`, raising ToolError(409) when missing/invalid."""
    if path is None:
        raise _invalid()
    station_path = Path(path)
    if not station_path.is_file():
        raise _invalid()
    try:
        raw = json.loads(station_path.read_text(encoding="utf-8"))
    except (OSError, ValueError) as exc:
        raise _invalid() from exc
    return parse_station_config(raw)
