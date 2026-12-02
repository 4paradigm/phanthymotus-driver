"""Types and defaults for the traversability card."""

from typing import Literal, TypedDict


TOOL_NAME = "traversability"
DEPTH_TOPIC = "/{ns}/camera/depth"
RESULT_TOPIC = "/{ns}/traversability/last"
DEPTH_FORMAT = "image/depth-zlib"
RESULT_FORMAT = "data/json"
DEPTH_WIDTH = 640
DEPTH_HEIGHT = 480
DEPTH_BYTES = DEPTH_WIDTH * DEPTH_HEIGHT * 2
DEFAULT_WATCH_INTERVAL_MS = 500
STALE_AFTER_S = 1.5


class TraversabilityConfig(TypedDict):
    enabled: bool
    depth_topic: str
    gravity_frame: str
    max_range_m: float
    min_ground_points: int
    plane_rms_max_m: float
    gravity_angle_max_deg: float
    min_inlier_ratio: float
    hole_min_width_m: float
    drop_min_m: float
    edge_min_width_m: float
    step_min_m: float
    step_max_m: float
    grid_res_m: float
    publish_confirm_frames: int
    publish_release_frames: int


CONFIG_DEFAULTS: TraversabilityConfig = {
    "enabled": False,
    "depth_topic": DEPTH_TOPIC,
    "gravity_frame": "",
    "max_range_m": 4.0,
    "min_ground_points": 800,
    "plane_rms_max_m": 0.03,
    "gravity_angle_max_deg": 15,
    "min_inlier_ratio": 0.6,
    "hole_min_width_m": 0.08,
    "drop_min_m": 0.15,
    "edge_min_width_m": 0.10,
    "step_min_m": 0.05,
    "step_max_m": 0.30,
    "grid_res_m": 0.1,
    "publish_confirm_frames": 3,
    "publish_release_frames": 5,
}


Reason = Literal[
    "not_running", "no_depth", "stale_stream", "bad_depth_format",
    "no_intrinsics", "no_ground_reference", "degenerate_plane", "too_far",
]
Frame = Literal["base_link", "camera_link"]
HazardKind = Literal["pit", "drop", "edge", "step"]


class SimpleRequest(TypedDict):
    action: Literal["scan", "stop", "status"]


class WatchAction(TypedDict):
    action: Literal["watch"]


class WatchRequest(WatchAction, total=False):
    interval_ms: int


ToolRequest = SimpleRequest | WatchRequest


class CameraIntrinsics(TypedDict):
    """Resolved intrinsics for the rectified depth image."""

    fx: float
    fy: float
    cx: float
    cy: float
    width: Literal[640]
    height: Literal[480]


class Ground(TypedDict):
    height_m: float
    pitch_deg: float
    roll_deg: float
    inlier_ratio: float
    rms_m: float
    valid: Literal[True]


class Slope(TypedDict):
    max_deg: float
    at_bearing_deg: float


class Hazard(TypedDict):
    kind: HazardKind
    bearing_deg: float
    range_m: float
    width_m: float
    height_delta_m: float | None
    confidence: float


class TraversableRegion(TypedDict):
    polygon: list[list[float]]  # Each vertex is [x_m, y_m].
    bearing_deg: float
    max_range_m: float


class DetectionSuccess(TypedDict):
    ok: Literal[True]
    stamp: float
    frame: Frame
    ground: Ground
    slope: Slope
    hazards: list[Hazard]
    traversable: list[TraversableRegion]
    reason: None


class DetectionFailure(TypedDict):
    ok: Literal[False]
    reason: Reason


DetectionResult = DetectionSuccess | DetectionFailure


class WatchState(TypedDict):
    watching: bool
    interval_ms: int | None


class WatchControlResult(WatchState):
    ok: Literal[True]


class StopControlResult(WatchControlResult):
    state: Literal["idle"]  # Bundle lifecycle acknowledgement for the watch.


class FrameSummary(TypedDict):
    stamp: float
    frame: Frame
    hazard_count: int


class StatusResult(WatchState):
    ok: Literal[True]
    config: TraversabilityConfig
    running: bool
    health: Literal["ready", "waiting", "fault", "stopped"]
    reason: Reason | None
    extrinsics_missing: bool | None  # Unknown until evaluated.
    last_result: FrameSummary | DetectionFailure | None
