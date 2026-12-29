"""Dual-arm overhang-aware side grasp with reversible, evidence-gated transport."""

from __future__ import annotations

import asyncio
from dataclasses import dataclass
import math
import time
from typing import Any, Optional

import numpy as np

from ... import rotation
from ...transport import RobotControlError
from ..base import ToolError
from .preview_ik import LEFT_PARK_DEG, PARK_DEG, park_transition, preview
from .rgbd_scene import check_view, observe
from .station import StationConfig
from .tabletop import (
    NOMINAL_380ML_HEIGHT_MM,
    Bench,
    TrackMeasurement,
    Upright,
    cap,
    check,
    track_bottle,
)


CLOSE_MM = 0
MIN_CONTACT_MM = 5
CREST_MM = 50
LOADED_SAG_550_MM = 11.0
LOADED_SAG_380_MM = 8.0
TRANSIT_SETTLE_S = 0.18
GRIP_FAST_SPEED = 60
GRIP_EASE_SPEED = 35


@dataclass
class Plan:
    source: Upright
    target: list
    edge: float
    arm: str
    quat: tuple
    backoff: list
    approach: list
    carry: list
    retreat: list
    created: float
    ik: dict
    park: bool = False
    station: Optional[StationConfig] = None
    overhang: bool = False
    open_mm: float = 85.0
    release_open_mm: float = 85.0
    back_mm: float = 21.0
    grip_height_mm: float = 140.0
    nominal_height_mm: float = 230.0
    payload_sag_mm: float = LOADED_SAG_550_MM
    target_y_mm: Optional[float] = None
    low_xy: Optional[tuple[float, float]] = None

    def describe(self):
        return dict(
            arm=self.arm,
            source_xy_mm=[round(float(self.source.top[0]), 1), round(float(self.source.top[1]), 1)],
            landing_mm=self.target,
            edge_x_mm=self.edge,
            pick_tcp_mm=self.approach[-1],
            release_tcp_mm=self.carry[-1],
            park_empty_arm=self.park,
            overhang_pull_out=self.overhang,
            approach_open_mm=self.open_mm,
            back_mm=self.back_mm,
            grip_height_mm=self.grip_height_mm,
            wrist_xyzw=list(self.quat),
            ik=self.ik,
            nominal_clearance_mm=CREST_MM,
            valid_s=120,
        )


def check_arm(state, arm: str, station: Optional[StationConfig]) -> None:
    check_view(state, station)
    peer = "right" if arm == "left" else "left"
    check(
        state["motion_readiness"]["ready"]
        and state["robot_status"].get("collision_enable")
        and state["robot_status"].get("collision_enable_valid"),
        "控制器或碰撞保护未就绪",
    )
    check(max(abs(v) for v in state["joints"]["dq"]) < 0.07, "双臂尚未静止")
    check(abs(state["eef"][peer]["position_mm"][1]) > 305, "另一臂未让出通道")
    width = state["grippers"][arm]["opening_mm"]
    check(width < 4 or width >= 79, "起始开口疑似夹持，禁止自动张爪")


def isolated_return(xyz, hits, obj, head_t):
    """Recognize a single disconnected depth speck on the upper bottle's sightline."""
    if obj.level != "upper" or not 32 <= len(hits) < 96 or head_t is None:
        return False
    origin = np.asarray(head_t, dtype=float)
    if np.any(np.ptp(hits, axis=0) > 15):
        return False
    denom = hits[:, 0] - origin[0]
    if np.any(np.abs(denom) < 1e-6):
        return False
    scale = (obj.top[0] - origin[0]) / denom
    at_bottle = origin + (hits - origin) * scale[:, None]
    if not (
        np.all((scale > 1.1) & (scale < 1.25))
        and np.all(abs(at_bottle[:, 1] - obj.top[1]) < 14)
        and np.all((at_bottle[:, 2] > obj.floor + 25) & (at_bottle[:, 2] < obj.floor + 78))
    ):
        return False
    centre = np.median(hits, axis=0)
    local = xyz[np.all(abs(xyz[:, :2] - centre[:2]) < 22, axis=1)]
    return np.count_nonzero((local[:, 2] > obj.floor + 12) & (local[:, 2] < centre[2] + 90)) == len(hits)


def _wrist(yaw_deg: float, tilt_deg: float) -> tuple[float, float, float, float]:
    return rotation.euler_xyz_to_quat(0, math.radians(-90 - tilt_deg), math.radians(yaw_deg))


def _check_overhang_corridor(
    scene,
    bench: Bench,
    obj: Upright,
    target: list[float],
    pre_xy: np.ndarray,
    hd: np.ndarray,
    pos,
    quat,
    *,
    inserted: bool,
    aligned: bool,
) -> None:
    """Multi-bottle corridor guard along the actual heading ray: allow side neighbors, block obstructions."""
    xyz = scene.xyz
    x, y, z = xyz.T
    valid = np.ones(len(xyz), dtype=bool)
    if inserted or aligned:
        local = (xyz - pos) @ np.asarray(rotation.quat_to_matrix(quat))
        housing = np.all((local > [-63, -78, -65]) & (local < [140, 78, 220]), axis=1)
        forearm = np.all((local > [-42, -71, 215]) & (local < [75, 71, 305]), axis=1)
        valid &= ~(housing | forearm)

    lower_xy = obj.top[:2] if obj.level == "lower" else np.asarray(target[:2], dtype=float)
    upper_xy = np.asarray(target[:2], dtype=float) if obj.level == "lower" else obj.top[:2]
    perp = np.array([-hd[1], hd[0]], dtype=float)

    # Exclude known standing lower bottles that are clear of the chosen heading ray.
    for other in bench.objects:
        if other is obj or other.level != "lower":
            continue
        rel = other.top[:2] - lower_xy
        along = float(np.dot(rel, hd))
        lat = abs(float(np.dot(rel, perp)))
        if along < -18.0 and lat < 62.0:
            raise ToolError("目标瓶沿接近方向前方有另一水瓶阻挡，请先搬走前方水瓶", code="scene_mismatch", http_status=409)
        valid &= ((x - other.top[0]) ** 2 + (y - other.top[1]) ** 2) > 36.0**2

    # Check the actual heading-aligned lower corridor in front of lower_xy (up to 50 mm before bottle center).
    rel_x = x - lower_xy[0]
    rel_y = y - lower_xy[1]
    along_all = rel_x * hd[0] + rel_y * hd[1]
    lat_all = np.abs(rel_x * perp[0] + rel_y * perp[1])
    stroke = float(np.linalg.norm(lower_xy - pre_xy))
    if stroke > 65.0:
        front_lane = (
            valid
            & (along_all > -(stroke + 20.0))
            & (along_all < -50.0)
            & (lat_all < 42.0)
            & (z > bench.lower + 25.0)
            & (z < min(bench.lower + 155.0, bench.lip_z - 15.0))
        )
        check(np.count_nonzero(front_lane) < 35, "低台目标沿接近通道前方存在障碍，禁止直插或拉出")

    # Check heading-aligned upper lane in front of the upper bottle/slot.
    up_valid = np.ones(len(xyz), dtype=bool)
    for other in bench.objects:
        if other is obj or other.level != "upper":
            continue
        rel = other.top[:2] - upper_xy
        if abs(float(np.dot(rel, perp))) >= 54.0 or float(np.dot(rel, hd)) >= -18.0:
            up_valid &= ((x - other.top[0]) ** 2 + (y - other.top[1]) ** 2) > 36.0**2
    urelx = x - upper_xy[0]
    urely = y - upper_xy[1]
    ualong = urelx * hd[0] + urely * hd[1]
    ulat = np.abs(urelx * perp[0] + urely * perp[1])
    up_front = (
        valid
        & up_valid
        & (ualong > -125.0)
        & (ualong < -48.0)
        & (ulat < 42.0)
        & (z > bench.upper + 20.0)
        & (z < bench.upper + 230.0)
    )
    check(np.count_nonzero(up_front) < 35, "高台目标前方存在障碍，通道受阻")


def _plan_overhang(
    scene,
    bench: Bench,
    obj: Upright,
    state: dict,
    arm: str,
    target: list[float],
    edge: float,
    low_xy,
    target_y_mm,
    st: Optional[StationConfig],
) -> Plan:
    sign = 1 if arm == "left" else -1
    check_arm(state, arm, st)
    nominal_h = NOMINAL_380ML_HEIGHT_MM if obj.cap_clipped else obj.height
    sag_mm = LOADED_SAG_550_MM if nominal_h >= 200.0 else LOADED_SAG_380_MM

    # Adaptive jaw opening prevents touching close side neighbors (e.g. 60-75 mm c2c).
    if obj.neighbor_gap_mm is not None and obj.neighbor_gap_mm < 15.0:
        open_mm = 65.0
    elif obj.neighbor_gap_mm is not None and obj.neighbor_gap_mm < 25.0:
        open_mm = 70.0
    elif obj.neighbor_gap_mm is not None and obj.neighbor_gap_mm < 40.0:
        open_mm = 78.0
    else:
        open_mm = 85.0

    # Release opening: always 85 mm on upper counter; adaptive on crowded lower return.
    if obj.level == "lower":
        release_open_mm = 85.0
    else:
        lowers = [o for o in bench.objects if o.level == "lower"]
        min_low_dist = min((math.dist(target[:2], o.top[:2]) for o in lowers), default=999.0)
        release_open_mm = 68.0 if min_low_dist < 84.0 else 85.0

    start = [float(obj.top[0]), float(obj.top[1]), float(obj.floor)]
    lower, upper = (start, target) if obj.level == "lower" else (target, start)
    low_edge = bench.edge_at(lower[1])
    up_edge = bench.edge_at(upper[1])

    pos = state["eef"][arm]["position_mm"]
    joints = state["joints"][arm + "_deg"]
    park_target = [470.0, 280.0 * sign, -175.0]
    park = False
    at_side_park = math.dist(pos, park_target) < 18.0
    check(
        at_side_park or (sign * pos[1] >= 255.0 and 385.0 < pos[0] < 540.0 and -315.0 < pos[2] < -140.0),
        "起点不在侧方等待区或默认位，请先核对机器人状态",
    )

    # Tier 1: deep-wrap shoulder/body grasp (back 22..31 mm extends tips 22..31 mm past center -> zero squirt).
    # Tier 2: neck-collar fallback (h=150 mm, R=13.8 mm, back 34..40 mm still wraps past neck center) for X>=678 mm.
    # CRITICAL: Insert, pull-out, push-in, and retreat MUST translate strictly PARALLEL to
    # the finger heading `hd = [cos(yaw), sin(yaw)]` so fingers never crab-walk into the bottle!
    # Search ascending |yaw| first to stay as close to straight +X as kinematics allow.
    tiers = (
        [(140.0, (22.0, 25.0, 28.0, 32.0), 18.0)]
        if nominal_h >= 200.0
        else [
            (122.0, (22.0, 25.0, 28.0, 31.0), 18.0),
            (150.0, (34.0, 36.0, 38.0, 40.0), 14.0),
        ]
    )

    best = None
    for grip_h, back_pool, lift_dz in tiers:
        low_z = round(lower[2] + grip_h, 1)
        high_z = round(upper[2] + grip_h, 1)
        crest_z = round(high_z + CREST_MM, 1)
        for yaw_abs in (0, 5, 10, 15, 20, 25, 30):
            for back in back_pool:
                for tilt in (7, 5, 10, 3):
                    yaw = -yaw_abs * sign
                    quat = _wrist(yaw, tilt)
                    hd = np.array([math.cos(math.radians(yaw)), math.sin(math.radians(yaw))])
                    pick_xy = (np.array(lower[:2]) - back * hd).round(1)
                    place_xy = (np.array(upper[:2]) - back * hd).round(1)
                    # Heading-aligned stroke clear of the curved overhang lip (zero crab-walk!).
                    target_pre_x = min(low_edge - 90.0, 515.0)
                    stroke = max(115.0, (float(pick_xy[0]) - target_pre_x) / max(float(hd[0]), 0.5))
                    low_pre_xy = (pick_xy - stroke * hd).round(1)
                    gate_x = round(min(505.0, up_edge - 92.0), 1)
                    up_stroke = max(108.0, (float(place_xy[0]) - (up_edge - 85.0)) / max(float(hd[0]), 0.5))
                    up_pre_xy = (place_xy - up_stroke * hd).round(1)

                    # Reject heading rays that sweep laterally across another lower bottle!
                    perp = np.array([-hd[1], hd[0]])
                    blocked = False
                    for other in bench.objects:
                        if other is obj or other.level != "lower":
                            continue
                        rel = other.top[:2] - np.array(lower[:2])
                        along = float(np.dot(rel, hd))
                        lat = abs(float(np.dot(rel, perp)))
                        if (-stroke - 20.0 < along < -18.0 and lat < 62.0) or (-18.0 <= along < 25.0 and lat < 54.0):
                            blocked = True
                            break
                    if blocked:
                        continue

                    low_pre = [float(low_pre_xy[0]), float(low_pre_xy[1]), low_z]
                    low_pick = [float(pick_xy[0]), float(pick_xy[1]), low_z]
                    low_lift = [float(pick_xy[0]), float(pick_xy[1]), low_z + lift_dz]
                    low_pull = [float(low_pre_xy[0]), float(low_pre_xy[1]), low_z + lift_dz]

                    up_pre = [float(up_pre_xy[0]), float(up_pre_xy[1]), high_z]
                    up_pick = [float(place_xy[0]), float(place_xy[1]), high_z]
                    up_crest = [float(place_xy[0]), float(place_xy[1]), crest_z]
                    crest_gate = [gate_x, float(place_xy[1]), crest_z]
                    mid_climb = [
                        round(min(float(low_pre_xy[0]) + 5.0, gate_x), 1),
                        round(0.5 * (float(low_pre_xy[1]) + float(place_xy[1])), 1),
                        round(0.5 * (low_z + lift_dz + crest_z), 1),
                    ]

                    if obj.level == "lower":
                        enter = [low_pre, low_pick]
                        path = [low_lift, low_pull, mid_climb, crest_gate, up_crest, up_pick]
                        leave = [up_pre, park_target]
                    else:
                        enter = [up_pre, up_pick] if at_side_park else [park_target, up_pre, up_pick]
                        up_lift = [float(place_xy[0]), float(place_xy[1]), high_z + 25.0]
                        path = [up_lift, crest_gate, mid_climb, low_pull, low_lift, low_pick]
                        leave = [low_pre, park_target]

                    ik = preview(arm, joints, [(p, quat) for p in enter + path + leave])
                    if ik["ok"]:
                        cand = (ik["min_margin_deg"], -yaw_abs, -back, grip_h, back, quat, enter, path, leave, ik, low_pre_xy, hd)
                        if best is None or (cand[0], cand[1], cand[2]) > (best[0], best[1], best[2]):
                            best = cand
                if best is not None and best[0] >= 6.5:
                    break
            if best is not None and best[0] >= 6.5:
                break
        if best is not None:
            break

    check(best is not None, "双臂悬檐逆解预演均未通过，请检查水瓶位置或手臂初始姿态")
    _, _, _, grip_h, back, quat, enter, path, leave, ik, low_pre_xy, hd = best
    _check_overhang_corridor(scene, bench, obj, target, low_pre_xy, hd, pos, quat, inserted=False, aligned=False)

    return Plan(
        source=obj,
        target=target,
        edge=edge,
        arm=arm,
        quat=quat,
        backoff=enter[-2],
        approach=enter,
        carry=path,
        retreat=leave,
        created=time.monotonic(),
        ik=ik,
        park=park,
        station=st,
        overhang=True,
        open_mm=open_mm,
        release_open_mm=release_open_mm,
        back_mm=back,
        grip_height_mm=grip_h,
        nominal_height_mm=nominal_h,
        payload_sag_mm=sag_mm,
        target_y_mm=target_y_mm,
        low_xy=tuple(low_xy) if low_xy is not None else None,
    )


def plan(
    scene,
    bench: Bench,
    obj: Upright,
    state: dict,
    low_xy=None,
    *,
    station: Optional[StationConfig] = None,
    target_y_mm: Optional[float] = None,
):
    st = station if station is not None else getattr(scene, "station", None)
    head_t = getattr(scene, "head_t", None)
    if head_t is None and st is not None:
        head_t = st.head_t

    # Determine primary arm; in center band |y|<15 mm allow peer fallback if needed.
    primary_arm = "left" if obj.top[1] >= 15.0 else "right"
    if low_xy is not None:
        primary_arm = "left" if low_xy[1] >= 0.0 else "right"
    edge_at_obj = bench.edge_at(float(obj.top[1]))

    legacy_open = (
        len(bench.objects) == 1
        and not obj.cap_clipped
        and obj.height >= 200.0
        and target_y_mm is None
        and ((obj.level == "lower" and 389 < obj.top[0] < 473) or (obj.level == "upper" and (low_xy is None or low_xy[0] <= 460)))
        and 48 <= abs(obj.top[1]) <= 180
    )
    if not legacy_open:
        arms_to_try = [primary_arm]
        if low_xy is None and target_y_mm is None and abs(obj.top[1]) < 25.0:
            arms_to_try.append("right" if primary_arm == "left" else "left")
        last_err = None
        for arm in arms_to_try:
            try:
                target, edge = bench.landing(scene.xyz, obj, low_xy, target_y_mm=target_y_mm, arm=arm)
                return _plan_overhang(scene, bench, obj, state, arm, target, edge, low_xy, target_y_mm, st)
            except ToolError as exc:
                last_err = exc
        assert last_err is not None
        raise last_err

    # Legacy S3 open-area single-bottle route (preserved verbatim for 550mL open-table compatibility).
    target, edge = bench.landing(scene.xyz, obj, low_xy)
    sign = 1 if obj.top[1] > 0 else -1
    arm = "left" if sign > 0 else "right"
    check_arm(state, arm, st)
    yaw = -25 * sign

    def wrist(angle):
        return _wrist(yaw, angle)

    quat = wrist(7)
    heading = np.array([math.cos(math.radians(yaw)), math.sin(math.radians(yaw)), 0])
    start = [*obj.top[:2], obj.floor]
    lower, upper = (start, target) if obj.level == "lower" else (target, start)
    grip_height = 140

    def tcp(base, back=21):
        return (np.array(base) + [0, 0, grip_height] - back * heading).round(1).tolist()

    low, high = tcp(lower), tcp(upper)
    lane = round(float((lower[1] + upper[1]) * 0.5), 1)
    crest = round(upper[2] + grip_height + 55, 1)
    gate = round(min(500.0, edge - 100), 1)
    enter = [tcp(lower, 131), low]
    path = [
        [*low[:2], low[2] + 35],
        [455, lane, -175],
        [gate, lane, -95],
        [gate, lane, crest],
        [*high[:2], crest],
        [*high[:2], high[2] + 35],
        high,
    ]
    leave = [tcp(upper, 131), [480, 220 * sign, high[2]], [470, 280 * sign, -175]]
    if obj.level == "upper":
        enter, path, leave = leave[::-1] + [high], path[-2::-1] + [low], enter[:1]
        path[0] = [*high[:2], high[2] + 27]
        path[1] = [high[0] - 42, high[1], high[2] + 36]
        path.insert(2, [high[0] - 89, high[1], crest])
    backoff = enter[-2]
    pos = state["eef"][arm]["position_mm"]
    angle = rotation.angle_between(state["eef"][arm]["quaternion_xyzw"], quat)
    aligned = math.dist(pos[:2], enter[-2][:2]) <= 13 and abs(pos[2] - enter[-2][2]) <= 38 and angle < 0.09
    nearest = min(
        (wrist(a) for a in (7, 9.5, 11.5)),
        key=lambda q: rotation.angle_between(state["eef"][arm]["quaternion_xyzw"], q),
    )
    inserted = (
        state["grippers"][arm]["opening_mm"] >= 79
        and rotation.angle_between(state["eef"][arm]["quaternion_xyzw"], nearest) < 0.03
        and math.dist(pos[:2], enter[-1][:2]) <= 4
        and abs(pos[2] - enter[-1][2]) <= 11
    )
    if inserted:
        quat = nearest
        enter = enter[-1:]
    elif aligned:
        enter = enter[-2:]
    check(
        inserted or aligned or (sign * pos[1] >= 263 and 390 < pos[0] < 535 and -310 < pos[2] < -140),
        "起点不在侧方等待区或预抓位，请先核对机器人状态",
    )
    x, y, z = scene.xyz.T
    corridor = (
        (x > 310)
        & (x < upper[0] + 63)
        & (abs(y - lane) < 84 + abs(lower[1] - upper[1]) / 2)
        & (z > np.where(x < edge - 24, bench.lower + 32, bench.upper + 20))
        & (z < 260)
        & ((x - obj.top[0]) ** 2 + (y - obj.top[1]) ** 2 > 49**2)
    )
    if inserted or aligned:
        local = (scene.xyz - pos) @ np.asarray(rotation.quat_to_matrix(quat))
        housing = np.all((local > [-63, -78, -65]) & (local < [140, 78, 220]), axis=1)
        forearm = np.all((local > [-42, -71, 215]) & (local < [75, 71, 305]), axis=1)
        corridor &= ~(housing | forearm)
    hits = scene.xyz[corridor]
    if (
        obj.level == "upper"
        and 32 <= len(hits) <= 200
        and np.all(np.ptp(hits, axis=0) < 32)
        and np.all(abs(hits[:, 1] - obj.top[1]) < 38)
        and np.all((hits[:, 0] > edge - 8) & (hits[:, 0] < edge + 32))
        and np.all((hits[:, 2] > bench.upper + 95) & (hits[:, 2] < bench.upper + 138))
    ):
        raise ToolError("搬运通道深度不确定，需复测", code="check_depth_again")
    check(len(hits) < 32 or isolated_return(scene.xyz, hits, obj, head_t), "搬运通道内存在额外凸起，需检查场景")
    if inserted:
        check(preview(arm, state["joints"][arm + "_deg"], [(backoff, quat)])["ok"], "退出路径逆解不通过")
    joints = state["joints"][arm + "_deg"]
    park = False
    if (
        obj.level == "upper"
        and math.dist(pos, [470, 280 * sign, -175]) < 12
        and state["grippers"][arm]["opening_mm"] >= 79
    ):
        park = park_transition(joints, arm=arm)
        check(park is not None, "等待位关节姿态超出局部调整范围")
        if park:
            joints = PARK_DEG[arm]
    ik = preview(arm, joints, [(p, quat) for p in enter + path + leave])
    if not ik["ok"] or ik["min_margin_deg"] < 6:
        best_m = ik["min_margin_deg"] if ik["ok"] else -1
        chosen = path
        for angle, shift in [(7, 10), (9.5, 0), (9.5, 10), (11.5, 10)]:
            candidate = nearest if inserted else wrist(angle)
            if inserted and (angle, shift) != (7, 10):
                continue
            span = min(510.0, edge - 90, gate + shift)
            route = [[span, *v[1:]] if v[0] == gate else v for v in path]
            result = preview(arm, joints, [(p, candidate) for p in enter + route + leave])
            if result["ok"] and result["min_margin_deg"] > best_m:
                best_m = result["min_margin_deg"]
                ik, quat, chosen = result, candidate, route
        path = chosen
    check(ik["ok"], "逆解预演不通过：" + ik["reason"])
    return Plan(
        obj,
        target,
        edge,
        arm,
        quat,
        backoff,
        enter,
        path,
        leave,
        time.monotonic(),
        ik,
        park,
        st,
        overhang=False,
        open_mm=85.0,
        release_open_mm=85.0,
        back_mm=21.0,
        grip_height_mm=140.0,
        nominal_height_mm=obj.height,
        payload_sag_mm=LOADED_SAG_550_MM,
        low_xy=tuple(low_xy) if low_xy is not None else None,
    )


async def observed_plan(ctx, scene, bench, obj, state, low_xy, *, target_y_mm: Optional[float] = None):
    source = obj
    dest = "upper" if source.level == "lower" else "lower"
    for attempt in range(5):
        try:
            return await asyncio.to_thread(plan, scene, bench, obj, state, low_xy, target_y_mm=target_y_mm)
        except ToolError as exc:
            if exc.code != "check_depth_again" or attempt == 4:
                raise
        stamp = scene.stamp
        scene = await observe(ctx)
        check(scene.stamp > stamp, "复测深度未更新")
        bench = await asyncio.to_thread(Bench.measure, scene)
        obj = bench.select(scene, dest, scene.pixel(source.top))
        check(math.dist(obj.top[:2], source.top[:2]) < 5 and abs(obj.floor - source.floor) < 3, "复测目标已变化")
        state = await ctx.robot.get_state(fresh=True)


async def fresh_plan(ctx, original: Plan) -> Plan:
    check(time.monotonic() - original.created < 120, "计划已过期，需重新观察")
    scene = await observe(ctx)
    check(scene.stamp > 0, "无效深度时间戳")
    state = await ctx.robot.get_state(fresh=True)
    bench = await asyncio.to_thread(Bench.measure, scene)
    dest = "upper" if original.source.level == "lower" else "lower"
    obj = bench.select(scene, dest, scene.pixel(original.source.top))
    check(math.dist(obj.top[:2], original.source.top[:2]) < 10, "目标已变化，需重新观察")
    use_low_xy = original.low_xy if dest == "lower" else None
    use_ty = original.target_y_mm if original.target_y_mm is not None else (original.target[1] if (dest == "upper" and original.overhang) else None)
    new = await observed_plan(ctx, scene, bench, obj, state, use_low_xy, target_y_mm=use_ty)
    check(
        new.arm == original.arm
        and new.park == original.park
        and math.dist(new.target, original.target) < 12
        and abs(new.source.floor - original.source.floor) < 5
        and math.dist(new.source.top[:2], original.source.top[:2]) < 10,
        "路径或支撑面发生变化",
    )
    return new


class Transfer:
    def __init__(self, ctx, proposal: Plan):
        self.ctx, self.plan = ctx, proposal
        self.arm = proposal.arm
        self.true_height = proposal.nominal_height_mm
        self.data: dict[str, Any] = dict(arm=self.arm, steps=[], grasp="empty", released=False)
        self.images: list[dict[str, Any]] = []
        self.last_stamp = 0

    def receipt(self, status, verification, reason):
        self.data["verification"] = dict(status=verification, reason=reason)
        return dict(status=status, message=reason, data=self.data, _tool_images=self.images)

    async def move(self, label, xyz, *, transit: bool = False):
        self.data["phase"] = label
        loaded = label in ("test_lift", "pull_out", "carry", "push_in", "lower", "lower_back")
        sag = self.plan.payload_sag_mm if loaded else 0.0
        if label == "lower" and self.plan.overhang and self.plan.source.level == "lower":
            # As the bottle seats onto the rigid upper marble, the surface unloads the arm.
            # Using partial sag prevents the unloaded TCP from floating +5..+6 mm high.
            sag = round(self.plan.payload_sag_mm * 0.58, 1)
        if label == "support_probe":
            sag = round(self.plan.payload_sag_mm * 0.50, 1)
        if label == "approach" and xyz[0] > 530:
            sag = 3.2
        if label == "insert" and xyz[0] > 550:
            sag = 4.8
        kwargs: dict[str, Any] = dict(
            arm=self.arm,
            position_m=(np.asarray(xyz) / 1000).tolist(),
            quaternion_xyzw=self.plan.quat,
            clip_to_workspace=False,
            payload_sag_mm=sag,
        )
        if transit:
            kwargs["stabilize_after"] = False
            kwargs["settle_window_s"] = TRANSIT_SETTLE_S
        try:
            result = await self.ctx.robot.move_eef_pose(**kwargs)
        except TypeError:
            kwargs.pop("stabilize_after", None)
            kwargs.pop("settle_window_s", None)
            result = await self.ctx.robot.move_eef_pose(**kwargs)
        actual = result.get("actual", {}).get("position_mm")
        self.data["steps"].append(
            dict(
                phase=label,
                xyz_mm=actual,
                error_mm=result.get("position_error_mm"),
                payload_sag_mm=sag,
                angle_deg=result.get("angle_error_deg"),
                failure=result.get("failure_reason"),
                segments=result.get("segments_sent"),
                seconds=result.get("elapsed_s"),
            )
        )
        check(
            result["status"] == "completed"
            and result.get("target_reached")
            and result.get("settled")
            and not result.get("clipped")
            and not result.get("failure_reason")
            and actual
            and result["angle_error_deg"] <= 2.8,
            label + " 未精确到位，停止后续动作",
        )
        if label == "test_lift":
            check(
                math.dist(xyz[:2], actual[:2]) <= 8 and abs(actual[2] - xyz[2]) <= 13,
                "试抬偏离垂直通道，停止",
            )
        elif (
            label == "carry"
            and self.plan.source.level == "lower"
            and len(self.plan.carry) >= 3
            and xyz == self.plan.carry[-2 if self.plan.overhang else -3]
            and math.dist(xyz, actual) > 8
        ):
            p = self.plan
            check(
                math.dist(xyz[:2], actual[:2]) <= 6 and 0 < xyz[2] - actual[2] <= 14,
                "越台落点偏离，保持夹持",
            )
            clearance = actual[2] - p.carry[-1][2]
            predicted = np.asarray(p.target) + [0, 0, self.true_height + clearance]
            top = await self.track(predicted, "hover_top", 16)
            check(
                top is not None
                and math.dist(top[:2], predicted[:2]) <= 14
                and top[2] - self.true_height - p.target[2] >= 24,
                "越台后未确认瓶底离台余量，保持夹持",
            )
        else:
            tol = 10.0 if transit else 8.5
            check(math.dist(xyz, actual) <= tol, label + " 偏差超出容许范围，停止")
        return np.array(actual)

    async def grip(self, label, opening, *, speed: int = GRIP_FAST_SPEED):
        self.data["phase"] = label
        try:
            result = await self.ctx.robot.set_gripper(side=self.arm, opening_mm=opening, speed=speed)
        except TypeError:
            result = await self.ctx.robot.set_gripper(side=self.arm, opening_mm=opening)
        width = result["grippers"][self.arm]["opening_mm"]
        self.data["steps"].append(
            dict(phase=label, target_mm=opening, width_mm=width, seconds=result.get("elapsed_s"))
        )
        check(result["status"] == "completed" and result.get("settled"), "夹爪未停稳")
        if opening >= 84:
            check(width >= 79, "夹爪张开不足")
        elif opening >= 55:
            check(abs(width - opening) <= 6, "自适应张爪未到位")
        return width, result.get("contact_likely", {}).get(self.arm, False)

    async def track(
        self,
        expected,
        label,
        tolerance=16,
        *,
        clipped: bool = False,
        in_hand: bool = False,
        floor: Optional[float] = None,
        expected_label_z: Optional[float] = None,
    ) -> Optional[np.ndarray]:
        meas = await self.track_full(
            expected,
            label,
            tolerance,
            clipped=clipped,
            in_hand=in_hand,
            floor=floor,
            expected_label_z=expected_label_z,
        )
        return None if meas is None else meas.top

    async def track_full(
        self,
        expected,
        label,
        tolerance=16,
        *,
        clipped: bool = False,
        in_hand: bool = False,
        floor: Optional[float] = None,
        expected_label_z: Optional[float] = None,
    ) -> Optional[TrackMeasurement]:
        scene = await observe(self.ctx)
        check(scene.stamp > self.last_stamp, "相机时间戳未更新，停止")
        self.last_stamp = scene.stamp
        exp = np.asarray(expected, dtype=float)
        if clipped or self.plan.overhang:
            eff_floor = float(floor) if floor is not None else float(exp[2] - self.true_height)
            eff_h = float(exp[2] - eff_floor)
            meas = await asyncio.to_thread(
                track_bottle,
                scene,
                exp[:2],
                eff_floor,
                eff_h,
                clipped=clipped,
                in_hand=in_hand,
                tolerance=float(tolerance),
                expected_label_z=expected_label_z,
            )
        else:
            raw = cap(scene.xyz, exp, tolerance + 5)
            meas = None if raw is None else TrackMeasurement(top=raw)
        top = None if meas is None else meas.top
        self.data[label] = None if top is None else top.tolist()
        if meas is not None and meas.label_z is not None:
            self.data[label + "_label_z"] = meas.label_z
        marks = [(label, scene.pixel(exp if top is None else top), "cyan")]
        ok = False
        if top is not None:
            if clipped:
                ok = math.dist(top[:2], exp[:2]) < tolerance
            else:
                ok = math.dist(top, exp) < tolerance
        if label in ("aligned", "test_top", "pulled_top", "seated") or not ok:
            self.images.append(scene.overlay(marks))
        return meas if ok else None

    async def wrist_evidence(self):
        try:
            meta, raw = await self.ctx.cameras.capture_one(self.arm + "_wrist", scale="full", timeout_s=1.0)
        except Exception:
            self.data["wrist_missing"] = True
            return
        self.images.append(
            dict(
                key="closed",
                label="闭爪后 · " + self.arm,
                jpeg_bytes=raw,
                width=meta["width"],
                height=meta["height"],
            )
        )

    async def check_hold(self, width):
        state = await self.ctx.robot.get_state(fresh=True)
        measured = state["grippers"][self.arm]["opening_mm"]
        self.data["steps"][-1]["hold_mm"] = measured
        check(MIN_CONTACT_MM <= measured <= 73 and abs(measured - width) < 8, "夹持开口变化异常，停止搬运")

    async def supported_release(self, base, tcp, pick, width, *, back=False, clipped_target=False):
        """Require upright bottle over the grasp and a seated base before opening."""
        p = self.plan
        self.data["phase"] = "check_support"
        delta = base[2] - p.source.floor
        gap = float(tcp[2] - pick[2] - delta)
        self.data["estimated_gap_mm"] = round(gap, 1)
        probe = not back and p.source.level == "lower" and 5 < gap <= 8.5
        check(-5 <= gap <= 5 or probe, "瓶底高度异常，保持夹持")
        expected = np.asarray(base, dtype=float) + [0, 0, self.true_height]
        center = p.source.top[:2] + tcp[:2] - pick[:2]

        async def stable(label, previous: Optional[TrackMeasurement] = None, *, tol_xy: float = 18.0) -> TrackMeasurement:
            meas = await self.track_full(
                expected,
                label,
                max(20.0, tol_xy + 6.0),
                clipped=clipped_target,
                in_hand=True,
                floor=float(base[2]),
                expected_label_z=None if previous is None else previous.label_z,
            )
            check(meas is not None, "瓶顶或瓶身偏斜、遮挡或未落稳，禁止继续松爪")
            top = meas.top
            check(
                math.dist(top[:2], base[:2]) <= tol_xy
                and math.dist(top[:2], center) <= tol_xy
                and (clipped_target or abs(top[2] - expected[2]) <= 9),
                "瓶顶偏斜、遮挡或未落稳，禁止继续松爪",
            )
            if previous is not None:
                if clipped_target:
                    check(math.dist(top[:2], previous.top[:2]) <= 4.5, "瓶身仍在偏移，禁止继续松爪")
                    if meas.label_z is not None and previous.label_z is not None:
                        check(abs(meas.label_z - previous.label_z) <= 4.5, "瓶身高度仍在变化，禁止继续松爪")
                else:
                    check(math.dist(top, previous.top) <= 4.5, "瓶顶仍在移动，禁止继续松爪")
            return meas

        first = await stable("seat_first")
        if probe:
            cap_gap = float(first.top[2] - expected[2])
            if abs(cap_gap - gap) >= 5:
                check(gap <= 7.0, "瓶顶与夹持高度不一致，保持夹持")
                frame = await observe(self.ctx)
                check(frame.stamp > self.last_stamp, "支撑复测缺少新帧")
                self.last_stamp = frame.stamp
                b = await asyncio.to_thread(Bench.measure, frame)
                matched = [
                    o
                    for o in b.objects
                    if o.level == "upper"
                    and math.dist(o.top[:2], base[:2]) <= 16
                    and abs(o.height - self.true_height) <= 4
                ]
                check(
                    abs(cap_gap) <= 3.0
                    and abs(b.upper - base[2]) <= 2.5
                    and len(matched) == 1
                    and math.dist(first.top, matched[0].top) <= 3.0,
                    "瓶顶与夹持高度不一致，保持夹持",
                )
                self.data["probe_support_mm"] = b.upper
            check(abs(cap_gap) <= 5.5, "瓶顶高度异常，保持夹持")
            goal = [float(tcp[0]), float(tcp[1]), round(float(pick[2] + delta), 1)]
            contact_pose = await self.move("support_probe", goal)
            await self.check_hold(width)
            check(
                abs(contact_pose[2] - tcp[2]) <= 2.0 and math.dist(contact_pose[:2], tcp[:2]) <= 3.5,
                "未确认支撑，保持夹持",
            )
            center = p.source.top[:2] + contact_pose[:2] - pick[:2]
            second = await stable("probe_top", first)
            check(
                abs(second.top[2] - first.top[2]) <= 2.0 and abs(second.top[2] - expected[2]) <= 5.5,
                "支撑复测时瓶顶下降或悬空，保持夹持",
            )
            first = second

        await asyncio.sleep(0.18 if p.overhang else 0.25)
        previous = await stable("seated", first)
        ease_steps = (max(54, int(round(width + 14))),) if p.overhang else (52, 65)
        final_open = p.open_mm if back else p.release_open_mm
        for step in ease_steps:
            if step <= width + 3 or step >= final_open - 4:
                continue
            width, _ = await self.grip("ease_" + str(step), step, speed=GRIP_EASE_SPEED)
            check(abs(width - step) < 6, "分段松爪开度异常，停止")
            neck_grasp = p.grip_height_mm >= 145.0
            cur = await stable("cap_" + str(step), tol_xy=28.0 if neck_grasp else 18.0)
            max_shift = 26.0 if neck_grasp else (10.0 if clipped_target else 11.0)
            if clipped_target:
                check(math.dist(cur.top[:2], previous.top[:2]) <= max_shift, "卸载时瓶身倾斜过大，停止松爪")
            else:
                check(math.dist(cur.top, previous.top) <= max_shift, "卸载时瓶顶变化过大，停止松爪")
            if neck_grasp and math.dist(cur.top[:2], previous.top[:2]) > 11.0:
                # Confirm the bottle has completely settled upright after plumb alignment.
                await asyncio.sleep(0.2)
                cur = await stable("cap_settle_" + str(step), cur, tol_xy=28.0)
            previous = cur
        await self.grip("reopen" if back else "release", final_open, speed=GRIP_FAST_SPEED)
        self.data.update(grasp="empty", released=not back)

    async def run(self, align_only=False):
        try:
            p = self.plan = await fresh_plan(self.ctx, self.plan)
            self.true_height = p.nominal_height_mm
            self.data["plan"] = p.describe()
            if p.park:
                self.data["phase"] = "park_empty_arm"
                move_kwargs = {self.arm + "_deg": PARK_DEG[self.arm], "duration_s": 2.0, "wait": True}
                result = await self.ctx.robot.move_joints(**move_kwargs)
                self.data["steps"].append(
                    dict(
                        phase="park_empty_arm",
                        seconds=result.get("elapsed_s"),
                        max_error_deg=result.get("max_error_deg"),
                    )
                )
                check(
                    result["status"] == "completed" and result.get("settled") and result.get("target_reached"),
                    "空爪等待位调整未到位",
                )
                state = await self.ctx.robot.get_state(fresh=True)
                check_arm(state, self.arm, p.station)
                sign = 1 if self.arm == "left" else -1
                check(
                    state["grippers"][self.arm]["opening_mm"] >= 79
                    and math.dist(state["eef"][self.arm]["position_mm"], [470, 280 * sign, -175]) < 15,
                    "等待位复测不符",
                )
                ik = await asyncio.to_thread(
                    preview,
                    self.arm,
                    state["joints"][self.arm + "_deg"],
                    [(v, p.quat) for v in p.approach + p.carry + p.retreat],
                )
                check(ik["ok"], "等待位调整后预演未通过")

            if len(p.approach) > 1:
                await self.grip("open", p.open_mm, speed=GRIP_FAST_SPEED)
            for idx, waypoint in enumerate(p.approach[:-1]):
                is_transit = p.overhang and idx < len(p.approach) - 2
                await self.move("approach", waypoint, transit=is_transit)

            src_clipped = p.source.cap_clipped
            before_meas = await self.track_full(
                p.source.top,
                "aligned",
                12 if src_clipped else 10,
                clipped=src_clipped,
                floor=p.source.floor,
                expected_label_z=p.source.body_z,
            )
            check(before_meas is not None, "接近时目标变化或被遮挡，未继续前伸")
            if align_only:
                return self.receipt("completed", "unknown", "已到预抓位，仅对准，未抓取")

            end = p.approach[-1]
            pick = await self.move("insert", end)
            check(
                math.dist(pick[:2], end[:2]) <= 6.5 and abs(pick[2] - end[2]) <= 9.5,
                "入爪偏差过大，未闭合",
            )
            if p.overhang and p.source.level == "lower" and src_clipped:
                # Under the overhang, the inserted gripper palm covers the waist label while
                # the marble lip clips the cap from the head camera. Use the aligned measurement
                # and verify via close contact width + open-air pull_out tracking.
                seated_meas = before_meas
            else:
                seated_meas = await self.track_full(
                    before_meas.top,
                    "before_close",
                    12,
                    clipped=src_clipped,
                    in_hand=True,
                    floor=p.source.floor,
                    expected_label_z=before_meas.label_z,
                )
                check(seated_meas is not None, "入爪后瓶位置异常，未闭合")

            self.data["grasp"] = "uncertain"
            width, contact = await self.grip("close", CLOSE_MM, speed=GRIP_FAST_SPEED)
            await self.wrist_evidence()
            self.data["contact_likely"] = bool(contact)
            if not contact or width < MIN_CONTACT_MM:
                if width < MIN_CONTACT_MM:
                    # Jaws closed completely empty -> reopen safely and back straight out.
                    await self.grip("reopen", p.open_mm, speed=GRIP_FAST_SPEED)
                    self.data.update(grasp="empty", released=False)
                else:
                    source = [*p.source.top[:2], p.source.floor]
                    await self.supported_release(source, pick, pick, width, back=True, clipped_target=src_clipped)
                await self.move("back_out", p.backoff)
                if p.open_mm < 84:
                    await self.grip("open_clear", 85, speed=GRIP_FAST_SPEED)
                return self.receipt("empty_grasp", "failed", "未夹到预期宽度，已张开并沿原路退出")
            check(width <= 73, "闭合受阻，未抬升")
            self.data["grasp"] = "possible"

            # Trial lift inside overhang (or on upper shelf).
            actual = await self.move("test_lift", p.carry[0])
            await self.check_hold(width)
            carry_start_idx = 1
            if p.overhang and p.source.level == "lower":
                # Under or near the overhang, +18 mm lift brings the cap into the overhang
                # shadow while the wrist occludes the waist label. Verify hold width after lift,
                # pull pure-X out into open air (still only +18 mm above lower floor), then
                # require full unoccluded 3D cap following & measure true bottle height!
                pull_actual = await self.move("pull_out", p.carry[1])
                await self.check_hold(width)
                carry_start_idx = 2
                exp_pull_xy = seated_meas.top[:2] + (pull_actual[:2] - pick[:2])
                exp_pull_z = p.source.floor + self.true_height + float(pull_actual[2] - pick[2])
                pulled = await self.track_full(
                    [exp_pull_xy[0], exp_pull_xy[1], exp_pull_z],
                    "pulled_top",
                    26,
                    clipped=False,
                    in_hand=True,
                    floor=p.source.floor + float(pull_actual[2] - pick[2]),
                )
                check(pulled is not None, "拉出悬檐后未观测到瓶顶跟随，保持夹持")
                self.data["grasp"] = "following"
                measured_h = round(float(pulled.top[2] - p.source.floor - (pull_actual[2] - pick[2])), 1)
                self.data["measured_height_mm"] = measured_h
                if 195.0 <= measured_h <= 252.0:
                    self.true_height = measured_h
                elif 160.0 <= measured_h < 195.0:
                    # Mid-air wrist tilt/sag can read 3-10 mm below true upright standing height.
                    self.true_height = round(max(175.5, min(181.0, measured_h)), 1)
            else:
                dz_tcp = float(actual[2] - pick[2])
                exp_lifted = seated_meas.top + actual - pick
                lifted_meas = await self.track_full(
                    exp_lifted,
                    "test_top",
                    20,
                    clipped=False,
                    floor=p.source.floor + dz_tcp,
                )
                min_rise = 18.0 if p.source.level == "upper" else 15.0
                if lifted_meas is None or (lifted_meas.top[2] - seated_meas.top[2]) < min_rise:
                    actual = await self.move("lower_back", pick.tolist())
                    source = [*p.source.top[:2], p.source.floor]
                    await self.supported_release(source, actual, pick, width, back=True, clipped_target=src_clipped)
                    await self.move("back_out", p.backoff)
                    if p.open_mm < 84:
                        await self.grip("open_clear", 85, speed=GRIP_FAST_SPEED)
                    return self.receipt("unverified", "unknown", "试抬未证实跟随，已放回并退出")
                self.data["grasp"] = "following"

            # Remaining carry waypoints (transit fast-settle on mid-air waypoints!)
            mid_wps = p.carry[carry_start_idx:-1]
            for i, wp in enumerate(mid_wps):
                is_push_in = p.overhang and p.source.level == "upper" and i == len(mid_wps) - 1
                lbl = "push_in" if is_push_in else "carry"
                use_transit = p.overhang and not is_push_in and (i < len(mid_wps) - 1 or p.source.level == "lower")
                await self.move(lbl, wp, transit=use_transit)
                await self.check_hold(width)

            # Vertical descent onto target support plane.
            goal = p.carry[-1].copy()
            goal[2] = round(float(pick[2] + p.target[2] - p.source.floor), 1)
            actual = await self.move("lower", goal)
            await self.check_hold(width)

            target_clipped = (
                p.overhang
                and p.source.level == "upper"
                and p.target[0] > p.edge - 5.0
            )
            await self.supported_release(p.target, actual, pick, width, clipped_target=target_clipped)

            for i, wp in enumerate(p.retreat):
                is_last = i == len(p.retreat) - 1
                await self.move("retreat", wp, transit=(p.overhang and not is_last))
                # If we used a narrow adaptive release opening on a crowded lower shelf,
                # open fully to 85 mm once pulled cleanly out of the overhang.
                if i == 0 and p.release_open_mm < 84.0:
                    await self.grip("open_clear", 85, speed=GRIP_FAST_SPEED)
            return await self.verify(target_clipped=target_clipped)
        except (ToolError, RobotControlError) as exc:
            return self.receipt("interrupted", "unknown", str(exc))

    async def verify(self, *, target_clipped: bool = False):
        self.data["phase"] = "verify"
        p = self.plan
        expected = np.array(p.target, dtype=float) + [0, 0, self.true_height]
        first = await self.track(
            expected,
            "released_top",
            26,
            clipped=target_clipped,
            floor=float(p.target[2]),
        )
        await asyncio.sleep(0.35 if p.overhang else 0.45)
        scene = await observe(self.ctx)
        self.images.append(scene.overlay([("goal", scene.pixel(expected), "lime")]))
        bench = await asyncio.to_thread(Bench.measure, scene)
        matches = [
            o
            for o in bench.objects
            if o.level != p.source.level
            and math.dist(o.top[:2], expected[:2]) < 26
            and (target_clipped or abs(o.height - self.true_height) < 16)
        ]
        self.data["after"] = [o.describe(scene) for o in bench.objects]
        if len(matches) == 1:
            self.data["placed"] = matches[0].describe(scene)
        old_gone = all(
            math.dist(o.top[:2], p.source.top[:2]) > 35.0
            for o in bench.objects
            if o.level == p.source.level
        )
        if not p.overhang:
            old_gone = old_gone and (cap(scene.xyz, p.source.top) is None)
        stable_match = False
        if first is not None and len(matches) == 1:
            if target_clipped:
                stable_match = math.dist(first[:2], matches[0].top[:2]) < 7.0
            else:
                stable_match = math.dist(first, matches[0].top) < 8.0
        if scene.stamp > self.last_stamp and stable_match and old_gone:
            return self.receipt("completed", "verified", "撤爪后两次观测目标在落点直立稳定，原位已清空")
        return self.receipt("unverified", "unknown", "已释放，未取得稳定直立落位证据，请重新观察")
