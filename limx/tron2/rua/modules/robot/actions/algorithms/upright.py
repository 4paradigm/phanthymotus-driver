"""Station-specific side grasp with a reversible, evidence-gated transport route."""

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
from .preview_ik import LEFT_PARK_DEG, park_transition, preview
from .rgbd_scene import check_view, observe
from .station import StationConfig
from .tabletop import Bench, Upright, cap, check


# A compliant PET bottle can stop at a nominal 38 mm despite a ~64 mm
# silhouette. Treat a stop short of the command only as a trial-lift
# candidate. Require independent 3D motion before any lateral transport.
CLOSE_MM = 0
MIN_CONTACT_MM = 5
CREST_MM = 55
LOADED_SAG_MM = 11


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

    def describe(self):
        return dict(
            arm=self.arm,
            landing_mm=self.target,
            edge_x_mm=self.edge,
            pick_tcp_mm=self.approach[-1],
            release_tcp_mm=self.carry[-1],
            park_empty_arm=self.park,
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
    """Recognize a single disconnected depth speck on the upper bottle's sightline.

    A real protrusion, a second cluster or a return outside the narrow optical
    core remains a blocker. Only applies to withdrawal of the upper bottle.
    """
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


def plan(scene, bench, obj, state, low_xy=None, *, station: Optional[StationConfig] = None):
    st = station if station is not None else getattr(scene, "station", None)
    head_t = getattr(scene, "head_t", None)
    if head_t is None and st is not None:
        head_t = st.head_t

    target, edge = bench.landing(scene.xyz, obj, low_xy)
    sign = 1 if obj.top[1] > 0 else -1
    arm = "left" if sign > 0 else "right"
    check_arm(state, arm, st)
    yaw = -25 * sign

    def wrist(angle):
        return rotation.euler_xyz_to_quat(0, math.radians(-90 - angle), math.radians(yaw))

    quat = wrist(7)
    heading = np.array([math.cos(math.radians(yaw)), math.sin(math.radians(yaw)), 0])
    start = [*obj.top[:2], obj.floor]
    lower, upper = (start, target) if obj.level == "lower" else (target, start)
    # Fingers protrude ~53 mm beyond TCP. The pad, not the tip or palm,
    # should surround the centre line. Both heights use the *same* offset.
    # Hold above the middle of the bottle. A low grasp allowed the
    # loaded bottle to pitch forward about the pads on the first ascent.
    grip_height = 140

    def tcp(base, back=21):
        return (np.array(base) + [0, 0, grip_height] - back * heading).round(1).tolist()

    low, high = tcp(lower), tcp(upper)
    lane = round(float((lower[1] + upper[1]) * 0.5), 1)
    crest = round(upper[2] + grip_height + CREST_MM, 1)
    gate = round(min(500.0, edge - 100), 1)
    # Diagonal rise before the ledge avoids the folded wrist singularity.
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
        # A nearly vertical second lift at full extension can spend almost
        # the entire 20 mm step on load compensation. Once the actual cap
        # rise is verified, gradually retract while gaining height.
        path[0] = [*high[:2], high[2] + 27]
        path[1] = [high[0] - 42, high[1], high[2] + 36]
        path.insert(2, [high[0] - 89, high[1], crest])
    backoff = enter[-2]
    pos = state["eef"][arm]["position_mm"]
    angle = rotation.angle_between(state["eef"][arm]["quaternion_xyzw"], quat)
    aligned = math.dist(pos[:2], enter[-2][:2]) <= 13 and abs(pos[2] - enter[-2][2]) <= 38 and angle < 0.09
    # A previous approach may have stopped with the bottle between
    # fully open pads. Never back up or re-insert blindly from here.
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
    # Exclude expected target and, on a resumed alignment, the parked open
    # gripper. Reject unexpected returns in the object's swept corridor.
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
        # An intermittent return near the lower part of a clear bottle may
        # disappear in an independent observation. Never accept this frame.
        raise ToolError("搬运通道深度不确定，需复测", code="check_depth_again")
    check(len(hits) < 32 or isolated_return(scene.xyz, hits, obj, head_t), "搬运通道内存在额外凸起，需检查场景")
    if inserted:
        check(preview(arm, state["joints"][arm + "_deg"], [(backoff, quat)])["ok"], "退出路径逆解不通过")
    # Identical TCPs can have very different joint configurations on
    # this 7-DoF arm. Keep the validated route if it has ample slack.
    # Otherwise search small changes of the pre-lift wrist and lane.
    # Never rotate in place around a bottle already between the jaws.
    joints = state["joints"][arm + "_deg"]
    park = False
    if (
        arm == "left"
        and obj.level == "upper"
        and math.dist(pos, [470, 280, -175]) < 12
        and state["grippers"][arm]["opening_mm"] >= 79
    ):
        park = park_transition(joints)
        check(park is not None, "等待位关节姿态超出局部调整范围")
        if park:
            joints = LEFT_PARK_DEG
    ik = preview(arm, joints, [(p, quat) for p in enter + path + leave])
    if not ik["ok"] or ik["min_margin_deg"] < 6:
        best = ik["min_margin_deg"] if ik["ok"] else -1
        chosen = path
        for angle, shift in [(7, 10), (9.5, 0), (9.5, 10), (11.5, 10)]:
            candidate = nearest if inserted else wrist(angle)
            if inserted and (angle, shift) != (7, 10):
                continue
            span = min(510.0, edge - 90, gate + shift)
            route = [[span, *v[1:]] if v[0] == gate else v for v in path]
            result = preview(arm, joints, [(p, candidate) for p in enter + route + leave])
            if result["ok"] and result["min_margin_deg"] > best:
                best = result["min_margin_deg"]
                ik, quat, chosen = result, candidate, route
        path = chosen
    check(ik["ok"], "逆解预演不通过：" + ik["reason"])
    return Plan(obj, target, edge, arm, quat, backoff, enter, path, leave, time.monotonic(), ik, park, st)


async def observed_plan(ctx, scene, bench, obj, state, low_xy):
    source = obj
    for attempt in range(5):
        try:
            return await asyncio.to_thread(plan, scene, bench, obj, state, low_xy)
        except ToolError as exc:
            if exc.code != "check_depth_again" or attempt == 4:
                raise
        stamp = scene.stamp
        scene = await observe(ctx)
        check(scene.stamp > stamp, "复测深度未更新")
        bench = await asyncio.to_thread(Bench.measure, scene)
        obj = bench.select(scene, "lower", scene.pixel(source.top))
        check(math.dist(obj.top, source.top) < 4 and abs(obj.floor - source.floor) < 3, "复测目标已变化")
        state = await ctx.robot.get_state(fresh=True)


async def fresh_plan(ctx, original):
    check(time.monotonic() - original.created < 120, "计划已过期，需重新观察")
    scene = await observe(ctx)
    check(scene.stamp > 0, "无效深度时间戳")
    state = await ctx.robot.get_state(fresh=True)
    bench = await asyncio.to_thread(Bench.measure, scene)
    dest = "upper" if original.source.level == "lower" else "lower"
    obj = bench.select(scene, dest, scene.pixel(original.source.top))
    check(math.dist(obj.top, original.source.top) < 9, "目标已变化，需重新观察")
    new = await observed_plan(ctx, scene, bench, obj, state, original.target[:2] if dest == "lower" else None)
    check(
        new.arm == original.arm
        and new.park == original.park
        and math.dist(new.target, original.target) < 10
        and abs(new.source.floor - original.source.floor) < 5
        and math.dist(new.source.top, original.source.top) < 9,
        "路径或支撑面发生变化",
    )
    return new


class Transfer:
    def __init__(self, ctx, proposal):
        self.ctx, self.plan = ctx, proposal
        self.arm = proposal.arm
        self.data: dict[str, Any] = dict(arm=self.arm, steps=[], grasp="empty", released=False)
        self.images: list[dict[str, Any]] = []
        self.last_stamp = 0

    def receipt(self, status, verification, reason):
        self.data["verification"] = dict(status=verification, reason=reason)
        return dict(status=status, message=reason, data=self.data, _tool_images=self.images)

    async def move(self, label, xyz):
        self.data["phase"] = label
        loaded = label in ("test_lift", "carry", "lower", "lower_back")
        sag = LOADED_SAG_MM if loaded else 0
        if label == "support_probe":
            sag = 8.8
        if label == "approach" and self.plan.source.level == "upper" and xyz[0] > 530:
            # At the high pregrasp (x ~550) the empty tool can hang 8 mm
            # below the requested TCP. Correct ~4 mm before insertion.
            sag = 3.4
        if label == "insert" and self.plan.source.level == "upper":
            # At full reach the open tool itself settles ~9 mm low.
            sag = 5.6
        result = await self.ctx.robot.move_eef_pose(
            arm=self.arm,
            position_m=(np.asarray(xyz) / 1000).tolist(),
            quaternion_xyzw=self.plan.quat,
            clip_to_workspace=False,
            payload_sag_mm=sag,
        )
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
            and result["angle_error_deg"] <= 2.5,
            label + " 未精确到位，停止后续动作",
        )
        # Before any horizontal transport use the actual displacement of
        # the short lift, not its requested endpoint, for following evidence.
        if label == "test_lift":
            check(
                math.dist(xyz[:2], actual[:2]) <= 8 and abs(actual[2] - xyz[2]) <= 13,
                "试抬偏离垂直通道，停止",
            )
        elif (
            label == "carry"
            and self.plan.source.level == "lower"
            and xyz == self.plan.carry[-3]
            and math.dist(xyz, actual) > 8
        ):
            # A low but level endpoint *above* the landing is recoverable
            # only when both sensors show the next move is straight down.
            p = self.plan
            check(
                math.dist(xyz[:2], actual[:2]) <= 5 and 0 < xyz[2] - actual[2] <= 13,
                "越台落点偏离，保持夹持",
            )
            clearance = actual[2] - p.carry[-1][2]
            predicted = np.asarray(p.target) + [0, 0, p.source.height + clearance]
            top = await self.track(predicted, "hover_top", 15)
            check(
                top is not None
                and math.dist(top[:2], predicted[:2]) <= 12
                and top[2] - p.source.height - p.target[2] >= 28
                and actual[2] > p.carry[-2][2],
                "越台后未确认瓶底离台余量，保持夹持",
            )
        else:
            check(math.dist(xyz, actual) <= 8, label + " 偏差超出容许范围，停止")
        return np.array(actual)

    async def grip(self, label, opening):
        self.data["phase"] = label
        result = await self.ctx.robot.set_gripper(side=self.arm, opening_mm=opening)
        width = result["grippers"][self.arm]["opening_mm"]
        self.data["steps"].append(
            dict(phase=label, target_mm=opening, width_mm=width, seconds=result.get("elapsed_s"))
        )
        check(result["status"] == "completed" and result.get("settled"), "夹爪未停稳")
        if opening == 85:
            check(width >= 79, "夹爪张开不足")
        return width, result.get("contact_likely", {}).get(self.arm, False)

    async def track(self, expected, label, tolerance=16):
        scene = await observe(self.ctx)
        check(scene.stamp > self.last_stamp, "相机时间戳未更新，停止")
        self.last_stamp = scene.stamp
        top = cap(scene.xyz, expected, tolerance + 5)
        self.data[label] = None if top is None else top.tolist()
        marks = [(label, scene.pixel(expected if top is None else top), "cyan")]
        if label in ("aligned", "test_top", "seated") or top is None or math.dist(top, expected) >= tolerance:
            self.images.append(scene.overlay(marks))
        return top if top is not None and math.dist(top, expected) < tolerance else None

    async def wrist_evidence(self):
        # Audit image, never used instead of width + 3D following evidence.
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
        check(MIN_CONTACT_MM <= measured <= 73 and abs(measured - width) < 7, "夹持开口变化异常，停止搬运")

    async def supported_release(self, base, tcp, pick, width, *, back=False):
        """Require an upright cap over the grasp and a seated base before opening."""
        p = self.plan
        self.data["phase"] = "check_support"
        delta = base[2] - p.source.floor
        gap = float(tcp[2] - pick[2] - delta)
        self.data["estimated_gap_mm"] = round(gap, 1)
        probe = not back and p.source.level == "lower" and 5 < gap <= 8
        check(-4 <= gap <= 5 or probe, "瓶底高度异常，保持夹持")
        expected = np.asarray(base) + [0, 0, p.source.height]
        center = p.source.top[:2] + tcp[:2] - pick[:2]

        async def stable(label, previous=None):
            top = await self.track(expected, label, 19)
            check(
                top is not None
                and abs(top[2] - expected[2]) <= 7
                and math.dist(top[:2], base[:2]) <= 16
                and math.dist(top[:2], center) <= 16,
                "瓶顶偏斜、遮挡或未落稳，禁止继续松爪",
            )
            if previous is not None:
                check(math.dist(top, previous) <= 4, "瓶顶仍在移动，禁止继续松爪")
            return top

        first = await stable("seat_first")
        if probe:
            # Full reach: once the table takes some of the load, the TCP
            # rises relative to the uncompressed bottle. Remove ~3.4 mm
            # of feed-forward once. A free bottle would descend with it.
            cap_gap = float(first[2] - expected[2])
            if abs(cap_gap - gap) >= 5:
                # The compliant PET can compress even though the cap has
                # already reached the table-relative height. Require an
                # independent support fit before permitting the probe.
                check(gap <= 6.5, "瓶顶与夹持高度不一致，保持夹持")
                frame = await observe(self.ctx)
                check(frame.stamp > self.last_stamp, "支撑复测缺少新帧")
                self.last_stamp = frame.stamp
                b = await asyncio.to_thread(Bench.measure, frame)
                check(
                    abs(cap_gap) <= 2.5
                    and abs(b.upper - base[2]) <= 2
                    and len(b.objects) == 1
                    and b.objects[0].level == "upper"
                    and abs(b.objects[0].height - p.source.height) <= 2
                    and math.dist(first, b.objects[0].top) <= 2
                    and math.dist(first[:2], base[:2]) <= 10,
                    "瓶顶与夹持高度不一致，保持夹持",
                )
                self.data["probe_support_mm"] = b.upper
            check(abs(cap_gap) <= 5, "瓶顶高度异常，保持夹持")
            # A support probe must not steer the pads back to the planned
            # centre while the bottle is already bearing on the surface.
            goal = [float(tcp[0]), float(tcp[1]), round(float(pick[2] + delta), 1)]
            contact_pose = await self.move("support_probe", goal)
            await self.check_hold(width)
            check(
                abs(contact_pose[2] - tcp[2]) <= 1.6 and math.dist(contact_pose[:2], tcp[:2]) <= 3,
                "未确认支撑，保持夹持",
            )
            center = p.source.top[:2] + contact_pose[:2] - pick[:2]
            second = await stable("probe_top", first)
            check(
                abs(second[2] - first[2]) <= 1.6 and abs(second[2] - expected[2]) <= 5,
                "支撑复测时瓶顶下降或悬空，保持夹持",
            )
            first = second
        await asyncio.sleep(0.25)
        previous = await stable("seated", first)
        # The jaws still surround the bottle as the pads unload. Recheck
        # after each change. Do not withdraw on any ambiguous observation.
        for step in (52, 65):
            if step <= width + 2:
                continue
            width, _ = await self.grip("ease_" + str(step), step)
            check(abs(width - step) < 5, "分段松爪开度异常，停止")
            top = await stable("cap_" + str(step))
            check(math.dist(top, previous) <= 11, "卸载时瓶顶变化过大，停止松爪")
            previous = top
        await self.grip("reopen" if back else "release", 85)
        self.data.update(grasp="empty", released=not back)

    async def run(self, align_only=False):
        try:
            p = self.plan = await fresh_plan(self.ctx, self.plan)
            self.data["plan"] = p.describe()
            if p.park:
                self.data["phase"] = "park_empty_arm"
                result = await self.ctx.robot.move_joints(left_deg=LEFT_PARK_DEG, duration_s=2.0, wait=True)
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
                check(
                    state["grippers"][self.arm]["opening_mm"] >= 79
                    and math.dist(state["eef"][self.arm]["position_mm"], [470, 280, -175]) < 12,
                    "等待位复测不符",
                )
                ik = await asyncio.to_thread(
                    preview,
                    self.arm,
                    state["joints"]["left_deg"],
                    [(v, p.quat) for v in p.approach + p.carry + p.retreat],
                )
                check(ik["ok"], "等待位调整后预演未通过")
            if len(p.approach) > 1:
                await self.grip("open", 85)
            for waypoint in p.approach[:-1]:
                await self.move("approach", waypoint)
            before = await self.track(p.source.top, "aligned", 10)
            check(before is not None, "接近时目标变化或被遮挡，未继续前伸")
            if align_only:
                return self.receipt("completed", "unknown", "已到预抓位，仅对准，未抓取")
            end = p.approach[-1]
            pick = await self.move("insert", end)
            check(math.dist(pick, end) <= 6, "入爪偏差过大，未闭合")
            seated = await self.track(before, "before_close", 11)
            check(seated is not None, "入爪后瓶顶位置异常，未闭合")
            self.data["grasp"] = "uncertain"
            width, contact = await self.grip("close", CLOSE_MM)
            await self.wrist_evidence()
            self.data["contact_likely"] = bool(contact)
            if not contact or width < MIN_CONTACT_MM:
                source = [*p.source.top[:2], p.source.floor]
                await self.supported_release(source, pick, pick, width, back=True)
                await self.move("back_out", p.backoff)
                return self.receipt("empty_grasp", "failed", "未夹到预期宽度，已张开并沿原路退出")
            check(width <= 73, "闭合受阻，未抬升")
            self.data["grasp"] = "possible"
            actual = await self.move("test_lift", p.carry[0])
            await self.check_hold(width)
            lifted = await self.track(seated + actual - pick, "test_top", 16)
            if lifted is None or lifted[2] - seated[2] < (20 if p.source.level == "upper" else 15):
                # Known clear vertical segment back to the original support.
                actual = await self.move("lower_back", pick.tolist())
                source = [*p.source.top[:2], p.source.floor]
                await self.supported_release(source, actual, pick, width, back=True)
                await self.move("back_out", p.backoff)
                return self.receipt("unverified", "unknown", "试抬未证实跟随，已放回并退出")
            self.data["grasp"] = "following"
            for wp in p.carry[1:-1]:
                await self.move("carry", wp)
                await self.check_hold(width)
            # Commanded and measured TCP can differ under load. Keep the
            # measured pick-to-release displacement close to the plane delta.
            goal = p.carry[-1].copy()
            goal[2] = round(float(pick[2] + p.target[2] - p.source.floor), 1)
            actual = await self.move("lower", goal)
            await self.check_hold(width)
            await self.supported_release(p.target, actual, pick, width)
            for wp in p.retreat:
                await self.move("retreat", wp)
            return await self.verify()
        except (ToolError, RobotControlError) as exc:
            return self.receipt("interrupted", "unknown", str(exc))

    async def verify(self):
        self.data["phase"] = "verify"
        p = self.plan
        expected = np.array(p.target) + [0, 0, p.source.height]
        first = await self.track(expected, "released_top", 24)
        await asyncio.sleep(0.45)
        scene = await observe(self.ctx)
        self.images.append(scene.overlay([("goal", scene.pixel(expected), "lime")]))
        bench = await asyncio.to_thread(Bench.measure, scene)
        matches = [
            o
            for o in bench.objects
            if o.level != p.source.level
            and math.dist(o.top, expected) < 24
            and abs(o.height - p.source.height) < 12
        ]
        self.data["after"] = [o.describe(scene) for o in bench.objects]
        old = cap(scene.xyz, p.source.top)
        if (
            scene.stamp > self.last_stamp
            and first is not None
            and len(matches) == 1
            and math.dist(first, matches[0].top) < 7
            and old is None
        ):
            return self.receipt("completed", "verified", "撤爪后两次观测目标在落点直立稳定，原位无对应瓶顶")
        return self.receipt("unverified", "unknown", "已释放，未取得稳定直立落位证据，请重新观察")
