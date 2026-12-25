"""Observation and execution share short-lived, single-use plans per registry."""

from __future__ import annotations

import asyncio
from collections import OrderedDict
import secrets

import numpy as np

from ..algorithms.rgbd_scene import observe
from ..algorithms.tabletop import Bench, check
from ..algorithms.upright import Transfer, observed_plan
from ..base import ToolError, ToolModule


class InspectTabletop(ToolModule):
    name = "inspect_tabletop"
    title = "RGBD 桌面测量与预演"
    kind = "perception"
    category = "rgbd"
    order = 1
    modifies_robot_state = False
    description = (
        "只读。头图测量两层弧形台面、全部直立水瓶（含悬檐下多瓶圆柱中心与相邻间隙）、自动落点与双臂逆解。"
        "搬运时指定 destination=upper（去高台）或 lower（回低台）；多瓶时传 bottle_index（如 1..N）或瓶盖 u,v 消歧。"
        "核对标注图后用 plan_id 调 transfer_upright。任意相机也可用 u,v 查可见表面三维点，腕图仅返回彩色相机坐标。"
    )
    pipeline = "3 组配对深度 → 弧形台面拟合与 RGB+圆柱多瓶检测 → 落点规划与双臂悬檐逆解预演"
    dependencies = ["robot.bridge.latest_pair", "algorithms.rgbd_scene", "algorithms.preview_ik"]
    unit_notes = "u,v 为 0–1 的 RGB 图像坐标，原点在左上。空间为 mm"
    input_schema = dict(
        type="object",
        required=[],
        additionalProperties=False,
        properties={
            "camera": dict(type="string", enum=["head", "left_wrist", "right_wrist"], description="默认 head"),
            "u": dict(type="number", minimum=0, maximum=1, description="目标在彩色图中的水平位置"),
            "v": dict(type="number", minimum=0, maximum=1, description="目标在彩色图中的垂直位置"),
            "bottle_index": dict(type="integer", minimum=1, maximum=20, description="仅头图，按标注序号 #1..#N 选择水瓶"),
            "destination": dict(type="string", enum=["upper", "lower"], description="仅头图，选择目的层以预演搬运"),
            "target_y_mm": dict(type="number", minimum=-285, maximum=285, description="可选：仅上高台时指定高台横向落点 Y (mm)"),
            "low_x_mm": dict(type="number", minimum=395, maximum=700, description="仅回低台时与 low_y_mm 同传，base_Link 前方坐标 mm"),
            "low_y_mm": dict(type="number", minimum=-280, maximum=290, description="仅回低台时与 low_x_mm 同传，同侧横向坐标 mm"),
        },
    )

    def __init__(self, plans):
        super().__init__()
        self.plans = plans

    async def execute(self, args, ctx):
        camera = args.get("camera", "head")
        destination = args.get("destination")
        bottle_index = args.get("bottle_index")
        target_y_mm = args.get("target_y_mm")
        low_xy = None
        if "low_x_mm" in args or "low_y_mm" in args:
            check(
                "low_x_mm" in args and "low_y_mm" in args and destination == "lower",
                "指定落点仅用于回低台，需同时给出 low_x_mm 与 low_y_mm",
            )
            low_xy = (args["low_x_mm"], args["low_y_mm"])
        if target_y_mm is not None:
            check(destination == "upper", "target_y_mm 仅用于上高台")
        check(("u" in args) == ("v" in args), "u、v 须成对提供")
        check(camera == "head" or (not destination and bottle_index is None and "u" in args), "腕图仅可查点")
        scene = await observe(ctx, camera)
        data = dict(
            frame="base_Link" if camera == "head" else camera + "_color_optical",
            rgb_ns=str(scene.stamp),
            units="mm",
            note="可见表面估计，缺测不代表空闲",
        )
        marks = []
        lines = []
        pixel = None
        if "u" in args:
            data["point"] = await asyncio.to_thread(scene.query, args["u"], args["v"])
            pixel = np.asarray(data["point"]["rgb_px"])
            marks.append(("sample", pixel, "white"))
        if camera == "head":
            try:
                bench = await asyncio.to_thread(Bench.measure, scene)
                uprights_info = []
                for i, o in enumerate(bench.objects, 1):
                    item = o.describe(scene)
                    item["index"] = i
                    item["arm_hint"] = "left" if o.top[1] >= 15.0 else "right"
                    uprights_info.append(item)
                data.update(
                    lower_z_mm=bench.lower,
                    upper_z_mm=bench.upper,
                    lip_z_mm=bench.lip_z,
                    lower_count=sum(1 for o in bench.objects if o.level == "lower"),
                    upper_count=sum(1 for o in bench.objects if o.level == "upper"),
                    uprights=uprights_info,
                )
                # Draw curved overhang lip polyline
                lip_pts = [scene.pixel([bench.edge_at(yy), yy, bench.upper]) for yy in range(-280, 281, 40)]
                lines.append((lip_pts, "#ffc34a", 2))
                for level, xyz in (("low", [445, -90, bench.lower]), ("high", [690, -88, bench.upper])):
                    marks.append((f"{level} Z {xyz[2]:.0f}", scene.pixel(xyz), "#ffc34a"))
                for i, o in enumerate(bench.objects, 1):
                    arm_ch = "L" if o.top[1] >= 15.0 else "R"
                    tag = f"#{i}{arm_ch}"
                    if o.neighbor_gap_mm is not None and o.neighbor_gap_mm < 22:
                        tag += "!"
                    color = "cyan" if o.level == "lower" else "#7cf5ff"
                    marks.append((tag, scene.pixel(o.top), color))
                if destination:
                    source = bench.select(scene, destination, pixel, bottle_index=bottle_index)
                    state = await ctx.robot.get_state(fresh=True)
                    proposal = await observed_plan(
                        ctx, scene, bench, source, state, low_xy, target_y_mm=target_y_mm
                    )
                    token = secrets.token_hex(6)
                    self.plans[token] = proposal
                    if len(self.plans) > 32:
                        self.plans.popitem(last=False)
                    data.update(
                        plan_id=token,
                        source=source.describe(scene),
                        destination=destination,
                        plan=proposal.describe(),
                    )
                    marks.append(("pick", scene.pixel(source.top), "#00ff66"))
                    marks.append(("place", scene.pixel(proposal.target), "lime"))
            except ToolError as exc:
                data["unavailable"] = str(exc)
        try:
            overlay = scene.overlay(marks, lines=lines) if lines else scene.overlay(marks)
        except TypeError:
            overlay = scene.overlay(marks)
        return dict(status="completed", data=data, _tool_images=[overlay])


class TransferUpright(ToolModule):
    name = "transfer_upright"
    title = "直立瓶状物跨台搬运"
    kind = "composite"
    category = "rgbd"
    order = 2
    description = (
        "真实动作。支持低台/悬檐下多瓶与高台双向直立搬运（自动选左/右臂、自适应邻瓶间隙张爪、纯 X 水平拉出悬檐后再抬升越台）。"
        "使用 inspect_tabletop 返回的单次 plan_id，复测后侧夹至 0 mm、试抬、拉出、越台、落稳检查后分段松开并撤离复查。"
        "默认完整执行。若中断须核对 phase、grasp 和最新图，禁止盲目续动。"
    )
    pipeline = "复测 → 自适应张爪与纯 X 侧插 → 闭爪至 0 mm → 试抬与纯 X 拉出悬檐 → 越台 → 落稳检查与分段松爪 → 撤离复测"
    dependencies = ["inspect_tabletop", "robot_control.move_eef_pose", "robot_control.set_gripper"]
    input_schema = dict(
        type="object",
        required=["plan_id"],
        additionalProperties=False,
        properties={
            "plan_id": dict(type="string", description="本次只读预演标识，120 秒内有效"),
            "align_only": dict(type="boolean", description="仅张爪并移动至预抓位，不前伸夹取"),
        },
    )

    def __init__(self, plans):
        super().__init__()
        self.plans = plans

    async def execute(self, args, ctx):
        proposal = self.plans.pop(args["plan_id"], None)
        check(proposal is not None, "计划无效或已用，重新观察")
        transfer = Transfer(ctx, proposal)
        align_only = args.get("align_only", False)
        record = getattr(ctx, "record_upper", None)
        if record and not align_only and proposal.source.level == "lower":
            return await record(transfer.run)
        return await transfer.run(align_only)


def create_tools():
    plans = OrderedDict()
    return [InspectTabletop(plans), TransferUpright(plans)]
