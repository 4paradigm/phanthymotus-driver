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
        "只读。头图测量两层支撑面、直立瓶状物、落点和逆解。搬运时指定 destination=upper（去高台）"
        "或 lower（回低台），可给瓶盖归一化 u,v 消歧。核对标注图后用 plan_id 调 transfer_upright。"
        "任意相机也可用 u,v 查可见表面三维点，腕图仅返回彩色相机坐标，不能直接控制机械臂。"
    )
    pipeline = "3 组配对深度 → 去噪与彩色重投影 → 工位配准 → 局部测量 / 平面与瓶顶 → 逆解预演"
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
            "destination": dict(type="string", enum=["upper", "lower"], description="仅头图，选择目的层以预演搬运"),
            "low_x_mm": dict(type="number", minimum=398, maximum=452, description="仅回低台时与 low_y_mm 同传，base_Link 前方坐标 mm"),
            "low_y_mm": dict(type="number", minimum=-157, maximum=157, description="仅回低台时与 low_x_mm 同传，同侧横向坐标 mm"),
        },
    )

    def __init__(self, plans):
        super().__init__()
        self.plans = plans

    async def execute(self, args, ctx):
        camera = args.get("camera", "head")
        destination = args.get("destination")
        low_xy = None
        if "low_x_mm" in args or "low_y_mm" in args:
            check(
                "low_x_mm" in args and "low_y_mm" in args and destination == "lower",
                "指定落点仅用于回低台，需同时给出 low_x_mm 与 low_y_mm",
            )
            low_xy = (args["low_x_mm"], args["low_y_mm"])
        check(("u" in args) == ("v" in args), "u、v 须成对提供")
        check(camera == "head" or (not destination and "u" in args), "腕图仅可查点")
        scene = await observe(ctx, camera)
        data = dict(
            frame="base_Link" if camera == "head" else camera + "_color_optical",
            rgb_ns=str(scene.stamp),
            units="mm",
            note="可见表面估计，缺测不代表空闲",
        )
        marks = []
        pixel = None
        if "u" in args:
            data["point"] = await asyncio.to_thread(scene.query, args["u"], args["v"])
            pixel = np.asarray(data["point"]["rgb_px"])
            marks.append(("sample", pixel, "white"))
        if camera == "head":
            try:
                bench = await asyncio.to_thread(Bench.measure, scene)
                data.update(
                    lower_z_mm=bench.lower,
                    upper_z_mm=bench.upper,
                    uprights=[o.describe(scene) for o in bench.objects],
                )
                for level, xyz in (("low", [445, -90, bench.lower]), ("high", [690, -88, bench.upper])):
                    marks.append((f"{level} Z {xyz[2]:.0f}", scene.pixel(xyz), "#ffc34a"))
                for i, o in enumerate(bench.objects):
                    marks.append((f"#{i + 1} H {o.height:.0f}", scene.pixel(o.top), "cyan"))
                if destination:
                    source = bench.select(scene, destination, pixel)
                    state = await ctx.robot.get_state(fresh=True)
                    proposal = await observed_plan(ctx, scene, bench, source, state, low_xy)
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
                    marks.append(("place", scene.pixel(proposal.target), "lime"))
            except ToolError as exc:
                data["unavailable"] = str(exc)
        return dict(status="completed", data=data, _tool_images=[scene.overlay(marks)])


class TransferUpright(ToolModule):
    name = "transfer_upright"
    title = "直立瓶状物跨台搬运"
    kind = "composite"
    category = "rgbd"
    order = 2
    description = (
        "真实动作。仅用于本工位密封直立瓶（约 60–68 mm 宽、205–245 mm 高）。"
        "使用 inspect_tabletop 返回的单次 plan_id，复测后侧夹至最窄、试抬、搬运，检查支撑和瓶顶稳定后分段松开并撤离复查。"
        "默认完整执行。仅需调试预抓时传 align_only=true。若中断须核对 phase、grasp 和最新图，禁止盲目续动。"
    )
    pipeline = "复测 → 水平侧抓 → 夹持开度与随动 → 越台 → 落稳检查 → 分段松爪 → 退出 → 双帧复测"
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
