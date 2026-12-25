"""Run supervised water deliveries and durable VLA episode export against a RUA service."""
from __future__ import annotations

import argparse
import json
import math
import os
from pathlib import Path
import random
import shlex
import shutil
import subprocess
import time
import zipfile

import httpx
import numpy as np

try:
    from .. import export_episode
    from ..module import DEFAULT_TASK
except ImportError:
    import importlib.util

    _RECORDER_DIR = Path(__file__).resolve().parents[1]
    _spec = importlib.util.spec_from_file_location("export_episode", _RECORDER_DIR / "export_episode.py")
    assert _spec and _spec.loader
    export_episode = importlib.util.module_from_spec(_spec)
    _spec.loader.exec_module(export_episode)
    DEFAULT_TASK = "将低台上的矿泉水瓶直立放到前方高台，放稳后松爪并撤离。"


DEFAULT_BASE_URL = os.environ.get("RUA_BASE_URL", "http://127.0.0.1:15795")
DEFAULT_LEFT_ARM_DEG = (-40.0, 60.0, -60.0, -60.0, 30.0, -30.0, -30.0)
DEFAULT_RIGHT_ARM_DEG = (-40.0, -60.0, 60.0, -60.0, -30.0, -30.0, 30.0)

# From the verified empty low-side retreat, first move laterally clear of the
# bottle. A direct joint interpolation to home sweeps the fingers past the cap.
SIDE = [-8.1, 74.2, -59.7, -100.5, 30.1, -32.1, 12.8]
HOME = DEFAULT_LEFT_ARM_DEG

# Self-contained left-arm forward kinematics matching LimX TRON2 URDF & SDK 3.6.1 limits.
_LEFT_ORIGINS = np.array(
    [
        [-0.44, 91.78, 54.74],
        [-32.0, 75.8, -6.63],
        [32.0, 0.0, -137.4],
        [4.0, 29.72, -212.6],
        [-4.0, -29.72, -68.5],
        [0.0, 36.7, -174.3],
        [31.7, -36.7, 0.0],
    ]
)
_LEFT_AXES = np.array(
    [
        [0.0, 0.9961947268929313, -0.0871554135479712],
        [1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0],
        [0.0, 1.0, 0.0],
        [0.0, 0.0, 1.0],
        [0.0, 1.0, 0.0],
        [1.0, 0.0, 0.0],
    ]
)
_LEFT_TCP = np.array([-33.8, 0.0, -212.5])
_LEFT_LOWER_RAD = np.array([-3.1416, -0.2618, -3.6652, -2.6180, -1.7453, -0.7854, -1.5708])
_LEFT_UPPER_RAD = np.array([2.6005, 3.1940, 1.4835, 0.2618, 1.3963, 0.7854, 1.5708])


class _ArmChain:
    """Self-contained dual-arm FK matching LimX TRON2 URDF & SDK 3.6.1 limits."""

    def __init__(self, arm: str = "left") -> None:
        sign = 1.0 if arm == "left" else -1.0
        self.origins = _LEFT_ORIGINS * np.array([1.0, sign, 1.0])
        self.axes = np.array(
            [
                [0.0, 0.9961947268929313, -0.0871554135479712 * sign],
                [1.0, 0.0, 0.0],
                [0.0, 0.0, 1.0],
                [0.0, 1.0, 0.0],
                [0.0, 0.0, 1.0],
                [0.0, 1.0, 0.0],
                [1.0, 0.0, 0.0],
            ]
        )
        self.skew = np.cross(self.axes[:, None, :], np.eye(3)).transpose(0, 2, 1)
        self.skew2 = self.skew @ self.skew
        if arm == "left":
            self.lower = _LEFT_LOWER_RAD
            self.upper = _LEFT_UPPER_RAD
        else:
            self.lower = np.array([-3.1416, -3.1940, -1.4835, -2.6180, -1.3963, -0.7854, -1.5708])
            self.upper = np.array([2.6005, 0.2618, 3.6652, 0.2618, 1.7453, 0.7854, 1.5708])

    def margin(self, q: np.ndarray) -> float:
        return math.degrees(float(np.min(np.minimum(q - self.lower, self.upper - q))))

    def forward(self, q: np.ndarray):
        theta = q[:, None, None]
        local = np.eye(3) + np.sin(theta) * self.skew + (1.0 - np.cos(theta)) * self.skew2
        frames = np.empty((8, 3, 3))
        frames[0] = np.eye(3)
        for i in range(7):
            frames[i + 1] = frames[i] @ local[i]
        origins = np.cumsum(np.einsum("ijk,ik->ij", frames[:-1], self.origins), axis=0)
        tip = origins[-1] + frames[-1] @ _LEFT_TCP
        return tip, frames[-1]


class _LeftArmChain(_ArmChain):
    def __init__(self) -> None:
        super().__init__("left")


def low_point(number: int):
    """Distinct targets for 50 deliveries plus the final unrecorded return."""
    if number == 1:
        return 438, 85
    if number == 7:
        return 440, 78
    if number == 44:
        # Near x=404, y=110 the measured pick height has caused a support check stop.
        return 412, 115
    if number == 51:
        return 408, 115
    n = number - 4
    return 405 + 6 * ((3 * n + 6) % 7), 76 + 7 * ((3 * n + n // 7 + 6) % 7)


class InvalidSample(RuntimeError):
    """The physical task succeeded but the recorder discarded the ZIP."""


def require(ok, msg):
    if not ok:
        raise RuntimeError(msg)


def choose_point(number, previous, used):
    """Allow for PET spring-back between commanded contact and actual release."""
    xy = low_point(number)
    if previous is None or (math.dist(previous, xy) >= 25 and xy not in used):
        return xy
    reserved = {low_point(i) for i in range(1, 52)}
    candidates = [
        (x, y)
        for x in range(403, 443, 2)
        for y in range(76, 119, 2)
        if (x, y) not in reserved and (x, y) not in used and math.dist(previous, (x, y)) >= 31
    ]
    require(candidates, "未找到与上次起点分离的低台点")
    nxt = low_point(number + 1)
    return min(candidates, key=lambda p: math.dist(xy, p) + max(0, 27 - math.dist(p, nxt)))


def near(a, b, tol=1.6):
    return bool(np.max(np.abs(np.array(a) - b)) <= tol)


def check_path(start, target, top):
    chain = _LeftArmChain()
    pads = np.array(
        [
            [x, y, z]
            for x in (-27, 0, 27)
            for y in (-55, -28, 0, 28, 55)
            for z in (-60, -10, 60)
        ]
    )
    for q in np.deg2rad(np.linspace(start, target, 81)):
        tcp, rot = chain.forward(q)
        points = tcp + pads @ rot.T
        require(
            chain.margin(q) >= 4
            and points[:, 2].min() > -385
            and points[:, 0].max() < 575
            and points[:, 1].min() > 30
            and np.min(np.linalg.norm(points[:, :2] - top[:2], axis=1)) > 60,
            "空爪回程靠近瓶身、台面或关节极限",
        )


def _api_base(base_url: str) -> str:
    clean = str(base_url or DEFAULT_BASE_URL).rstrip("/")
    return clean + "/" if clean.endswith("/api") else clean + "/api/"


class Exporter:
    """Durable episode exporter targeting either local disk (default) or an SSH host."""

    def __init__(
        self,
        *,
        output_dir: Path = export_episode.OUTPUT,
        source_dir: str = export_episode.SOURCE,
        container: str = export_episode.CONTAINER,
        ssh_host: str | None = None,
    ) -> None:
        self.output_dir = Path(output_dir)
        self.source_dir = str(source_dir)
        self.container = str(container or "")
        self.ssh_host = ssh_host
        self._export_path = Path(__file__).resolve().parents[1] / "export_episode.py"

    def _remote(self, program: str, *args: str, timeout: int = 150) -> dict:
        assert self.ssh_host
        cmd = [
            "ssh",
            "-T",
            "-o",
            "BatchMode=yes",
            "-o",
            "ConnectTimeout=10",
            self.ssh_host,
            shlex.join(["python3", "-", *args]),
        ]
        r = subprocess.run(cmd, input=program, text=True, stdout=subprocess.PIPE, check=True, timeout=timeout)
        return json.loads(r.stdout)

    def export(self, filename: str, cid: str, number: int) -> dict:
        if self.ssh_host:
            cli_args = [
                filename,
                "--output-dir",
                str(self.output_dir),
                "--source-dir",
                self.source_dir,
            ]
            if self.container:
                cli_args.extend(["--container", self.container])
            for attempt in range(2):
                try:
                    r = self._remote(self._export_path.read_text(encoding="utf-8"), *cli_args)
                    break
                except (subprocess.TimeoutExpired, subprocess.CalledProcessError):
                    if attempt:
                        raise
                    time.sleep(2)
        else:
            r = export_episode.process(
                filename,
                output_dir=self.output_dir,
                source_dir=self.source_dir,
                container=self.container,
            )
        require(
            r["task"] == DEFAULT_TASK and r["conversation_id"] == cid and r["count"] == number,
            "导出回执与任务、会话或条数不一致",
        )
        print(
            time.strftime("%H:%M:%S"),
            "已存",
            number,
            filename,
            round(r["duration_ns"] / 1e9, 3),
            "s",
            r["total_written"],
            "条消息",
            r["bytes"],
            "bytes",
            flush=True,
        )
        return r

    def progress(self) -> dict:
        if self.ssh_host:
            src = self._export_path.read_text(encoding="utf-8").split("if __name__")[0]
            stats = self._remote(
                src
                + f"""
root = Path({str(self.output_dir)!r})
root.mkdir(parents=True, exist_ok=True)
rows = read_index(root)
require(len(list(root.glob("record-*.zip"))) == len(rows), "有未索引录包")
last_xy = None
if rows:
    with zipfile.ZipFile(root / rows[-1]["filename"]) as z:
        mot = json.loads(z.read("manifest.json"))["motion"]
        pick = mot["pick_tcp_mm"]
        last_xy = mot.get("source_xy_mm") or [pick[0] + 19.03, pick[1] - 8.88]
print(json.dumps(dict(count=len(rows), tasks=list({{r["task"] for r in rows}}),
                      files=[r["filename"] for r in rows], last_xy=last_xy, free=shutil.disk_usage(root).free)))
"""
            )
        else:
            self.output_dir.mkdir(parents=True, exist_ok=True)
            rows = export_episode.read_index(self.output_dir)
            require(len(list(self.output_dir.glob("record-*.zip"))) == len(rows), "有未索引录包")
            last_xy = None
            if rows:
                with zipfile.ZipFile(self.output_dir / rows[-1]["filename"]) as z:
                    mot = json.loads(z.read("manifest.json"))["motion"]
                    pick = mot["pick_tcp_mm"]
                    last_xy = mot.get("source_xy_mm") or [pick[0] + 19.03, pick[1] - 8.88]
            stats = dict(
                count=len(rows),
                tasks=list({r["task"] for r in rows}),
                files=[r["filename"] for r in rows],
                last_xy=last_xy,
                free=shutil.disk_usage(self.output_dir).free,
            )
        require(not stats["tasks"] or stats["tasks"] == [DEFAULT_TASK], "导出目录存在不同任务")
        return stats


class Station:
    def __init__(self, base_url: str = DEFAULT_BASE_URL, exporter: Exporter | None = None) -> None:
        self.c = httpx.Client(base_url=_api_base(base_url), timeout=30, trust_env=False)
        self.exporter = exporter or Exporter()

    def get(self, route: str):
        for n in range(3):
            try:
                return self.c.get(route).raise_for_status().json()
            except httpx.TransportError:
                if n == 2:
                    raise
                time.sleep(1)

    def post(self, route: str, **data):
        reads = route == "tools/inspect_tabletop/call"
        for n in range(3):
            try:
                r = self.c.post(route, json=data)
            except httpx.TransportError:
                if not reads or n == 2:
                    raise
            else:
                if r.is_success:
                    return r.json()
                if not (reads and n < 2 and r.status_code == 409 and "未收到三组连续" in r.text):
                    raise RuntimeError(f"{route} HTTP {r.status_code} {r.text[:210]}")
            time.sleep(0.7)

    def idle(self):
        a = self.get("agent/status")
        require(
            a.get("can_control", True) and not a["active"] and not a["transfer_guard"] and not a["pending"],
            "控制权或执行锁异常",
        )
        s = self.get("robot/state?fresh=true")
        require(
            s["motion_readiness"]["ready"]
            and not s["motion"]["busy"]
            and s["robot_status"]["collision_enable"]
            and s["robot_status"]["collision_enable_valid"]
            and max(map(abs, s["joints"]["dq"])) < 0.07,
            "控制器、碰撞保护或静止检查未通过",
        )
        require(
            near(s["joints"]["right_deg"], DEFAULT_RIGHT_ARM_DEG)
            and s["grippers"]["right"]["opening_mm"] < 4
            and abs(s["head"]["pitch_deg"] + 50) < 1
            and abs(s["head"]["yaw_deg"]) < 1,
            "头部或右臂偏离默认位",
        )
        return s

    def inspect(self, dest, xy=None):
        args = {"destination": dest}
        if xy is not None:
            require(dest == "lower", "自定义落点仅限回程")
            args.update(low_x_mm=xy[0], low_y_mm=xy[1])
        d = {}
        for _ in range(3):
            d = self.post("tools/inspect_tabletop/call", arguments=args)["result"]["data"]
            if d.get("plan_id") and len(d["uprights"]) == 1:
                require(
                    d["plan"]["arm"] == "left"
                    and d["plan"]["ik"]["ok"]
                    and d["destination"] == dest
                    and d["source"]["level"] != dest
                    and (xy is None or near(d["plan"]["landing_mm"][:2], xy, 0.1)),
                    "预演不符合工位要求",
                )
                return d
            time.sleep(0.5)
        raise RuntimeError(d.get("unavailable", "无法确认水瓶位置"))

    def home(self):
        s = self.idle()
        q = s["joints"]["left_deg"]
        opening = s["grippers"]["left"]["opening_mm"]
        if not near(q, HOME):
            require(opening >= 79, "非默认姿态左爪未完全打开")
            top = self.bottle("lower")["top_mm"]
            require(math.dist(top, self.bottle("lower")["top_mm"]) < 4, "回默认前瓶子未稳定")
            p = s["eef"]["left"]["position_mm"]
            require(
                395 < top[0] < 456
                and 65 < top[1] < 156
                and -218 < top[2] < -175
                and 277 < p[0] < 335
                and abs(p[0] - top[0] + 119) < 19
                and abs(p[1] - top[1] - 55) < 19
                and -305 < p[2] < -274,
                "未处于低台放好后的空爪后撤位",
            )
            check_path(q, SIDE, top)
            check_path(SIDE, HOME, top)
            for target, seconds in [(SIDE, 2.5), (HOME, 4.0)]:
                s = self.idle()
                require(
                    near(s["joints"]["left_deg"], q) and s["grippers"]["left"]["opening_mm"] >= 79,
                    "复位起点有变化",
                )
                check_path(s["joints"]["left_deg"], target, top)
                r = self.post("robot/joints/move", left_deg=list(target), duration_s=seconds, wait=True)
                require(r["status"] == "completed" and r["settled"] and r["target_reached"], "复位未到位")
                time.sleep(0.4)
                q = target
        s = self.idle()
        require(near(s["joints"]["left_deg"], HOME), "左臂未归位")
        if s["grippers"]["left"]["opening_mm"] >= 79:
            r = self.post("robot/gripper/set", side="left", opening_mm=0)
            require(r["status"] == "completed" and r["settled"], "左空爪未停稳")
            time.sleep(0.4)
        self.at_home()
        d = self.inspect("upper")
        print("默认位通过，低台瓶顶 mm", d["source"]["top_mm"], "预演", d["plan"]["ik"])
        return d["source"]["top_mm"][:2]

    def at_home(self):
        s = self.idle()
        require(
            near(s["joints"]["left_deg"], HOME) and s["grippers"]["left"]["opening_mm"] < 4,
            "未恢复默认位和闭爪",
        )

    def matching_plan(self, cid, pending, dest, xy):
        args = pending["input"]
        if pending["name"] != "transfer_upright" or args.get("align_only") or not args.get("plan_id"):
            return False
        history = self.get("agent/conversations/" + cid)
        for row in history["messages"]:
            for b in row["blocks"]:
                if b["type"] != "tool_result" or b["tool_name"] != "inspect_tabletop" or b.get("is_error"):
                    continue
                d = b["result"].get("data", {})
                if d.get("plan_id") == args["plan_id"]:
                    p = d["plan"]
                    return (
                        d["destination"] == dest
                        and len(d["uprights"]) == 1
                        and d["source"]["level"] != dest
                        and p["arm"] == "left"
                        and p["ik"]["ok"]
                        and (xy is None or near(p["landing_mm"][:2], xy, 0.1))
                    )
        return False

    def transfer(self, dest, profile, number, xy=None, *, reobserve=True):
        before = self.get("recorder/status")
        require(
            before["auto"] == {"enabled": True, "task": DEFAULT_TASK}
            and before["auto_state"] == "armed"
            and before["state"] == "idle",
            "自动采集未就绪",
        )
        plan = self.inspect(dest, xy)
        if dest == "upper":
            self.at_home()
        else:
            state = self.idle()
            require(state["grippers"]["left"]["opening_mm"] >= 79, "高台回程起始爪未张开")
        prompt = DEFAULT_TASK if dest == "upper" else "将高台上的矿泉水瓶直立放回下方低台，放稳后松爪并撤离。"
        if xy is not None:
            prompt += (
                f"本次预演使用 inspect_tabletop(destination='lower', low_x_mm={xy[0]}, "
                f"low_y_mm={xy[1]})，按该落点执行。预演不通过就停止。"
            )
        cid = self.post("agent/conversations", title=f"递水采集 {number:02d} · {dest}")["id"]
        print(time.strftime("%H:%M:%S"), number, dest, cid, plan["source"]["top_mm"], flush=True)
        self.post(
            f"agent/conversations/{cid}/messages",
            mode="confirm",
            profile_id=profile,
            tool_names=["inspect_tabletop", "transfer_upright"],
            instruction=prompt + "只执行一次搬运。若有倾倒风险不要松爪，若中断即停止并报告。",
        )
        deadline = time.monotonic() + 210
        approved = False
        while True:
            time.sleep(1)
            a = self.get("agent/status")
            require(a["active"] in (None, cid) and time.monotonic() < deadline, f"等待执行异常，请核对 {cid}")
            if a["pending"]:
                request = a["pending"]
                ok = not approved and not a["transfer_guard"] and self.matching_plan(cid, request, dest, xy)
                self.post(
                    f"agent/conversations/{cid}/confirm",
                    approval_id=request["approval_id"],
                    approved=ok,
                )
                require(ok, "拒绝重复或与目标不符的搬运")
                approved = True
            if not a["active"]:
                break
        d = self.get("agent/conversations/" + cid)
        calls = [
            b
            for m in d["messages"]
            for b in m["blocks"]
            if b["type"] == "tool_result" and b["tool_name"] == "transfer_upright"
        ]
        if (
            reobserve
            and not approved
            and not calls
            and not a["transfer_guard"]
            and d["conversation"]["status"] == "idle"
            and not d["conversation"].get("last_error")
        ):
            self.idle()
            return self.transfer(dest, profile, number, xy, reobserve=False)
        require(
            approved and len(calls) == 1 and calls[0].get("verification", {}).get("status") == "verified",
            f"搬运未验收，检查 {cid}，禁止盲重试",
        )
        data = calls[0]["result"]["data"]
        require(
            data["released"]
            and data["grasp"] == "empty"
            and data["phase"] == "verify"
            and len(data["after"]) == 1
            and data["after"][0]["level"] == dest,
            "落点或松爪异常",
        )
        after = self.get("recorder/status")
        record = data.get("recording")
        require(d["conversation"]["status"] == "idle" and not a["transfer_guard"], "会话异常")
        self.idle()
        if dest == "lower":
            require(not record and after["records_count"] == before["records_count"], "回程产生意外录包")
            if xy is not None:
                measured = data["after"][0]["top_mm"][:2]
                print("低台目标与实测 mm", xy, measured, flush=True)
                require(math.dist(xy, measured) < 16, "低台实际落点偏差过大")
        else:
            if (
                record
                and record["state"] == "invalid"
                and record.get("discarded") is True
                and not record["filename"]
                and after["records_count"] == before["records_count"]
            ):
                raise InvalidSample(f"{cid} {record.get('errors')}")
            require(
                record
                and record["state"] == "saved"
                and record["validation_passed"]
                and after["records_count"] == before["records_count"] + 1,
                f"录包未通过 {record}",
            )
            self.exporter.export(record["filename"], cid, number)

    def bottle(self, expected=None):
        for _ in range(3):
            d = self.post("tools/inspect_tabletop/call", arguments={})["result"]["data"]
            if len(d.get("uprights", [])) == 1:
                obj = d["uprights"][0]
                require(expected is None or obj["level"] == expected, "水瓶不在指定台面")
                return obj
            time.sleep(0.4)
        raise RuntimeError("未找到唯一的直立水瓶，保持现场")

    def level(self):
        return self.bottle()["level"]


def check_arm_home_path(arm: str, start, target, obstacles_xy):
    """Verify joint interpolation from side-park to default home avoids all bottles and limits."""
    chain = _ArmChain(arm)
    sign = 1.0 if arm == "left" else -1.0
    pads = np.array(
        [
            [x, y, z]
            for x in (-27, 0, 27)
            for y in (-55, -28, 0, 28, 55)
            for z in (-60, -10, 60)
        ]
    )
    for q in np.deg2rad(np.linspace(start, target, 81)):
        tcp, rot = chain.forward(q)
        points = tcp + pads @ rot.T
        require(
            chain.margin(q) >= 4
            and points[:, 2].min() > -385
            and points[:, 0].max() < 598
            and (sign * points[:, 1]).min() > 30,
            f"{arm} 空爪回默认路径靠近台面或关节极限",
        )
        for xy in obstacles_xy:
            require(
                float(np.min(np.linalg.norm(points[:, :2] - xy, axis=1))) > 55,
                f"{arm} 空爪回默认路径靠近水瓶 {xy}",
            )


def varied_lower_targets(
    arm: str,
    count: int,
    round_idx: int,
    rng: random.Random,
    *,
    existing_xy: list[tuple[float, float]] | None = None,
) -> list[tuple[float, float]]:
    """Generate varied, collision-free lower-shelf return coordinates (>= 76 mm apart) across rounds."""
    occupied = list(existing_xy or ())
    if arm == "left":
        base_ys = [252.0, 176.0, 100.0, 24.0] if count >= 4 else [252.0, 172.0, 92.0]
        y_lo, y_hi = 20.0, 256.0
    else:
        tight_center = any(0.0 <= ey < 52.0 for _, ey in occupied)
        if count >= 4:
            base_ys = [-52.0, -126.0, -200.0, -274.0] if tight_center else [-38.0, -116.0, -194.0, -270.0]
        else:
            base_ys = [-55.0, -145.0, -235.0]
        y_lo, y_hi = -276.0, -32.0
    # Alternate depth profiles across rounds: deep under overhang (still Tier-1 deep-wrap reachable),
    # mid-overhang, lip edge, and staggered.
    depth_profiles = [
        (630.0, 646.0),
        (606.0, 632.0),
        (620.0, 644.0),
        (595.0, 622.0),
    ]
    x_lo, x_hi = depth_profiles[round_idx % len(depth_profiles)]
    chosen: list[tuple[float, float]] = []
    for i in range(min(count, len(base_ys))):
        by = base_ys[i]
        tx, ty = round(rng.uniform(x_lo, x_hi), 1), by
        for _ in range(40):
            cand_y = round(max(y_lo, min(y_hi, by + rng.uniform(-5.0, 5.0))), 1)
            cand_x = round(rng.uniform(x_lo, x_hi), 1)
            if all(math.dist((cand_x, cand_y), c) >= 72.0 for c in chosen + occupied):
                tx, ty = cand_x, cand_y
                break
        chosen.append((tx, ty))
    return chosen


def collect_multi_bottle(
    target: int,
    profile: str,
    *,
    base_url: str = DEFAULT_BASE_URL,
    output_dir: Path = export_episode.OUTPUT,
    source_dir: str = export_episode.SOURCE,
    container: str = export_episode.CONTAINER,
    ssh_host: str | None = None,
    return_after: bool = True,
    seed: int | None = None,
) -> None:
    """Multi-bottle random-selection RUA batch collector with full-round upper->lower restoration."""
    rng = random.Random(seed)
    exporter = Exporter(
        output_dir=output_dir,
        source_dir=source_dir,
        container=container,
        ssh_host=ssh_host,
    )
    s = Station(base_url=base_url, exporter=exporter)
    stats = exporter.progress()
    count = stats["count"]
    require(count <= target <= 200, "目标条数或已录条数异常")
    print(
        f"[multi] 导出目录已有 {count}/{target} 条，可用 {stats['free'] / 2**30:.1f} GiB",
        flush=True,
    )
    require(stats["free"] > 5 * 2**30, "磁盘可用空间不足 5 GiB")

    def idle_any():
        a = s.get("agent/status")
        require(
            a.get("can_control", True) and not a["active"] and not a["transfer_guard"] and not a["pending"],
            f"控制权或执行锁异常: {a}",
        )
        st = s.get("robot/state?fresh=true")
        require(
            st["motion_readiness"]["ready"]
            and not st["motion"]["busy"]
            and st["robot_status"]["collision_enable"]
            and st["robot_status"]["collision_enable_valid"]
            and max(map(abs, st["joints"]["dq"])) < 0.07
            and abs(st["head"]["pitch_deg"] + 50) < 1
            and abs(st["head"]["yaw_deg"]) < 1,
            "控制器、头部或静止检查未通过",
        )
        return st

    def scan_uprights():
        for _ in range(3):
            res = s.post("tools/inspect_tabletop/call", arguments={})["result"]["data"]
            if "uprights" in res:
                return res
            time.sleep(0.5)
        raise RuntimeError("桌面观测失败")

    def home_arm(arm: str):
        st = idle_any()
        home_deg = DEFAULT_LEFT_ARM_DEG if arm == "left" else DEFAULT_RIGHT_ARM_DEG
        q = st["joints"][arm + "_deg"]
        opening = st["grippers"][arm]["opening_mm"]
        if not near(q, home_deg):
            require(opening >= 79, f"{arm} 爪未完全张开，禁止空爪回默认")
            obs = scan_uprights()["uprights"]
            obstacles = [o["top_mm"][:2] for o in obs]
            check_arm_home_path(arm, q, home_deg, obstacles)
            payload = {arm + "_deg": list(home_deg), "duration_s": 3.0, "wait": True}
            r = s.post("robot/joints/move", **payload)
            require(r["status"] == "completed" and r["settled"] and r["target_reached"], f"{arm} 复位未到位")
            time.sleep(0.3)
        st = idle_any()
        require(near(st["joints"][arm + "_deg"], home_deg), f"{arm} 未归位")
        if st["grippers"][arm]["opening_mm"] >= 4:
            r = s.post("robot/gripper/set", side=arm, opening_mm=0, speed=60)
            require(r["status"] == "completed" and r["settled"], f"{arm} 闭爪未停稳")
            time.sleep(0.25)

    def home_both():
        home_arm("left")
        home_arm("right")
        st = idle_any()
        require(
            near(st["joints"]["left_deg"], DEFAULT_LEFT_ARM_DEG)
            and near(st["joints"]["right_deg"], DEFAULT_RIGHT_ARM_DEG)
            and st["grippers"]["left"]["opening_mm"] < 4
            and st["grippers"]["right"]["opening_mm"] < 4,
            "双臂未完全恢复默认位和闭爪",
        )

    def run_rua_transfer(dest: str, bottle: dict, number: int, *, low_xy=None) -> tuple[str, dict]:
        before = s.get("recorder/status")
        if dest == "upper":
            require(
                before["auto"] == {"enabled": True, "task": DEFAULT_TASK}
                and before["auto_state"] == "armed"
                and before["state"] == "idle",
                "自动采集未就绪",
            )
        b_idx = bottle["index"]
        bu, bv = bottle["top_uv"]
        if dest == "upper":
            prompt = (
                f"{DEFAULT_TASK}当前台面有多瓶水，请通过 inspect_tabletop(destination='upper', u={bu:.3f}, v={bv:.3f}) "
                f"预演并搬运该位置的低台水瓶（参考标注 #{b_idx}）。核对无误后调用 transfer_upright，只执行一次搬运。"
                f"若有倾倒风险不要松爪，若中断即停止并报告。"
            )
        else:
            lx, ly = low_xy
            prompt = (
                f"将高台上位于 u={bu:.3f}, v={bv:.3f}（参考标注 #{b_idx}）的矿泉水瓶直立放回下方低台，放稳后松爪并撤离。"
                f"请使用 inspect_tabletop(destination='lower', u={bu:.3f}, v={bv:.3f}, low_x_mm={lx}, low_y_mm={ly}) "
                f"预演并按该落点调用 transfer_upright，只执行一次搬运。预演不通过或有倾倒风险即停止并报告。"
            )
        cid = s.post("agent/conversations", title=f"多瓶递水 {number:03d} · {dest} #{b_idx}")["id"]
        print(
            f"{time.strftime('%H:%M:%S')} #{number:03d} {dest:5s} bottle=#{b_idx} "
            f"xy={bottle['top_mm'][:2]} cid={cid}",
            flush=True,
        )
        s.post(
            f"agent/conversations/{cid}/messages",
            mode="confirm",
            profile_id=profile,
            tool_names=["inspect_tabletop", "transfer_upright"],
            instruction=prompt,
        )
        deadline = time.monotonic() + 240
        approved = False
        while True:
            time.sleep(0.8)
            a = s.get("agent/status")
            require(a["active"] in (None, cid) and time.monotonic() < deadline, f"等待执行超时或异常 {cid}")
            if a["pending"]:
                req = a["pending"]
                args = req.get("input") or {}
                ok = (
                    not approved
                    and not a["transfer_guard"]
                    and req["name"] == "transfer_upright"
                    and not args.get("align_only")
                    and bool(args.get("plan_id"))
                )
                if ok:
                    hist = s.get("agent/conversations/" + cid)
                    matched_plan = False
                    for row in hist["messages"]:
                        for blk in row["blocks"]:
                            if blk["type"] == "tool_result" and blk["tool_name"] == "inspect_tabletop" and not blk.get("is_error"):
                                d = blk["result"].get("data", {})
                                if d.get("plan_id") == args["plan_id"]:
                                    p = d["plan"]
                                    matched_plan = (
                                        d.get("destination") == dest
                                        and d["source"]["level"] != dest
                                        and p["ik"]["ok"]
                                        and math.dist(d["source"]["top_mm"][:2], bottle["top_mm"][:2]) < 22.0
                                        and (low_xy is None or near(p["landing_mm"][:2], low_xy, 1.0))
                                    )
                    ok = matched_plan
                s.post(f"agent/conversations/{cid}/confirm", approval_id=req["approval_id"], approved=ok)
                if ok:
                    approved = True
            if not a["active"]:
                break
        conv = s.get("agent/conversations/" + cid)
        calls = [
            b
            for m in conv["messages"]
            for b in m["blocks"]
            if b["type"] == "tool_result" and b["tool_name"] == "transfer_upright"
        ]
        if not calls:
            return "no_call", {"cid": cid}
        call = calls[-1]
        res = call["result"]
        data = res.get("data", {})
        status = res.get("status", "unknown")
        ver = (call.get("verification") or data.get("verification") or {}).get("status")
        if status in ("empty_grasp", "unverified") and data.get("grasp") == "empty":
            return status, data
        require(
            approved and status == "completed" and ver == "verified" and data.get("released") and data.get("grasp") == "empty",
            f"搬运未验收 ({status}/{ver})，检查 {cid}",
        )
        after = s.get("recorder/status")
        if dest == "lower":
            require(not data.get("recording") and after["records_count"] == before["records_count"], "回程产生意外录包")
            return "ok", data
        rec = data.get("recording")
        if (
            rec
            and rec["state"] == "invalid"
            and rec.get("discarded") is True
            and not rec["filename"]
            and after["records_count"] == before["records_count"]
        ):
            raise InvalidSample(f"{cid} {rec.get('errors')}")
        require(
            rec and rec["state"] == "saved" and rec["validation_passed"] and after["records_count"] == before["records_count"] + 1,
            f"录包未通过 {rec}",
        )
        exporter.export(rec["filename"], cid, number)
        # Reclaim container staging copy immediately after durable fsync + SHA-256 export.
        try:
            s.c.delete(f"recorder/records/{rec['filename']}").raise_for_status()
        except Exception as exc:
            print(f"[multi] 警告：删除暂存录包 {rec['filename']} 失败: {exc}", flush=True)
        return "ok", data

    def restore_all_to_lower(round_idx: int, step_num: int):
        obs = scan_uprights()["uprights"]
        uppers = [o for o in obs if o["level"] == "upper"]
        if not uppers:
            return
        print(f"[multi] 第 {round_idx} 轮恢复现场：将 {len(uppers)} 瓶高台水瓶放回低台（不录制）", flush=True)
        for arm in ("left", "right"):
            home_both()
            snap = scan_uprights()["uprights"]
            arm_uppers = [o for o in snap if o["level"] == "upper" and o["arm_hint"] == arm]
            if not arm_uppers:
                continue
            existing_lowers = [tuple(o["top_mm"][:2]) for o in snap if o["level"] == "lower"]
            targets = varied_lower_targets(
                arm, len(arm_uppers), round_idx, rng, existing_xy=existing_lowers
            )
            # Place innermost bottles first (ascending |Y|) so the arm never reaches
            # across already-placed lower-shelf neighbors.
            remaining_targets = list(targets)
            for _ in range(len(arm_uppers)):
                cur_uppers = sorted(
                    (o for o in scan_uprights()["uprights"] if o["level"] == "upper" and o["arm_hint"] == arm),
                    key=lambda o: abs(o["top_mm"][1]),
                )
                if not cur_uppers or not remaining_targets:
                    break
                b = cur_uppers[0]
                xy = min(remaining_targets, key=lambda p: abs(p[1] - b["top_mm"][1]))
                remaining_targets.remove(xy)
                for attempt in range(3):
                    # Verify slot is feasible before prompting agent; fallback to slightly forward X if needed
                    cand_xy = xy if attempt == 0 else (round(max(585.0, xy[0] - 18.0 * attempt), 1), xy[1])
                    bu, bv = b["top_uv"]
                    chk = s.post(
                        "tools/inspect_tabletop/call",
                        arguments={"destination": "lower", "u": bu, "v": bv, "low_x_mm": cand_xy[0], "low_y_mm": cand_xy[1]},
                    )["result"]["data"]
                    if not chk.get("plan_id"):
                        print(f"[multi] 回程预检 {cand_xy} 不可行 ({chk.get('unavailable')})，尝试备选落点", flush=True)
                        if attempt == 2:
                            raise RuntimeError(f"回程落点全部不可行: {b} -> {xy}")
                        continue
                    st_code, _ = run_rua_transfer("lower", b, step_num, low_xy=cand_xy)
                    if st_code == "ok":
                        break
                    home_arm(arm)
                    if attempt == 2:
                        raise RuntimeError(f"回程放回低台失败: {b}")
                    cur_uppers = [o for o in scan_uprights()["uprights"] if o["level"] == "upper" and o["arm_hint"] == arm]
                    if not cur_uppers:
                        break
                    b = min(cur_uppers, key=lambda o: math.dist(o["top_mm"][:2], b["top_mm"][:2]))
            home_arm(arm)
        home_both()

    home_both()
    require(s.get("recorder/status")["state"] == "idle", "已有录制任务")
    s.post("recorder/auto", enabled=True, task=DEFAULT_TASK)
    try:
        number = count + 1
        round_idx = 0
        previous_xy = stats.get("last_xy")
        consec_failures = 0
        while number <= target:
            disk_free = exporter.progress()["free"]
            require(disk_free > 4_500_000_000, f"剩余空间不足 ({disk_free / 2**30:.2f} GiB)")
            home_both()
            obs = scan_uprights()["uprights"]
            lowers = [o for o in obs if o["level"] == "lower"]
            if not lowers:
                round_idx += 1
                restore_all_to_lower(round_idx, number)
                continue
            pool = [o for o in lowers if previous_xy is None or math.dist(o["top_mm"][:2], previous_xy) >= 25.0]
            candidates = list(pool or lowers)
            rng.shuffle(candidates)
            chosen = None
            for cand in candidates:
                cu, cv = cand["top_uv"]
                chk = s.post(
                    "tools/inspect_tabletop/call",
                    arguments={"destination": "upper", "u": cu, "v": cv},
                )["result"]["data"]
                if chk.get("plan_id"):
                    chosen = cand
                    break
                print(
                    f"[multi] 随机候选 #{cand['index']} ({cand['top_mm'][:2]}) 当前不可行"
                    f" ({chk.get('unavailable')})，顺延下一随机瓶",
                    flush=True,
                )
            require(chosen is not None, "当前低台所有剩余水瓶均无法通过上台预演，请检查现场")
            try:
                st_code, data = run_rua_transfer("upper", chosen, number)
            except InvalidSample as exc:
                print(f"[multi] 第 {number} 条采样不合格已丢弃，继续下一瓶: {exc}", flush=True)
                s.post("recorder/auto", enabled=True, task=DEFAULT_TASK)
                home_both()
                previous_xy = chosen["top_mm"][:2]
                continue
            if st_code != "ok":
                consec_failures += 1
                print(f"[multi] 第 {number} 条未成功 ({st_code})，已安全退回，累计失败 {consec_failures}", flush=True)
                home_both()
                require(consec_failures < 3, "连续多次抓取失败，停止检查现场")
                continue
            consec_failures = 0
            previous_xy = chosen["top_mm"][:2]
            number += 1
        if return_after:
            round_idx += 1
            restore_all_to_lower(round_idx, number)
    finally:
        a = s.get("agent/status")
        if not a["active"] and s.get("recorder/status")["state"] == "idle":
            s.post("recorder/auto", enabled=False, task=DEFAULT_TASK)
    require(exporter.progress()["count"] == target, "最终计数异常")


def collect(
    target: int,
    profile: str,
    *,
    base_url: str = DEFAULT_BASE_URL,
    output_dir: Path = export_episode.OUTPUT,
    source_dir: str = export_episode.SOURCE,
    container: str = export_episode.CONTAINER,
    ssh_host: str | None = None,
    return_after: bool = False,
    first_xy=None,
) -> None:
    exporter = Exporter(
        output_dir=output_dir,
        source_dir=source_dir,
        container=container,
        ssh_host=ssh_host,
    )
    s = Station(base_url=base_url, exporter=exporter)
    stats = exporter.progress()
    count = stats["count"]
    require(count <= target <= 50, "目标条数或已录条数异常")
    print("导出目录已有", count, "条，目标", target, "条，可用 GiB", round(stats["free"] / 2**30, 1), flush=True)
    require(stats["free"] > (target - count) * 1_300_000_000 + 5 * 2**30, "磁盘空间不足")
    s.idle()
    extra = [
        r["filename"]
        for r in s.get("recorder/records")["records"]
        if r["task"] == DEFAULT_TASK and r["filename"] not in stats["files"] and r.get("validation_passed")
    ]
    require(not extra, f"先核对尚未导出的录包 {extra}")
    require(s.get("recorder/status")["state"] == "idle", "已有录制任务")
    s.post("recorder/auto", enabled=True, task=DEFAULT_TASK)
    try:
        previous = stats.get("last_xy")
        used = set()
        number = count + 1
        invalid = 0
        while number <= target:
            level = s.level()
            if level == "upper":
                xy = (
                    first_xy
                    if first_xy and number == count + 1 and not invalid
                    else choose_point(number, previous, used)
                )
                require(previous is None or math.dist(previous, xy) >= 15, "计划落点与上次起点过近")
                s.transfer("lower", profile, number, xy)
                used.add(tuple(xy))
            else:
                require(level == "lower", "水瓶不在预期层")
            actual = s.home()
            require(previous is None or math.dist(actual, previous) >= 15, "相邻两条的实测起点过近")
            try:
                s.transfer("upper", profile, number)
            except InvalidSample as exc:
                print("本次实物已落稳，采样不合格已丢弃", exc, flush=True)
                invalid += 1
                if invalid > 1 or s.level() != "upper" or exporter.progress()["count"] != number - 1:
                    raise
                s.post("recorder/auto", enabled=True, task=DEFAULT_TASK)
                previous = actual
                continue
            invalid = 0
            number += 1
            previous = actual
        if return_after and target and s.level() == "upper":
            require(exporter.progress()["count"] == target, "回程前核对条数失败")
            s.transfer("lower", profile, target + 1, choose_point(target + 1, previous, used))
            s.home()
    finally:
        a = s.get("agent/status")
        if not a["active"] and s.get("recorder/status")["state"] == "idle":
            s.post("recorder/auto", enabled=False, task=DEFAULT_TASK)
    require(exporter.progress()["count"] == target, "最终计数异常")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--target", type=int, required=True, help="导出目录最终条数")
    parser.add_argument("--profile", required=True, help="已验证的 RUA 模型配置 ID")
    parser.add_argument("--base-url", default=DEFAULT_BASE_URL, help=f"RUA 服务地址（默认 {DEFAULT_BASE_URL}）")
    parser.add_argument("--output-dir", type=Path, default=export_episode.OUTPUT, help="导出归档目录")
    parser.add_argument("--source-dir", default=export_episode.SOURCE, help="录包源目录")
    parser.add_argument("--container", default=export_episode.CONTAINER, help="可选：Docker 容器名")
    parser.add_argument("--ssh-host", default=None, help="可选：远程宿主机 user@host；留空则本地导出")
    parser.add_argument("--return-after", action="store_true", help="最后一条保存后将水放回低台并回默认位")
    parser.add_argument("--multi-bottle", action="store_true", help="多瓶随机抓取与整轮恢复模式（支持双臂悬檐）")
    parser.add_argument("--seed", type=int, default=None, help="多瓶随机选瓶种子（可选）")
    parser.add_argument(
        "--first-xy",
        type=int,
        nargs=2,
        metavar=("X", "Y"),
        help="从高台恢复时的首次回程改用指定的低台坐标 mm",
    )
    parser.add_argument("--execute", action="store_true", required=True, help="实际运行双台递水工位")
    args = parser.parse_args(argv)
    if args.multi_bottle:
        collect_multi_bottle(
            args.target,
            args.profile,
            base_url=args.base_url,
            output_dir=args.output_dir,
            source_dir=args.source_dir,
            container=args.container,
            ssh_host=args.ssh_host,
            return_after=args.return_after,
            seed=args.seed,
        )
    else:
        collect(
            args.target,
            args.profile,
            base_url=args.base_url,
            output_dir=args.output_dir,
            source_dir=args.source_dir,
            container=args.container,
            ssh_host=args.ssh_host,
            return_after=args.return_after,
            first_xy=args.first_xy,
        )


if __name__ == "__main__":
    main()
