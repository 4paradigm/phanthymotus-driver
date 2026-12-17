#!/usr/bin/env python3
"""Adam Pro 在驱动容器内交互设置双臂绝对角。仅调用本机 MCP，不创建 DDS 发布者。"""
import argparse
import http.client
import json
import math
from pathlib import Path
import sys
import time

AXES = ("shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow",
        "wrist_yaw", "wrist_pitch", "wrist_roll")
NAMES = [side + "_" + axis for side in ("left", "right") for axis in AXES]
MISSED = {
    "STABLE_OFFSET": "反馈稳定但未到位。排除接触、卡阻和反馈异常后才能预览 hold。",
    "NO_PROGRESS": "目标关节响应不足。请检查执行器、反馈及是否受阻，禁止追加动作。",
    "OFFSET_BLOCKED": "偏差过大、方向异常或多个关节未到位。请停止测试。",
    "HOLD_MISSED": "保持目标未跟上。不会再次重设目标，请停止测试。",
}
PHASES = {
    "AT_TARGET": "实测在容差内，满足到位条件", "INTERPOLATING": "指令插值中", "OBSERVING": "等待连续反馈",
    "OFFSET_WARNING": "本段结束，实测已稳定。偏差已记录，未确认精确到位。驱动继续保持。",
    "PATH_PAUSED": "轨迹暂停，未完成剩余行。驱动保持最后指令，未释放。",
    "IDLE": "空闲", "STALE": "反馈过期", "RELEASING": "正在交接", "FAULT": "故障",
    **MISSED,
}


class IncompleteStep(RuntimeError):
    """Segment not verified. Never queue or retry the next point."""


def require(ok, why):
    if not ok:
        raise ValueError(why)


def rpc(action, **fields):
    # One request, no redirects, proxies or automatic retries.
    body = {"jsonrpc": "2.0", "id": 1, "method": "tools/call",
            "params": {"name": "arm_control", "arguments": {"action": action, **fields}}}
    conn = http.client.HTTPConnection("127.0.0.1", 15722, timeout=6 if action == "stop" else 2)
    try:
        conn.request("POST", "/mcp", json.dumps(body, allow_nan=False),
                     {"Content-Type": "application/json"})
        res = conn.getresponse()
        require(res.status == 200, f"MCP HTTP {res.status}")
        data = json.loads(res.read())
        require("error" not in data, str(data.get("error")))
        result = json.loads(data["result"]["content"][0]["text"])
        require("error" not in result and result.get("success") is not False, str(result))
        return result
    finally:
        conn.close()


def state():
    s = rpc("get_state")
    require(s.get("terminal_api") == 1 and s.get("protocol") == "rt/lowcmd"
            and set(s.get("joints", {})) == set(NAMES),
            "当前驱动不含匹配的终端接口，检查镜像版本。")
    return s


def unique(pairs):
    result = {}
    for key, value in pairs:
        require(key in NAMES and key not in result, f"关节名未知或重复 {key!r}")
        require(type(value) in (int, float) and math.isfinite(value), f"{key} 需要有限数值")
        result[key] = value
    require(result, "请至少指定一个关节")
    return result


def parse(tokens):
    if len(tokens) == 1 and tokens[0].startswith("@"):
        doc = json.loads(Path(tokens[0][1:]).read_text(encoding="utf-8"), object_pairs_hook=unique)
        require(isinstance(doc, dict), "文件须是关节名与绝对度数的 JSON 对象")
        return doc
    return unique((key, float(value)) for key, value in (t.split("=", 1) for t in tokens))


def fmt(n):
    return "      --" if n is None else f"{n:8.3f}"


def show(s, plan=None):
    print(f"Adam Pro   {s['state']}   owner={s['owner']}   tick={s['lowstate_tick']}   "
          f"反馈年龄 {s['feedback_age_ms']} ms   角度满足到位判据={s['settled']}")
    print(f"DDS 匹配={s['dds_matched']}   PAC 电源检查={s['power_ok']}   "
          f"线程运行={s['worker_running']}   段号={s['segment_id']}")
    if "path_lag_limit_deg" in s and "tracking_limit_deg" in s:
        print(f"批量路径暂停 ≥{s['path_lag_limit_deg']:g}°   全身终端跟踪故障 >{s['tracking_limit_deg']:g}°")
    phase = s.get("motion_phase")
    if phase:
        print(phase, PHASES.get(phase, "未知阶段"))
    if s.get("tracking_fault"):
        print("故障首帧", s["tracking_fault"])
    if s.get("path"):
        path = s["path"]
        print("批次起始行", path["first"], "已发送", path["written"], "/", path["count"],
              "暂停原因", path["reason"])
        for e in path.get("events", ()):
            warning = e.get("warning")
            if warning:
                print(f"路点 {e['row']:03} 跟随告警", warning)
    if phase == "OFFSET_WARNING":
        print("稳定偏差", "  ".join(f"{k} {s['joints'][k]['error_deg']:.5f}°"
                                    for k in s["offset_joints"]))
        print("请核对新目标和实测位置。若疑似受阻或反馈异常，请停止测试。")
    if s.get("arrival_mode"):
        observed = {None: "未评估", True: "有", False: "未确认"}[s.get("motion_observed")]
        print(f"插值中或未降至到位速度={s['moving']}   角度在容差内={s['within_tolerance']}   本段可测响应={observed}   "
              f"可申请下一段={s['ready_for_next']}")
        block = s.get("next_block") or {}
        if block.get("code") == "NOT_STILL":
            print("NOT_STILL   tick", block.get("tick"), "超速关节 °/s", block.get("over_limit_deg_s"))
        elif block.get("code") and block["code"] != phase:
            print("下一段暂不可用", block["code"])
        weak = [name for name in NAMES if s["joints"][name].get("response") in
                ("unconfirmed", "reverse")]
        if weak:
            print("未确认向目标响应的关节", ", ".join(weak))
    if s.get("hold_record"):
        prev = s["hold_record"]
        print(f"上一段 {prev['segment_id']} 未到位，旧目标 {prev['previous_target_deg']:.5f}°，"
              f"复核时实测 {prev['measured_deg']:.5f}°。本段单独验证保持。")
    print("关节                       实测°   指令°  原目标°  新目标°    变化°" if plan
          else "关节                       实测°   指令°    目标°  绝对误差°")
    for name in NAMES:
        r = s["joints"][name]
        actual = r["measured_deg"]
        line = f"{name:22} {fmt(actual)} {fmt(r['commanded_deg'])} {fmt(r['target_deg'])}"
        if plan and name in plan:
            line += f" {fmt(plan[name])} {fmt(plan[name] - actual)}"
        elif plan:
            line += "    保留" if r["target_deg"] is not None else "    保持"
        else:
            line += " " + fmt(r["error_deg"])
        print(line)
        if r.get("tolerance_deg") is not None and r.get("speed_deg_s") is not None:
            label = "偏差提示参考值" if s.get("arrival_mode") == "fixed" else "到位容差"
            print(f"  {label} ±{r['tolerance_deg']:.5f}°   实测速度 {r['speed_deg_s']:.4f}°/s")
    for key in ("motor_flags", "last_error", "feedback_error"):
        if s.get(key):
            print(key, s[key])
    print("退出本客户端不会停止驱动。", flush=True)


def confirm(word):
    require(sys.stdin.isatty() and sys.stdout.isatty(), "须在交互终端中确认")
    if input(f"输入 {word} 确认，回车取消 > ").strip() != word:
        print("已取消本次请求。")
        return False
    return True


def is_stable_offset(s):
    """Accept only a driver-confirmed, fault-free end of a normal terminal step."""
    return (s.get("motion_phase") == "OFFSET_WARNING"
            and s.get("segment_complete", True) is True  # compatible with original batch v3
            and s.get("arrival_mode") == "fixed" and s.get("owner") == "terminal"
            and s.get("state") == "active" and s.get("feedback_fresh") is True
            and s.get("moving") is False and s.get("settled") is False
            and s.get("within_tolerance") is False and bool(s.get("offset_joints"))
            and not s.get("motor_flags") and not s.get("tracking_fault")
            and not s.get("last_error") and not s.get("feedback_error")
            and not (s.get("path") or {}).get("reason"))


def wait_for_arrival(result):
    end = time.monotonic() + result["span_s"] + 5.0
    live = sys.stdout.isatty()
    while time.monotonic() < end:
        time.sleep(.1)
        s = state()
        if live:
            print("\r\033[K", end="", flush=True)
        require(s["state"] == "active" and s["owner"] == "terminal" and
                s["segment_id"] == result["segment_id"] and s["feedback_fresh"],
                f"当前动作中断或反馈无效，状态为 {s['state']}，错误为 {s['last_error']}")
        if s["settled"]:
            show(s)
            print("本段已满足实测到位判据。驱动继续保持。下一段提交时将重新检查。")
            return s
        if s.get("motion_phase") == "OFFSET_WARNING":
            require(is_stable_offset(s), "稳定偏差状态不一致，停止本次等待并核对反馈")
            show(s)
            print("未自动重发或释放。下一段仍须手动预览和确认。")
            return s
        if s.get("motion_phase") in MISSED:
            show(s)
            raise IncompleteStep("本段未到位，控制权仍在终端。没有自动追加动作或释放。")
        if live:
            errors = [(r["error_deg"], k, r) for k, r in s["joints"].items()
                      if r.get("error_deg") is not None]
            if errors:
                error, name, joint = max(errors)
                print(f"最大偏差 {name}  实测 {joint['measured_deg']:.3f}°  "
                      f"目标 {joint['target_deg']:.3f}°  差 {error:.3f}°", end="\r", flush=True)
    if live:
        print()
    raise IncompleteStep("尚未确认到位或读数稳定，勿叠加或重发。请用 state 查看最新状态。")


def send(plan, seconds=None, *, precise=False):
    state()  # Refuse an old image. Never fall back to a legacy motion verb.
    mode = "precise" if precise else "fixed"
    preview = rpc("prepare_step", joints=plan, duration_s=seconds, arrival_mode=mode)
    require(preview.get("arrival_mode") == mode, "客户端与驱动的到位判据版本不一致，本次未提交。")
    require(preview["joints_deg"] == plan, "目标与驱动预览不一致")
    show(preview["snapshot"], plan)
    offset = preview.get("offset_segment")
    ack = {}
    if preview["snapshot"].get("motion_phase") == "OFFSET_WARNING":
        require(type(offset) is int and offset == preview["snapshot"]["segment_id"]
                and not preview["initial_takeover"] and not precise, "上一段偏差信息不一致，未提交")
        print(f"第 {offset} 段已结束。SEND 表示已复核上方偏差并确认当前新目标。")
        ack["confirm_offset"] = offset
    print("新段采用原精细判据" if precise else
          f"新段偏差提示参考值 ±{preview['tolerance_deg']:.2f}°。运动响应和全身状态单独检查。")
    print("本次绝对角度", json.dumps(plan, ensure_ascii=False, allow_nan=False))
    if preview["initial_takeover"]:
        print("首次接管全部 31 轴。腿、腰、颈和未指定手臂关节会收到保持角及增益。")
    print("请核实开发者模式、可靠支撑、场地净空、控制权独占和急停。")
    print("未验证自碰撞、环境碰撞、腕部联合限位或平衡。首次测试空载。")
    if not confirm("TAKEOVER" if preview["initial_takeover"] else "SEND"):
        return
    result = rpc("commit_step", step_id=preview["step_id"], **ack)
    require(result.get("write_confirmed") is True, "首帧写入未确认")
    print(f"第 {result['segment_id']} 段首帧已写入。等待运动反馈，预计插值 {result['span_s']:.2f} 秒。")
    return wait_for_arrival(result)


def hold():
    s = state()
    require(s.get("motion_phase") == "STABLE_OFFSET" and s["owner"] == "terminal"
            and s["state"] == "active" and s["feedback_fresh"],
            "仅在终端控制且出现 STABLE_OFFSET 时可预览 hold。")
    segment = s["segment_id"]
    review = rpc("prepare_step", hold_segment=segment)
    plan, snap = review["joints_deg"], review["snapshot"]
    require(review.get("hold_segment") == segment and not review["initial_takeover"]
            and snap["segment_id"] == segment and snap["motion_phase"] == "STABLE_OFFSET"
            and len(plan) == 1, "保持预览与本段状态不一致")
    key, value = next(iter(plan.items()))
    require(key in NAMES and abs(value - snap["joints"][key]["measured_deg"]) <= 1e-5,
            "保持预览与实测值不一致")
    show(snap, plan)
    print(f"放弃第 {segment} 段未到位的目标。仅调整 {key} 指令至预览实测值 {value:.5f}°。")
    print("这是新的 2 秒控制段。保持力可能改变，手臂可能再次移动或下垂。")
    print("仅在确认空载、支撑可靠、无接触或卡阻、反馈可信、人员净空且急停可用时继续。")
    if not confirm("HOLD"):
        return
    result = rpc("commit_step", step_id=review["step_id"], confirm_hold=segment)
    require(result.get("write_confirmed") is True and result["segment_id"] == segment + 1,
            "新保持段写入未确认，勿重复操作")
    wait_for_arrival(result)


def release():
    s = state()
    require(s["owner"] == "terminal" and s["state"] == "active", "当前无正常终端控制会话")
    print("将停止当前插值，释放双臂、腰和颈的保持增益并停止发包。确认无负载、支撑可靠、人员已离开。")
    if confirm("RELEASE"):
        print(rpc("stop", expected_segment=s["segment_id"]))
        print("驱动已停止发包。请现场核实控制权交接。")
        return True
    return False


def session(seconds, *, precise=False):
    require(sys.stdin.isatty() and sys.stdout.isatty(), "session 须在交互终端中运行")
    s = state()
    require("ready_for_next" in s, "当前驱动尚未部署新版终端判据")
    show(s)
    print("普通动作采用精细判据。" if precise else "普通动作按驱动反馈区分实测到位和稳定偏差。偏差本身不判错。")
    print("直接输入关节名=绝对度数，多个用空格分开。每段需手动确认。")
    print("state 查看，hold 预览调整保持目标，release 空载交接后退出，quit 只退出客户端。")
    if not s["worker_running"] and s["state"] == "idle":
        print("如需重启反馈线程，输入 start。")
    while True:
        line = input("arm > ").strip()
        if not line:
            continue
        if line == "quit":
            print("已退出客户端，未停止驱动。")
            return
        try:
            if line == "state":
                show(state())
            elif line == "start":
                require(state()["state"] == "idle", "仅限空闲状态启动线程")
                print(rpc("start"))
            elif line == "release":
                if release():
                    return
            elif line == "hold":
                hold()
            else:
                send(parse(line.split()), seconds, precise=precise)
        except (IncompleteStep, ValueError) as exc:
            print(exc, "未自动重试。请核实现场和当前状态。", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="cmd", required=True)
    sub.add_parser("state", help="查看一次实测状态")
    sub.add_parser("watch", help="约 5 Hz 查看双臂实测、指令、目标和误差")
    sub.add_parser("start", help="启动反馈和工作线程，单独调用不会发送运动指令")
    sub.add_parser("release", help="空载时释放共享的上身增益并结束写入，非急停")
    sub.add_parser("hold", help="稳定偏差时预览一次实测位置保持，需要单独确认")
    q = sub.add_parser("session", help="在同一个终端手动逐段输入，保留控制权")
    q.add_argument("--seconds", type=float, default=2.0, help="普通指令的期望过渡时间")
    sub.add_parser("save", help="输出单侧或双侧实测 JSON").add_argument("side", choices=["left", "right", "both"])
    p = sub.add_parser("send", help="确认后仅提交一次多关节绝对角并等待实测反馈")
    p.add_argument("targets", nargs="*", help="关节名=绝对度数，用空格分隔，或 @文件.json")
    p.add_argument("--seconds", type=float, help="期望过渡时间，驱动可按限速延长")
    for cmd in (q, p):
        cmd.add_argument("--precise", action="store_true", help="启用精细到位判据。默认普通模式记录稳定偏差")
    args = parser.parse_args()
    if args.cmd == "state":
        show(state())
    elif args.cmd == "watch":
        while True:
            s = state()
            if sys.stdout.isatty():
                print("\033[H\033[2J", end="")
            show(s)
            time.sleep(.2)
    elif args.cmd == "start":
        state()
        print(rpc("start"))
        print("请在 watch 核实实测反馈和 DDS 匹配。")
    elif args.cmd == "save":
        s = state()
        require(s["feedback_fresh"], "实测反馈不可用")
        print(json.dumps({k: s["joints"][k]["measured_deg"] for k in NAMES
                          if args.side == "both" or k.startswith(args.side + "_")}, indent=2))
    elif args.cmd == "release":
        release()
    elif args.cmd == "session":
        session(args.seconds, precise=args.precise)
    elif args.cmd == "hold":
        hold()
    else:
        items = args.targets or input("关节名=绝对度数，空格分开，或 @文件.json > ").split()
        result = send(parse(items), args.seconds, precise=args.precise)
        if result and not result["settled"]:
            if not args.precise and is_stable_offset(result):
                # Exit status covers completion of this one request only.
                # The driver still requires a separate review before the next step.
                print("本段结束，偏差已记录。下一段须重新预览和手动确认。")
            else:
                raise SystemExit(2)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        sys.exit("已退出本地客户端，未停止驱动。请确认现场状态。")
    except Exception as exc:
        sys.exit(f"{exc}\n未自动重试。请求若已提交，现场动作可能仍在继续，请检查反馈。")
