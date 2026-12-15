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
          f"反馈年龄 {s['feedback_age_ms']} ms   到位={s['settled']}")
    print(f"DDS 匹配={s['dds_matched']}   PAC 电源检查={s['power_ok']}   "
          f"线程运行={s['worker_running']}   段号={s['segment_id']}")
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


def wait_for_arrival(result):
    end = time.monotonic() + result["span_s"] + 5.0
    while time.monotonic() < end:
        time.sleep(.1)
        s = state()
        require(s["state"] == "active" and s["owner"] == "terminal" and
                s["segment_id"] == result["segment_id"] and s["feedback_fresh"],
                f"当前动作中断或反馈无效，状态为 {s['state']}，错误为 {s['last_error']}")
        if s["settled"]:
            show(s)
            print("本段已满足实测到位判据。驱动继续保持，空载交接请显式使用 release。")
            return
    raise RuntimeError("等待实测到位超时，勿叠加下一步或重复发送。驱动可能仍在工作。")


def send(plan, seconds=None):
    state()  # Refuse an old image. Never fall back to a legacy motion verb.
    preview = rpc("prepare_step", joints=plan, duration_s=seconds)
    require(preview["joints_deg"] == plan, "目标与驱动预览不一致")
    show(preview["snapshot"], plan)
    print("本次绝对角度", json.dumps(plan, ensure_ascii=False, allow_nan=False))
    if preview["initial_takeover"]:
        print("首次接管全部 31 轴。腿、腰、颈和未指定手臂关节会收到保持角及增益。")
    print("请核实开发者模式、可靠支撑、场地净空、控制权独占和急停。")
    print("未验证自碰撞、环境碰撞、腕部联合限位或平衡。首次测试空载。")
    if not confirm("TAKEOVER" if preview["initial_takeover"] else "SEND"):
        return
    result = rpc("commit_step", step_id=preview["step_id"])
    require(result.get("write_confirmed") is True, "首帧写入未确认")
    print(f"第 {result['segment_id']} 段首帧已写入。等待实测到位，预计插值 {result['span_s']:.2f} 秒。")
    wait_for_arrival(result)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="cmd", required=True)
    sub.add_parser("state", help="查看一次实测状态")
    sub.add_parser("watch", help="约 5 Hz 查看双臂实测、指令、目标和误差")
    sub.add_parser("start", help="启动反馈和工作线程，单独调用不会发送运动指令")
    sub.add_parser("release", help="空载时释放共享的上身增益并结束写入，非急停")
    sub.add_parser("save", help="输出单侧或双侧实测 JSON").add_argument("side", choices=["left", "right", "both"])
    p = sub.add_parser("send", help="确认后仅提交一次多关节绝对角并等待实测反馈")
    p.add_argument("targets", nargs="*", help="关节名=绝对度数，用空格分隔，或 @文件.json")
    p.add_argument("--seconds", type=float, help="期望过渡时间，驱动可按限速延长")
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
        s = state()
        require(s["owner"] == "terminal" and s["state"] == "active", "当前无正常终端控制会话")
        print("将停止当前插值，释放双臂、腰和颈的保持增益并停止发包。确认无负载、支撑可靠、人员已离开。")
        if confirm("RELEASE"):
            print(rpc("stop", expected_segment=s["segment_id"]))
            print("驱动已停止发包。请现场核实控制权交接。")
    else:
        items = args.targets or input("关节名=绝对度数，空格分开，或 @文件.json > ").split()
        send(parse(items), args.seconds)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        sys.exit("已退出本地客户端，未停止驱动。请确认现场状态。")
    except Exception as exc:
        sys.exit(f"{exc}\n未自动重试。请求若已提交，现场动作可能仍在继续，请检查反馈。")
