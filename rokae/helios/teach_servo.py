"""Run the installed iNex ServoJ SDK in a separate interpreter with its own loader paths."""

import asyncio
from contextlib import asynccontextmanager
import json
import math
import os
from pathlib import Path
import select
import struct
import sys
import time
from urllib.parse import urlsplit

import yaml


PERIOD = 0.01


class ServoPipe:
    def __init__(self, proc):
        self.proc = proc
        self.sent = 0
        self.velocity_limits = None
        self.plan_modes = None

    async def reply(self, timeout):
        line = await asyncio.wait_for(self.proc.stdout.readline(), timeout)
        if not line:
            raise RuntimeError("iNex SDK 子进程退出，请检查 SDK、运行时标识及连接")
        message = json.loads(line)
        if "error" in message:
            raise RuntimeError(message["error"])
        return message

    async def command(self, value, timeout=2):
        self.sent += 1
        expected = self.sent
        async def exchange():
            self.proc.stdin.write(json.dumps(value, allow_nan=False).encode() + b"\n")
            await self.proc.stdin.drain()
            while True:
                reply = await self.reply(timeout)
                if reply.get("ack") == expected:
                    return reply.get("published_ns")
        return await asyncio.wait_for(exchange(), timeout)


@asynccontextmanager
async def native_servo(url, part, snapshot):
    root = Path(os.environ.get("HELIOS_INEX_SDK", "/opt/helios-inex-sdk"))
    if not (root / "env.sh").is_file():
        raise RuntimeError("按时间回放需要挂载原厂 iNex SDK")
    host = urlsplit(url).hostname
    address = f"[{host}]" if ":" in host else host
    proc = await asyncio.create_subprocess_exec(
        "/bin/bash", "-c", 'source "$1/env.sh" >/dev/null && exec "$2" -u "$3" "$4" "$5"',
        "helios-servo", str(root), sys.executable, str(Path(__file__).resolve()), str(part), address,
        stdin=asyncio.subprocess.PIPE, stdout=asyncio.subprocess.PIPE)
    try:
        pipe = ServoPipe(proc)
        ready = await pipe.reply(6)
        for key in ("min_deg", "max_deg"):
            if len(ready[key]) != 7 or any(not math.isclose(a, b, abs_tol=0.001)
                                            for a, b in zip(ready[key], snapshot[key])):
                raise RuntimeError("SDK 与 HMI 返回的单臂软限位不一致")
        pipe.velocity_limits = ready["velocity_deg_s"]
        pipe.plan_modes = ready["plan_modes"]
        yield pipe
    finally:
        proc.stdin.close()
        try:
            await asyncio.wait_for(proc.wait(), 4)
        except asyncio.TimeoutError:
            proc.kill()
            await proc.wait()


def servo_velocity_limits(params_path, part, tune_reply):
    # iNex PlanServoTuneRep: status, reject, seven doubles, error_code, padding.
    status, reject, _, _, _, _, _, runtime_max, _, error = decode_reply(
        "plan/get_servo_tune", "<II7di4x", tune_reply)
    if status or reject or error or not math.isfinite(runtime_max) or runtime_max <= 0:
        raise RuntimeError("iNex ServoJ 调参查询失败或速度上限无效")
    key = {1: "left_arm", 2: "right_arm"}[part] + "_joint_max_vel_deg_s"
    try:
        # Some vendor files contain non-UTF-8 comments. Only numeric axes are accepted.
        config = yaml.safe_load(params_path.read_text(encoding="utf-8", errors="replace"))
    except (OSError, yaml.YAMLError) as exc:
        raise RuntimeError("无法读取 iNex motion_params.yaml，请检查机身运动配置的只读挂载") from exc
    values = config.get(key) if isinstance(config, dict) else None
    if (not isinstance(values, list) or len(values) != 7
            or any(type(v) not in (int, float) or not math.isfinite(v) or v <= 0 for v in values)):
        raise ValueError(f"iNex {key} 必须包含七个正的有限速度")
    return [min(limit, runtime_max) for limit in values]


def decode_reply(method, fmt, data):
    # SDK examples decode the documented prefix; newer firmware can append fields.
    required = struct.calcsize(fmt)
    if len(data) < required:
        raise RuntimeError(f"{method} 回包截断：收到 {len(data)} 字节，至少需要 {required} 字节")
    return struct.unpack_from(fmt, data)


def serve(client, wire, part, params_path=Path("/opt/helios-inex-config/robot/motion_params.yaml"), *, reply_stream=None):
    def rpc(method, fmt, *args):
        rc, data = client.call_rpc(method, struct.pack(fmt, *args), 1000)
        if rc != 0:
            raise RuntimeError(f"{method} rc={rc}")
        return data

    def halt():
        reply = rpc("robot/halt", wire.FMT_HALT, part, 0)
        _, _, status, reject, _ = decode_reply("robot/halt", wire.FMT_MOTION_REP, reply)
        if status or reject:
            raise RuntimeError(f"robot/halt 被拒绝 {status}/{reject}")

    if part not in (1, 2) or client.connect(timeout_ms=2000) != 0:
        raise RuntimeError("iNex SDK 无法连接所选手臂")
    armed = False
    sequence = 0
    received = 0
    try:
        # Allow discovery to complete. Only the read-only readiness RPC can be retried.
        for attempt in range(3):
            client.spin_once()
            time.sleep(0.15)
            try:
                data = rpc("robot/get_soft_limits", wire.FMT_QUERY, part)
                break
            except RuntimeError:
                if attempt == 2:
                    raise
        values = decode_reply("robot/get_soft_limits", wire.FMT_GET_SOFT_REP, data)
        if values[:3] != (0, 0, 7) or values[-1]:
            raise RuntimeError("iNex SDK 读取七轴软限位失败")
        low, high = values[3:10], values[10:17]
        tune = rpc("plan/get_servo_tune", wire.FMT_QUERY, part)
        velocities = servo_velocity_limits(params_path, part, tune)
        modes = [getattr(wire, key, None) for key in ("PLAN_MODE_SERVO_J", "PLAN_MODE_IDLE")]
        print(json.dumps({"min_deg": low, "max_deg": high, "velocity_deg_s": velocities, "plan_modes": modes},
                         allow_nan=False), file=reply_stream, flush=True)
        while True:
            if armed and not select.select([sys.stdin], [], [], 0.25)[0]:
                raise TimeoutError("ServoJ 目标更新中断")
            line = sys.stdin.readline()
            if not line:
                break
            command = json.loads(line)
            received += 1
            ack = {"ack": received}
            # Live targets can expire while queued on stdin. Recorded playback
            # retains the existing untimed list protocol.
            deadline = None
            if isinstance(command, dict):
                deadline, command = command["deadline_ns"], command["command"]
                if type(deadline) is not int or time.monotonic_ns() >= deadline:
                    raise TimeoutError("ServoJ 指令已过期")
            if command == "disown":
                armed = False
                print(json.dumps({"ack": received}), file=reply_stream, flush=True)
                break
            if command in ("start", "idle") and not armed:
                armed = command == "start"  # A timed-out mode change can still have reached the controller.
                mode = wire.PLAN_MODE_SERVO_J if armed else wire.PLAN_MODE_IDLE
                data = rpc("robot/set_mode", wire.FMT_ROBOT_SET_MODE, part, mode, 0)
                if any(decode_reply("robot/set_mode", wire.FMT_ROBOT_SET_MODE_REP, data)):
                    raise RuntimeError(f"原厂拒绝切换 ServoJ 规划模式 {mode}")
            elif command == "halt" and armed:
                halt()
                armed = False
            elif armed and isinstance(command, list) and len(command) == 7:
                if not all(math.isfinite(q) and lo <= q <= hi for lo, q, hi in zip(low, command, high)):
                    raise ValueError("ServoJ 目标超出单臂软限位")
                sequence += 1
                data = struct.pack(wire.FMT_SERVO_CMD, sequence, part, wire.PLAN_SERVO_CMD_J, 0,
                                   *([0.] * 12), *command, *([0.] * 7), PERIOD, 0., 0.)
                if deadline is not None and time.monotonic_ns() >= deadline:
                    raise TimeoutError("ServoJ 目标在发布前已过期")
                if client.publish("plan/servo_cmd", data) != 0:
                    raise RuntimeError("ServoJ 目标发布失败")
                ack["published_ns"] = time.monotonic_ns()
                client.spin_once()
            else:
                raise ValueError("无效的 ServoJ 指令或状态")
            print(json.dumps(ack), file=reply_stream, flush=True)
    finally:
        try:
            if armed:
                halt()
        finally:
            client.disconnect()


if __name__ == "__main__":
    from common import logsafe

    # fd 1 carries JSON replies to ServoPipe. Send Python SDK diagnostics to the container's stderr.
    reply_stream = sys.stdout
    logsafe.install(check_fd=False)
    sys.stdout = sys.stderr
    try:
        part = int(sys.argv[1])
        os.environ["INEX_CONNECT"] = f"tcp/{sys.argv[2]}:7447"
        os.environ["INEX_MACHINE_ID"] = Path("/opt/helios-inex-config/machine_id").read_text().strip()
        from inex import Client
        import robot_wire
        serve(Client(), robot_wire, part, reply_stream=reply_stream)
    except Exception as exc:
        print(json.dumps({"error": str(exc) or type(exc).__name__}), file=reply_stream, flush=True)
        os._exit(1)
    os._exit(0)  # The SDK's example avoids native loader teardown after disconnect.
