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


PERIOD = 0.01


class ServoPipe:
    def __init__(self, proc):
        self.proc = proc
        self.sent = 0
        self.velocity_limits = None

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
                    return
        await asyncio.wait_for(exchange(), timeout)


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
        yield pipe
    finally:
        proc.stdin.close()
        try:
            await asyncio.wait_for(proc.wait(), 4)
        except asyncio.TimeoutError:
            proc.kill()
            await proc.wait()


def serve(client, wire, part):
    def rpc(method, fmt, *args):
        rc, data = client.call_rpc(method, struct.pack(fmt, *args), 1000)
        if rc != 0:
            raise RuntimeError(f"{method} rc={rc}")
        return data

    def halt():
        reply = rpc("robot/halt", wire.FMT_HALT, part, 0)
        _, _, status, reject, _ = struct.unpack(wire.FMT_MOTION_REP, reply)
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
        values = struct.unpack(wire.FMT_GET_SOFT_REP, data)
        if values[:3] != (0, 0, 7) or values[-1]:
            raise RuntimeError("iNex SDK 读取七轴软限位失败")
        low, high = values[3:10], values[10:17]
        data = rpc("robot/get_motion_limits", wire.FMT_QUERY, part)
        motion = struct.unpack(wire.FMT_GET_MOTION_REP, data)
        velocities = motion[3:10]
        if motion[:3] != (0, 0, 7) or motion[-1] or not all(math.isfinite(v) and v > 0 for v in velocities):
            raise RuntimeError("iNex SDK 读取七轴规划速度上限失败")
        print(json.dumps({"min_deg": low, "max_deg": high, "velocity_deg_s": velocities},
                         allow_nan=False), flush=True)
        while True:
            if armed and not select.select([sys.stdin], [], [], 0.25)[0]:
                raise TimeoutError("ServoJ 目标更新中断")
            line = sys.stdin.readline()
            if not line:
                break
            command = json.loads(line)
            received += 1
            if command == "disown":
                armed = False
                print(json.dumps({"ack": received}), flush=True)
                break
            if command == "start" and not armed:
                armed = True  # A timed-out mode change can still have reached the controller.
                data = rpc("robot/set_mode", wire.FMT_ROBOT_SET_MODE, part, wire.PLAN_MODE_SERVO_J, 0)
                if any(struct.unpack(wire.FMT_ROBOT_SET_MODE_REP, data)):
                    raise RuntimeError("原厂拒绝切入 ServoJ")
            elif command == "halt" and armed:
                halt()
                armed = False
            elif armed and isinstance(command, list) and len(command) == 7:
                if not all(math.isfinite(q) and lo <= q <= hi for lo, q, hi in zip(low, command, high)):
                    raise ValueError("ServoJ 目标超出单臂软限位")
                sequence += 1
                data = struct.pack(wire.FMT_SERVO_CMD, sequence, part, wire.PLAN_SERVO_CMD_J, 0,
                                   *([0.] * 12), *command, *([0.] * 7), PERIOD, 0., 0.)
                if client.publish("plan/servo_cmd", data) != 0:
                    raise RuntimeError("ServoJ 目标发布失败")
                client.spin_once()
            else:
                raise ValueError("无效的 ServoJ 指令或状态")
            print(json.dumps({"ack": received}), flush=True)
    finally:
        try:
            if armed:
                halt()
        finally:
            client.disconnect()


if __name__ == "__main__":
    try:
        part = int(sys.argv[1])
        os.environ["INEX_CONNECT"] = f"tcp/{sys.argv[2]}:7447"
        os.environ["INEX_MACHINE_ID"] = Path("/opt/helios-machine-id").read_text().strip()
        from inex import Client
        import robot_wire
        serve(Client(), robot_wire, part)
    except Exception as exc:
        print(json.dumps({"error": str(exc) or type(exc).__name__}), flush=True)
        os._exit(1)
    os._exit(0)  # The SDK's example avoids native loader teardown after disconnect.
