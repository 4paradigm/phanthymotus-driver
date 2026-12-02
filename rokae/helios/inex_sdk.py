"""Head motion over the iNexus Client SDK 1.0.3 binary RPC interface."""

import asyncio
import ctypes
import os
import struct
import time
from pathlib import Path


# The Helios iNex 1.1 motion reply adds four padding bytes and a 16-byte token
# after the SDK 1.0.3 MotionRep fields. The controller binds heartbeats to that token.
SINGLE_POINT_REPLY_SUFFIX = "4x16s"
SINGLE_POINT_HEARTBEAT = "robot/single_point_heartbeat"
SINGLE_POINT_HEARTBEAT_FORMAT = "<16sQ"
SDK_DIR = Path("/opt/helios/inex-sdk")
SDK_VERSION = "1.0.3"


class InexSdk:
    async def __aenter__(self):
        if any(os.environ.get(key) for key in ("INEX_CONNECT", "INEX_PEER_WHITELIST", "INEX_ZENOH_CONNECT")):
            raise RuntimeError("头部控制使用本机 iNexus SDK，请清除跨机连接配置")
        try:
            version_info = (SDK_DIR / "VERSION").read_text(encoding="utf-8")
        except (OSError, UnicodeError) as exc:
            raise RuntimeError(f"未检测到已挂载的 iNexus Client SDK {SDK_VERSION}，请检查 HELIOS_INEX_SDK_DIR") from exc
        if f"version={SDK_VERSION}" not in version_info.splitlines():
            raise RuntimeError(f"iNexus Client SDK 版本不匹配，需要 {SDK_VERSION}")
        try:
            # Load only the client library on demand. Adding the vendor library
            # directory to LD_LIBRARY_PATH also shadows libraries used by ROS.
            # The SDK Python extension normally supplies libacl symbols to the
            # client library; load that system dependency before opening it.
            self._acl = ctypes.CDLL("libacl.so.1", mode=ctypes.RTLD_GLOBAL)
            self._native = ctypes.CDLL(str(SDK_DIR / "lib/aarch64/libinex_client.so"))
            from inex import Client
            import robot_wire
        except (ImportError, OSError) as exc:
            raise RuntimeError(f"iNexus Client SDK {SDK_VERSION} 不完整或无法加载，请检查 SDK 安装目录") from exc
        self.wire = robot_wire
        self.client = Client()
        status = self.client.connect(wait=True, timeout_ms=1800)
        if status != 0:
            self.client.disconnect()
            raise RuntimeError(f"iNexus SDK 连接失败（{status}）")
        return self

    async def __aexit__(self, *_):
        self.client.disconnect()

    def spin_once(self):
        self.client.spin_once()

    async def _rpc(self, method, payload, reply_format, *, timeout=2, keep_control=None):
        request_id = self.client.call_rpc_async(method, payload)
        if request_id < 0:
            raise RuntimeError(f"iNexus SDK 未能发送 {method}（{request_id}）")
        deadline = time.monotonic() + timeout
        next_heartbeat = time.monotonic()
        while (now := time.monotonic()) < deadline:
            self.spin_once()
            status, reply = self.client.poll_rpc(method, request_id)
            if status == 0:
                expected = struct.calcsize(reply_format)
                if not isinstance(reply, bytes) or len(reply) < expected:
                    actual = len(reply) if isinstance(reply, bytes) else type(reply).__name__
                    raise RuntimeError(f"iNexus SDK {method} 回执长度不足（实际 {actual}，至少 {expected} 字节）")
                # The vendor examples decode the versioned reply prefix with unpack_from.
                return struct.unpack_from(reply_format, reply)
            if status != 4:  # iNexus SDK RPC Pending
                raise RuntimeError(f"iNexus SDK {method} 调用失败（{status}）")
            if keep_control is not None and now >= next_heartbeat:
                await keep_control()
                next_heartbeat = time.monotonic() + 0.15
            await asyncio.sleep(0.025)
        raise TimeoutError(f"iNexus SDK {method} 超时")

    async def head_limits(self, keep_control=None):
        values = await self._rpc("robot/get_soft_limits",
                                 struct.pack(self.wire.FMT_QUERY, self.wire.PART_HEAD),
                                 self.wire.FMT_GET_SOFT_REP, keep_control=keep_control)
        status, _, axes = values[:3]
        if status != 0 or axes != 2:
            raise RuntimeError("iNexus SDK 未返回有效的头部软限位")
        return values[3:5], values[10:12]

    async def power_on_head(self, keep_control):
        code, = await self._rpc("robot/power_on",
                                struct.pack(self.wire.FMT_CODE_REQ, 0, self.wire.SERVO_GROUP_EXTERNAL),
                                self.wire.FMT_CODE_REP, timeout=6, keep_control=keep_control)
        if code != 0:
            raise RuntimeError(f"iNexus SDK 头部上电失败（{code}）")

    async def move_head(self, positions, speed_scale, keep_control):
        payload = struct.pack(self.wire.FMT_MOVETOJOINT, self.wire.PART_HEAD, 0,
                              *positions["body"], 0.0, 0.0, *positions["head"],
                              0.0, 0.0, 0.0, 0.0, *positions["left_arm"],
                              *positions["right_arm"], speed_scale)
        _, active, status, reject, mask, token = await self._rpc(
            "robot/start_movetojoint", payload, self.wire.FMT_MOTION_REP + SINGLE_POINT_REPLY_SUFFIX,
            keep_control=keep_control)
        if status != 0 or active != 1:
            raise RuntimeError(f"iNexus SDK 未启动头部动作（status={status}, reject={reject}, limits={mask:#x}）")
        if not any(token):
            raise RuntimeError("iNex 未返回有效的单点运动心跳令牌")
        return token

    def motion_heartbeat(self, token, sequence):
        status = self.client.publish(SINGLE_POINT_HEARTBEAT,
                                     struct.pack(SINGLE_POINT_HEARTBEAT_FORMAT, token, sequence))
        if status != 0:
            raise RuntimeError(f"iNexus SDK 单点运动心跳发送失败（{status}）")

    async def halt_head(self):
        payload = struct.pack(self.wire.FMT_HALT, self.wire.PART_HEAD, 0)
        _, _, status, reject, _ = await self._rpc("robot/halt", payload, self.wire.FMT_MOTION_REP)
        if status != 0:
            raise RuntimeError(f"iNexus SDK 头部停止失败（status={status}, reject={reject}）")
