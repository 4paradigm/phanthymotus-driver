#!/usr/bin/env python3
"""配对源准入：把 DDS 输入/操作绑定到显式配对设备，并用 HMAC 会话凭证认证。

纯文本 device_id 与 boot_id 可被同主机任意进程读取、伪造，因此在契约语法
校验之外，本模块再增加两层来源控制：

1. 配对源白名单：只接受显式配置的 allowed_device_id，input 与 operation 必须
   共享同一设备身份，未配置即拒绝（fail-closed），不存在"未配置=放行"；
2. HMAC 签名：帧须携带用配对密钥对规范化内容计算的 HMAC-SHA256；密钥不经过
   DDS 传输，仅能读 boot_id 的本地进程无法伪造。

签名的生产端由 PICO driver 在配对时派生密钥并逐帧注入；本模块只负责校验，
不依赖 ROS，可在无机器人环境单测。
"""
from __future__ import annotations

import hashlib
import hmac
import json

SIGNATURE_FIELD = "signature"
# 传输注解字段：由接收侧/bridge 注入，不属于发布端签名覆盖范围，
# 签名与验签的规范化载荷都将其剔除，避免到达下一跳后被误判为篡改。
TRANSPORT_ONLY_FIELDS = frozenset({SIGNATURE_FIELD, "capture_wall_ms"})


def _canonical_payload(frame):
    """剔除签名与传输注解后用稳定序列化得到待签名的字节内容。"""
    payload = {k: v for k, v in frame.items()
               if k not in TRANSPORT_ONLY_FIELDS}
    return json.dumps(
        payload, sort_keys=True, separators=(",", ":"),
        allow_nan=False,
    ).encode("utf-8")


def compute_signature(secret, frame):
    """供发布端/测试使用：返回帧的十六进制 HMAC-SHA256。"""
    if isinstance(secret, str):
        secret = secret.encode("utf-8")
    return hmac.new(
        secret, _canonical_payload(frame), hashlib.sha256).hexdigest()


def sign_frame(secret, frame):
    """返回带 signature 字段的新帧，不修改原帧。"""
    signed = dict(frame)
    signed[SIGNATURE_FIELD] = compute_signature(secret, frame)
    return signed


class SourceAuthenticator:
    """校验消息来源；admit 通过返回 None，否则抛 ValueError 稳定码。"""

    def __init__(self, *, allowed_device_id=None, pairing_secret=None,
                 require_signature=True):
        self._allowed = (
            allowed_device_id.strip()
            if isinstance(allowed_device_id, str)
            and allowed_device_id.strip() else None)
        if isinstance(pairing_secret, str) and pairing_secret.strip():
            self._secret = pairing_secret.encode("utf-8")
        elif isinstance(pairing_secret, (bytes, bytearray)):
            self._secret = bytes(pairing_secret)
        else:
            self._secret = None
        self.require_signature = require_signature

    def admit(self, frame):
        device_id = frame.get("device_id")
        if not isinstance(device_id, str) or not device_id:
            raise ValueError("source_device_id_missing")
        if self._allowed is None:
            raise ValueError("paired_source_not_configured")
        if not hmac.compare_digest(device_id, self._allowed):
            raise ValueError("source_device_id_unpaired")
        if self.require_signature:
            if self._secret is None:
                raise ValueError("pairing_secret_not_configured")
            signature = frame.get(SIGNATURE_FIELD)
            if not isinstance(signature, str):
                raise ValueError("source_signature_missing")
            expected = compute_signature(self._secret, frame)
            if not hmac.compare_digest(signature, expected):
                raise ValueError("source_signature_invalid")
