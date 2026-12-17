"""Validate a physical left/right controller mapping."""

# =============================================================================
# 文件：franka/fr3/arm_ips.py
# 作用：校验"左手/右手 -> IP"的映射结构，保证左右臂地址不会互相覆盖或写成非法 IP。
#
# 主要定义：
#   mapping(value) -> dict    功能：校验并复制 {left: ip, right: ip}；
#                             输入：任意对象；输出：规范化后的 dict（非法则抛 ValueError）
#
# 上游调用本文件的：pick_place/__init__.py（apply_arm_mapping）、device.py、arm_ip_sync.py。
# 本文件调用的：hardware.py:canonical_ip。
# =============================================================================

from hardware import canonical_ip


def mapping(value):
    if not isinstance(value, dict) or set(value) != {'left', 'right'}:
        raise ValueError('Arm IP mapping must contain exactly left and right')
    result = {side: canonical_ip(value[side]) for side in ('left', 'right')}
    if result['left'] == result['right']:
        raise ValueError('Left and right controller IPs must be distinct')
    return result
