"""Camera identity and data semantics; no ROS, image or device SDK imports."""

# =============================================================================
# 文件：franka/fr3/camera_contract.py
# 作用：相机数据契约（纯函数，无 ROS/图像/设备 SDK 依赖）：统一光学坐标系命名与流语义，
#       保证不同相机、不同实例的话题名与标定身份一致。
#
# 主要定义：
#   optical_frame_id(namespace, serial, channel) -> str  光学坐标系 ID
#   stream_semantics(namespace, serial, channel) -> dict 流语义（编码、单位、对齐关系）
#
# 上游调用本文件的：camera.py、camera_backend.py、realsense.py。
# 本文件调用的：无。
# =============================================================================

def optical_frame_id(namespace, serial, channel):
    if channel not in ("rgb", "depth", "infrared"):
        raise ValueError("Unsupported camera channel")
    if not serial:
        return None
    # Distinct encodings prevent punctuation-normalization collisions.
    identity = "serial_" + serial if serial.isascii() and serial.isalnum() else "hex_" + serial.encode("utf-8").hex()
    return f"{namespace}_{identity}_{channel}_optical"


def stream_semantics(namespace, serial, channel):
    result = {
        "frame_id": optical_frame_id(namespace, serial, channel),
        "timestamp_source": "publication_clock",
        "hardware_capture_timestamp_available": False,
        "image_semantics": {
            "rgb": "color", "depth": "native_depth_distance",
            "infrared": "left_near_infrared_intensity_not_temperature",
        }[channel],
    }
    if channel == "depth":
        result.update(depth_aligned_to_rgb=False, depth_unit="mm", invalid_depth_value=0)
    return result
