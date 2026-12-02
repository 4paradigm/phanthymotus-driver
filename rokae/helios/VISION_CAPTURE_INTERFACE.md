# Helios 拍照接口

`vision_capture` 从正在运行的 `camera_rgb` 卡片取最新一帧并保存为 JPEG，不重新打开 V4L2 设备，不控制机器人运动，也不修改相机卡选择。

## 数据来源

`camera_capture.CameraCapture` 在每次收到完整 JPEG 时保留一帧，字段如下：

| 字段 | 含义 |
|---|---|
| `data` | JPEG 字节，最多一帧（编码器已有 2 MiB 上限） |
| `sequence` | 该路采集进程的递增帧号 |
| `received_ns` | Driver 接收该帧的 `time.time_ns()` |
| `received_monotonic` | 用于判断帧年龄的单调时钟 |

没有厂家曝光时间或硬件时间戳；`received_ns` 是 Driver 接收时间，不是采集时刻。

## 前提与生命周期

- 同一路相机的 `camera_rgb` 卡片必须正在运行。`vision_capture` 自己不创建采集进程。
- 相机源由卡片的 `camera` 参数选择：`chest_rgb`、`head_rgb`、`head_front_fisheye`、`head_rear_left_fisheye`、`head_rear_right_fisheye`；默认取 `vision_capture.camera`。
- `stop` 只释放卡片状态，不停止 `camera_rgb`。
- 相机卡停止后，`camera_rgb` 会释放采集进程，`vision_capture` 随即返回“未运行”。

## 动作

| 动作 | 行为 |
|---|---|
| `start` | 检查是否挂载了 `camera_rgb`；不打开相机 |
| `capture_photo` | 取所选相机最新一帧，校验帧年龄后写入 JPEG |
| `info` | 输出目录、可用/活跃相机、每路最新帧年龄、最近一次拍照 |
| `stop` | 返回 idle；不停止相机 |

成功拍照返回：

```json
{"ok": true, "media_type": "photo", "camera": "chest_rgb",
 "file_path": "/opt/phanthy-motus/data/vision_capture/photos/IMG_20261202_101530_123456_chest_rgb_0001.jpg",
 "captured_at": "2026-12-02T10:15:30+08:00",
 "frame_age_s": 0.031, "frame_sequence": 42, "bytes": 38120}
```

## 文件与配置

- `output_dir` 默认 `/opt/phanthy-motus/data/vision_capture`，照片写入其下的 `photos/`。
- 文件名包含本地时间、相机 ID 和进程内递增序号；同一进程内不会重名。
- `max_frame_age_s` 默认 1.0；超过该年龄的帧拒绝保存，避免把停流后的旧画面当新照片。
- `deploy/service.yml` 将宿主 `/opt/phanthy-motus/data/vision_capture` 挂载到容器同一路径；容器根文件系统只读，没有该挂载时写入会失败。

## 失败返回

| `code` | 场景 |
|---|---|
| `PRECONDITION_FAILED` | 没有挂载 `camera_rgb` 插件 |
| `INVALID_CAMERA` | `camera` 不是五个已知源之一 |
| `CAPTURE_FAILED` | 相机未运行、没有帧、帧过期或文件写入失败 |

失败时不保留半成品文件。

## 不包含

录像、音频、上传、多路同时录制、相机控制/切换、机器人运动。这些需要单独评审；当前版本保持只读语义，只新增本地文件写入。

## 验证

`tests/test_helios_vision_capture.py` 用假帧覆盖工具契约、默认/指定相机、无相机、未运行、过期帧、文件内容、路径唯一性、`info` 和 `DriverBundle` 分发；并验证 `CameraCapture` 保留最新一帧、停止后清空。真机 bot 镜像和画布验收仍需按 README 的正式流程完成。
