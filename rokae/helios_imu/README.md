# ROKAE Helios-2.1 Camera IMU

`imu` 是一张只读 Sensor 卡。它从头部和胸部 Gemini 335Lg 各采集一组加速度与角速度，通过 `/rokae_helios/state/imu` 发布同一条 `data/json` 流。每颗 IMU 使用 50 Hz 采集模式，合并后的 JSON 约 10 Hz。两颗相机各自采样和计时。

| 字段 | 含义 |
| --- | --- |
| `head_accel_*_m_s2`、`chest_accel_*_m_s2` | 对应相机坐标系下的三轴加速度 |
| `head_gyro_*_rad_s`、`chest_gyro_*_rad_s` | 对应相机坐标系下的三轴角速度 |
| `head_orientation_*`、`chest_orientation_*` | 估算姿态四元数，顺序为 XYZW |
| `head_*`、`chest_*` 的 `state`、`frame_id`、`device_stamp_us`、`frame_count`、`age_ms`、`error` | 各路采集状态、坐标系、设备时间、帧计数、样本年龄和错误 |

姿态从传感器坐标系旋转到重力对齐的局部坐标系。滤波器按设备时间积分陀螺仪读数，并用加速度计修正横滚和俯仰。偏航以各自初始化时的航向为零点，可能随时间漂移。初始化前四元数为空。一路停流或过期时，该路的测量值清空，另一路继续更新。无前缀的原有字段仍对应胸部，方便已有消费者读取。

## 部署

驱动使用 ROS 2 Domain 42 和 Core 的 Fast DDS 配置，在 `127.0.0.1:15756` 提供 MCP。部署前在机器人的 `/opt/phanthy-motus/.env` 填写下列参数。设备节点须与两颗相机的序列号核对，示例中的路径和序列号需要换成实机值。

```dotenv
HELIOS_ORBBEC_SDK_HOST_DIR=/path/to/OrbbecSDK-2.9.3
HELIOS_ORBBEC_HEAD_IMU_SERIAL=<head-camera-serial>
HELIOS_ORBBEC_IMU_SERIAL=<chest-camera-serial>
HELIOS_ORBBEC_HEAD_IMU_COLOR_DEV=/dev/video12
HELIOS_ORBBEC_HEAD_IMU_DEPTH_DEV=/dev/video14
HELIOS_ORBBEC_HEAD_IMU_SUBDEV=/dev/v4l-subdev27
HELIOS_ORBBEC_CHEST_IMU_COLOR_DEV=/dev/video4
HELIOS_ORBBEC_CHEST_IMU_DEPTH_DEV=/dev/video6
HELIOS_ORBBEC_CHEST_IMU_SUBDEV=/dev/v4l-subdev23
```

1. 用 `./build.sh rokae/helios_imu` 构建，或使用该 PR 对应的验收镜像。[主服务配置](deploy/service.yml)包含 SDK 挂载和设备映射，控制台部署直接读取与主 Compose 同目录的 `.env`。用 PR Bot 的 Try it 脚本时，先在当前 Shell 执行 `export COMPOSE_ENV_FILES=/opt/phanthy-motus/.env`，让脚本生成的独立 Compose 项目读取相同参数。
2. 如果 Core 使用 bridge 网络，在主服务之后合并 [Core 网络覆盖配置](deploy/compose.core-network.yml)，并设置 `HELIOS_CORE_CONTAINER`。先用 `docker compose config` 检查合并结果，再启动服务。
3. 可用 `HELIOS_ORBBEC_HEAD_IMU_FRAME_ID` 和 `HELIOS_ORBBEC_IMU_FRAME_ID` 指定坐标系。`/rokae_helios/state/imu` 只应由一个驱动发布。
4. 在画布添加 `imu`，打开「查看数据流」。核对 `head_state` 与 `chest_state` 都为 `online`，两路计数和设备时间戳持续增长。

## 验证

`python -m pytest -q tests/test_helios_dual_imu.py`

`python scripts/check_service_yml.py rokae/helios_imu`
