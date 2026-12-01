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

驱动使用 ROS 2 Domain 42 和 Core 的 Fast DDS 配置，在 `127.0.0.1:15756` 提供 MCP。使用下述机载 SDK 安装路径和接线的 Helios-2.1，可以直接运行 PR Bot 的 Try it 命令，也可以通过控制台部署。默认按 Orbbec SDK 枚举的 GMSL2 链路匹配相机，头部为 `gmsl2-0`，胸部为 `gmsl2-2`。更换同一链路上的相机后，驱动仍按安装位置匹配新设备。

| 项目 | 头部 | 胸部 |
| --- | --- | --- |
| GMSL2 链路 | `gmsl2-0` | `gmsl2-2` |
| V4L2 节点 | `/dev/video12`、`/dev/video14`、`/dev/v4l-subdev27` | `/dev/video4`、`/dev/video6`、`/dev/v4l-subdev23` |

机载 Orbbec SDK 2.9.3 默认从 `/home/admin/OrbbecViewer_v2.9.3_202607160623_b7e38ef_linux_arm64` 只读挂载。SDK 目录须包含 `libOrbbecSDK.so.2.9.3` 和 `OrbbecSDKConfig.xml`。SDK 目录、V4L2 节点编号或接线不同的设备，可以用 [主服务配置](deploy/service.yml) 中的环境变量覆盖对应默认值。需要按序列号绑定时，同时填写 `HELIOS_ORBBEC_HEAD_IMU_SERIAL` 和 `HELIOS_ORBBEC_IMU_SERIAL`。

控制台部署从主 Compose 同目录的 `.env` 读取覆盖值。使用 Try it 且需要覆盖时，通过 `sudo env COMPOSE_ENV_FILES=/absolute/path/to/helios-imu.env bash -s -- IMAGE` 显式传入配置文件。如果 Core 使用 bridge 网络，在主服务之后合并 [Core 网络覆盖配置](deploy/compose.core-network.yml)，并设置 `HELIOS_CORE_CONTAINER`。部署前可用 `docker compose config` 检查参数。

在画布添加 `imu`，打开「查看数据流」。核对 `head_state` 与 `chest_state` 都为 `online`，两路计数和设备时间戳持续增长。`/rokae_helios/state/imu` 应由一个驱动发布。

## 验证

`python -m pytest -q tests/test_helios_dual_imu.py`

`python scripts/check_service_yml.py rokae/helios_imu`
