# 云深处山猫 M20 Driver

本 Driver 依据供应商《山猫 M20 开发指南》（适用系统版本 V1.1.8）实现。

## 固定版本构建依赖

镜像构建不会在容器内访问 GitHub，也不会执行 `git clone`。仓库已包含固定版本的官方 `deep-robotics-msg` ZIP，无需手动下载：

- 提交版本：`a0d1a29eec5c4db5a9107595bb51e3be8122b86c`
- 文件名：`deep-robotics-msg-a0d1a29eec5c4db5a9107595bb51e3be8122b86c.zip`
- 放置位置：`deep_robotics/lynx_m20/deep-robotics-msg-a0d1a29eec5c4db5a9107595bb51e3be8122b86c.zip`
- 上游来源：`https://github.com/DeepRoboticsLab/deep-robotics-msg/archive/a0d1a29eec5c4db5a9107595bb51e3be8122b86c.zip`
- SHA256：`1d268a76e80af8ea5aa3dc28de0c236de87bce55a5d397fdad1e23515f02a537`

示例：

```bash
shasum -a 256 deep_robotics/lynx_m20/deep-robotics-msg-a0d1a29eec5c4db5a9107595bb51e3be8122b86c.zip
bash build.sh --mirror tuna deep_robotics/lynx_m20
```

Dockerfile 会在解压和编译前再次校验 SHA256。归档内保留上游 `LICENSE`，更新依赖时必须同时更新提交版本、文件名和 SHA256。

## 可选 IMU 基础读数

标准版和 Pro 均可使用。将实际加载的 `config.yaml` 顶层 `imu_readouts` 设为布尔值 `true`，重启驱动并刷新工具列表。默认关闭，原有 `imu` 源和原始消息结构不变。源卡使用 `topics.imu`（默认 `/IMU`），仍需与设备发布端的 QoS 匹配。

在画布把本驱动的 `imu` 输出分别接到所需的处理卡，四张并联，任选其一即可。每张接收一路 `data/json`。启动画布后，先核对源消息，再对照各卡输出的 `result`。以下数值为合成输入示例。

| 处理卡 | 观察值 | 验证方法 |
| --- | --- | --- |
| `imu_stamp_cadence` | 相邻源时间间隔与频率 | 同一坐标帧相隔 20 ms 应见 `interval_ms=20`、`source_rate_hz=50`。首帧、时间重复或倒退时频率为空。 |
| `imu_rotation_rate` | 三轴角速度合量 | 输入 (0.3, 0.4, 0) rad/s 应见 `magnitude_rad_s=0.5` 和约 28.65 °/s。合量不含旋转方向。 |
| `imu_accel_variation` | 最近最多 16 帧的三轴加速度去均值合成 RMS | 其余轴不变，X 在 ±1 m/s² 间交替，满窗后 `rms_m_s2=1`。首帧读数为空。换帧、时间不递增或间隔超过 0.5 s 时重新积累。 |
| `imu_tilt` | 传感器 Z 轴与参考 Z 轴夹角 | 单位姿态的 `tilt_deg=0`，绕 X 旋转 90° 后为 90°。安装方向未确认时不能推断车体倾角。 |

手动调用时从 `imu.info` 的 `topic_out[0].topic` 取得 Core 域话题，作为处理卡的 `start` 参数 `input_topic`，例如 `/host/lynx_m20/imu`。输出为同一目录下的卡名。处理卡 `info` 报告状态与计数，`read` 仅在最近 5 秒内成功处理且无后续错误时返回有效结果。此新鲜度按本机接收处理时间判断，采样频率按源时间计算，均不代表传输时延。

时序卡需要非空 `frame_id` 和有效非零源时间。相应估计的协方差首项为负、读数非有限或姿态四元数模长超出 0.99–1.01 时，依赖该读数的卡跳过本帧并记录错误。有效帧到来后恢复。逐张停止时确认对应输出停止，已有源仍可向其他卡发流。停止后重新启动会清空窗口并重新计数。

## 已实现接口

- `basic_server` 原生协议：TCP `10.21.31.103:30001` 可靠指令与 1 Hz 心跳，UDP `10.21.31.103:30000` 高频运动指令；包含官方 16 字节帧头、JSON ASDU、响应关联与状态上报缓存。
- ROS 2 / Fast DDS：`/MOTION_STATE`、`/GAIT`、`/NAV_CMD`、`/MOTION_INFO`、`/IMU`、前后雷达、硬急停、选配充电和 GNSS。
- 运动：起立、趴下、软急停、4 种官方步态、归一化轴控制、导航速度与停止。`axis`/`velocity` 支持 `duration`：留空默认 1 秒，大于 0 时持续刷新并到期自动归零，明确设为 0 时持续到独立 `stop`；底层 0.5 秒失联看门狗保持生效。ROS 2 起立会按文档等待反馈后执行 `state=1 → state=17`。
- 运动事件：新增只读 `motion_events` Sensor，发布动作请求/接受、真实运动状态与步态变化、运动开始/更新/停止、定时结束和命令失败；请求接受与真实反馈确认分开记录。
- 选配自主充电：开始、退出和异常强制复位。
- 设备与状态：前后灯、常规/导航/辅助模式、休眠与自动休眠、16 关节反馈、双电池、温度和错误列表。
- 双路相机：返回官方 H.265 RTSP 地址 `video1`/`video2`；文档明确相机不发布 ROS 2/DDS 话题。
- M20 Pro：将 `model_variant` 改为 `pro` 后，额外开放里程计、定位初始化、单点导航、取消和状态查询。

## 型号边界

默认 `model_variant: standard`。供应商文档明确建图、定位和内置导航仅 M20 Pro 支持，因此标准版不会注册导航工具。建图由 Pro 机载 `drmap` 命令管理，不通过本 Driver 远程执行高权限 shell。

供应商文档未提供舞蹈、自定义特技或关节位置控制接口，本 Driver 不虚构这些能力。

## 验证状态

机器人目前还没到位。协议编解码、能力契约、配置和 Python 语法已在开发机验证；Fast DDS 发现、真实状态机、速度方向、选配件存在性、充电及 Pro 导航仍需真机验真。首次联调前请确认系统版本为 V1.1.8、外接主机接入 `10.21.31.x` 或 `10.21.33.x` 网段，并确保没有与 `planner` 或 `charge_manager` 并发发布 `/NAV_CMD`。
