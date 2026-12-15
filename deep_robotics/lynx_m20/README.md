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

## 已实现接口

- `basic_server` 原生协议：TCP `10.21.31.103:30001` 可靠指令与 1 Hz 心跳，UDP `10.21.31.103:30000` 高频运动指令；包含官方 16 字节帧头、JSON ASDU、响应关联与状态上报缓存。
- ROS 2 / Fast DDS：`/MOTION_STATE`、`/GAIT`、`/NAV_CMD`、`/MOTION_INFO`、`/IMU`、前后雷达、硬急停、选配充电和 GNSS。
- 运动：起立、趴下、软急停、4 种官方步态、归一化轴控制、导航速度与停止。`axis`/`velocity` 支持 `duration`：留空默认 1 秒，大于 0 时持续刷新并到期自动归零，明确设为 0 时持续到独立 `stop`；底层 0.5 秒失联看门狗保持生效。ROS 2 起立会按文档等待反馈后执行 `state=1 → state=17`。
- 运动事件：新增只读 `motion_events` Sensor，发布动作请求/接受、真实运动状态与步态变化、运动开始/更新/停止、定时结束和命令失败；请求接受与真实反馈确认分开记录。
- 选配自主充电：开始、退出和异常强制复位。
- 设备与状态：前后灯、常规/导航/辅助模式、休眠与自动休眠、16 关节反馈、双电池、温度和错误列表。
- 双路相机：返回官方 H.265 RTSP 地址 `video1`/`video2`；文档明确相机不发布 ROS 2/DDS 话题。
- M20 Pro：将 `model_variant` 改为 `pro` 后，额外开放里程计、定位初始化、单点导航、取消和状态查询。

## 静置时核对关节、运动反馈和 IMU

录制数据前，先确认采样是否连续、关节槽位是否完整、惯导能否提供需要的估计。标准版和 Pro 都可以在本驱动 `config.yaml` 顶层设置 `telemetry_checks: true`，重启驱动后生效。默认关闭，原有源卡和机器人域订阅不变。只需启动现场要用的处理卡。

1. 在画布上添加同一驱动的源卡和处理卡。把表中左列的 **原始 data/json** 输出分别接到需要的处理卡。每张处理卡只接一条线，不能串联。例如 `joints → joint_field_coverage` 和 `joints → joint_torque_rank` 共用同一个源。
2. 启动画布，先在 Monitor 确认源上有新帧，再看处理卡输出。对照同期的原始帧，先检查字段和时间，再看窗口值。卡片不发送动作指令。
3. 使用 MCP 时，先用源的 `info` 获取实际输出话题，对处理卡调用 `start` 并将该话题作为 `input_topic`。每个工具只支持一个实例，输出到源话题同级的同名话题，消息包含 `card`、`source_card` 和 `result`。调用 `read` 也可取最近一次结果。
4. 停止一张处理卡后，核对它的 `info` 为 `idle`、计数不再增长，同源其余处理卡仍更新。停止同源最后一张处理卡后移除处理端订阅，原有源卡继续转发。重启从新样本建立基线。

| 原始源 | 处理卡 | 如何对照结果 |
| --- | --- | --- |
| joints | `joint_field_coverage` | 逐项查看 16 槽的缺失或无效字段和重复 ID。字段齐全时 `complete` 为真，ID 冲突另看 `duplicates`。 |
| joints | `joint_thermal_offsets` | 每槽驱动读数减电机读数，以及电机读数相对 16 槽中位数的有符号偏差。 |
| joints | `joint_torque_rank` | 按扭矩绝对值取前三槽，保留符号，并列取槽号小者。 |
| joints | `joint_travel_window` | 各槽最近至多 16 帧位置极差和相对本段首帧的位置变化。首帧无比较值。 |
| joints | `joint_status_bit_census` | 从最低位起数每一位有多少槽置位，对比相邻帧的异或掩码和变化槽号。 |
| motion_info | `motion_height_baseline` | 当前高度读数减连续段的首个值。例如 0.25 到 0.5 得 0.25。 |
| motion_info | `motion_state_dwell` | 按源时间计算当前和上一段状态的持续秒数。步态改变不重置状态计时，最近 16 帧的状态与步态组合另行计数。 |
| motion_info | `motion_counter_audit` | 比较相邻 uint64 帧号。8 到 11 之间缺两个编号，不能据此认定丢包。帧号用十进制字符串，超过 JS 精确整数范围的间隔也用字符串。 |
| imu | `imu_estimate_coverage` | 查看三组估计的可用性及四元数模长。协方差首项 −1 表示无估计，全零表示协方差未知。模长超出 [0.99, 1.01] 标为无效。 |
| imu | `imu_force_direction` | 传感器系加速度合量（m/s²）和方向余弦。含重力，零向量无方向。 |
| imu | `imu_stamp_jitter` | 最近至多 16 个源时间间隔的总体标准差（ms）。至少两个间隔才给出数值。 |
| imu | `imu_gyro_noise_budget` | 最近至多 16 帧去均值后的合成角速度 RMS（rad/s）及相邻角速度差商（rad/s²）。包含实际运动。 |
| imu | `imu_pose_increment` | 相邻姿态最短转角（度）和四元数半球切换标记。单位四元数整体变号时转角为零。 |

**读数边界**

- 关节按固定 SDK 的 `data.joints_data` 数组下标 0–15 核对，保留原始数值。重复 ID 不代表相同部件，状态位和温差不直接判作故障。使用主线嵌套消息，扁平化报文或骨架输出不适用。
- 跨帧指标使用 `header.stamp`。零戳标为 `untimed`，不作跨帧推断。时间不递增、间隔超过 500 ms、IMU 坐标帧名变化或关节 ID 排列变化时，对应窗口重建。帧号按无符号模差判定，差值达到半周期时按倒退或重置处理。
- `info` 和 `read` 的 `data_status` 表示处理卡自身的接收情况。首帧前为 `waiting_for_data`，距上次成功处理超过 5 秒为 `stale`。本地单调时钟无法判断源数据的绝对年龄。只有 `fresh` 时 `read` 返回结果，空值表示尚无读数。无效样本或发布失败令该卡报错并清空窗口，后续有效样本可恢复。Monitor 可能保留上一帧，请同时检查 `sample_count` 是否增长。

## 型号边界

默认 `model_variant: standard`。供应商文档明确建图、定位和内置导航仅 M20 Pro 支持，因此标准版不会注册导航工具。建图由 Pro 机载 `drmap` 命令管理，不通过本 Driver 远程执行高权限 shell。

供应商文档未提供舞蹈、自定义特技或关节位置控制接口，本 Driver 不虚构这些能力。

## 验证状态

机器人目前还没到位。协议编解码、能力契约、配置和 Python 语法已在开发机验证；Fast DDS 发现、真实状态机、速度方向、选配件存在性、充电及 Pro 导航仍需真机验真。首次联调前请确认系统版本为 V1.1.8、外接主机接入 `10.21.31.x` 或 `10.21.33.x` 网段，并确保没有与 `planner` 或 `charge_manager` 并发发布 `/NAV_CMD`。
