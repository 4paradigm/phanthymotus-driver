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

## imu 卡（姿态）

独立 sensor 卡 `imu`，把已有 ROS2 `/IMU`（`sensor_msgs/Imu`）的样本扁平成顶层标量，不控制机器人。

- payload：四元数 `quat_w/x/y/z`、角速度 `gyro_x/y/z`、线加速度 `acc_x/y/z`、时间戳 `stamp_sec` + `stamp_nanosec`、`frame_id`，全部顶层标量（`data/json`）。字段名就是 `stamp_sec` / `stamp_nanosec`，不是单个 `stamp` 对象——嵌套对象会被渲染器当成原始 JSON 文本显示。
- `usable`（bool）：这一帧是否**至少有一组**可信数据（四元数齐，或角速度与线加速度两组三轴都齐）。由 `imu_spec.imu_is_usable()` 计算后**直接下发**，消费端不必自己重算。注意 `usable=true` 不等于姿态可用——姿态只看 `quat_*` 是否为 null。
- 不可用声明：`sensor_msgs/Imu` 用 `orientation_covariance[0]`（以及 `angular_velocity_covariance`、`linear_acceleration_covariance`）为**负值**表示「这组没测」。厂商常常在标记不可用的同时仍然塞一个**单位四元数**，那种占位值会被置 null，不会当成真实姿态画出去。按符号判定而非只认 `-1`，与仓库 `agibot/A3` 的处理一致。
- 收不到 `/IMU` 或分量无效时对应字段为 null；**首帧之前也返回同一套字段（全 null、`usable=false`）**，让画布能区分「还没收到样本」和「字段不存在」，schema 不会在首帧前后跳变。
- 未知 action 返回 `null`（运行时据此报 Unknown tool），不会被当成一次成功读取。
- 该 tool 由独立 `M20ImuPlugin` 声明，不再由 `M20StatePlugin` 重复声明，避免同名 tool 冲突；ROS2 订阅与发布仍走原有共享节点。
- 注册守卫：`config.yaml` 的 `plugins.imu.enabled`，`Dockerfile` 单独 `COPY imu_spec.py`。

## 型号边界

默认 `model_variant: standard`。供应商文档明确建图、定位和内置导航仅 M20 Pro 支持，因此标准版不会注册导航工具。建图由 Pro 机载 `drmap` 命令管理，不通过本 Driver 远程执行高权限 shell。

供应商文档未提供舞蹈、自定义特技或关节位置控制接口，本 Driver 不虚构这些能力。

## 验证状态

机器人目前还没到位。协议编解码、能力契约、配置和 Python 语法已在开发机验证；Fast DDS 发现、真实状态机、速度方向、选配件存在性、充电及 Pro 导航仍需真机验真。首次联调前请确认系统版本为 V1.1.8、外接主机接入 `10.21.31.x` 或 `10.21.33.x` 网段，并确保没有与 `planner` 或 `charge_manager` 并发发布 `/NAV_CMD`。
