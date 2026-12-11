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

## 统一运动状态 loco_state

- 单一只读 Sensor，以现有 /MOTION_INFO 订阅为唯一数据源，替代 motion_info、native_motion_status、native_basic_status 三个公开入口；不增加 ROS 订阅，不调用已实测返回 57347 的 1002/4、1002/6。
- Core 输出 /<namespace>/lynx_m20/loco_state（data/json）。顶层标量 motion_state、gait_state、vel_x、vel_y、vel_yaw、height；保留厂商原始数值与枚举，未标定的单位/枚举不擅自解释。源 frame_id、stamp sec/nanosec 与 received_at_ms 分开；零源时间戳不是拒收理由。
- info 和直接查询返回 topic_out、sample、data_status、age_ms、ready、complete；1 秒监测阈值基于单调接收时钟（非安全阈值）。无消息、全无效字段及陈旧分别标记；缺失/非有限字段为空。Canvas 流只在实际收到样本时发布，断流时最后一帧可能仍留在画布，查询以新鲜度为准。
- 复用同一底层反馈，start/stop 只描述消费入口，shared_sampling=true；不会停止运动控制、事件所依赖的共享订阅或机器人运动。内部原始 MotionInfo 缓存及有效样本事件保持。旧 motion_info 工具和 topic 连线需要迁移。
- 关节、IMU、里程计、运动事件、运动执行、连续速度控制不变。原生基础状态中的使用模式/休眠归 device，充电归 charging/charge_status（现暂停待确认充电桩）；本 PR 不实现未证实的字段，不改控制或其他人的 Card。native_device_status 不在范围。
- 参考公司同厂商驱动的 loco_state（PR #435/#470）和 V03 实测：源数据持续变化、源时间戳为零。此次新的投影及完整 Core/Canvas 链路仍待真机验收。

## 型号边界

默认 `model_variant: standard`。供应商文档明确建图、定位和内置导航仅 M20 Pro 支持，因此标准版不会注册导航工具。建图由 Pro 机载 `drmap` 命令管理，不通过本 Driver 远程执行高权限 shell。

供应商文档未提供舞蹈、自定义特技或关节位置控制接口，本 Driver 不虚构这些能力。

## 验证状态

机器人目前还没到位。协议编解码、能力契约、配置和 Python 语法已在开发机验证；Fast DDS 发现、真实状态机、速度方向、选配件存在性、充电及 Pro 导航仍需真机验真。首次联调前请确认系统版本为 V1.1.8、外接主机接入 `10.21.31.x` 或 `10.21.33.x` 网段，并确保没有与 `planner` 或 `charge_manager` 并发发布 `/NAV_CMD`。
