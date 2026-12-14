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

## 高层运动（loco）及共享事件

公开 Card 从 motion 迁移为 loco（旧画布实例需迁移，不重复注册）；原有运动动作和归一化输入包络、0 秒持续至显式停止契约保留。工作模式 normal/navigation/assist 从 device 原子迁移至 loco.mode，要求 confirm=true，仅通过已知原生命令 1101/5，回复不代表实测模式；device 暂保留灯光直到同事 led #724 合并，避免丢失能力。

姿态及步态通过同一 /MOTION_INFO 的接收序号、新鲜度与目标状态确认，使用公共 ACP CompletionGate/acp_notify 及 runtime response_sent 钩子。原生明确协议错误不视为受理；收到无法判定的回包只标记 reply_received。ROS 起立第二阶段仅在请求后的新鲜 state=1 且未取消时下发 state=17。ACP completed 只代表观察到请求目标状态，不证明物理动作无风险。模式、速度流和零帧发送没有可靠独立物理完成证据，分别返回请求回复或流状态，不伪造 ACP 完成。既有定时流、看门狗和重复零帧保持单一实现；停止失败时清除本地流，不重播旧非零指令。

motion_events 保留原 topic，统一请求 ID、事件顺序、首帧观测/变化、动作回执及速度流终止；start/stop 仅管理卡片消费状态，不停止共享事件采样。旧消费者可能依赖旧事件名/载荷，迁移待验收。

本 PR 只处理底盘共享锁与本地导航占用协调：导航请求发送前保留占用，明确取消回复后释放；不把超时当作实际停止，不改变原厂导航算法。外部遥控、实际导航停止、硬急停枚举仍未验证。#725 loco_servo/#770 loco_state 未合并，必须在集成时协调同一锁、pending_motion_transition 及新鲜度；#725 的 start/resume/逐帧闸门需检查 pending transition，不能以本 PR 单独测试代替联合验收。禁止把 Draft 直接部署为生产运动控制。

## 型号边界

默认 `model_variant: standard`。供应商文档明确建图、定位和内置导航仅 M20 Pro 支持，因此标准版不会注册导航工具。建图由 Pro 机载 `drmap` 命令管理，不通过本 Driver 远程执行高权限 shell。

供应商文档未提供舞蹈、自定义特技或关节位置控制接口，本 Driver 不虚构这些能力。

## 验证状态

机器人目前还没到位。协议编解码、能力契约、配置和 Python 语法已在开发机验证；Fast DDS 发现、真实状态机、速度方向、选配件存在性、充电及 Pro 导航仍需真机验真。首次联调前请确认系统版本为 V1.1.8、外接主机接入 `10.21.31.x` 或 `10.21.33.x` 网段，并确保没有与 `planner` 或 `charge_manager` 并发发布 `/NAV_CMD`。
