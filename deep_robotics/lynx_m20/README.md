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

## loco_servo 卡（连续底盘速度输入）

独立 actuator 卡 `loco_servo`，给导航策略 / VLA 用的 `motus.control/1` twist 流；普通走动仍用 `motion` 卡。

- **输入**：`topic_in: control/velocity`，话题由 `start` 的 `input_topic` 指定，约定 `motus.control/1` twist 六维 `[vx, vy, vz, wx, wy, wz]`。descriptor 在 `info().control_interface` 声明。
- **速度空间**：M20 原生 Cmd=21 是归一化轴（X/Y/Yaw ∈ [-1,1]），供应商未提供实测 m/s 标定，因此 descriptor 用 `normalised` 单位、vz/wx/wy 锁零，**不虚构 SI 速度**。加速度步长是保守估计，需真机标定。
- **安全**：`dry_run` 默认 `true`（只检查计数、不驱动底盘）；切实时必须 `config {"dry_run": false, "confirm": true}` 显式确认。静默 0.5 s（`velocity_command_timeout`）由共享 `ControlSink` 看门狗触发 `_hold`，连续多次静默升级为 abort。
- **实时控制还有一道硬件闸门**：`confirm=true` 只是调用方的自我声明，不是机器人的姿态。`start` 走实时模式、运行中 `config` 从空跑切实时、**以及每一帧真正下发的指令**，都要先看 `/MOTION_INFO` 的运动状态：只有 `stand`(1) 与 `rl_control`(17) 放行；趴下(4)、急停(2)、`idle`(0)、**读不到状态**、`basic_server.enabled=false` 一律拒绝（`MOTION_NOT_PERMITTED` / `MOTION_STATE_UNKNOWN` / `NATIVE_DISABLED`），切实时被拒时保持空跑。说不出机器人现在什么姿势，就不给它开 Cmd=21。
- 闸门按帧检查而不是只在启动时检查，是因为 `start` 时站着不代表之后还站着：机器人中途趴下或被急停时，上游策略仍在按 20 Hz 发报文，只在启动时检查的话这些指令会继续写进已经在跑的流。现在 `_apply()` 每帧先过闸门，被拒时把已有流停掉、计数 `refused`、并播 `loco_servo_gate_refused` 事件（带 `code`），不会静默继续驱动。
- **恢复会报事件**：暂停/看门狗停流之后，第一帧让底盘重新动起来时发一条 `loco_servo_motion_resumed`（只发状态转移那一次，不是每帧），避免「被停住的底盘悄悄又动了」。
- **看门狗有自己的时钟**：`ControlSink.tick()` 由挂在 core 节点上的定时器驱动（周期 = 看门狗/2，250 ms），**不依赖新报文**。报文一停就没有回调，若只靠 `_on_message` 调 `tick()`，看门狗永远不触发——速度会一直保持下去。定时器创建失败时 `start` 直接拒绝，不上线一个「报文停了还在走」的底盘卡。
- **停止走 Cmd=21 流，不是裸帧**：接受的指令经 `M20Nodes.open_servo_stream()` 写进既有 20 Hz 原生流（同一路流内更新目标值，不重启流），停止由 `M20Nodes.close_servo_stream()` → `stop_velocity()` 用**同一路 Cmd=21 发三帧零**。直接发裸帧会绕过 `native_velocity_command` 的跟踪，回落成 Cmd=25，零帧停不住 Cmd=21。
- **仲裁**：`x-resource: ["base"]`。motion / navigation 在飞行中拒绝 `start`，**`resume` 同样要过这一关**——暂停期间别人可能已经把底盘拿走了，这时候恢复就等于把它的指令顶掉，所以返回 `CHASSIS_BUSY` 并保持暂停态（`pause` 不受限，它只会让底盘更安全）。反向由 `M20MotionPlugin` 与 `M20ProNavigationPlugin` 在执行显式指令前调用 `pause_for_explicit_command` 先停流——显式指令优先于运行中的策略流。
- **抢占与激活都是原子的**：`M20Nodes.chassis_lock` 是一把共享可重入锁，`loco_servo` 的「检查占用 → 置 running」和 motion/navigation 的「检查 → 停流 → 下发」都在它里面完成。没有这把锁，motion 可能在 servo 检查完、还没置 running 的那一瞬间启动，随后被 servo 的下一帧覆盖。拿锁顺序固定 `chassis_lock → 插件自己的锁`，两边一致，不会绕成环。
- **导航租约**：导航是 1003/2101 的一次性请求、协议里没有可靠的完成回执，所以用租约表示占用：`goal`/`localize` 在设备**接受**后才记租约，`cancel` 在**取消真的被接受后**才释放，`navigation status` 在已有租约时续租，租约默认 600 s 后自动过期（`navigation_lease_seconds`），避免把底盘永久锁死。两个方向都不能只看「请求发出去了」：设备回一条非零错误时导航并没有跑，白锁 600 秒；取消被拒或超时时导航可能还在跑，这时松手会让 servo 立刻抢到底盘。回执是否算「接受」由 `basic_server.response_accepted()` 判定（识别 `Error`/`ErrorCode`/`ErrCode`/`Code`/`Result`/`Ret` 的零值约定，一个都没有时按接受处理——原生协议没有统一错误字段，不能凭空把正常回执判成失败）。
- **未测量的两个时间常数**：`max_obs_age_ms = 1000` 是上游时间戳的年龄上限（比 500 ms 看门狗宽，容纳半秒抖动），`max_delta_per_step` 是保守加速度步长。两者都**不是实测值**，启用实时控制前必须用真机延迟与加速度实测收紧。
- `start` 返 `{"state": "ready", "input": ..., "dry_run": ...}`；`stop` 返 `{"state": "idle"}` 并释放订阅与定时器；`pause`/`resume` 保留订阅只停流；`info` 用标准 `topic_in: [{"topic": ..., "format": "control/velocity"}]` 报输入话题（画布按这个接输入，私有字段名它认不出来；空闲时可带 `input_topic` 询问），并额外报 `watchdog_timer`（定时器是否在位）、`arbitration`（当前占用底盘的是 motion / navigation / null）与 `motion_state`（闸门依据的姿态名字）。
- 注册守卫：`config.yaml` 的 `plugins.loco_servo.enabled`。

## 型号边界

默认 `model_variant: standard`。供应商文档明确建图、定位和内置导航仅 M20 Pro 支持，因此标准版不会注册导航工具。建图由 Pro 机载 `drmap` 命令管理，不通过本 Driver 远程执行高权限 shell。

供应商文档未提供舞蹈、自定义特技或关节位置控制接口，本 Driver 不虚构这些能力。

## 验证状态

机器人目前还没到位。协议编解码、能力契约、配置和 Python 语法已在开发机验证；Fast DDS 发现、真实状态机、速度方向、选配件存在性、充电及 Pro 导航仍需真机验真。首次联调前请确认系统版本为 V1.1.8、外接主机接入 `10.21.31.x` 或 `10.21.33.x` 网段，并确保没有与 `planner` 或 `charge_manager` 并发发布 `/NAV_CMD`。
