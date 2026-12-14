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

## battery 卡（原生电池状态）

独立 sensor 卡 `battery`，轮询 `native_device_status`（Type 1002 Cmd 5）的双电池字段，不控制机器人。

- 字段：双电池 SOC / 电压 / 电流 / 温度 / SOH / 循环，包电压校验、瞬时放电功率、180 秒时间加权平均功率、累计放电能量、剩余续航估算。
- SOH **只认消息里显式的字段**（`SOH`/`soh`/`health`），缺了就是 null。`remaining_capacity / nominal_capacity` 算出来的是 SOC（还剩百分之几）而不是 SOH（衰减到标称容量的百分之几），拿它兜底等于把正常放电的电池报成健康度八成；这两个字段只在没给 SOC 时用来推 SOC。
- `start` 启动 1 Hz 原生轮询（`generation` 防 stop→start 双线程发布）；`stop` 停轮询；`dispatch("battery")` 立即读一次。
- 能量积分步长跟着 `poll_interval_s` 走（`BatteryPower(max_gap_s=周期 × 2)`），不是写死的小常量：轮询周期可在 0.2–5 s 之间配，用固定步长卡 1 Hz 的相邻样本会把每一拍都判成断流，累计能量、平均功率、续航就永远是空的。超过两倍周期的间隔才算真断流，那一段不参与积分。
- 一次 `1002/5` 最长 1.5 s，`stop` 只等 1 s：读到一半被 `stop` 或下一次 `start` 顶掉时，这一拍既不写回快照也不发布，避免「已经报 idle 还在发样本」。
- 单位按官方 `BatteryDataValue.msg`（10 mV / 10 mA / 10 mAh）换算；放电电流为负。1002/5 的 Items 键名在供应商文档与现有代码中均未记录，用候选键名表解析并在 payload 输出 `unmapped_fields`，真机按实际返回补候选键即可，不改插件层。
- M20 额定 Wh 未提供，**不编造**：只有 config.yaml 显式配置 `capacity_wh` 且窗口满 180 秒才输出 `remaining_runtime_minutes`，否则为 null。包电压上下限可选配置。
- 读失败或字段未映射：派生值为 null、`fresh=false`、`ready=false`，保留已累计放电能量，`error` 给出截断原因；原生 `request` 抛错会记到 `native.last_error`。
- 注册守卫：`config.yaml` 的 `plugins.battery.enabled`，`driver.yaml` 声明 `battery`，`Dockerfile` 单独 `COPY battery_spec.py`。

## 型号边界

默认 `model_variant: standard`。供应商文档明确建图、定位和内置导航仅 M20 Pro 支持，因此标准版不会注册导航工具。建图由 Pro 机载 `drmap` 命令管理，不通过本 Driver 远程执行高权限 shell。

供应商文档未提供舞蹈、自定义特技或关节位置控制接口，本 Driver 不虚构这些能力。

## 验证状态

机器人目前还没到位。协议编解码、能力契约、配置和 Python 语法已在开发机验证；Fast DDS 发现、真实状态机、速度方向、选配件存在性、充电及 Pro 导航仍需真机验真。首次联调前请确认系统版本为 V1.1.8、外接主机接入 `10.21.31.x` 或 `10.21.33.x` 网段，并确保没有与 `planner` 或 `charge_manager` 并发发布 `/NAV_CMD`。
