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

## 型号边界

默认 `model_variant: standard`。供应商文档明确建图、定位和内置导航仅 M20 Pro 支持，因此标准版不会注册导航工具。建图由 Pro 机载 `drmap` 命令管理，不通过本 Driver 远程执行高权限 shell。

供应商文档未提供舞蹈、自定义特技或关节位置控制接口，本 Driver 不虚构这些能力。

## 标准部署与共享运行时

- 使用公司 Dashboard / PR 镜像部署流程；镜像内的 `/deploy/service.yml` 是正式部署契约。使用 host 网络、只读 fleet DDS profile、固定 Driver ID 与有界日志。
- 本体 ROS Domain 0 由内核到 basic_server 的路由选择机器人侧 IPv4 地址（已知 10.21.31.0/24 或 10.21.33.0/24），不允许回退到全网卡。独立 spawn 进程负责 Core Domain 42，仅绑定 127.0.0.1；父进程不创建 Core DDS context。缺失/非法 profile 或路由时启动失败，避免不隔离的 DDS。共享进程异常退出时 Driver 进入原有停止/容器重启流程。
- 现场 M20 Pro 在公司 Compose 项目的持久部署环境中明确设置 `M20_MODEL_VARIANT=pro`，启动时环境变量优先于镜像配置；未设置时保持 standard 兼容。禁止用 Standard 镜像默认值替代现场 Pro 确认。不要直接修改运行容器的配置。Core 侧部署配置应核对实际生效值。
- 各 Card 在组装阶段通过共享 `nodes.core.create_publisher` 注册 Topic，Bridge 启动前完成注册。连续数据采用有界最新值队列，运动事件保留已入队顺序，队满拒绝新事件并记录丢弃；不是可靠持久化事件总线。后续音频输入/控制订阅需独立验证其队列和生命周期，不能直接假定与输出等价。
- 保留原有 Card、Topic 格式、原厂协议与控制路径。选配气体/云台授权及 Secret 由对应适配层声明，不纳入通用 Runtime。
- Card 生命周期与业务动作分离：`info`/`start`/`stop` 分别按公司契约返回 `ready`、`ready`（流式可为 `running`）、`idle`；不得把通用启停映射为充电、导航或休眠命令。实际充电使用 `start_charging`/`stop_charging`（原 `start`/`stop` 名称保留给生命周期），实际运动停止使用 `stopmotion`，运动 Card 的生命周期停止仍执行安全停止。共享状态/运动事件发布器由 bundle 管理，Canvas 停止不会关闭其他 Card 的共享资源；该响应不证明硬件已停止发布。独立采样、录音或控制资源必须按各自 Card 契约验证停止及释放。
- 新增或迁移 Card 必须通过生命周期/业务命令分离、共享资源所有权、显式业务动作与错误参数回归测试。注册和生命周期通过不代表真实硬件功能验收通过。
- 回滚：使用公司部署入口恢复之前核验的镜像与持久配置；同一设备只运行一个完整 Driver。公共契约检查：`python scripts/check_service_yml.py deep_robotics/lynx_m20`，回归：`python -m unittest discover -s tests -p 'test_lynx_m20*.py'`。

## 验证状态

协议编解码、能力契约、配置和 Python 语法可在开发机验证；本次公共运行时的精确镜像尚待正式真机回归，Fast DDS 发现、真实状态机、速度方向、选配件存在性、充电及 Pro 导航仍需真机验真。首次联调前请确认系统版本为 V1.1.8、外接主机接入 `10.21.31.x` 或 `10.21.33.x` 网段，并确保没有与 `planner` 或 `charge_manager` 并发发布 `/NAV_CMD`。

## Battery

The read-only `battery` sensor uses `/BATTERY_DATA` (`drdds/msg/BatteryData`)
in the robot domain and publishes JSON on `/{namespace}/state/battery` in the
Core domain. Use `query` for the latest sample and `info` for source and stream
status. Canvas `start` and `stop` control publication. Set
`battery.enabled: false` to omit the card.

The card reports SOC and confirmed units per slot (V, A, Ah). Empty slots
report null SOC. The source timestamp is populated when the vendor sets it.
Receipt time and freshness use the local wall and monotonic clocks,
respectively. After three seconds without a frame, the card reports stale
and clears measurements until a new frame arrives. The stream follows
the BMS cadence (about 1 Hz). Aggregate SOC and temperature unit are unknown.
The monitor and topic contract are based on PR #799.

## host_health

`host_health` is enabled by default, including with older configurations. Set
`host_health.enabled: false` to disable it. Use `query` for raw CPU, memory, root
filesystem, thermal zones and fan PWM visible to the Driver. `start` publishes
flat `data/json` samples at 1 Hz by default, `info` provides raw detail, and
`stop` ends sampling. CPU usage needs two counter samples. Memory and disk
capacities in the stream use GiB, and thermal zones report °C. Missing values
are null. `pwm_raw` is the read-only 0–255 value from the single verified
`pwmfan` device. Fan RPM and remote AOS/NOS metrics are unavailable.

## HIKMICRO optical and thermal video


The optional Pro cards use separate physical inputs. `inspection_camera`
previews RTSP 102 (704×576) and snapshots ISAPI 101 (2688×1520).
`thermal_camera` previews RTSP 202 (640×512) and snapshots ISAPI 201
(1920×1080). RTSP 101 and 201 are the corresponding main streams. Leave
the device PIP mode set to its existing `normal` mode for independent views.

Enable each card explicitly in the approved Pro configuration and mount its
existing HIKMICRO credential JSON and TLS certificate read-only. The
two previews publish `image/jpeg` on distinct Card topics. Use `start`,
`info` and `stop` on each Card, then open the corresponding Canvas topic.
`snapshot` publishes an on-demand full-resolution image on that Card's
`/snapshot` topic, even while preview is stopped. The thermal image shows
the device palette and overlays. For numeric temperature data use the
separate thermometry interface.

`preview_width` and `preview_height` bound the output without cropping or
upscaling. `target_fps` caps preview rate without generating repeated frames.
`jpeg_fallback` is disabled by default. When enabled, a failing RTSP stream
can temporarily publish low-rate ISAPI JPEGs; `info` then reports
`source=jpeg_fallback` and `degraded=true`. Each Card reconnects and releases
its own decoder. It uses the existing credential Secret for Digest RTSP and
the verified certificate for HTTPS snapshot requests. The decoder's
credential input stays on its private stdin and is absent from process args.

## PTZ status

Optional read-only ptz_state uses the shared QueryCard at 1 Hz, channel 1. start/stop own only this sampling thread; no hardware control is sent. info is passive while idle, query requests a live sample. Raw azimuth/elevation/absoluteZoom are retained; degree scales, zoom ratio and motion state remain unknown. A failed read clears the previous position.

## PTZ control (disabled by default)

ptz is a separate actuator and depends on the shared authenticated client and independent ptz_state. Registration does not grant motion permission. enabled, allow_control, exclusive_control_verified and installation_clearance_verified must all be true before any control; momentary_verified and absolute_stop_verified separately gate each command type. These physical verification flags remain false until supervised hardware acceptance.

Relative pulses require integer speeds within an explicitly verified limit (hard ceiling 20) and 100-1000 ms duration. AbsoluteEx targets must fit installation bounds and fresh device capabilities. Requests use a validated 0.1-1 s socket timeout and absolute feedback has a 2 s observation deadline. Socket timeouts do not guarantee a hard physical stop. Concurrent commands are rejected; stop wakes the active command and all submitted movement paths attempt a zero command in finally. A failed stop latches an error until explicit stopmotion is acknowledged. Lifecycle info/start/idle stop issue no hardware commands. Responses distinguish interruption, target feedback and stop acknowledgment; physical_confirmed always remains false.
