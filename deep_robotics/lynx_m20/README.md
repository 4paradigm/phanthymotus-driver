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

Standard 和 Pro 的雷达卡都以 `sensor/pointcloud` 发布，每帧最多 10,000 个点。聚合状态仅记录点数、帧信息和数据新鲜度。解码使用 `python3-numpy` 批量读取带步长的 XYZ，Pro 还会检查采集时间以拒绝合流帧。这样可以避免在两路 ROS 回调内逐点执行 Python 解码。Ubuntu 22.04 ARM64 的 NumPy 包约 4 MB，安装后约 22 MB。这是软件包本身的大小，镜像实际增量取决于基础镜像和已有依赖。[Ubuntu 软件包](https://packages.ubuntu.com/jammy-updates/python/python3-numpy)

## 双雷达和状态监控

M20 Pro 需要在 **GOS** 的雷达驱动配置 `/opt/robot/share/node_driver/config/config.yaml` 中启用 `send_separately: true`。确认 `rsdriver.service` 已加载该配置，前雷达 `lidar` 订阅 `/LIDAR/POINTS`，后雷达 `lidar_rear` 订阅 `/LIDAR/POINTS2`。合流时无法可靠区分两颗雷达，驱动不会把一路数据复制到两张卡上。

`state` 每秒推送一次。连续 3 秒没有有效新帧时雷达标记为 `stale`，源时钟回退后需观察到新时间戳继续递增才恢复。`/MOTION_INFO` 仅用于聚合状态和运动反馈，聚合摘要省略零载荷。非有限浮点值统一显示为 `null`。

若 `stream_status` 报告 `publish_error`，可查询 `state.publish_errors` 定位失败的话题。单路发布成功后自动清除该路错误。Core 发布进程异常退出时驱动停止并由 Compose 的 `restart: always` 重启。

## 已实现接口

Compose 部署的 Standard 和 Pro 都按到 `basic_server.host` 的 IPv4 路由选取机器人侧 DDS 源地址。多网卡部署也可在 `ros.robot_dds_address` 指定宿主机上已配置的机器人侧 IPv4 地址。Agent Core 使用单独挂载的回环配置。

Agent Core 收到注册后会立即探测 MCP，所以共享运行时先绑定 HTTP 端口再注册。退出时由同一处停止插件，回收 M20 的 DDS 发布进程，再关闭 ROS 上下文并等待执行器线程退出。

- `basic_server` 原生协议：TCP `10.21.31.103:30001` 可靠指令与 1 Hz 心跳，UDP `10.21.31.103:30000` 高频运动指令；包含官方 16 字节帧头、JSON ASDU、响应关联与状态上报缓存。
- ROS 2 / Fast DDS：`/MOTION_STATE`、`/GAIT`、`/NAV_CMD`、`/MOTION_INFO`、`/IMU`、前后雷达、硬急停、选配充电和 GNSS。
- 运动：起立、趴下、软急停、4 种官方步态、归一化轴控制、导航速度与停止。`axis`/`velocity` 支持 `duration`：留空默认 1 秒，大于 0 时持续刷新并到期自动归零，明确设为 0 时持续到独立 `stop`；底层 0.5 秒失联看门狗保持生效。ROS 2 起立会按文档等待反馈后执行 `state=1 → state=17`。
- 运动事件：新增只读 `motion_events` Sensor，发布动作请求/接受、真实运动状态与步态变化、运动开始/更新/停止、定时结束和命令失败；请求接受与真实反馈确认分开记录。
- 选配自主充电：开始、退出和异常强制复位。
- 照明灯：独立 `lights` Actuator 卡片（Standard / Pro 均注册），直接提供 `front` 和 `rear` 两个 `off`/`on` 开关参数（无额外 `action` 选择栏），下发原生 `basic_server` 命令 `1101/2`；详见下文 [Lights](#lights)。
- 休眠：独立 `hibernation` Actuator 卡片（Standard / Pro 均注册），支持进入休眠和唤醒。进入休眠前自动检查条件。详见下文 [休眠](#休眠)。
- 设备状态：16 关节反馈、双电池和温度。
- `imu` 将 `/IMU` 的姿态、角速度和线加速度等字段以 `data/json` 发布到 `/<ns>/lynx_m20/imu`。
- **Standard 和 Pro** 的 `joints` 在 `/<ns>/lynx_m20/state/joints` 输出 `sensor/skeleton`，画布通过 `model` 加载骨架。原始关节 JSON 请从聚合状态 `state.joints` 读取。
- 关节优先按名称匹配。仅当 `data_id` 完整覆盖 0–15 或 1–16 时按编号补全。仅对 16 个名称均为四空格、编号均为 0 的 SDK 占位帧按数组顺序映射。无法确认的角度输出 `null`。`stream_status.joints` 的 `age_s` 是原始关节数据接收时长，转换失败标记 `invalid`，发布失败标记 `publish_error`。
- 双路相机：返回官方 H.265 RTSP 地址 `video1`/`video2`；文档明确相机不发布 ROS 2/DDS 话题。
- M20 Pro：将 `model_variant` 改为 `pro` 后，额外开放里程计、定位初始化、单点导航、取消和状态查询。

## 型号边界

Compose 读取宿主机的 `/opt/phanthy-motus/.env`（安装脚本创建，与其它 Driver 共用，任何 Compose 版本均可）。在 Pro 主机的该文件中追加 `M20_MODEL_VARIANT_DEFAULT=pro`，以后即可原样使用 Bot 的部署命令。显式设置的 `M20_MODEL_VARIANT` 优先于主机默认值，两者均未设置时使用驱动配置中的 `standard`。供应商文档明确建图、定位和内置导航仅 M20 Pro 支持，因此标准版不会注册导航工具。建图由 Pro 机载 `drmap` 命令管理，不通过本 Driver 远程执行高权限 shell。

供应商文档未提供舞蹈、自定义特技或关节位置控制接口，本 Driver 不虚构这些能力。

## 标准部署与共享运行时

- 使用公司 Dashboard / PR 镜像部署流程；镜像内的 `/deploy/service.yml` 是正式部署契约。使用 host 网络、只读 fleet DDS profile、固定 Driver ID 与有界日志。
- 本体 ROS Domain 0 只启用 GOS 本机雷达使用的回环地址和经校验的机器人网卡地址（`10.21.31.0/24` 或 `10.21.33.0/24`）。父进程在创建 DDS 参与者前加载机器人配置，`ros.core_domain_id` 为 `null`。独立发布进程使用只读挂载的 `dds-local.xml` 接入 Core Domain 42。缺少该文件或机器人路由时启动失败。
- 现场 M20 Pro 可通过持久环境变量 `M20_MODEL_VARIANT=pro` 或上文的宿主机配置选择型号。切换镜像后核对生效的型号，不要直接修改运行容器。
- 各 Card 在组装阶段通过共享 `nodes.core.create_publisher` 注册 Topic，Bridge 启动前完成注册。连续数据采用有界最新值队列，运动事件保留已入队顺序，队满拒绝新事件并记录丢弃；不是可靠持久化事件总线。后续音频输入/控制订阅需独立验证其队列和生命周期，不能直接假定与输出等价。
- 保留原厂协议与控制路径。选配气体/云台授权及 Secret 由对应适配层声明，不纳入通用 Runtime。
- Card 生命周期与业务动作分离：`info`/`start`/`stop` 分别按公司契约返回 `ready`、`ready`（流式可为 `running`）、`idle`；不得把通用启停映射为充电、导航或休眠命令。实际充电使用 `start_charging`/`stop_charging`（原 `start`/`stop` 名称保留给生命周期），实际运动停止使用 `stopmotion`，运动 Card 的生命周期停止仍执行安全停止。共享状态/运动事件发布器由 bundle 管理，Canvas 停止不会关闭其他 Card 的共享资源；该响应不证明硬件已停止发布。独立采样、录音或控制资源必须按各自 Card 契约验证停止及释放。
- 新增或迁移 Card 必须通过生命周期/业务命令分离、共享资源所有权、显式业务动作与错误参数回归测试。注册和生命周期通过不代表真实硬件功能验收通过。
- 回滚：使用公司部署入口恢复之前核验的镜像与持久配置；同一设备只运行一个完整 Driver。公共契约检查：`python scripts/check_service_yml.py deep_robotics/lynx_m20`，回归：`python -m unittest discover -s tests -p 'test_lynx_m20*.py'`。

## 验证状态

音频默认关闭。合并前须由部署负责人核对当前提交与 ARM64 镜像摘要并签收[当前镜像验收](acceptance/hikvision-audio.md)。当前提交的实测数据以 PR 里与该提交对应的官方 ARM64 镜像、现场回执和恢复读数为准。[扬声器 #929](https://github.com/4paradigm/phanthymotus-driver/pull/929) 核对写入帧数、现场听感、末次 HTTP 应答、停止后缓冲和音量回读。临时硬件音量上限 70 为保守估值，不能据此推断设备最大值。

**此前版本的验收记录（2026-12-30）**  扬声器 `49ff6a4` 播放队列最长等待 97 ms，限值 800 ms。独立的 DDS 队列限值为 200 ms，需另查 `bridge_queue_dropped`。更换镜像须按[现场验收清单](acceptance/hikvision-audio.md)重新核验。

在 M20 Pro 上使用提交 `78cb6635` 的驱动，通过 Agent Core 监控 WebSocket 只读采样 10 秒，前后雷达各收到 101 帧，每帧 10,000 个有效点，状态收到 11 帧。统计可能包含连接时的缓存帧。该结果仅覆盖当时的传感器数据流，后续退出和故障恢复修改需单独验证。

已在静止的 M20 Pro 实机上只读订阅 `/JOINTS_DATA` 和 `/IMU`。采集到的关节数据已在开发机回放，验证每帧能转换为完整的 16 关节骨架数据。另用官方 [SDK 编码公式](https://github.com/DeepRoboticsLab/sdk_deploy/blob/aebe93a7db39ecfec01af40ba269b8456b733d94/src/M20_sdk_deploy/interface/robot/simulation/mujoco_simulation_ros2.py) 和 [URDF](https://github.com/DeepRoboticsLab/deep_robotics_model/blob/d87167d022441480821c5b952781b51ff7521b4c/M20/urdf/M20.urdf) 离线核对了关节顺序、轴方向和零点偏移。

除休眠卡流程外，骨架与实机动态同步、Fast DDS 发现、真实状态机、速度方向、选配件存在性、充电及 Pro 导航仍需分别真机验真。首次联调前请确认系统版本为 V1.1.8、外接主机接入 `10.21.31.x` 或 `10.21.33.x` 网段，并确保没有与 `planner` 或 `charge_manager` 并发发布 `/NAV_CMD`。

## gas_sensor

M20 Pro 六气体只读卡。通过 GOS 原厂 gas-modbus 的 UDP 中继读取 CO、H₂S、CO₂、NOX（ppm）、O₂（%VOL）和 EX（%LEL）。中继地址由 `gas_sensor.host` 和 `gas_sensor.udp_port` 配置，默认 `127.0.0.1:8686`。卡片不直接访问串口，不写 Modbus 寄存器，不解释报警或校准状态。

- **输出**　通过 `/<ns>/lynx_m20/gas_sensor` 发布扁平 `data/json`。使用中继给出的工程量 `value`，不按 `magnification` 再次换算。六项显示统一保留两位小数并附单位（例如 `0.00 ppm` 和 `20.91 %VOL`），只影响显示，不表示测量精度。过期、无效或停止时显示 `—`，且 `fresh=false`。MCP 的 `info` 和默认工具调用另含 `topic_out`。卡片由生命周期管理，不提供模型业务动作。

- **注册**　与 `odometry`、`navigation` 一样仅在 Pro 上可用。市场清单对应默认 Standard 型号，Pro 工具以运行时 `tools/list` 为准。Pro 默认注册，缺省或空配置段兼容默认值。设置 `gas_sensor.enabled: false` 或环境变量 `M20_GAS_SENSOR_ENABLED=false` 可隐藏。非法配置段、模块加载、构造或发布器创建失败会记录日志并跳过本卡。共享 Bridge 启动失败仍由 Driver 处理。已保存的画布若引用缺失的工具，须先恢复该工具或调整画布。

- **授权**　原厂中继只保留最后一个接收端。确认现场独占后，才可在宿主 `/opt/phanthy-motus/.env` 设置 `M20_GAS_RELAY_EXCLUSIVE=true`。两个环境变量都由 `env_file` 提供，镜像切换后仍生效。变量缺失时使用 YAML 默认值；显式设置时去除首尾空白，忽略大小写，仅 `true` 生效。MCP 不能授权。未获独占授权时 `start` 不创建 socket，返回 `ready`，且与 `info` 和状态帧一样，通过 `error` 说明原因。只有采集启动后才返回 `running`，实际读数可用性看 `fresh`。

- **恢复与停止**　重复启动不重复登记。首次登记遇到拒绝或连接重置，或中继重启后静默时，沿用同一 socket 每 15 秒重登记。3 秒过期阈值基于现场亚秒级读数保守选取，15 秒为限频重试间隔，两者均非厂商保证。短时发布失败会撤销读数并保留接收端，等待新样本或重试失效帧。致命通信错误会保留原因并释放接收端，需要重新启动卡片。停止后发布 `idle` 并释放本地接收线程和 socket，保留共享 Bridge，不保证原厂端注销。停止未确认时应重试 `stop`，期间拒绝重启。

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

Canvas telemetry uses flat `bat1_` and `bat2_` prefixes for vendor slots 0
and 1. Each exposes state, SOC (%), voltage (V), current (A), remaining and
nominal capacity (Ah), and cycle count. The stream also includes freshness,
data quality, SOC/voltage differences and minimum SOC. Field issues appear
only when present. `query` adds the nested per-slot snapshot, receipt and
source timestamps; `info` reports the stream status. Other BMS fields
(production date, balancing, MOS, cell/NTC counts, serial number,
temperatures) are not decoded.
Consumers of the former `battery_0_*`/`battery_1_*` stream keys must switch
to `bat1_*`/`bat2_*` respectively. The output topic and units are unchanged.

## M20 Pro 海康音频

仅支持经批准的 HM-TD5767T-7/W 双向音频通道 1。镜像默认不注册音频卡，注册也不会开始采集或播放。单机只部署一个 Driver。通道状态读取与写入不是原子操作，同时启动两个容器会绕过空闲判断。

1. 使用受管部署在宿主机预置 `/opt/phanthy-motus/drivers/deep-robotics-lynx-m20/hikvision`，限制为服务账户可读。容器只读挂载到 `/run/secrets/hikvision`，与可见光共用目录。未配置设备时 Compose 可创建 root 所有的空目录。正式启用前由部署方预置目录与文件并核实服务账户读取权限。不要把凭据写入镜像、YAML 或日志。
2. 在该目录提供 `m20_hikvision.json`（username 和 password）和设备信任证书 `m20_hikvision_device_cert.pem`。凭据和证书内容不得填入环境变量。必须在启用前确认只读挂载非空且账号可读。若报告 `missing or unreadable HIKMICRO credential mount`，核对预置目录、文件名和权限。若报告 `invalid credential file`，检查文件类型、JSON 结构和 8 KiB 上限。排障时不要输出文件内容。不要在共用 `/opt/phanthy-motus/.env` 中写入 `CONFIG_PATH`，它会影响其他 Driver。
3. 仅支持同机 Core，使用 host 网络和回环地址。
4. 确认解析为 Pro。音频变量与 `M20_MODEL_VARIANT` 一样由 Compose 项目环境传入。正式项目使用 `/opt/phanthy-motus/.env`。独立 PR 项目需要在启动进程中显式传入已批准的值，不能只依赖服务的 `env_file`。指定非敏感的 `M20_AUDIO_HOST`（设备 IPv4）和 `M20_AUDIO_TLS_SERVER_NAME`（已核实的证书名称）。当前固件的证书只有 CN，因此仅对指定设备名允许 CN 回退。固件提供带匹配 SAN 的证书后应移除此兼容处理并重新验证。
5. 通过 `M20_SPEAKER_ENABLED=true` 控制注册。仅在获批的受控验收窗口或当前镜像通过验收且取得通道独占授权后，才可设 `M20_AUDIO_EXCLUSIVE=true`。
6. 可通过 `M20_AUDIO_SPEAKER_VOLUME` 指定临时硬件音量，填 0 至 70 的十进制整数。未设置或仅含空白时沿用 `speaker_volume`（镜像默认 50）。显式 0 设置为音量 0，其他格式错误或越界时拒绝开流。出现 `missing original speaker volume` 时，核实设备通道 1 的 `speakerVolume` 原值可读，禁止猜测恢复值。
7. 重部署后核对 MCP 工具清单和原有 Pro 卡片。已注册的卡通过 `info` 返回后端或桥接初始化错误。若显式启用后仍缺卡，检查 Driver 注册日志中的 `Skipping optional audio` 及镜像版本，保持停用并回滚。

注册和独占开关只接受去掉首尾空白、不区分大小写的 true。空串或拼写错误视为关闭，未设置才沿用 `config.yaml`。设备地址、TLS 名称、基线摘要的环境变量仅含空白或为空时，沿用配置文件中的值。撤销授权时先 stop 并确认恢复，再将开关改为 false 并重新部署。

- `speaker.enabled: true` 开启注册。画布未连线时，省略 input_topic 的 start 只返回当前状态，不打开通道或中断已有播放。显式传入空值或无效主题时报错。播放需提供绝对 input_topic，接收 16 kHz 单声道 S16_LE AudioChunk（audio/pcm-16k，兼容 pcm_16k_16bit_mono）。每个输入包须是非空的完整 16 位采样，最多 6400 字节。连续包按 640 字节组帧，两种标签都识别 TTS 的 AUDIO_EOF_MAGIC。句尾只补齐最后一帧，标记本身不入队，订阅继续。未满帧按首个采样入队时间计时，没有结束标记时等待后续采样，超时、断流、停止或换源均丢弃余量。set_volume / get_volume 设置和读取软件增益，范围 0 至 100%，0 静音，默认 100%。成功返回 `state=ready`、软件增益 `volume` 和当前播放状态 `playback_state`，不改写硬件音量。启动或停止尚未完成时拒绝音量读写，待状态稳定后重试。桥接输入丢弃在本机跨进程队列等待超过 200 毫秒的块。该计时从桥接进程接收时开始，不含上游延迟。订阅变更期间需等子进程确认，若此时上游已开始播报，等待过久可能丢失开头。先确认新订阅就绪再发送。播放队列最多 40 帧（800 毫秒），发送计数不能证明实际发声。订阅明确被拒时可在排障后再次 start。若回执超时、序号不匹配或退订未确认，stop 和 info 会持续返回 error 及 restart_required。确认设备恢复后经批准重启 Driver，重复 stop 不能解除该错误。

[Core 认证中间件](https://github.com/4paradigm/phanthymotus/blob/a1ca849/agent-core/src/auth.py#L107-L126)在启用认证时只允许来自同机的 Driver 向 `/api/acp/complete` 提交回执。`acp_notify` 能校验证书并向具名地址发送请求，远端证书不能替代同机授权。为避免开流后才发现请求被拒，音频仅支持同机部署。`AGENT_CORE_URL` 默认 `https://localhost:15678`，仅支持 localhost、127.0.0.1 或 [::1] 的 HTTP(S) 根地址。非回环地址即使配置了 CA 也拒绝开流。若为 HTTPS 显式提供 `AGENT_CORE_CA_CERT`，启动前检查 CA 能否加载。停止与恢复不依赖回调可达。

耗时超过 1.5 秒的启停返回 action_id 和 starting 或 stopping。MCP 响应写出后，Driver 通过 ACP 报告终态。停止尚未完成时再次 stop 只返回当前 stopping 状态，不会再次清理或发出第二个 action_id。`info.last_completion` 记录最近一次异步结果及送达状态。麦克风（#928）和扬声器（#929）的 `x-resource` 都声明 `two_way_audio`，对应海康通道 1 的异步启停。扬声器同时声明 `mouth`。Core 登记带 action_id 的异步启停及其资源，后续冲突的执行器会等待。传感器自身不等待该屏障。设备会话的互斥与释放由 Driver 内的 AudioSession 管理。若终态丢失，同通道或未声明资源的执行器可能等待超时，多个等待预算可累加。底盘 `base` 和导航 `base/map` 与音频不冲突。

扬声器切换话题按旧流退出 19 秒、6 次控制交换各 4 秒、失败清理 19 秒、两次订阅变更各 3 秒、等待响应写出 5 秒、回调与退避 10.5 秒估算，约 84 秒。Core 等待预算为 120 秒。这些预算不保证网络操作耗时上限，需结合现场数据调整。若 `delivered=false`，先核对 `info` 的设备状态和帧计数，排查 Core 证书与连接。通道占用或基线错误按下文人工核对，勿盲目重试。

未经授权保持关闭。开流前检查型号、通道 disabled 和 G.711 μ-law。disabled 不能证明独占，须先确认无人使用。缺省仅允许 LineIn/LineOut。其他配置须由管理员在确认无遗留会话后预先核准，显式传入 `M20_AUDIO_BASELINE_SHA256`。用核准的通道 1 XML 直接子元素的本地名和去掉首尾空白的文本（空文本取空串）组成字典 `fields`，取 `hashlib.sha256(json.dumps(fields, sort_keys=True).encode()).hexdigest()`。非空摘要必须与全部字段匹配，格式错误拒绝开流。不要从启动时的现场值自动生成。

保留原输入，只将输出切换为 Speaker 并写入 `audio.hikvision.speaker_volume`（默认 50，范围 0 至 70，70 为历史设备探测用过的保守上限，并非厂商最大值）。启动期间收到停止请求时，在当前请求结束后中止后续步骤，回滚已写入的临时配置。结束后关闭通道并回读核对。只在尝试过临时配置写入时才写回原始 XML。目标与原配置一致时，全程不写通道配置。恢复未确认时禁止重开，排障后再次 stop 重试。

M20 在本镜像的 `requirements.txt` 单独锁定 Requests 和 urllib3，用于设备私有证书校验、Digest 认证及流式 PUT 格式（`Content-Length: 0`，无 `Transfer-Encoding` 分块标记）。升级前先运行 `tests/test_lynx_m20_audio_http.py::AudioTests::test_stream_stop_and_restart` 核对请求头和传输字节，再复测设备兼容性。

**停止与恢复**  升级前先 stop，确认 `session_open=false` 且 `cleanup_failures` 为空。镜像通过 exec 将停止信号交给 Driver，先执行底盘停止回调，再释放音频，最后关闭共享节点。整机停止会通知所有音频线程，不经过 MCP 的 1.5 秒异步判断。单卡 stop 只停止本方向。流中断最多重试两次，间隔为 0.5 和 1 秒。

M20 Driver 的容器停止宽限期为 45 秒，覆盖底盘停止、音频清理和 DDS 桥接退出。按下述模拟中约 26 秒的退出时间计算，仍有约 19 秒余量。每次请求按可能有一次 Digest 重发估算，套接字超时不能保证总耗时上限。

- 启动时每次控制请求连接和读取共用 2 秒，连接最多 1 秒、读取最多 1.5 秒。停止在等卡锁前发出取消，当前一步结束后即回滚，不再发起新的开流步骤。当前一步按 4 秒估算。
- 最后一个线程退出后关闭通道、读取配置、按需写回、再次回读。每步请求预算 750 ms，按此前单卡正常停止少于 400 ms 估算，需在目标镜像实测。仅当回读与本次临时配置的全部字段匹配时才写回原始 XML。原值已恢复则跳过写入，发现其他配置、重复字段或无法回读时禁止写入。
- 每轮最多 4 次交换，按 6 秒估算。失败后同一次停止最多再试一轮。整机退出和并发停止共用这次重试。流连接和读取超时分别为 1 和 2 秒，线程等待 19 秒覆盖流退出约 6 秒及两轮清理约 12 秒。开流期间取消按当前一步和两轮清理合计约 16 秒估算。
- 模拟停止重叠、关闭应答丢失、恢复未生效、回读失败和节点延迟时，整机退出约 23 至 26 秒。超时或恢复未确认时保持停用。进程存活时应排障后再次执行 stop，成功前禁止重新开流。

**异常退出处理**  操作前在受控现场保留获准的通道原配置。强杀、断电或超出容器停止宽限期会丢失内存快照。遇到通道仍忙或与核准基线不符时，禁止自动接管、反复开关或猜测原值。经管理员确认独占并批准后，用厂商工具核对设备和通道 1，关闭已确认属于本 Driver 的遗留会话，恢复事前留存的原配置并逐项回读。无法确认归属或基线时保持音频关闭。核对完成后再恢复已批准的镜像与配置。

**协议依据与限制**  2026-12-12 在 M20 Pro 的 HM-TD5767T-7/W 通道 1 上做过独立协议验证。初值为 disabled、G.711ulaw、LineIn/LineOut、音量 50。临时切换 MicIn/Speaker 并保持音量 50，回读匹配。单次 open 后并行 GET 和 PUT 期间收到 40 块数据，close 与恢复 PUT 均返回 HTTP 200，GET 核对原有直接字段全部一致。上传端结束时没有成功的最终 HTTP 回执。该次协议验证与上方的单卡 HTTPS 验收分别记录。

## Lights

The standalone `lights` actuator card is registered on both Lynx M20 Standard
and Pro variants. Because native `basic_server` command `1101/2` always writes
both lamps together (`{"Front": 0|1, "Back": 0|1}`) and M20 Pro firmware
provides no verified lamp readback (`1002/5` returns `ErrorCode: 57347`), the
card exposes two required switch dropdowns directly without an extra `action`
field:

- `front`: `"off"` or `"on"` (default `"off"`)
- `rear`: `"off"` or `"on"` (default `"off"`)

Responses preserve the native reply, classify `acknowledged` (only on explicit
zero `ErrorCode`), `rejected`, `unconfirmed` (timeout, transport error, or
missing result), `invalid_reply`, or `disabled` (when `basic_server.enabled` is
`false`), and always report `physical_state_confirmed: false`. Card lifecycle
calls (`start`, `info`, `stop`) return `ready`/`idle` without transmitting lamp
commands.

For a canvas or Solution that previously switched lamps through `device`, use
the standalone `lights` card with `"off"`/`"on"` switch values. See
`acceptance/basic-lights.md` for hardware acceptance checks.

## 休眠

通过 `config.yaml` 的 `basic_server` 连接机器人控制服务，在画布中添加 `hibernation` 执行卡。手动操作无需连线，默认选中 `Enter hibernation`。

| 画布操作 | MCP action | 使用方法 |
| --- | --- | --- |
| Enter hibernation | `hibernate` | 机器人必须已经停止、趴下并处于常规或辅助模式。驱动实时复检全部休眠条件，通过后以 `1101/6` 发送 `Sleep: true`。卡片不会替用户执行趴下或模式切换。失败时返回 JSON 中的 `reason`、`sleep_blockers` 和 `message`。 |
| Wake robot | `wake` | 直接以 `1101/6` 发送 `Sleep: false`，失败时返回 JSON 原因。 |

选择操作后点击执行。驱动使用 `1101/7` 自动回读，重试窗口为 2 秒。回读与目标一致时返回 `state: success`。失败时通过 JSON 的 `reason` 和 `message` 说明原因。

进程启动后的第一条底盘命令会先读取 `1101/7`，确认设备已唤醒才放行。休眠期间或休眠结果不明确时，驱动限制新的底盘运动、导航目标和充电进出桩。重试底盘命令时会重新读取 `1101/7`，观察到 `Sleep: 0` 后解除互锁。停止运动、软急停和取消导航仍可用，拒绝命令时会发布 `motion_command_blocked` 事件。灯光使用独立资源，实际效果以设备反馈为准。充电异常复位 `reset` 可在休眠互锁期间执行，仍需等待正在执行的底盘命令结束。重新执行 `wake` 并回读确认唤醒后，驱动解除互锁。后续手动休眠会读取新的模式反馈。

原 `device` 卡的 `sleep` 和 `wake` 分别迁移为 `hibernation` 的 `hibernate` 和 `wake`。模式切换、自动休眠和独立休眠查询已移除。旧画布需要通过机器人端切换 `ControlUsageMode`。协议字段见[云深处 M20 模式接口](https://developer.deeprobotics.cn/docs/m20/interfaces/device/mode/)。

`0.05 m/s` 是用于判断线速度静止的保守工程阈值，`0.05 rad/s` 是用于判断角速度静止的保守工程阈值。`2 秒` 是同步回读的固定重试窗口，两者都不是供应商硬件测量值。M20 Pro 的导航状态 `0` 表示空闲、`4` 表示完成，`0x2300` 表示单点任务完成，`0x2302` 表示任务取消。来源是云深处 M20 导航任务接口。

M20 Pro 真机测试由作者报告已通过休眠卡流程。后续共享运动互锁的代码变更仍应在 M20 Pro 上复测运动、导航与休眠之间的切换。仓库中的离线回归和协议回读测试也已通过。
