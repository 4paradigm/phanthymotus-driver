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
- 设备与状态：常规/导航/辅助模式、休眠与自动休眠、16 关节反馈、双电池和温度（灯光控制已从 `device` 迁出至独立 `lights` 卡片，`device` 不再提供或接受灯光动作）。
- `imu` 将 `/IMU` 的姿态、角速度和线加速度等字段以 `data/json` 发布到 `/<ns>/lynx_m20/imu`。
- **Standard 和 Pro** 的 `joints` 在 `/<ns>/lynx_m20/state/joints` 输出 `sensor/skeleton`，画布通过 `model` 加载骨架。原始关节 JSON 请从聚合状态 `state.joints` 读取。
- 关节优先按名称匹配。仅当 `data_id` 完整覆盖 0–15 或 1–16 时按编号补全。仅对 16 个名称均为四空格、编号均为 0 的 SDK 占位帧按数组顺序映射。无法确认的角度输出 `null`。`stream_status.joints` 的 `age_s` 是原始关节数据接收时长，转换失败标记 `invalid`，发布失败标记 `publish_error`。
- 双路相机：返回官方 H.265 RTSP 地址 `video1`/`video2`；文档明确相机不发布 ROS 2/DDS 话题。
- 可见光预览卡 `inspection_camera` 仅用于 M20 Pro 的选配 HIKMICRO，按需启用并向 Core 发布 JPEG。
- M20 Pro：将 `model_variant` 改为 `pro` 后，额外开放里程计、定位初始化、单点导航、取消和状态查询。

## 型号边界

Compose 读取宿主机的 `/opt/phanthy-motus/.env`（安装脚本创建，与其它 Driver 共用）。在 Pro 主机的该文件中追加 `M20_MODEL_VARIANT_DEFAULT=pro`，以后即可原样使用 Bot 的部署命令。显式设置的 `M20_MODEL_VARIANT` 优先于主机默认值，两者均未设置时使用驱动配置中的 `standard`。供应商文档明确建图、定位和内置导航仅 M20 Pro 支持，因此标准版不会注册导航工具。建图由 Pro 机载 `drmap` 命令管理，不通过本 Driver 远程执行高权限 shell。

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

在 M20 Pro 上使用提交 `78cb6635` 的驱动，通过 Agent Core 监控 WebSocket 只读采样 10 秒，前后雷达各收到 101 帧，每帧 10,000 个有效点，状态收到 11 帧。统计可能包含连接时的缓存帧。该结果仅覆盖当时的传感器数据流，后续退出和故障恢复修改需单独验证。

已在静止的 M20 Pro 实机上只读订阅 `/JOINTS_DATA` 和 `/IMU`。采集到的关节数据已在开发机回放，验证每帧能转换为完整的 16 关节骨架数据。另用官方 [SDK 编码公式](https://github.com/DeepRoboticsLab/sdk_deploy/blob/aebe93a7db39ecfec01af40ba269b8456b733d94/src/M20_sdk_deploy/interface/robot/simulation/mujoco_simulation_ros2.py) 和 [URDF](https://github.com/DeepRoboticsLab/deep_robotics_model/blob/d87167d022441480821c5b952781b51ff7521b4c/M20/urdf/M20.urdf) 离线核对了关节顺序、轴方向和零点偏移。

当前合并版本尚待真机回归，骨架与实机动态同步、Fast DDS 发现、真实状态机、速度方向、选配件存在性、充电及 Pro 导航仍需真机验真。首次联调前请确认系统版本为 V1.1.8、外接主机接入 `10.21.31.x` 或 `10.21.33.x` 网段，并确保没有与 `planner` 或 `charge_manager` 并发发布 `/NAV_CMD`。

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

## inspection_camera 可见光预览

M20 Pro 可选的 HIKMICRO 卡从 RTSP 102 取流，在 Core 域的 `/<ns>/lynx_m20/inspection_camera` 发布 `image/jpeg`。仅支持实时预览。原厂 `video1` 和 `video2` 地址查询保持不变。卡片默认关闭，按需注册到 MCP，注册失败时日志只记录阶段和异常类型，其他 Pro 工具仍可用。

### 准备离线解码包

Standard 和 Pro 共用 ARM64 镜像，只有启用预览的 Pro 需要准备 PyAV，**从内置 PyAV 的预览版升级也需要这一步**。云端构建固定 ROS 基础镜像摘要并校验 CPython 3.10、ARM64 扩展后缀及锁文件。升级 Python 时同步更新 wheel、锁文件和部署目录。

在联网管理机上，从本目录下载带原始动态库和许可证的 wheel。

```sh
python3 -m pip download --only-binary=:all: --no-deps --require-hashes \
  --implementation cp --python-version 3.10 --abi cp310 --platform manylinux_2_28_aarch64 \
  -r requirements.arm64.lock -d wheels
```

离线交付原始 wheel，无需在宿主机上安装或解压。目标机管理员使用对应发布版本中可信的 `requirements.arm64.lock`，在含该文件和 wheel 的目录执行以下步骤。目标目录应归 root 所有，其他账户不可写。不要修改运行中的挂载。

```sh
(
  set -eu
  umask 022
  wheel=av-15.1.0-cp310-cp310-manylinux_2_28_aarch64.whl
  hash=$(sed -nE 's/#.*//; s/.*--hash=sha256:([[:xdigit:]]{64})[[:space:]]*$/\1/p' requirements.arm64.lock)
  printf '%s  %s\n' "$hash" "$wheel" | sha256sum -c -
  dest=/opt/phanthy-motus/drivers/deep-robotics-lynx-m20/pyav-15.1.0-cp310
  install -d -m 0755 "$dest"
  install -m 0644 "$wheel" "$dest/$wheel"
)
```

Compose 将该目录只读挂载到 `/opt/lynx-m20/pyav`。原包约 35.83 MiB，容器内另需约 104.46 MiB 可执行临时空间。首次 `start` 在读取凭据前按镜像内锁文件校验 SHA-256，把同一份字节解压到私有目录。仅解码子进程加载该副本，凭据走标准输入，标准输出按帧传输长度、编码宽高和 JPEG。驱动不联网安装依赖。重连和再次启动复用私有副本，容器重启会清理 `/work/.m20-pyav`。换包须重新部署，回滚时恢复原镜像及部署片段并保留原凭据和依赖目录。

### 部署与授权

使用支持 `bind.create_host_path` 的 Compose v2 和标准 `deploy/service.yml`。未配置相机时允许创建空目录。启用前在宿主机目录 `/opt/phanthy-motus/drivers/deep-robotics-lynx-m20/hikvision`（root 所有，0700）放置 `m20_hikvision.json`（0600），包含 `username` 和 `password`。目录只读挂载到 `/run/secrets/hikvision`。拒绝符号链接，凭据不得写入 YAML、环境变量或 Git。

RTSP 102 的 Digest 认证交换和视频均未加密。仅在获准明文传输的隔离机器人网络上，在宿主机 `/opt/phanthy-motus/.env` 中设置以下变量。

```
M20_MODEL_VARIANT=pro
M20_INSPECTION_CAMERA_ENABLED=true
M20_HIKVISION_ALLOW_INSECURE_RTSP=true
```

两个开关独立生效，去除首尾空白并忽略大小写后只有 `true` 表示开启。画布不能授权明文传输。要修改相机地址、端口或通道，请调整 `config.yaml` 的 `inspection_camera.host`、`rtsp_port`、`rtsp_channel_id`，在云端重新构建并按正式流程部署。

### 操作与排障

- `start` 启动预览。`info` 返回状态和脱敏错误。初始和正常停止后为 `idle`，`running` 包括重连期间。`ready` 表示最近 3 秒有帧提交到 Core 桥且该话题没有已知发布故障。
- `config` 只接受 `preview_width`、`preview_height`、`target_fps`，默认上限 704×576、25 fps。按单调时钟限帧，等比缩小，宽高向下取偶数，最小 2 像素。配置或凭据预检失败会保留原流。改配置后等新帧到达，再从 `preview_dimensions` 和 `camera_info` 读取实际尺寸。相机 ID 固定为 `deeprobotics/lynx-m20/inspection_camera`，消息时间戳为主机发布时间，画面内时间来自相机。
- `stop` 可取消启动，最多等待工作线程 2.5 秒。正常等待时为 `stopping`。若回收失败，查看 `info` 并再次停止，确认资源释放后再启动。
- 解码包报错时，检查只读挂载、文件名和哈希。若报 ABI 或锁文件错误，核对镜像与包版本。`offline PyAV decoder unavailable` 需检查读取权限、临时空间和动态库。加载失败会停止预览。`camera credentials unavailable` 需检查凭据挂载、权限及内容。
- 断流、8 秒无帧或帧边界、尺寸异常时重新读取凭据并重连。重试间隔为 1、2、4、8 秒，之后保持 8 秒，收到有效帧后重置。按日志检查认证、通道、网络或编解码。
- `preview publish failed` 只丢弃当前帧，保留连接。桥接进程报告 `publish_failed` 或 `worker_exited` 时也会清除就绪状态。`frames` 统计桥接队列接收的帧，`output_fps` 在重连后重新计算，`max_queue_age_s` 统计完整 JPEG 等待提交的最长时间。

交付前在获准使用的 M20 Pro 上检查 `tools/list`、持续出帧、停止后解码进程归零、再次启动恢复画面，以及缺少凭据时里程计和导航仍可用。本机可单独安装本机平台的 `av==15.1.0` 运行编码单元测试。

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

**Breaking change:** the `device` card no longer exposes or dispatches `lights`,
`front`, or `rear`, and the switch values changed from booleans to `"off"`/`"on"`.
A canvas or Solution that switched lamps through `device` fails with
`Unsupported device action: lights` after upgrading; replace that step with the
standalone `lights` card. See
`acceptance/basic-lights.md` for hardware acceptance checks.
