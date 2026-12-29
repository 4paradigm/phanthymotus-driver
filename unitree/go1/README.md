# Unitree Go1 · go1_bundle（状态 + 控制驱动 · 卡片开发蓝本）

> 一张"卡片" = Driver 暴露的一个 MCP 工具 = 平台画布上一个可拖拽、可被大模型单独调用的能力。
>
> 默认注册 **26 张卡**，含只读 Navi 底盘速度预览 `loco_servo`。运动卡 `loco` 与预览卡分开，调用前请核对卡名。
> 目的有二：① 把这些卡干净地上架；② 作为后来者新增其它卡片的开发起点 —— 怎么加卡见 [CONTRIBUTING.md](CONTRIBUTING.md)。

## 实现基座

- 官方原始 `unitree_legged_sdk`（Go1 分支 v3.8.6）的 pybind11 模块 `robot_interface`（`HighCmd`/`HighState`）。镜像内 `cmake -DPYTHON_BUILD=ON` 按容器 python 版本构建，**rclpy 可同进程共存** → 状态卡发 ROS2 topic 在画布渲染。
- 所有卡共用**同一个** raw SDK client（`go1_sdk_client.py` → `sdk_proxy.py` 子进程）：唯一的 UDP 收发线程，把 `HighState` 解析成一份线程安全的 `snapshot()`；状态卡只读 `snapshot()` 的不同切片，控制卡（如 `loco`）经该 client 的下发原语（`move`/`stop_move`）发 `HighCmd`。
- 无 `robot_interface` 时自动 **STUB**（不收发、`fresh=false`）。有 SDK 时即使设备不在线，原客户端仍会发送心跳。仅收到新高层状态包才更新接收时间。
- 固定 **HIGHLEVEL**（读 `HighState` / 下发 `HighCmd`）。控制卡须上真机验证量程+安全后才能上架（见 CONTRIBUTING.md §4）。

## Navi 底盘速度联调（只读）

> **预览会限制 Navi 的输出。** 启动时 Navi 读取这张卡的预览限值（`limits_source=preview_policy`）。前后速度上限为 0.5 m/s，横向为 0.3 m/s，偏航角速度上限为 0.75 rad/s。这些数值只用于联调，不能作为实动参数。请把 `cmd` 单独接到预览卡，确认没有实动卡订阅同一话题。换卡前先停止项目并断开预览连线。

1. 在 Go1 驱动中搜索 `loco_servo`，把 Navi 的 `cmd` 输出接到它唯一的 `control/velocity` 输入。不要接 `head_cmd`，也不要为联调调用 `loco.move`。随包 `config.yaml` 和缺少该卡的旧 `CONFIG_PATH` 挂载默认启用。要隐藏卡片，把 `plugins.loco_servo.enabled` 设为 `false`，下次驱动启动时生效。
2. 驱动启动时仅注册卡片。画布启动卡片后，驱动在 Core 所在 ROS 2 域订阅接入话题，默认域为 42。缺失接线、多路接线、订阅失败或尝试 `dry_run=false` 启动时返回错误。用 `info` 核对 `topic_in`、`dry_run=true` 和 `physical_output=false`。
3. 检查 `accepted`、`rejected`、`reason` 和 `preview`。六轴顺序为 `vx, vy, vz, wx, wy, wz`，前后和横向用 m/s，偏航用 rad/s，其余三轴须为零。单帧按预览策略限步，零值立即归零。暂停、断流到期或停止后查询应见零预览。停止只关闭订阅，不能刹车、撤销其他卡的动作或解除保护。
4. 对照 `info.feedback`。前后 `vx_m_s`、横向 `vy_m_s` 来自 `HighState.velocity[0:2]`，偏航 `wz_rad_s` 来自 `HighState.yawSpeed`。同一包还记录 `mode` 与 `gait_type`。读共享缓存不等待 SDK 请求队列。预览值不写入反馈。收包正常也不能证明机器人按指令运动。

SDK 诊断的 `preview_write_drops` 统计当前进程中缓存正被读取而跳过写入的次数。
这时保留原有样本和接收时间，不把旧数据当作新反馈。它与 Navi 接收端丢帧计数 `dropped` 分开。

接收判据见 [UDPState 定义](unitree_legged_sdk/include/unitree_legged_sdk/comm.h)
和 [Python 绑定](unitree_legged_sdk/python_wrapper/python_interface.cpp)。
驱动初始化时，若导入的旧版 `robot_interface` 缺少 `udpState.RecvCount`，会在日志中提示一次。
此时 `Recv()=0` 无法确认收到新包，状态卡和速度预览都不会据此更新时间。先核对镜像与随包 SDK 绑定，
不要把没有更新的读数当作静止。模式和步态按 `HighState` 的无符号单字节整数显示，缺失或非法时为 `null`。
随包 amd64 SDK 的隔离回环中，无包时 `Recv()=-1`，三次校验失败时均为 `-3`，
`RecvCRCError` 依次为 1、2、3，`RecvCount` 全程为 0。
这些结果只覆盖无包和错误包。未用设备验证有效高层包及其断流后的计数，也未验证
ARM64 库对此的行为。时间按本地接收计算，不据此推断设备采样时刻或停稳。

| `feedback.status` | 如何判断 |
|---|---|
| `received` | 三轴齐全，`receive_age_ms` 为自容器收到高层包起的单调时钟耗时。 |
| `incomplete` | `issues` 按轴标注 `missing` 或 `invalid`，该轴显示 `null`。 |
| `stale` | 已达 500 ms 的本地接收窗口或时序异常，显示的是历史反馈。该窗口仅用于诊断。 |
| `no_packet`、`sdk_unavailable`、`worker_stopped`、`busy`、`unavailable` | 尚无有效包、SDK 不可用、子进程已停、缓存忙或接口缺失。三轴均未知。 |

高层包未提供可核验的设备采样时戳、急停和控制权，`sample_age_ms`、`estop`、`control_owner` 均为 `null`。未声明未经核实的整机占地、硬件死区或响应模型。仅做过离线和隔离回环测试，未验证目标机固件、实机反馈或运动。

## 卡片总览

### 传感卡（sensor，读 `HighState` / 系统状态）

| 卡片（= 文件） | 能力 | 输出（ROS2 topic） |
|---|---|---|
| `loco_state` | 运动状态 | `/{ns}/loco/state`：mode / gait / velocity_body_mps / yaw_speed_rad_s / body_height_m / position_m（里程计，漂移） |
| `battery` | 电量（BMS） | `/{ns}/state/battery`：soc_percent / current_ma / cycle_count / temps / cell_voltage_mv |
| `imu` | IMU | `/{ns}/state/imu`：四元数 / 角速度 / 加速度 / 欧拉角 / 温度 |
| `feet` | 足端 | `/{ns}/state/feet`：足底力[4] + 高层时足端相对机身位置/速度 |
| `fall_alarm` | 跌倒/侧翻告警 | `/{ns}/state/fall_alarm`：IMU roll/pitch → ok/tilted/fallen（阈值可配） |
| `odometry` | 里程计 | `/{ns}/state/odometry`：position/yaw + 相对起点位移（只读） |
| `obstacle_range` | 超声波避障 | `/{ns}/state/obstacle_range`：range_raw[4]（仅 HIGHLEVEL；方向/单位官方未定义，原样输出） |
| `udp_diagnostics` | UDP 通信健康 | `/{ns}/state/udp_diagnostics`：收发计数 + CRC/丢包/标志错误计数 |
| `joints` | 12 腿关节 | `/{ns}/state/joints`：q/dq/tau/temp（骨架渲染，需 `model` 卡提供 URDF） |
| `remote_controller` | 无线遥控器 | `/{ns}/state/remote_controller`：16 按键 + 5 摇杆轴（`HighState.wirelessRemote[40]`） |
| `activity_monitor` | 活动度统计 | `/{ns}/state/activity`：后台采样速度/模式，action=report 返回 last_30s + since_start（距离/运动占比/平均速度/峰值/当前模式） |
| `camera_rgb` | RGB 去畸变图像（5 机位·multiInstance） | `start` 才连对应 Nano → CompressedImage；`stop` 断开释放相机 |
| `camera_depth` | 彩色深度图（5 机位·multiInstance） | `start` 才连对应 Nano → CompressedImage；`stop` 断开释放相机 |
| `camera_pointcloud` | XYZ 点云与 JPEG 俯视预览（5 机位·multiInstance） | `start` 才连对应 Nano → PointCloud2；`stop` 断开释放相机 |

**升级时核对运动反馈。** `loco_state` 不再把缺失的模式、步态和速度补成零。
`mode`、`gait_type`、`velocity_body_mps.forward`、`velocity_body_mps.lateral`、
`velocity_index_2_raw` 和 `yaw_speed_rad_s` 可能返回 `null`。仪表盘应显示“未知”，
仅在对应数值有效时计算速度和判断静止。缺少平面速度分量时，
`activity_monitor` 不将该样本计入运动占比，不能用 `moving_ratio` 证明底盘停稳。

### 控制卡（actuator，下发 `HighCmd` / 外设动作；须真机验证量程+安全后上架）

| 卡片（= 文件） | 能力 | 关键动作 |
|---|---|---|
| `loco` | 基础运动 | `move`（三维速度）/ `stop_move` / `balance_stand` / `stand_up` / `stand_down` / `damp` / `recovery_stand` |
| `loco_servo` | Navi 底盘速度联调（只读） | 接入 `cmd`，用 `info` 查看限步预览和实际收包情况 |
| `body_pose` | 机身姿态与高度 | `set_attitude`（roll/pitch/yaw）/ `set_body_height` / `set_foot_raise_height` / `reset` |
| `switch_gait` | 步态切换 | `idle` / `trot` / `trot_run` / `climb_stair` / `trot_obstacle`（高风险步态须 `confirm=true`） |
| `special_motion` | 特殊动作 | `jump_yaw_left` / `straight_hand`（同步阻塞执行，须 `confirm=true`） |
| `gesture` | 表演/表情 | 作揖/点头/摇头/歪头/环视/跳舞/俯卧撑/坐/昂首等（异步） |
| `beep` | 头部扬声器 beep | Nano `beep_adapter.py`（:18082 /v1/beep/actions） |
| `speaker` | 头部扬声器播放 | Nano `speaker_adapter.py`（:18083 /v1/speaker/actions）→ 播放远端音频流 |
| `face_light` | 面部灯带颜色 | `set_color` / `preset` / `off` + 逐灯接口和内部定时灯效 |
| `system_health` | 整体健康检查 | `robot_info`：CPU/内存/磁盘/电池/MQTT 体检 |

### 资源卡（resource）

| 卡片（= 文件） | 能力 | 输出 |
|---|---|---|
| `model` | Go1 四足 URDF | 返回 URDF，供 `joints` 骨架渲染 |

`{ns}` 为 `config.yaml` 的 `ros_namespace`（默认 `bundle`；留空则取 hostname）。

## 相机架构（camera.py 三合一）

五路相机（front/chin/left/right/belly）分布在三块 Nano 板（.13/.14/.15）：

```
Nano 板 (.13/.14/.15)              Pi 驱动容器 (.161)
┌─ rgb_stream (TCP :9201~9205) ──▶ camera.py (camera_rgb)        → /{ns}/vision/{pos}/mono
├─ depth_stream (TCP :9101~9105) ─▶ camera.py (camera_depth)     → /{ns}/camera/{pos}/depth
└─ pointcloud_stream (TCP :9401~9405) → camera.py (camera_pointcloud) → /{ns}/camera/{pos}/pointcloud
```

- 三路均为**按需开相机**：卡 `start` 才建 TCP 连接，Nano 侧才打开相机；`stop` 断开，Nano `_exit(0)` 释放相机（systemd `Restart=always` 重启待命）。
- **同一物理相机三路互斥**：同一机位的 rgb / depth / pointcloud 不能同时 `start`，谁先连上谁占设备。
- Nano 端服务由容器首启时 `nano_bootstrap.sh` 自动编译部署（`rgb_stream` 默认启用；`depth_stream` / `pointcloud_stream` 须传 `DEPTH_ENABLE=1` / `PCL_ENABLE=1`）。

## 卡片装配约定（关键）

**卡名 == 模块名 == config.yaml 里的 key。** `main.py` 遍历 `config.yaml` 中
`enabled: true` 的卡名，`import_module(卡名)` 并调用其 `make_plugin(...)` 装配。
聚合文件（`sensors.py`/`controllers.py`/`ext_devices.py`）各自 `import_module` 后，
通过同名 `make_*` 函数（如 `make_battery`/`make_loco`/`make_beep`）找到卡片类。所以：

> **新增一张卡**：若属于传感类，在 `sensors.py` 末尾追加 `Plugin` + `make_<卡名>`；
> 控制类加到 `controllers.py`；外部设备加到 `ext_devices.py`。
> 然后在 `config.yaml` 打开它。不用改 `main.py`。

## 接口约定（与平台其它驱动一致）

- **状态卡读取**：无业务输入。`action=info`（或 `read`/`get`）返回最新数据 + `topic_out`；每条数据带 `timestamp_ms` / `control_level` / `fresh`，**无新包不伪造**。
- **生命周期**：每张卡都处理 `start`/`stop`：`start → {"state":"running"}`、`stop → {"state":"idle"}`。
- **`dispatch()` 返回**：一律 plain dict（或 `None`），由 MCP 处理器自动包 `{"content":[...]}`，**不要**自己预包。
- **ROS2 可选**：装了 rclpy → 按各卡频率发 topic；没装 → 只支持 MCP `action=info` 轮询（`topic_out` 为空）。
- **`topic_out` 格式**：每个条目必须是 `{"topic": "/path/to/topic", "format": "data/json"}` 对象，不能是裸字符串。

## 文件结构

```
go1_bundle/
├── main.py                 # MCP server 入口 + 按 config 卡名自动装配（HIGHLEVEL）
├── go1_sdk_client.py       # 共享 raw SDK client（已由 sdk_proxy.py 子进程承接）
├── sdk_proxy.py            # SDK 子进程代理：隔离 robot_interface 避免 GIL 冲突
│   ── 聚合卡文件（sensors.py = 12 张）──
├── sensors.py              # 状态卡合集：battery/imu/feet/fall_alarm/obstacle_range/
│                           #   remote_controller/udp_diagnostics/loco_state/odometry/joints/
│                           #   activity_monitor/model
│   ── 聚合卡文件（controllers.py = 6 张）──
├── controllers.py          # 运动控制合集及只读 loco_servo
│   ── 聚合卡文件（ext_devices.py = 4 张）──
├── ext_devices.py          # 外部设备合集：beep/speaker/face_light/system_health
│   ── 视觉卡（三合一）──
├── camera.py               # RGB / 深度 / 点云 三合一（multiInstance）
│   ── 外设适配器（非卡片，Nano 侧服务）──
├── beep_adapter.py         # beep 卡的 Nano 侧适配器（:18082）
├── speaker_adapter.py      # speaker 卡的 Nano 侧适配器（:18083）
├── config.yaml             # 卡片开关 / 端口 / 命名空间
├── driver.yaml             # 驱动元数据（id / port / 描述）
├── requirements.txt        # 运行期 pip 依赖（pyyaml / paho-mqtt；rclpy/robot_interface 由镜像构建）
├── Dockerfile              # ARM64；镜像内构建 robot_interface.so
├── deploy/                 # Nano 侧服务部署（nano_bootstrap.sh 等）
├── deploy/camera/          # Nano 侧 C++ 流媒体源码（含 rgb_stream.cc / nvjpeg_worker.cc / depth_stream.cc / pointcloud_stream.cc）
├── README.md               # 本文件
└── CONTRIBUTING.md         # ★ 如何在此基础上新增卡片
```

## 本地运行（无硬件 STUB 亦可）

```bash
cd unitree/go1_bundle
pip install -r requirements.txt          # pyyaml / paho-mqtt；rclpy/robot_interface 缺失会自动降级
python3 main.py                          # 默认读 config.yaml；CONFIG_PATH 可覆盖

# 另开一个终端，列卡片：
curl -s localhost:15717/mcp -H 'Content-Type: application/json' \
  -d '{"jsonrpc":"2.0","id":1,"method":"tools/list"}' | python3 -m json.tool

# 读一次 battery：
curl -s localhost:15717/mcp -H 'Content-Type: application/json' \
  -d '{"jsonrpc":"2.0","id":2,"method":"tools/call","params":{"name":"battery","arguments":{"action":"info"}}}'
```

无 `robot_interface`（如开发机 Mac）时数据为空、`fresh=false`，属正常 STUB 行为。

## 构建镜像

```bash
# 在仓库根目录：
./build.sh go1_bundle
```

启动示例（含 Nano 侧部署）：

```bash
sudo docker run --rm --name go1_bundle \
  --network host --privileged --ipc host --pid host \
  -e NETWORK_INTERFACE=eth0 -e ROS_DOMAIN_ID=42 \
  go1_bundle:test
```

如需同时部署 depth / pointcloud 的 Nano 端常驻服务：

```bash
sudo docker run --rm --name go1_bundle \
  --network host --privileged --ipc host --pid host \
  -e NETWORK_INTERFACE=eth0 -e ROS_DOMAIN_ID=42 \
  -e DEPTH_ENABLE=1 \
  -e PCL_ENABLE=1 \
  go1_bundle:test
```

> ⚠ `DEPTH_ENABLE=1` / `PCL_ENABLE=1` 会在 Nano 板上装常驻 systemd 服务。三张视觉卡指向同一物理相机时仍互斥，按需启动即可。

## 端口

`15715`（MCP）。平台驱动端口区间 `15700–15799`。

## agent core 发现不了驱动的常见原因

1. **启动时序**：agent core 启动时会对所有已注册 MCP 做一次 auto-ping。若 go1_bundle 尚未就绪，工具列表会被持久化为空，之后不会自动重试。解决：容器稳定后手动触发一次 ping：
   ```bash
   curl -sk -X POST https://localhost:15678/api/mcp/<mcp_id>/ping
   ```
2. **ping 内部异常**：工具的 `info` action 返回格式不合规（如 `topic_out` 使用裸字符串而非 `{"topic":..., "format":...}` 对象）会导致 agent core 解析崩溃，整个 ping 失败。
3. **重复注册**：同一 `server_name` 被注册两次时 agent core 会去重合并，若 URL 未更新则找不到设备。

---

新增卡片请从 **[CONTRIBUTING.md](CONTRIBUTING.md)** 开始。
