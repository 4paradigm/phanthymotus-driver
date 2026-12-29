# ROKAE Helios-2.1 驱动

通过 iNex 和底盘 WebSocket 读取 20 轴关节、双电池和急停状态，通过 VMR SDK 和底盘 WebSocket 读取里程计位姿与速度，并按需读取上半身 RGB 相机以及头部和胸部的深度相机及 IMU。传感器卡可独立开始和停止。`base_drive` 提供按速度和时长的底盘开环移动（默认关闭），`loco_relative_move` 提供底盘闭环相对移动，`arm_control` 提供关节运动与双臂复位。`point2point_teach` 和 `trajectory_teach` 提供单臂拖动示教与回放：开始拖动、开始录制和回放均需显式设置 `confirm=true`，一次只操作一臂，回放会实际驱动该臂。

| 工具 | 类型 | 输出 |
|---|---|---|
| `joints` | sensor | 关节骨架和逐轴状态，默认 10 Hz |
| `battery` | sensor | 两块电池状态，默认 1 Hz |
| `estop` | sensor | 急停、上身上电与控制服务运行时间 |
| `camera_rgb` | sensor，支持多实例 | 选择一路彩色相机，标准 JPEG / FPS 视图，默认 15 fps |
| `vision_capture` | actuator，支持多实例 | 每张卡选一台相机，拍照保存 JPG，录像保存 MP4，返回文件与附件路径 |
| `camera_depth` | sensor，支持多实例 | 每个实例选择头部或胸部，发布原生毫米深度，见 [深度部署与接口](DEPTH_INTERFACE.md) |
| `loco_state` | sensor | 原厂里程计位置和朝向、机体系速度，默认 10 Hz |
| `imu` | sensor | 头部和胸部相机的加速度、角速度及估算四元数，各自以约 10 Hz 发布 JSON |
| `model` | resource | 运行时读取本机 iNex 的 URDF，骨架渲染器自动调用 |
| `base_drive` | actuator | 按 `vx`/`vy`/`vyaw` 和 `duration_s` 移动，在名义终点（速度×时长）停车，通过 ACP 完成；默认关闭 |
| `base_servo` | actuator | 接收 ActuCore Navi 的 `control/velocity`，默认仅校验速度帧 |
| `loco_relative_move` | actuator | 按起始机体系前进 / 左移后转向，闭环到位后通过 ACP 完成 |
| `mic` | sensor | AIUI 麦克风阵列选定声道，`audio/pcm-16k`，接 Perception ASR |
| `speaker` | actuator | 播放 `audio/pcm-16k`（如 Perception TTS），见 [AUDIO_INTERFACE.md](AUDIO_INTERFACE.md) |
| `arm_control` | actuator | 单臂七轴关节运动与双臂复位，默认启用 iNex 后端 |
| `waist` | actuator | 四轴腰部：升降 j1–j3、偏航 j4、上下电与只读状态，与 `arm_control` 共用 iNex 会话 |
| `point2point_teach` | actuator | 单臂拖动示教、点位管理和有序回放 |
| `trajectory_teach` | actuator | 手把手录制单臂连续轨迹，自动回起点并回放 |

## 手臂控制 `arm_control`

卡片名沿用仓库人形机器人的 `arm_control`。已有画布中的 `joint_move` 卡片需替换为 `arm_control`。

`move_j` 填绝对关节角，留空轴保持当前角度。`rel_joint_mov_j` 填关节偏移，留空按零。单臂动作通过 `side=left/right` 选择手臂。各轴输入框下方标注经机载 iNex SDK 核对的软限位，按 J1 至 J7 两臂均为 −178°～178°、−120°～120°、−178°～178°、−60°～145°、−178°～178°、−60°～60°、−90°～90°。相对动作按当前角度加偏移后的最终目标校验，执行时以控制器返回的软限位为准。

`reset` 需设置 `confirm_move=true`，以 10% 速度执行双臂固定姿态。画布可能保留上一次动作的选臂、关节值和速度，复位会忽略这些字段。校验双臂目标后先运行右臂 `[-90, 90, 0, 0, 0, 0, 0]`，确认到位停稳后再运行左臂 `[90, 90, 0, 0, 0, 0, 0]`，单位为度。复位可通过 `stop_motion` 中断，`side` 留空时由卡片选择当前手臂。

画布生命周期 `stop` 将卡片置为 `idle` 并停止接收新的运动请求。已接受的动作仍会执行到终态，也可在停卡后通过显式确认的 `stop_motion` 停动。调用 `start` 恢复卡片的动作入口。`pause`、`resume` 与 `stop_motion` 等运动业务动作都要显式 `confirm_move=true`，用 `action_id` 和 ACP 报告终态。单臂运动的速度为整数百分比，默认 10。`detect_collision` 仅保留越疆字段兼容，不支持启用越疆安全皮肤，也不修改珞石本体保护。

越疆的运动命令可以逐次传加速度；iNex SDK 的 `LoadJointWaypointsReq` 只有 `speed_scale`，没有单次加速度字段。iNex 的关节运动指南也明确说单段 PTP 的加速度和 jerk 由 `motion_params.yaml` 管理。因此画布不提供加速度输入，直接调用时也会拒绝该字段，不修改控制器全局配置。

`joint_controller.py` 使用 iNex WebSocket 获取非抢占控制权和实时状态，默认用原生 SDK 下发单臂运动。卡片要求选择的手臂已由操作者在 HMI 准备好，同时检查急停、上电、规划器状态、实测位置/速度及七轴软限位。绝对和相对动作各加载一个关节目标并单次执行。暂停使用按臂 `robot/halt`，继续调用 `robot/resume_joint_waypoint_path` 恢复同一个队列。停止使用按臂制动、确认停稳、`plan/cancel` 和新的停稳反馈；取消拒绝、反馈缺失或控制权丢失时不会回报成功，也不会退回整机 `robot/stop_motion`。

iNex 后端默认启用，备齐宿主机文件时单卡 `start` 返回 `ready`，否则返回 `unavailable` 并列出缺失的文件。Driver 和卡片启动时尚未建立运动会话。仅做表单联调时，使用下方的禁用手臂运动覆盖文件，`start` 返回 `unavailable`。

标准部署和 Bot `Try it` 都从 `deploy/service.yml` 读取配置。默认只读挂载宿主机的 `/opt/phanthy-motus/data/certs/cert.pem`，并用 `https://127.0.0.1:15678` 回传动作结果。Core 的自签证书没有 SAN，ACP 使用挂载的证书验证对端链路、跳过主机名校验，因此不需要额外的主机名别名。这份证书由同一台主机上的 Core 首次启动时生成，是唯一必需的挂载；缺少它时部署会报错。自定义部署可用 `HELIOS_CORE_CA_FILE` 和 `HELIOS_AGENT_CORE_URL` 覆盖，挂载目标 Core 的公共证书并确保回调地址可达。`ready` 只表示后端已启用，首次动作回执时才建立 TLS 连接。

就绪失败的回执包含具体的上电、急停、整机状态、规划器或关节速度原因。如果加载路点后、发送启动请求前的复检失败，清理只取消所选臂的路点，不对尚未启动的路径发 `halt`。如果已发送启动请求，则仍按制动、确认停稳、取消队列的顺序清理。缺少可识别的制动应答时，回执会给出响应字段名；不会把未知应答当作停止成功。

`arm_control` 已通过 Helios-2.1 真机画布验证。验证状态见 [VALIDATION.md](VALIDATION.md)。

### 默认原生 SDK 运动通道

标准部署和 Bot `Try it` 默认使用机身上的 iNex SDK，无需额外 Compose 文件。原生 SDK 负责加载、启动、制动、续跑和取消单臂队列，并在取消成功后用原生 `plan/query_status` 确认该臂处于 IDLE、模式为 0 且队列条数为 0。关节实测反馈、急停、运动档位准备和非抢占租约仍由 iNex WebSocket 提供，不要求打开网页。SDK 超时或退出不自动重发原命令，也不切换到 WebSocket 重发。启动日志中的 `motion_transport=native-sdk` 表示已选择该通道，实际 SDK 会话在收到动作后才建立。

在独占测试窗口进行运动验收：Driver 保留并检查 HMI 租约，但原生客户端之间是否受同一仲裁尚未验证。请确保没有其他原生运动客户端、示教或遥控同时运行。SDK 目录和机身标识所在目录默认从 `/opt/phanthy-motus/vendor/inex-sdk` 和 `/opt/inex/config` 只读挂载（容器内为 `/opt/helios-inex-sdk` 和 `/opt/helios-inex-config/machine_id`），路径可分别用 `HELIOS_INEX_SDK_DIR`、`HELIOS_INEX_CONFIG_DIR` 覆盖。**这两个挂载在部署上是可选的**：宿主机没有时 Docker 只会建出空目录，Driver 其余卡片（关节、相机、深度、里程计）照常服务，只有 `arm_control` 的 `start` 返回 `unavailable` 并指出缺哪个文件。两个挂载源都是目录而不是文件，所以缺失的路径不会在厂家自己的文件位置上留下一个同名目录。Docker 在创建容器时就固定挂载内容：补装 SDK 或机身标识后要**重建容器**，`restart` 仍会用那个空挂载。

设置 `HELIOS_INEX_NATIVE_MOTION=0` 后，手臂运动指令改走旧 WebSocket 通道，此时不需要 SDK 和机身标识。标准 `deploy/service.yml` 在创建容器时只要求 Core 回执证书存在；缺少 iNex SDK 或机身标识不影响部署，只让 `arm_control` 不可用。下方的禁用手臂运动覆盖文件用于**主动**关掉这张卡片（例如表单联调），不是缺少厂家文件时的救急手段。

原生接口的核对基线为 aarch64 的 iNexus Client SDK 1.0.3。宿主机应固定使用与控制器固件和 Driver Python 兼容、经现场验证的版本。SDK 包需同时提供配套的 `env.sh`、`inex` Python 绑定、`libinex_client.so` 和 `robot_wire.py`。替换 SDK 或升级固件前，核对路点请求、运动及取消响应和规划状态的二进制布局与单位，再复测非抢占租约、到位、停止和取消。按版本及 SHA-256 保存已验证的 SDK 包，并通过 `HELIOS_INEX_SDK_DIR` 指向对应目录。若厂商许可允许团队内部托管，可将归档放入受访问控制的 COS，以固定版本和 SHA-256 分发，校验后安装。机身标识由目标机器人提供。

### 禁用手臂运动

需要静态查看表单，或宿主机缺少手臂 SDK、机身标识或 Core 回执证书时，将 [deploy/compose.no-arm-motion.yml](deploy/compose.no-arm-motion.yml) 加在基础 Compose 后面。覆盖文件要求 Docker Compose v2.24.4 或以上，强制 `HELIOS_JOINT_MOVE_ENABLED=0`，只保留相机、udev 和 DDS 使用的挂载。标准部署文件中的三个手臂专用挂载在容器创建前被替换。单独设置环境变量只能关闭卡片运动，Compose 仍会检查基础文件中的挂载。

已有 Compose 项目在原来的 `docker compose` 命令中追加这份覆盖文件，并用原项目名更新 `rokae-helios` 服务。首次部署到缺少这些文件的机器时，从对应 PR 的仓库根目录执行，先把 `image` 换成 Bot 构建结果里的镜像完整名称。

```bash
image='<Bot 构建的 Helios 镜像完整名称>'
{
  printf 'services:\n'
  sed -e "s|__IMAGE__|${image}|" -e 's/^/  /' rokae/helios/deploy/service.yml
} | docker compose -p pr-image-rokae-helios -f - \
  -f rokae/helios/deploy/compose.no-arm-motion.yml up -d --no-deps rokae-helios
```

旧版 Compose 可使用一份生成的基础配置副本。将 `rokae-helios` 服务中的 `HELIOS_JOINT_MOVE_ENABLED` 写成字面量 `0`，并从 `volumes` 删除目标为 `/run/helios-core-ca/cert.pem`、`/opt/helios-inex-sdk` 和 `/opt/helios-inex-config` 的三条长格式挂载。用 `docker compose -f <配置副本> config` 检查这三个目标已移除，然后沿用原 Compose 项目名更新该服务。

## 腰部 `waist`

body 组为四轴：j1–j3 是升降电机，j4 是腰部偏航（固定接线）。

| 动作 | 参数 | 说明 |
|---|---|---|
| `status` | 无 | 只读：角度、速度、上电、`robot_mode`、急停、控制权持有者、软限位 |
| `power_on` / `power_off` | `confirm_move=true` | 只切换 body 电源组；不可中断 |
| `move_waist_absolute` | `j1..j4`、`speed`、`confirm_move=true` | 绝对角度（度），留空轴保持当前角度 |
| `move_waist_relative` | `j1..j4`、`speed`、`confirm_move=true` | 相对偏移（度），留空按 0 |
| `set_leg_height` | `height`、`speed`、`confirm_move=true` | 高度 0–100 线性插值 j1..j3（默认 0 为 `-65, 130, -65`，100 为 `0, 0, 0`），j4 保持 |
| `home_leg_lift` | `speed`、`confirm_move=true` | 升降回高度 0 |
| `rotate_waist_absolute` / `rotate_waist_relative` | `angle`、`speed`、`confirm_move=true` | j4 绝对角度或相对偏移 |
| `home_waist_yaw` | `speed`、`confirm_move=true` | j4 回 0° |
| `request_stop` | 无 | 中断当前运动；终态由原动作的 ACP 回执报告。打断（`on_interrupt_all` / `on_interrupt_motion`）也调用它，没有在动时返回 `idle` |

所有动作共用一个 `speed`，整数 5–30%，默认 10%。单次位移上限：`move_waist_*` 20°，其余预设 180°；按行程计算，例如偏航从 −150° 到 +60° 行程 210°，即使两端都在软限位内也会拒绝。每次运动都读取控制器 `robot/get_soft_limits(part=BODY)` 校验目标。运动超时按行程估算：`10 s + 2 × 行程 / (nominal_speed_deg_s × speed%)`，上限 `max_motion_timeout_s`（默认 300 s）；`nominal_speed_deg_s` 默认 10（保守估计值，偏低只会让超时更宽松），需在真机实测 j4 速度后校准。以上参数都在 `config.yaml` 的 `waist` 段。

腰部和 `arm_control` 使用同一个 `InexJointController`，进程内同一时间只持有一个 iNex 会话：手臂运动期间请求腰部动作会立即失败并说明会话被哪个部件占用，反之亦然。卡片同时声明 `x-resource: [arm, waist, leg]`，让 ACP 在排队层面就串行化两者。外部 HMI 客户端持有控制权时动作同样被拒绝，不抢占。

运动要求 body 已上电、`robot_mode` 为 WholeBody(3) 或 BodyOnly(4)、无急停、规划器空闲且静止；`power_on` 允许控制器处于未上电状态。运动失败、超时或被 `request_stop` 中断时，先制动、确认停稳、取消队列，再释放控制权；清理未确认时回执为 `error` 并带原因。制动、取消和停稳确认不依赖控制权：运动中控制权被其他 HMI 客户端取走或心跳失败时，本卡仍会发送制动。body 碰撞检测与安全监控属于厂家配置，本卡不启用。

`status.state` 取值：`ready`（可运动）、`running`、`not_ready`（空闲但不可运动，如 `robot_mode` 不是 3/4，原因见 `not_ready`）、`unpowered`、`fault`、`unavailable`（后端未配置或 HMI 不可达）。

释放控制权时，厂家 iNex 服务端可能数秒才应答 `session/release`，本驱动最多等 12 s。超时不改变已完成动作的回执：结果仍为 `completed`，附 `release_warning`。若 HMI 仍保留租约，下一次动作会以“控制权已被占用”拒绝，不会抢占。`arm_control` 同样适用。

真机记录（旧独立驱动，ms-1826，镜像 `release.261221.2a3da6f`）：上电、升降、90° 偏航、回零、下电均已完成；未覆盖 180° 偏航和运动中中断。合并后的实现需重新验收。

## 数据与单位

### 急停与上电状态

`estop` 通过 `/rokae_helios/state/estop` 发布 `data/json`。查看急停状态前先核对 `source`。当它为 `override` 时，即使显示 `online`，也不能据此判断运动控制器的急停状态。

| 字段 | 含义 |
|---|---|
| `source` | `deployment` 表示当前订阅地址与启动时的部署地址一致（优先使用 `HELIOS_STATE_URL`），`override` 表示地址不同。停止或断连时仍标记所选地址的来源，不代表连接有效。 |
| `is_estop` | iNex 硬件急停来源。按 iNex 1.0.9 的 `safety/estop_status` 消息中 `params.source_mask` 第 1 和第 2 位解析 |
| `is_remote_estop` | iNex 软件急停来源。按同一来源掩码的第 0 位解析 |
| `is_power_on` | iNex `robot/system_status.powered_mask` 报告双臂、躯干、头部中有任一部件上电 |
| `work_time` | iNex 控制服务连续运行时间，单位为秒。每 10 秒只读查询 `system/uptime`，按整数请求 ID 匹配回复，读取 `result.system_uptime_s`。两次查询间按接收后经过的时间递增。回复无效、断连或连续 30 秒无有效回复时返回 `null` |
| `state` | `online` 表示有有效急停状态且未触发。`estop_active` 表示 iNex 报告整体急停，包含未归入前两个来源的触发。其他值表示等待、失联、数据过期、无效或停止 |

急停和上电状态流各自检查数据新鲜度。超过 `config.yaml` 中的 `estop_stale_timeout_s`（默认 1 秒，约 10 个实测平均周期）未收到有效消息时，清空对应值并重连。`state` 只反映急停流，`work_time` 为 `null` 表示运行时间不可用。硬件与软件来源位来自 iNex 组件，非零掩码尚未实机对照，详见[验证记录](VALIDATION.md#estop)。底盘控制器状态由其独立接口提供。

### 里程计

- `/{namespace}/loco/state`（`data/json`）显示原厂 `position=[x,y,null]`、
  `rpy=[null,null,yaw]`、`velocity=[vx,vy,null]` 和 `yaw_speed`。位置采用米，
  yaw 采用弧度。`position` 和 `rpy` 来自 VMR SDK 的 `odometry.odom_state`。
- `/{namespace}/state/odom`（`state/odom`）提供 `motus.odom/1`。`pose` 采用同一原厂位姿，
  参考系为 `/{namespace}` 命名空间下的 `odom → chassis_planar`。标准报文用平面模型
  的 `z=0` 和 yaw 四元数表达。`twist=[vx,vy,null,null,null,wz]` 仍来自底盘 WebSocket。
- 卡片持续采样。画布停卡或启动时保留原厂坐标，Driver 退出时关闭两路订阅。
  断线、过期或 SDK 缺失时相应数据为空，两路反馈独立判断状态和接收时间。

### 关节与电池

`joints` 只发布一条流 `/rokae_helios/state/joints`（`sensor/skeleton`）：每轴 `q`（rad）、`dq`（rad/s）、`motor_torque_nm`、`gravity_torque_nm`（Nm），按名称匹配 URDF；另含连接状态 `state` / `available`、`message`、数据年龄、接收时间和 `torque_status`。

| iNex `joint/state` 分组 | URDF 关节 | 轴数 |
|---|---|---|
| `pos.left_arm` | `left_joint_1..7` | 7 |
| `pos.right_arm` | `right_joint_1..7` | 7 |
| `pos.waist` | `body_joint_1..4` | 4 |
| `pos.head` | `head_joint_1..2` | 2 |

位置保持厂家原始弧度值，不改零位、符号或限位。独立 `joint/scope` 流提供电机反馈力矩和模型重力矩，单位 Nm；头部未报告重力矩时为 null。两路流分别判断过期，不宣称同步采样。电机反馈不是关节力矩传感器读数，尚未通过实际加载校验，详见 [TORQUE_INTERFACE.md](TORQUE_INTERFACE.md)。

`battery` 发布 `/rokae_helios/state/battery`（`data/json`），从底盘 `UiDatagram.robot_base.data_pool.multi_battery_info` 解码。输出采用与 G1 电池卡相同的扁平写法：所有值都是顶层字段，每块电池以 `battery_1_` / `battery_2_` 为前缀。官方 Core 的日志视图每个字段一行，监控页"最新"模式每个字段一格。示例（数值仅作格式说明）：

```json
{"battery_1_soc": 98, "battery_1_voltage": 53.26, "battery_1_current": 0,
 "battery_1_cell_vol_min": 3.515, "battery_1_cell_vol_max": 3.589,
 "battery_1_temperature_min": 25, "battery_1_temperature_max": 25, "battery_1_cycle": 10,
 "battery_1_remaining_capacity": 17346, "battery_1_full_charge_capacity": 17700, "battery_1_state": "online",
 "battery_2_soc": 98, "...": "battery_2_* 同上",
 "state": "online", "message": "两块电池状态正常", "age_ms": 250, "timestamp_ms": 1795165967411}
```

| 字段 | 单位 / 含义 |
|---|---|
| `battery_1_*` / `battery_2_*` | 前缀为厂家编号 1 / 2，尚未核对物理左右位置 |
| `battery_N_soc` | %；0 是有效数值 |
| `battery_N_voltage` | 总电压 V，由原始 mV 换算 |
| `battery_N_current` | 原始电流 mA，保留符号；不据此推断充放电 |
| `battery_N_cell_vol_min` / `_max` | 单体电压范围，V |
| `battery_N_temperature_min` / `_max` | 当前帧 BMS 最低 / 最高传感器温度，°C |
| `battery_N_cycle` | 循环次数 |
| `battery_N_remaining_capacity` / `battery_N_full_charge_capacity` | 剩余 / 当前满充容量，mAh，不是设计容量 |
| `battery_N_state` | `online`、`not_reported`、`invalid_soc`，或整体停止/过期状态 |
| `state` / `message` | 整体状态：`online`（两块有效）、`partial`（仅一块）、`idle`、`stale`、`reconnecting` 等 |
| `age_ms` | 距离最近一次有效电池报文的毫秒数 |

缺失值保留 null，不补零。不推断 SOH、设计容量或充电状态。单体电压尺度依据实机原始值和总压一致性，仍需厂家明确单位确认。BMS 版本字符串仍会解析校验，但不再发布。协议、来源及限制见 [BATTERY_INTERFACE.md](BATTERY_INTERFACE.md)。

关节默认 1 秒、电池默认 3 秒无有效报文即过期。断线、无效、过期或停止时清空相应数据；无关报文不刷新有效期。关节流的 `received_at_ms` 是 Driver 接收时间；`timestamp_ms` 是发布时刻。没有厂家采样时间，无法仅凭接收计数排除控制器内部数据冻结。

### 视觉导航底盘伺服 `base_servo`

**部署前先核对关闭路径。** 已核对的 Core 停止接口只留 5 秒，移除或重新部署可能强制删除容器，均可绕过 Compose 宽限。若无法限制这些操作并保证受控关闭至少 65 秒，保持实控关闭。见[人工恢复与关闭服务](#人工恢复与关闭服务)。

模型工具列表只提供 `pause` 与只读 `info`。画布通过驱动直接调用 `start`、`stop` 和 `info`。实控启用、恢复、重试停车和解除锁定须由获授权的现场人员核实条件后直接调用。工具列表只限制模型能看到的动作，仍需限制驱动接口的直接访问权限。

把同一个前视 `camera_rgb` 实例同时接给 `vop` 与 `visual_depth`，将检测结果、深度图和本底盘 `loco_state` 的 `state/odom` 接到 ActuCore `navi`。从 Navi 的 `cmd` 输出（端口 0，`control/velocity`）单独连到本卡。不要同时接入速度预览卡。原生深度与 RGB 是不同光学来源，直接接入前须做时间同步和空间配准。应在目标范围内独立核验深度、视场角及车体净距。

- `info` 在未启动时就提供 `control_interface`。接收 `motus.control/1` 的六轴 `twist`，顺序为 `vx vy vz wx wy wz`，坐标系为 `base_link`。只接受前进速度 `vx`（m/s）和左右偏航 `wz`（rad/s），禁止横移和倒车。输入源为官方 `mcp__actucore__navi`。
- 工具的 `topic_in.default_topic` 和 `info.input_topic` 给出部署指定的话题。Core 按 `control/velocity` 接线，只传入话题，不验证发送方。VLA 和头部输出不适用。缺省话题为 `/actucore/navi/cmd`，定制时将 `HELIOS_SERVO_NAVI_TOPIC` 或 `servo_navi_topic` 与上游配置为同一绝对话题。确保该话题只有一个获准的发布者，帧内来源不提供身份认证。
- `start(input_topic, dry_run, confirm_motion, confirm_controlled_shutdown)` 仅允许部署指定的话题，也接受单元素 `input_topics`。多话题、话题不符或两种写法冲突时在订阅与申请控制权前拒绝。每次 start 默认 `dry_run=true`，不占底盘、不启动 SDK 工作者。项目启动后先核对 `info`，再由 Navi 选择目标并执行 `navigate_to`。本卡不发起目标搜索。画布自动启动默认空跑。切换实控前先取消旧目标，单独停止空跑会话，确认 `idle` 后按原话题显式启动实控。等待 `ready` 后才允许发送新目标。3 秒内没有首个有效帧会退出控速。
- 实控启动立即返回 `loading`，表示正在核对静止反馈和控速准入。此时不接受速度。轮询 `info` 直到 `ready` 再发目标。停止请求返回 `stopping` 时仍保留底盘占用，停稳并交权后才返回 `idle`（暂停为 `paused`）。会话故障和物理停车分开判断，`pause` 保留故障。
- 正常到达时 Navi 先发零速帧，随后静默。收到该帧且停稳交权后伺服进入 `paused`，目标是否到达以 Navi 结果为准。若末帧丢失或仅取消上游，最后一条非零命令可能到期。此时 `state=error`、`error=command_expired` 表示速度流异常结束，父进程和 SDK 工作者先发现到期均按此报告。若 `zero_accepted`、`released`、`stop_confirmed` 均为真，已确认停车与交权。保留故障供排查，显式 `stop` 确认故障后方可重新启动，不可直接 `resume`。
- 仅在零速与交权均获 SDK 确认且新鲜反馈持续停稳时，`stop_confirmed=true`。`stop_confirmed=false` 表示尚未确认停车。若最终为 `stop_unconfirmed`，即使已收到零速和释放回执也保持锁定，按下文人工核验。`stop_confirmed=null` 不提供物理停稳证明。无论会话状态如何，都不能用单个状态名代替回执与反馈。
- 只接受官方 Navi 的单帧六轴速度消息。顶层字段限于 `schema`、`source`、`seq`、`stamp_ms`、`obs_stamp_ms`、`ttl_ms`、`priority`、`mode`、`dof`、`values` 和可选的 `control_interface` 原样回显。每帧检查来源与允许的字段。官方 Navi 在首帧及此后每 50 帧回显协商描述，仅在携带时比对完整内容。拒绝 `chunk`、`gripper` 等扩展，只报告首个字段名，超长或非标准标识符以 `<invalid>` 代替。未协商的扩展字段、不同的描述、倒车、非零侧移或超出协商上限的原始请求均拒绝。该输入约束在步长处理前生效，避免将异常请求截成一次合法前进。ControlSink 负责帧格式、时效、同会话序号、仲裁、步长及输出硬限位。恢复后保留上一会话的序号下限，突发缓存按待提交帧序号更新。
- 官方 Navi 的 `control_stream.negotiate.ttl_ms` 按两个周期协商指令有效期。10 Hz 下每周期 100 ms，本卡将指令上限和断流看门狗均限定为 200 ms。超过此值的指令被拒绝，较短有效期和观测剩余时间优先生效。200 ms 是软件时限，不能据此推断物理制动时间。允许的未来时差仍为 30 ms。每步按相对移动的线加速度 0.4 m/s²、角加速度 45°/s² 除以 10 Hz，分别限制为 0.04 m/s 和约 0.07854 rad/s。突发非零帧仅保留最新候选，零速优先。实控进程沿用相对移动的 SDK 刷新频率，每次写入前检查剩余有效期。过期或断流不续发旧速度。
- 空跑默认按 Navi 的 500 ms 上限检查观测。实控须按本机链路核验并显式配置 `servo_max_obs_age_ms`（整数，100 < 值 ≤ 500）。以非零帧提交时刻减 `obs_stamp_ms` 计算年龄，含排队时间。剩余观测有效期须大于一个 10 Hz 周期（100 ms），否则拒绝本帧，不续期、不重放缓存。以 500 ms 为例，年龄达到 400 ms 即拒绝非零帧。零速不受该余量要求限制，仍做协议与时效校验。通过检查后，真实可执行时长仍取指令与观测剩余有效期的较小值。
- `info.peak_obs_age_ms` 为本次启动或恢复后提交的非零候选帧最大观测年龄，无样本时为空。`dropped` 统计已判定过期、重复或乱序等丢帧，其中因观测余量不足丢弃的非零帧计入 `obs_drops`。`rejected` 统计契约、限值拒绝与提交被中止的帧。`first_rejection` 只保留首次拒绝或中止原因，不被日常丢帧占用。突发时被替换的待提交帧没有提交判定，不能用接收数减去通过数推算拒绝数。Navi 可能在上游忽略旧观测或发出零速。未收到非零帧时需同时检查视觉输入与 Navi 决策，不能只凭零拒绝判定时效合格。
- `pause`、`stop` 和系统运动中断先阻断新帧。执行中受理暂停或停止会返回 `stopping` 与 `action_id`。Core 工具和启用等待的中断钩子可按编号等待 ACP 终态。画布或人工直调仍须轮询 `info`。空跑完成只表示会话暂停或结束，`stopped=false`、`stop_confirmed=null`。实控时检查 `zero_accepted`、`released`、`stop_confirmed`，后者要求新鲜实测速度为零且位姿持续稳定。工作进程用独立管道返回零速与释放回执。缺失回执时，即使进程已经退出也保持锁定。空跑不产生物理停稳证明。`accepted` 为通过检查的帧数，`output` 为限幅后的输出，`acknowledged_writes` 统计 SDK 明确接受的循环写入（含循环内零速，不含退出时的零速）。运行中由下一次请求带回，正常终报补齐最后一次。缺失终报时只能作为已确认的下限。三者均不能证明到达。
- `resume` 仅用于已暂停的会话，重新准入并丢弃旧帧，保留上次接受的序号下限。停止后重新 start。先取消上游旧目标。实控期间，参数无效、无位移且无转角、已有移动或停止任务、已有未确认停车故障的移动请求均不会中断伺服。显式 `stop_move` 可请求中断，完成条件见下文。通过上述检查的定时或相对移动请求会中断伺服并拒绝本次移动，确认停稳后由调用方另发新目标。伺服占用期间 `base_drive.info.state=reserved`，包括准入、停车和故障锁定阶段。实际运动状态看里程计。
- 伺服占用底盘时，`loco_relative_move.stop_move` 和 `base_drive.stop_move` 只通知当前伺服会话停车，不启动另一个 SDK 进程。受理返回 `stopping`、`stopped=false` 和 `action_id`。按该编号等待 ACP。仅当零速、交权、持续停稳均已确认且持久互锁成功清除时，才上报 `completed` 和 `stopped=true`。这只确认该次停车，导航目标是否到达另查 Navi。
- 上述四个入口按会话分别回报，允许暂停和停止并发，最终以停止为准。伺服动作保留会话故障，两张移动卡只报告停车结果。等待物理证据最多 30 秒，不延长指令有效期。等待超时、未取得控速权或证据不足均按 `error` 和 `stopped=false` 处理，另查 `base_servo.info`。仅等待超时不会释放底盘或触发补发。同一会话同一入口的待处理请求不重复受理。关闭或恢复中的请求不创建新的等待项。仅有故障互锁时移动卡拒绝停车，伺服卡返回当前状态。切勿用重复的 `stop_move` 代替人工恢复。
- VMR 客户端连接超时沿用同机型的 3000 ms。实控的申请、循环写入、退出零速与交权共用一个 `servo_call_timeout_ms`，须显式配置现场核验的整数毫秒值，范围为 1 至 100。上限取 Navi 一个周期，不能直接套用非连续移动的 3000 ms。若唤醒或释放需要更长时间，保持实控禁用，不能靠拉长速度写入超时来适配。速度写入返回时超出调用预算或指令已到期，立即转入停车，禁止补发。
- 父进程等待每次控速申请后续握手最多 4 秒，允许慢返回和唤醒退避。获准后重新检查实测速度、位姿漂移和取消状态。循环期间请求中断 1 秒后关闭命令通道，独立终报管道最多再等 7 秒供零速和交权完成。上述等待不延长 200 ms 指令有效期。正常终报通过 `info.sdk_peak_ms` 给出各阶段最高用时（毫秒），键为 `acquire`、`write`、`zero`、`release`，未调用或未收到终报的项不填。
- 工作进程启动首包限时 6 秒，启动超时和提前退出分别报 `worker_startup_timeout` 和 `worker_startup_failed`。若控速申请返回拒绝且最新健康反馈明确处于电机唤醒状态，沿用相对移动的 8 秒申请窗口和 0.5 秒重试间隔。每次申请须重新确认未取消、反馈新鲜、速度为零和位姿稳定。只重试明确返回 false 且有唤醒证据的申请。普通拒绝、抛出超时异常或未知故障均不再申请。取得控速后只在最初 2 秒内容忍已知唤醒状态，尚未观测到运动时最多 4 秒。调度心跳单独出现不算电机唤醒。
- 定时或相对移动确认停车后，下一次伺服准入可沿用同一底盘最近一次工作进程回报的静止通知。新的报告覆盖旧值，不取并集。仍须有新鲜的电机唤醒码，未知通知、严重故障和过期健康反馈均阻止运动。收到新的零级样本后以该样本为准。
- `stop_basis=refused` 表示申请明确返回拒绝。若唤醒重试因反馈过期或位姿漂移终止，`error` 保留 `stale_feedback` 或 `stationary_feedback_required`，没有其他故障时才显示 `control_refused`。禁止向可能属于其他控制方的底盘补发零速。排除反馈故障、核实无速度写入、无控制权遗留且底盘静止后可调用 `recover(confirm_control_free=true)`。此操作只读，成功后回执及 `stop_confirmed` 仍为空。
- 已调用控速申请但发生超时、异常或回执类型错误时，底盘可能已交权。原工作进程不再重试申请，不进入运动循环，立即尝试零速与交权。两项回执和新鲜停稳反馈齐备后上报 `acquire_error`，需要显式停止并重新启动。任何一项无法确认时保持 `stop_unconfirmed` 锁定。
- 同一进程出现 `stop_unconfirmed` 且存储正常时先保障现场安全。确认原进程已退出、排除其他控制方、允许本次停车和交权后，显式调用 `retry_stop(confirm_exclusive=true)`。受理后返回 `stopping` 与 `retry_id`，按下文查询终态。两项回执齐全时仅复查反馈，否则复用相对移动的 `stop_only`，只发零速并尝试释放，不申请控速、不接收速度流。普通停止、中断和退出均不会自动重试。
- `stop_basis=released` 表示零速和交权均获确认，仍须通过停稳复查。`at_rest` 只说明工作进程观察到静止，底盘仍锁定。此时须另行独立核实控速已释放且底盘静止，再用上述只读 `recover` 复查。成功时标记 `verified_free`，`zero_accepted`、`released` 和 `stop_confirmed` 均为 `null`。新一次 `retry_stop` 受理后，先前的 `at_rest` 失效。重试未取得终报时不能沿用旧静止证据解锁，查看 `recovery_error`。
- 停服时在原关闭预算内等待已受理的只读恢复完成，超时按未确认处理。恢复与正常停车均限时 2.5 秒复查，要求至少 1 秒连续的新鲜零速度和稳定位姿。失败保留底盘互斥，排除问题后可显式重试。成功只回到 `idle`，旧目标不会恢复。禁止自动解锁或通过重启绕过检查。
- 里程计的可用状态只表示可读。实控沿用相对移动的 300 ms 时效上限，分别检查位姿、速度，任一路超时即拒绝或停车。先在静止和空跑时记录两路更新间隔及最大年龄，确认静止速度能回到零。若不达标，保持实控关闭并检查数据源。

#### 人工恢复与关闭服务

服务在已有持久卷中独占 `/var/lib/helios-teach/navi.pending`，与示教数据库分开。启动控速子进程前同步写入标志。确定未申请控速、已确认零速交权并停稳、或完成下表的人工核验后才清除。升级和重建必须保留同一数据卷，禁止手动清空标志。之前未实现此记录的版本须在升级前另行确认停稳和交权。

- 若启动时记录未清，`info` 显示 `stop_unconfirmed` 和 `stop_basis=restart`。即使禁用伺服，仍阻止三张卡运动。先独立核实旧进程已退出、底盘静止且控制权空闲，再调用只读 `recover` 复查新反馈。此时禁止用 `retry_stop` 发指令。
- 若 `stop_basis=storage_error`，先检查持久卷、写权限和重复驱动实例。保持现场保护和底盘锁定，独立确认停稳及交权后修复存储，通过受控关闭流程重启。此记录只能阻止再次准入，强制移除时仍须依靠独立断流保护停车。

仅限获授权的现场人员在满足上述条件后使用 Agent Core 的 `POST /api/mcp/<mcp_id>/call`。选择当前驱动实例，正文为 `{"tool":"base_servo","arguments":{"action":"info"}}`，读取返回内容中的状态。人工动作使用同一入口，按下表替换 `arguments`。驱动原始工具声明完整的动作和确认参数。Core 按 `x-action-params` 拆分给模型的工具仅包含 `pause` 和 `info`。该直接接口不登记 ACP 等待项。

| 已独立核实的条件 | arguments | 结果核对 |
|---|---|---|
| 本次运行内停车未确认、存储正常、原控速进程已退出且本次排他停车已获准 | `{"action":"retry_stop","confirm_exclusive":true}` | 记录返回的 `retry_id`，轮询同一实例的 `info`，每次核对编号。仅当状态为 `idle` 且零速、交权和停稳均确认为真时成功 |
| 明确拒绝且未写入、仅有静止证据或重启遗留记录，已独立核实停稳及控制权空闲 | `{"action":"recover","confirm_control_free":true}` | 同步复查反馈，成功返回 `idle`。明确拒绝保留 `refused`，静止或重启恢复标记 `verified_free`。三种情况下 `stop_confirmed` 均为 `null` |

重试编号保留到下一次受理重试、只读恢复或新会话。编号缺失或变化、超时、响应丢失、返回 `error` 均不得推定成功，禁止自动重发。保留现场保护，核对 `recovery_error` 和控制权。

停服务前先取消上游目标并停止本卡及其他执行卡。实控后核实零速、交权和持续停稳，任何一项未知均不得靠容器操作恢复。驱动关闭时先拒绝新伺服会话和恢复，并通知伺服停止，再按原顺序清理各卡和 ROS。公共框架会记录单卡停止异常并继续清理。若伺服线程未按时退出或停车未确认，珞石入口在清理完成后以非零状态退出。退出码 0 也不能证明现场停稳。强制终止可能丢失回执。重启后用持久化记录恢复伺服互锁。

标准 `deploy/service.yml` 默认关闭实控，沿用 30 秒关闭宽限。启动时读取的正整数秒数见 `info.servo_stop_grace_s`，缺失或无法解析时为 `null`。此值只反映驱动收到的配置，须另行核对 Compose 实际宽限及停服调用方。`HELIOS_SERVO_STOP_GRACE_S` 同时设置整个服务的 Compose 宽限及驱动读取的秒数。即使伺服关闭，显式配置低于机械臂所需的 30 秒或格式无效时，驱动启动会打印一次 `WARNING`。驱动无法修改已生效的容器时限，操作机械臂前须修正部署配置并核对实际宽限。获准实控时须设为至少 65 的整数，覆盖机械臂 30 秒、停车重试 30 秒及调度余量 5 秒。重试等待含子进程 25 秒、反馈复查 2.5 秒与启动清理余量 2.5 秒。正常退出无需等满。

**外层限制**　已核对的 [Agent Core 驱动管理接口](https://github.com/4paradigm/phanthymotus/blob/f807940216e40247652095858c99411080be1439/agent-core/src/api/drivers.py#L573-L595)停止容器只给 5 秒，移除及[重新部署](https://github.com/4paradigm/phanthymotus/blob/f807940216e40247652095858c99411080be1439/agent-core/src/api/drivers.py#L439-L457)可能强制移除容器。仅修改 Compose 不能延长这些路径。现场须核对实际版本、限制此类操作并保证正常关闭路径至少留足 65 秒。无法保证时保持实控关闭。

**实控启动与恢复**　启动时指定 `dry_run=false`。每次实控 `start` 和 `resume` 均要求现场人员分别确认本次运动获准（`confirm_motion=true`），以及已限制短超时停服、强制移除和重部署，已核实受控关闭时间和底盘独立失联停车（`confirm_controlled_shutdown=true`）。只传旧版运动确认会在订阅和占用底盘前被拒绝。两项都必须为布尔真值，不继承上次确认。禁止将它们固化到自动启动参数中。驱动无法验证平台权限或拦截强制删除。

**实控限制**　发布配置 `servo_motion_enabled: false`。`info.limits_profile=configured` 表示四项限值均显式配置且通过参数校验，实控关闭时也可核对。`dry_run` 表示未配齐或校验失败，仅供空跑协商，缺省值为 0.1 m/s、0.25 rad/s、500 ms。另查 `motion_enabled` 判断部署是否允许申请实控，查 `dry_run` 判断会话模式。以上字段均不证明已完成现场标定。只有在独立验证 VMR 排他、底盘自身断流停车、健康和急停、可用空间、反馈时效和制动距离后，才可在经批准的部署配置中启用并明确设置 `servo_max_linear_m_s`、`servo_max_angular_rad_s`、`servo_max_obs_age_ms` 和 `servo_call_timeout_ms`。两项速度限值还受定时移动和相对移动速度上限约束。若显式配置的任一速度上限被调低，`info.limits_clamped=true`。实际前进和偏航上限见 `info.control_interface.limits.upper` 的第 1、6 项。伺服、定时移动各有独立开关，开启其中一张卡不会启用另一张。没有通过画布永久开启实控的选项。直接调用的并发保护仅覆盖同一进程的定时移动、相对移动和本卡。外部导航、回充、跟随或其他 Driver 仍须独立排除。SDK 调用挂起或整机断电时，软件看门狗无法保证物理制动。

**升级前核对开关**　标准部署中，`HELIOS_SERVO_MOTION_ENABLED` 未设置或为空时沿用 `config.yaml` 的 `servo_motion_enabled`，发布值为 `false`。非空环境变量覆盖文件，仅 `1` 申请启用，`0` 或其他非空值均禁用。旧部署若曾将文件开关改为 `true`，升级后该设置可能生效。现场条件未核实前显式设为 `0` 并检查 `info.motion_enabled=false`。

关闭宽限不足 65 秒时即使开关打开也禁止实控。以下四项可在空跑时预先核对，包括 `HELIOS_SERVO_MAX_LINEAR_M_S`（m/s）、 `HELIOS_SERVO_MAX_ANGULAR_RAD_S`（rad/s）、`HELIOS_SERVO_MAX_OBS_AGE_MS`（ms）和 `HELIOS_SERVO_CALL_TIMEOUT_MS`（ms）。四项限值为空时沿用文件配置。未明确配置两项速度限值、观测年龄上限及 SDK 调用超时，或数值非法时保持空跑，检查 `info.config_error`。启用后仍须核对 `info.motion_enabled`、实际限值和本次两项人工确认。切勿用定时移动开关或空跑示例值替代现场确认。

### 定时移动 `base_drive`

`move` 以恒定机体速度 `vx`（m/s，前为正）、`vy`（m/s，左为正，需另行开启横移）、`vyaw`（°/s，逆时针为正）移动，目标为速度×`duration_s`。做法与启元 Q1 的 `loco` 相同：纯开环，发令时长在动作前按标定算好，途中不用反馈决定停车或修正。详见 [CHASSIS_MOVE_INTERFACE.md](CHASSIS_MOVE_INTERFACE.md)：

- 标定按前、后、左、右、左转、右转分开，共两层。基础模型（速度比例、加速度、减速度、停车延迟）按速度和距离换算发令时长；在此之上，把某个速度下实测的误差（实测−目标，米或度）填进 `error`，下次发令时长按差值补偿，不同速度之间线性插值。
- 配置写在 `config.yaml` 的 `chassis_calibration`，或部署时用 `HELIOS_BASE_DRIVE_CALIBRATION` 传同样结构的 JSON（优先）。例如前进 1 m/s 多走 8 cm、左转 90°/s 少转 4°：`{"forward":{"error":[[1.0,0.08]]},"turn_left":{"error":[[90,-4]]}}`。
- 默认标定：平移由 2026-12-21、22 的 41 次真机动作（1～7 m）拟合，以激光定位为准，四个方向共用一组值，其中横移只实测过 1 m/s × 1 s，其余沿用前后方向的结果；转弯由 2026-12-22 的 25 次转弯重新拟合，以里程计×1.081（与底盘三路陀螺仪之比）为准。转弯时激光定位会漂移，不要用它标定转角。
- 实测覆盖到平移 1.5 m/s、转弯 180°/s。实际车速会超过 1.5 m/s 的动作，发令时长是外推值，先在空旷场地实测。
- 刹车距离长：发零速（包括 `stop_move`）后，1 m/s 还会滑约 1.1 m，1.5 m/s 约 2.3 m。
- `HELIOS_BASE_DRIVE_CALIBRATION` 写错时不影响驱动里的其他卡片，只是本卡拒绝 `move`，原因见 `info` 的 `calibration_error`。
- 底盘唤醒和轮子转向期间（最长约 2.7 s）不计时，按里程计的起步行程反推真正起步的时刻，从那一刻开始计时。
- 停稳后返回实测位移和误差（定位优先，否则里程计），用于标定。开环无法修正每次加速快慢的差异，速度越高、时间越短越明显；要求终点准确时用 `loco_relative_move`。

运动默认关闭：部署时设置 `HELIOS_CHASSIS_MOTION_ENABLED=1`（横移另设 `HELIOS_CHASSIS_ALLOW_LATERAL=1`），变量为空时按 `config.yaml`。速度上限 `chassis_max_linear_m_s`（`vx` 与 `vy` 的合速度）为 1.5，`chassis_max_angular_deg_s` 为 180，都是真机测过的最高速度，只能调低。单次时长上限 `chassis_max_duration_s` 默认 12 秒，即真机测过的最长动作；确需更久时在 `config.yaml` 里放宽，最多 3525 秒。动作在独立 SDK 子进程中执行，连接、底盘唤醒和刹车码容忍、获取控速重试、零速与释放确认、`stop_move` 异步确认和未确认停车锁存都与 `loco_relative_move` 共用同一套实现（`relative_move_worker.serve`）。两张卡互斥：一张在走或在停时，另一张的 `move` 被拒绝。

### 相对移动

`move` 的 `x_m`、`y_m`、`yaw_deg` 至少一项须非零。空参数或全零请求在申请底盘前拒绝，停车须用 `stop_move`。

`move` 保持起始朝向平移 `x_m`（前）/ `y_m`（左），停稳并把位置修正到 3 cm 内，再转 `yaw_deg`（逆时针为正，最多 ±360°），停稳并把角度修正到 1.5° 内。修正合计最多 5 次；只有转向本身使位置偏出 3 cm 时，转完才会再平移。每段沿固定方向逼近，不在段内反向；超调先停稳，再由下一次修正补回。

起步时线速度限制为 0.06 m/s、角速度为 6°/s（仍受配置上限约束），观察到运动后再逐渐提速。接近目标时，指令速度只随实际剩余距离平滑下降，加速和减速均限制变化率；最低运行指令恢复为 0.02 m/s / 2°/s（配置上限更低时服从配置）。不再用滞后的实测速度反复扣减制动距离，避免“测得快 → 指令骤降至近零 → 测得慢 → 又加速”的段内停走。只有实际位姿进入到位容差，才结合观测速度在容差内选择发零速的位置：平移瞄准离目标约 1 cm 处发零速（实测零速后滑行 0–6 mm，此前停在差 2–2.5 cm 的容差边缘）；若停稳后测得的滑行超过 1 cm，之后的修正按该滑行距离提前发零速。完成仍以停稳后的 3 cm / 1.5° 判定，必要时做有界修正。

电机唤醒、车轮转向和反馈量化都会增加“首次发令到首次运动”的时间，不能把这段时间内的指令积分当作已走距离。唤醒期间底盘短暂报 1 级的唤醒码（电机休眠、未使能、刹车，如 2/2）：起步后 2 s 内容忍；若底盘尚未开始动，最多容忍到 4 s。起步前底盘在 0 级时已存在的提示码（例如未定位时的 0/1、4/1、311/1）在唤醒期间一并容忍；其他新出现的异常码仍立即停车。上一个动作刚停车时底盘会保持刹车（1 级、2/2）超过 4 s：这与唤醒前的状态相同，只要异常码都在唤醒码和已知静止提示码之内就直接起步，按上面的唤醒规则处理。卡片把上一个动作最后一次 0 级时的提示码交给下一个动作，所以连续发令不会被拒绝；只有出现其他 1 级异常码且不知道静止提示码时，才最多等 4 s 让底盘回到 0 级（期间不发运动指令）。结果中的 `startup_time_s` 记录这段起步时间，`response_delay_s` 保留为兼容别名；它仅用于诊断和保守的静止观察窗口，不用于预测到位。仿真另外覆盖低速死区和低频、量化位姿反馈，检查非零指令期间的实际停顿；死区数值是测试假设，真实速度响应仍需用最终镜像测量。

伺服占用底盘期间按[伺服停车规则](#视觉导航底盘伺服-base_servo)处理。以下说明适用于相对移动本身。

`stop_move` 发送取消信号，打断（`on_interrupt_all` / `on_interrupt_motion`）也调用它。空闲且无停车故障时直接返回 `idle`。异步停车受理后立即返回 `stopping` 和 `action_id`，停止在后台完成后经 ACP 上报（`x-completion` 包含 `stop_move`）。只有收到子进程确认 SDK 接受零速和释放控速的结果，完成结果才是 `idle`；仅进程退出不代表确认停车。停止最多留 10 s 给在途 RPC、零速和释放调用，仍未退出则强制结束，完成结果为 `error`。零速/释放失败、缺失结果或被强制结束后，卡片保留未确认停车故障，拒绝新 `move`；再次调用 `stop_move` 会启动只发送零速并释放控速的恢复进程，确认成功后才解除故障。恢复过程不获取运动控制、不发送非零速度，也不依赖定位或异常状态订阅。SDK 拒绝零速或释放时（本进程未持有控速，例如 `set_third_speed_ctrl` 被拒），改由底盘自身确认：里程计（无则定位）1 s 内位移不超过 5 mm、航向变化不超过 0.5° 即视为已停车，结果中 `stop_basis` 为 `at_rest`（正常释放为 `released`）。获取控速失败的 `move` 同样如此，因此一次被拒的获取只返回 `speed control not acquired`，不会锁住卡片。

`move` 和 `stop_move` 的 ACP 完成只在带 `action_id` 的 MCP 回复发出之后才上报：卡片把 `action_id` 作为带标记的字符串（`ActionId`，序列化后仍是普通字符串）返回，公共 MCP 处理器（main 的 `marked_strings`）在回复写出后对它调用 `response_sent(action_id)`。Agent Core 只从这条回复登记待完成动作，提前到达的完成会被丢弃，Core 会一直等到 300 s 超时。没收到该回调（宿主不支持）时，最多等 5 s 后照常上报。

位姿优先使用激光定位（状态正常且置信度 ≥ 0.5）：初始化在原有 3 s 窗口内等待健康激光反馈，窗口结束仍不可用才回退到轮式里程计；一次动作内不切换来源。反馈超过 0.3 s 未更新、整车异常、5 s 无进展或超时都会停车并返回 `error`。相邻两帧位姿相差超过 20 cm 或 10° 视为跳变：该来源在本次动作内不再采用，停车并返回 `feedback_jump`，不会把跳变后的位姿当作新基准；置信度不足的帧只丢弃当前位姿，之后的帧仍与最后一帧正常位姿比较。完成结果含起止位姿、剩余误差（起始机体系）和 `stop_reason`。反馈误差不是卷尺测量误差，尤其回退到轮式里程计时，需要同时记录实测距离和角度。

每次动作在已有 SDK 的 Python 3.12 子进程中执行，连接与获取控速都计入时间预算。通过 `nav.set_third_speed_ctrl` 获取控速（被拒时每 0.5 s 重试，最长约 8 s，每次被拒连同当时的底盘异常码写入日志，仍失败才返回 `speed control not acquired` 和 `acquire_refusals`）后按 50 Hz 目标周期下发速度（周期包含 RPC 耗时，不在调用后另加完整 20 ms），结束时发送零速并释放控速；父进程另设超时兜底。结果经专用管道返回，stdout/stderr 原样留给容器日志，Python 输出经 `common.logsafe` 保持整行。每段逼近和最终结果各写一行 `[loco_relative_move pid=…]` 日志，运动中每 0.5 s 另写一行 `drive`：`kind` 区分平移/转向，`left` 和 `observed` 分别是剩余量及观测速度（平移用 m、m/s，转向用 rad、rad/s），`vx/vy/wz` 是下发速度，`send_ms/gap_ms` 是 RPC 耗时与相邻调用间隔。结果包含 `max_command_gap_s`，用于区分速度指令与通信间隙造成的停顿。巡航上限由 `relative_max_linear_m_s`（默认 0.3）和 `relative_max_angular_deg_s`（默认 30）设置，必须是大于 0 的有限数；纠偏的合成速度和低速接近也遵守上限。

## 麦克风与扬声器

与 deep_robotics/s10_pro、unitree 的 `mic` / `speaker` 同一契约：ALSA `arecord` / `aplay`，16 kHz 单声道 S16_LE，每帧 512 样本（32 ms），`audio_msgs/msg/AudioChunk`、`format = "audio/pcm-16k"`。麦克风为科大讯飞 AIUI USB 阵列（`plughw:CARD=AIUIUSBMC`，8 声道），发布 `mic_channel` 指定的一路；扬声器经 Orin 板载声卡（`plughw:CARD=APE`）线路输出与自动功放播放，播放期间打开出厂静音的 `CVB-RT OUT`，停止后恢复；喇叭只接在线路输出一侧，单声道输入会复制成左右双声道再播放（现场 A/B 实测单声道无声）。卡片启动时才打开设备。详见 [AUDIO_INTERFACE.md](AUDIO_INTERFACE.md)。

## 画布与 Core 前端

在卡片共享配置中保存状态地址，再将需要的 `joints`、`battery`、`estop`、`camera_rgb`、`imu` 或 `loco_state` 加入画布并启动。`model` 无需单独运行；首次请求时读取同一 iNex 地址的 `/api/robot_3d_model` 及其同源 `urdf_url`，核对 20 轴名称后在进程内缓存。没有把厂家模型打入镜像。模型服务暂不可用时明确返回错误，不影响传感器订阅启动。监控页从 `joints` 自动生成骨架。

官方 Core 无需修改即可使用：监控页按真实 Driver ID 读取 URDF 显示骨架，电池在日志视图每字段一行、"最新"模式每字段一格。已知差异：

- 官方骨架把 URDF 中全部连杆画成线段，包括头部 4 个相机、胸部深度相机和 4 个轮子的固定安装坐标；关节姿态本身取自实时数据。
- 厂家模型中 `head_link_2` 的坐标原点偏离头部中线 33 mm，使对称安装的头部相机连线看起来不对称。`model` 下发前把该原点沿 `head_joint_2` 的转轴（y）平移回中线，并对其子连杆和自身 visual/collision/inertial 做同量补偿：转轴、各相机的实际位置和运动学均不变。头部显示为正面上下两个相机（眼部深度相机、下巴 RGB）在中线、背面两个相机左右对称。模型不满足"绕 y 轴、无旋转偏置"条件时原样下发。
- 配置页"查看数据流"面板在官方 Core 中不读取 Driver 模型，显示的是通用默认人形，应以监控页为准。

`4paradigm/phanthymotus` 中另有可选的 Helios 显示适配分支（MCP ID 传递、URDF RPY 顺序修复、取景和人形外观），需单独评审，不是本 Driver 运行的前提。通用骨架可能保留失联前姿态，应结合骨架消息中的 `available` / `state` 判断在线状态。

## 配置

侧栏切换 `state_url` 只更新关节反馈、模型和急停读数。关节运动和示教仍使用驱动启动时的部署地址。切换到其他控制器后，请核对读数来源与实际控制对象，切勿依据另一台设备的急停读数操作当前设备。新订阅启动失败时保留原地址。若旧连接清理失败，驱动上报错误并保留已切换的新地址。

默认读取上身 `ws://192.168.0.161:8888/ws` 及底盘 `ws://192.168.0.100/ws/AGVInfo`。可通过共享配置 `state_url` / `battery_state_url`，或环境变量 `HELIOS_STATE_URL` / `HELIOS_BATTERY_STATE_URL` 覆盖；`joints`、`model` 和 `estop` 共用 `state_url`（在 `joints` 共享配置中留空或传入 `null` 保留当前地址，输入 `default` 恢复部署默认地址，切换后 `estop` 在收到新数据前显示为 `null`），`battery` 与 `loco_state` 共用同一条底盘订阅。地址字段声明为敏感配置，避免打包 Solution 时公开私有地址。

`config.yaml` 控制发布、过期、连接和重连时间。MCP 仅监听 `127.0.0.1:15747`，ROS domain 42，复用 `common/vendor_runtime.py` 注册到 Core。传感器通过 WebSocket 只读订阅。示教卡通过 iNex 执行单臂模式切换与回放。里程计位姿、定时移动与相对移动由镜像内的 VMR 客户端（`/opt/vmr-sdk`）在独立的 Python 3.12（`/opt/sdk-python`）子进程中读取，ROS 进程仍用基础镜像的 Python；两者均从 COS 下载并校验 SHA-256，机身无需准备 SDK 目录。SDK 地址默认 `192.168.0.100:9003`，由 `odometry_sdk_host` / `odometry_sdk_port` 覆盖。

## RGB 相机

`camera_rgb` 复用 G1 使用的 `image/jpeg` 通用渲染器，无需新 Core 补丁。在每张卡的实例配置中选择 `Camera`；可添加多张卡同时查看不同相机。五路上半身相机已通过短时并发采集测试，按现场确认的安装位置命名：胸部 RGB、头部 RGB（G300，640×400）与头前鱼眼、头后左鱼眼、头后右鱼眼（SHW3H，640×512），保持原始宽高比。

相机不随 Driver 启动自动打开，第一张引用该通道的卡启动时创建采集进程，最后一张停止时释放。相同通道的多张卡共享一个采集进程，停止一张不影响其他卡。每张卡使用独立且稳定的 ROS topic，切换相机后订阅地址不变。首帧校验通过才返回运行成功；设备被占用、无彩色帧或启动超时明确报错。

底盘前后两台 S10 相机不在选择器中：底盘配置当前 `read_rgb=0`，没有已验证的 RGB 数据源。此 Driver 不启用底盘 RGB、不重载避障感知、不把深度/红外画面当作 RGB。详细来源、采集约束及未完成事项见 [CAMERA_INTERFACE.md](CAMERA_INTERFACE.md)。

部署片段以只读方式绑定 `/dev` 和 `/run/udev`，容器 cgroup 放行五个彩色节点（字符设备 81:26、81:38、81:44、81:46、81:48）、Tegra VI 采集通道（`capture-vi-channel`）及深度和 IMU 共用的六个节点（见下节）。开机时相机节点可能比 Docker 晚出现，通过目录挂载让关节及电池在此期间也能启动。不能放开为整个 81 主设备号或使用 privileged。Tegra VI 的次设备号由设备树通道决定，RGB 采集前同时核对 sysfs 设备名称和设备号。若硬件或设备树改变导致 RGB 设备号变化，更新部署规则与 `SOURCES` 后复测。`camera_publish_fps` 控制输出帧率，默认 15（允许 1～15），先丢帧再缩放编码，避免堆积历史帧。

## 拍照与录像

从基础驱动拖入 `vision_capture`（Actuator）并启动项目。在动作表单的 **Camera** 下拉框中选择胸部 RGB、头部 RGB、头前鱼眼、头后左鱼眼或头后右鱼眼，再点击执行。可同时添加多张卡并分别选择机位。每次拍摄或录像都须明确指定机位，选择为空时返回错误。实时画面和帧率可在 `camera_rgb` 查看。

拍摄完成后释放本次使用的机位，其他使用者仍在使用该机位时继续共享底层采集。拍照、录像、结束录像通过显式的 `camera` 寻址，每个物理机位允许一个录像任务。多个机位可以并行录像。画布和 Skill 可直接传 `camera`、动作及相应参数。生命周期 `start`、`stop` 要求 `instance_id`；无实例 `info` 用于 Core 发现，指定 `camera` 查询录像状态。若画布手动执行未携带实例 ID，使用同一机位的 `stop_recording` 结束对应录像。最后一张已启动卡片停止时，驱动会释放并取消未携带实例 ID 的录像，不会发布未完成的文件，之后调用 `stop_recording` 返回 `idle`。若录像清理仍在进行，`stop` 返回 `stopping`，可用相同的 `instance_id` 调用 `info` 等待 `idle`。所有实例共享媒体目录，JPG 和 MP4 通过动作结果返回 `filename`、`file_path`、`channel_reply_path` 和 `mime`，兼容字段 `path` 与 `file_path` 相同。

| 操作 | 用法 |
|---|---|
| `capture_image` | 等待新一帧并保存 JPG。可用 `image_name` 指定不带扩展名的文件名 |
| `record_video` | 录制 1–60 秒的无声 MP4，默认 5 秒。可用 `video_name` 指定不带扩展名的文件名。开始时返回 `recording` 和 `action_id`，文件写完后通过 ACP 返回 `recorded` 和路径，也可用 `list` 查看 |
| `start_recording` / `stop_recording` | 手动录像达到 60 秒时自动保存。在同一机位开始下一次录像前，首次调用 `stop_recording` 仍会返回文件路径和 `duration_limit_reached=true`，再次调用返回 `idle` |
| `list` / `delete` | 按修改时间从新到旧混排列出照片和视频。删除时用 `name` 指定带扩展名的文件名，文件不存在时返回 `NOT_FOUND` |

`camera_rgb` 与 `vision_capture` 沿用现有的中文机位显示名称，机位 ID 不变。保存时遇到重名返回 `FILE_EXISTS`，保留原文件。若媒体目录映射无效，拍摄卡会在请求时报告配置错误，其他卡片仍能启动。

录像复用镜像中的 GStreamer JPEG 解码和 MP4 封装能力，通过 Ubuntu 的 `gstreamer1.0-plugins-ugly` 提供 `x264enc`。应用通过标准 Compose 挂载把媒体保存到宿主机 `/opt/phanthy-motus/data/images`，Core 默认在 `/work/resource/images` 读取。使用其他映射时，将同一宿主机目录挂到 Core 允许发送的目录，再在部署环境中将 `PHANTHY_CHANNEL_OUTPUT_DIR` 设为 Core 容器内该目录的绝对路径。例如使用 `/work/attachments/helios`，返回的附件路径就是 `/work/attachments/helios/<文件名>`。

## 相机 IMU

Drag `imu` from `ROKAE Helios-2.1 Driver` onto the canvas, start the project and open "View data stream". The card reads the head and chest Gemini 335Lg IMUs at 50 Hz each and publishes about 10 Hz `data/json` on `/rokae_helios/state/imu/head` and `/rokae_helios/state/imu/chest`, with the same fields as the other robots' `state/imu`:

| Field | Meaning |
| --- | --- |
| `quaternion` | Estimated orientation `[w, x, y, z]`; null until initialised |
| `gyroscope` | Angular velocity `[x, y, z]`, rad/s, camera frame |
| `accelerometer` | Acceleration `[x, y, z]`, m/s², camera frame |
| `rpy` | Roll, pitch, yaw from `quaternion`, rad |
| `frame_id`, `device_stamp_us`, `state`, `error` | Camera frame, device time and stream status |

The two cameras sample and time independently. Gravity corrects roll and pitch. Yaw starts at zero and can drift. While the card is running, a stale camera keeps publishing `state: stale` with null measurements. Stopping the card ends publication on both topics. The `info` action then reports both cameras as `idle` with null measurements.

Set each camera's GMSL2 link (`uid`) and coordinate frame (`frame_id`) in `config.yaml` under `imu_cameras`. The default links are `gmsl2-0` for the head and `gmsl2-2` for the chest. Custom configurations must define both fields for both cameras.

The card starts the accelerometer and gyroscope streams. The Orbbec SDK also opens each camera's RGB, depth, metadata and subdevice nodes, so the cgroup allows 81:41/42/43 (head) and 81:29/30/31 (chest) in addition to the RGB nodes. The image includes Orbbec SDK 2.9.3.

## 本地验证

仓库根目录安装本 Driver 的 requirements 及 pytest 后执行：

```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 PYTHONPATH=. python -m pytest -q tests/test_helios_*.py tests/test_odom_format.py
python scripts/check_service_yml.py rokae/helios
```

测试覆盖映射和单位、缺失和非有限值、独立过期、断线重连、停止再启动、握手取消、MCP 模型响应，急停来源和地址切换、RGB 相机实例隔离，以及电池连接不发送应用层控制消息。固定样本仅用于回归，不作为生产数据源。

## 构建与部署

使用仓库标准构建入口 `./build.sh rokae/helios`。Dockerfile 使用仓库通用的 `ros-base` 驱动基础镜像，使用系统 Python3 安装 aiohttp、PyYAML 和 Protobuf；不再携带 Core 应用及其虚拟环境。依赖安装使用 `--no-cache-dir`，源文件放在依赖层之后以便复用缓存。镜像只运行 Driver。

`deploy/service.yml` 为 bot 提取的标准 host 网络服务片段。Core 和 Driver 必须共享 loopback，并使用 domain 42 及同一 DDS loopback 配置；只改变 HTTP 地址不能解决 DDS 隔离。

部署片段通过 `/run/udev:/run/udev:ro` 将机器人宿主机的 udev 数据库只读挂载到容器内，供镜像内的 Orbbec SDK 枚举相机时读取设备属性。

当前调试机器人上的 Core 使用 bridge 网络。为支持该布局，提供 [deploy/compose.core-network.yml](deploy/compose.core-network.yml)，在 bot 生成的 Compose 文件之后合并，设置 `HELIOS_CORE_CONTAINER` 为实际 Core 容器名；该覆盖只调整 Driver 的网络命名空间。重建 Core 后必须重建 Driver 以跟随新容器。正式部署前应评审完整合并配置，并停止旧 Driver，避免双实例注册。

正式流程为个人 Fork 功能分支 → PR → `/request_bot_review` → bot 镜像和部署指令 → 真机画布验证 → Master / 老师验收 → 合并。已有手工调试部署不能替代 bot 镜像验证。各阶段的检查范围见 [VALIDATION.md](VALIDATION.md)。

模型来源见 [resource/SOURCE.md](resource/SOURCE.md)。本次不包含 STL、机器人访问令牌或机器专用的开机服务。

## 单臂点位示教 `point2point_teach`

原工具名为 `arm_teach`。升级已有画布时，将旧节点换成 `point2point_teach` 并恢复连线。Driver 继续使用原 SQLite 点位及序列。

选择 `left` 或 `right`。关节角、软限位、预览和圆滑过渡均以度表示；回放速度按原厂最大速度的百分比设置。点位和有序序列按手臂分别保存在持久卷 `/var/lib/helios-teach`。

画布上的 `begin_drag` 和 `play` 都有默认值为 `false` 的 `confirm` 字段。确认所选手臂及本次动作后选择 `true` 再执行；MCP 调用传 JSON 布尔值 `true`。`end_drag` 和 `stop_motion` 可直接执行。

1. 操作者在原厂 HMI 准备并上电选定手臂。`begin_drag` 返回 `dragging` 表示 iNex 已接受该臂的自由拖动档。按本机末端配置的示教步骤摆位，停稳后用 `record_point` 逐个记录命名点。`end_drag` 恢复关节位置模式。
2. `list` 列出该臂的点位和序列。`save_sequence` 的 `point_names` 接受有序 JSON 点名数组，例如 `["取件","展示","取件"]`；同名序列按新顺序保存。
3. `preview` 接受 `kind=point` 或 `sequence` 及名称，返回实测七轴角度、各目标对当前角度的差值，以及每轴剩余软限位。点位仍被序列引用时，先编辑或删除相应序列，再删除点位。
4. `play` 回放一个点或整条序列一次。默认速度 5%，中间点默认逐点到位；设置 `blend_deg` 可开启中间点圆滑过渡，末点过渡为零。`status` 给出回放状态，`stop_motion` 中止当前操作。回放终态通过 ACP 回传，完成以选定臂规划器和反馈位置核对。

项目启动时，`point2point_teach.start` 返回 `ready`。会话结束后，`status` 返回 `idle`，最近一次动作的结果保存在 `last_operation` 中。空闲时调用 `end_drag` 或 `stop_motion` 会返回本卡没有活动会话。

## 单臂轨迹示教 `trajectory_teach`

1. 在 iNex 准备并上电选定手臂。在画布选择 `start_recording`，填写 `side=left` 或 `right` 和新的轨迹名，设置 `confirm=true` 后执行。看到 `recording` 后，手把手带着该臂做一遍动作，在想停留的位置按实际时长停住。
2. 点 `stop_recording`。Driver 退出自由拖动，保存七轴实测角度和相邻反馈的时间间隔。首尾按最大单轴变化 0.1° 识别静止段，保留与运动相邻的边界帧和全部中间帧。全程静止、反馈中断或超过 5 分钟会返回错误。主动中止录制选 `stop_motion`。后台线程按顺序成批写入 SQLite。正常停止或中止会等待已排队的帧落盘；进程被强制终止时可恢复最后一次已提交的事务。中止、故障或进程退出后，已提交的帧按原名保留。用 `list` 或 `preview` 查看不完整记录的原因、帧数和时长；只有正常保存的完整轨迹可回放。
3. 用 `list` 查看本侧轨迹，选 `preview` 核对起点、终点、裁剪后时长、当前位置到起点的七轴差和全程软限位余量。左右臂各自命名，同侧重名会提示另取名称。`delete` 按侧和名称删除。
4. 确认回起点和示范动作的整个运动空间后执行一次 `play`（`confirm=true`）。手臂若偏离起点，先按厂家速度的 8% 回起点。Driver 核对实测位置后自动播放一遍，结束停在示范末点。在 `returning_to_start` 和 `playing` 阶段都可以用 `stop_motion` 中止。`status` 和 ACP 提供执行结果。

| `play` 参数 | 回放行为 |
|---|---|
| `timing=recorded`（默认） | 按原始时间线插值，以 100 Hz 向选定臂发送 iNex ServoJ 目标。`rate` 可选 `0.25x`、`0.5x`、`1x`、`1.5x`、`2x`。例如原来停 2 秒，半速时停 4 秒。 |
| `timing=path` | 提取关节路点，由厂家规划器按 `speed_pct`（默认 5%）重新定速。录制时的等待时长不参与规划。 |

按录制节奏回放时，可直接在卡片上操作：

- `pause` 沿轨迹减速，返回 `paused` 表示已核对暂停目标并停稳。`position_s` 为录制时间线上的秒数。暂停期间保留两张示教卡的共用锁。
- `resume`（`confirm=true`）重新检查控制权、七轴位置和限速，从暂停时间逐渐加速。手臂偏离暂停位置会报错。每段续播都有独立的 ACP 动作编号，暂停时前一段以 `cancelled` 和 `reason=paused` 结束。
- `set_rate`（`rate`、`confirm=true`）在播放中平滑切换倍率，暂停时设置续播倍率。允许的档位取决于整条轨迹的各轴峰值速度和机身限速。
- 暂停时点 `stop_motion` 可结束本次回放并释放占用。回起点阶段和 `path` 模式可用 `stop_motion` 中止。

两张示教卡共用控制锁，同一时刻只能启动一次拖动、录制或回放。录制使用所选臂七个厂家编码器示波通道的 `t_us` 采样时间（微秒）。以 J1 采样时刻为基准，只在其余六轴均有覆盖的时间段内插值，得到同一时刻的七轴关节角。通道缺失、时间倒退或单轴采样中断超过 1 秒时拒绝或中止录制。既有轨迹继续使用其保存的时间线。按时间回放使用机身 iNex SDK 的 `robot/set_mode`、`plan/servo_cmd` 和单臂 `robot/halt`。SDK、运行时标识 `machine_id` 和运动配置 `robot/motion_params.yaml` 沿用 `arm_control` 的两个只读目录挂载（`/opt/helios-inex-sdk`、`/opt/helios-inex-config`），缺失时只影响手臂相关卡片。SDK 在独立进程内连接与 HMI 同一主机的 7447 端口，回起点之前先核对两路七轴软限位。Driver 从 `motion_params.yaml` 读取所选臂的七轴速度上限，并用厂家 `plan/get_servo_tune` 返回的 ServoJ 速度上限逐轴取小值，再校验所选倍率下的七轴峰值速度。8% 回起点只作用于原厂路点规划。超限时会给出关节号、所需速度与上限，可降低倍率或选择路径模式。路径回放使用原厂 WebSocket 路点接口。

按时间回放时，Driver 只读订阅机身 iNex 的 `diagnostic/scope_stream`，使用所选臂 `state.joint.{side}_arm.jnt_pos_fb_0..6` 的编码器反馈。七轴通道须已启用，Driver 与 iNex 须共享机身单调时钟。Driver 在回起点前核对通道和时间戳，播放时按每一轴的厂家采样时间匹配当时已发布的 ServoJ 目标。任一轴的偏差超过 5°、反馈年龄或采样间隔超过 200 ms，或时间戳异常时中止回放。偏差报错包含关节号、目标角、实测角和样本年龄。
