# Helios-2.1 电机状态

`motor_state` 是只读传感器。画布启动卡片后，Driver 在一条 iNex WebSocket 连接上订阅六个话题，每秒生成 5 个快照，每个快照同时发布为实时表格和逐轴标量流（均为 `data/json`、ROS 2 `std_msgs/msg/String`）。停止卡片会关闭连接，清空表格数值，并在标量流发布一帧 `idle`。服务启动、查看卡片信息和读取当前快照均可在没有订阅的情况下完成。地址使用部署的 `HELIOS_STATE_URL` 或 `config.yaml` 中的 `state_url`，也可从本卡的共享配置覆盖。

## 轴映射与现场依据

2026-11-30 在 Helios-2.1 上同时只读订阅六路状态。厂家网页 `app.js` 中的 `syncArmEnabledFromServo()` 指定了各部位的伺服组、起始下标和轴数。`pages/system.js` 的轴表给出了标签。下表的总线位置来自同期 `hardware/ethercat_slaves_status` 的命名从站，仅用于交叉核对。运行时按伺服组和组内下标取值。

| 伺服组及下标（从 0 起） | 输出关节 | 厂家标签 | 现场 EtherCAT 从站（位置） |
|---|---|---|---|
| `left_arm[0..6]` | `left_arm` 内的 `left_joint_1..7` | 左臂 J1–J7 | `left_arm_1..7`（7–13） |
| `right_arm[0..6]` | `right_arm` 内的 `right_joint_1..7` | 右臂 J1–J7 | `right_arm_1..7`（15–21） |
| `body[0]` | `waist` · `body_joint_1` | 小腿 | `body_1`（6） |
| `body[1]` | `waist` · `body_joint_2` | 大腿 | `body_2`（5） |
| `body[2]` | `waist` · `body_joint_3` | 腰 | `body_3`（4） |
| `body[3]` | `waist` · `body_joint_4` | 胸 | `body_4`（3） |
| `extend[0]` | `head` · `head_joint_1` | 颈 | `extend_1`（2） |
| `extend[1]` | `head` · `head_joint_2` | 头 | `extend_2`（1） |
| `body[4..5]`、`extend[2..5]` | 无对应电机 | 本机轴表未分配 | 本机从站列表无对应条目 |

现场两组均包含 6 个槽位。`body.online` 为 `[true,true,true,true,false,false]`，`extend.online` 为 `[true,true,false,false,false,false]`。在线汇总只取表中已确认的 20 轴。23 个从站还包含分支器和左右末端设备。

5 秒采样中，从站列表收到 10 帧，其他五个话题各收到 50 帧。采样时 20 轴均在线、均未使能，`powered_mask=0`，各轴无故障，23 个从站的 AL 状态均为 8。现场核实范围为静止机器人的实时上报和厂家网页映射。

## 输出字段

点「查看数据流」默认打开 `/<namespace>/state/motors/table`。每帧只有一个 `motors` 数组，包含 20 行，依次为左臂 7 行、右臂 7 行、躯干 4 行、头部 2 行。每行的第一列是 URDF 关节名 `name`，其余八列见下表。即使部分数据过期或卡片停止，20 行仍按相同顺序显示。Core 逐格更新，纵向可以停在任意部位，横向可以查看后面的状态列。

`/<namespace>/state/motors` 沿用 Adam 的 `motor_{idx:02d}_{关节名}_{物理量}` 标量字段，适合按字段取值或查看诊断汇总。左臂编号 00–06，右臂 07–13，躯干 14–17，头部 18–19。例如，`motor_00_left_joint_1_position_rad` 是左臂第一轴的位置，`motor_19_head_joint_2_error_code` 是头部第二轴的故障码。

MCP 的 `read` 返回四个部位数组 `left_arm`、`right_arm`、`waist`、`head`，其中每轴的字段与表格相同。标量流中，位置、速度、电机和重力力矩的后缀分别为 `position_rad`、`velocity_rad_s`、`torque_nm`、`gravity_torque_nm`。下表的四个伺服状态字段直接用作后缀。

| 每轴字段 | 单位或含义 | iNex 数据源 |
|---|---|---|
| `q`、`dq` | rad、rad/s。未上报速度时 `dq=null` | `joint/state` 的 `pos`、`vel` |
| `tau` | Nm，电机反馈力矩 | `joint/scope` 的部位数组 |
| `gravity_tau` | Nm，模型重力补偿力矩。头部未上报，值为 `null` | `joint/scope` 的 `*_gravity` |
| `online`、`enabled` | 伺服在线、已使能，布尔值 | `hardware/servo_status` 的 `online`、`enable` |
| `error`、`error_code` | 厂家故障标志（布尔值）及原始整数码 | `hardware/servo_status` 的同名字段 |

iNex 的这些话题没有电机温度、电流、电压。电机反馈力矩的物理量解释见 [力矩接口文档](TORQUE_INTERFACE.md)。

| 顶层汇总 | 口径 |
|---|---|
| `all_online`、`all_enabled` | 20 轴分别全部在线、全部使能 |
| `fault_count` | `error=true` 或 `error_code!=0` 的电机数，每轴只算一次。控制器故障单列 |
| `hardware_fault_code`、`hardware_fault_message` | `hardware/hardware_status` 的 `fault_code`、`fault_message`，保留厂家原值 |
| `hardware_error_code`、`is_hardware_error` | `hardware/hardware_status` 的同名字段 |
| `ethercat_slave_count` | `hardware/ethercat_slaves_status` 的从站数。校验数组长度和位置唯一性 |
| `ethercat_all_op` | 控制器 `is_all_op=true` 且从站列表非空、所有 `al_state=8` 时为真。任一数据源不可用时为 `null` |
| `powered_mask`、`robot_mode` | `robot/system_status` 的原始整数值 |

## 新鲜度

`state` 表示逐轴反馈的新鲜度。当 `joint/state`、`joint/scope`、`hardware/servo_status` 三路都新鲜时为 `online`。控制器、从站列表和系统状态各有自己的接收状态。现场一次 9 秒订阅中，从站列表的 10 帧均在首秒到达，其他五路各收到 90 帧。因此可以同时看到电机 `online`、从站列表 `stale`、从站数为 `null`。`idle` 表示停止，`reconnecting` 表示正在连接或断线重连，`waiting` 表示已连接并等待数据，`invalid` 表示帧格式无效，`stale` 表示样本超时。

每个话题独立按单调时钟计龄，超时使用 `stale_timeout_s`（默认 1 秒）。无效帧或超时只清空依赖该话题的字段，新鲜话题继续提供数值。所有话题都停止提供有效帧时，Driver 会重连。断线、重新建立连接和停止都会清空整批缓存。来自新连接的数据逐路填充。

标量流和 MCP `read` 中的 `received_at_ms`（Unix 毫秒）和 `age_ms` 取三路逐轴反馈中最老的最新样本。过期时仍可查看年龄。缺少任何一路逐轴样本、断线或停止时，两项均为 `null`。`timestamp_ms` 是生成输出的时刻。各源状态在 MCP `read` 的 `sources` 中按话题索引，标量流使用独立字段，例如 `source_hardware_ethercat_slaves_status_state` 和 `source_joint_state_received_at_ms`。iNex 没有提供源采样时间，各路采样独立。
