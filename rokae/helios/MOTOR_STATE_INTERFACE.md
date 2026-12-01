# Helios-2.1 电机状态

`motor_state` 是只读传感器。画布启动卡片后，Driver 在一条 iNex WebSocket 连接上订阅伺服、控制器、EtherCAT 从站和系统状态四路诊断，以 5 Hz 发布一个 `data/json` 话题（ROS 2 `std_msgs/msg/String`）。停止时关闭连接，最后一帧把读数清为 `null`。服务启动、查看卡片信息和读取当前快照均可在没有订阅的情况下完成。地址使用部署的 `HELIOS_STATE_URL` 或 `config.yaml` 中的 `state_url`，也可从本卡的共享配置覆盖。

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

画布话题为 `/<namespace>/state/motors`。逐轴字段采用与 [T800 电机健康卡](../../engineai/t800/device.py) 相似的并列数组。每个数组有 20 项，下标 0–6 为左臂，7–13 为右臂，14–17 为躯干，18 为颈，19 为头。Helios 保留厂家的在线标志和独立的故障标志。

| 逐轴字段 | 含义 |
|---|---|
| `online`、`enabled` | 电机是否在线、是否使能，取自伺服组的 `online`、`enable` |
| `error`、`error_code` | 厂家故障标志和原始整数码，分别保留，即使标志与码不一致 |

在「监控 → 最新」里，`offline_joints` 列出掉线轴编号，`disabled_joints` 列出未使能轴编号。`motor_errors` 列出故障轴的 `joint_index`、URDF 关节名 `name` 和厂家码 `code`。例如轴 19 有故障时，名称为 `head_joint_2`。未使能可以是正常的下电状态。健康的伺服样本可以产生空列表。伺服样本缺失、无效或过期时，三个列表均为 `null`，四个数组的每项也为 `null`。

MCP `read` 按 `left_arm`、`right_arm`、`waist`、`head` 分组，每轴包含 `name` 和上述四个伺服字段。画布和 `read` 都包含下表中的汇总以及各来源的新鲜度。关节角度、速度、电机反馈力矩和模型重力矩由 `joints` 提供。iNex 未提供电机温度、电流、电压。

| 顶层汇总 | 口径 |
|---|---|
| `health` | 整体健康，口径同 [T800 `fault_summary`](../../engineai/t800/device.py)：伺服样本不新鲜时为 `unknown`；有电机故障、有轴掉线、控制器报故障（`is_hardware_error` 或 `fault_code!=0`）或总线不是全部 OP 时为 `fault`；否则为 `ok`。未使能不算故障（下电时属正常） |
| `all_online`、`all_enabled` | 20 轴分别全部在线、全部使能 |
| `fault_count` | `error=true` 或 `error_code!=0` 的电机数，每轴只算一次。控制器故障单列 |
| `hardware_fault_code`、`hardware_fault_message` | `hardware/hardware_status` 的 `fault_code`、`fault_message`，保留厂家原值 |
| `hardware_error_code`、`is_hardware_error` | `hardware/hardware_status` 的同名字段 |
| `ethercat_slave_count` | `hardware/ethercat_slaves_status` 的从站数。校验数组长度和位置唯一性 |
| `ethercat_all_op` | 控制器 `is_all_op` 与从站列表（非空且所有 `al_state=8`）中**可用的**数据源都为真时为真，任一为假时为假；两者都不可用时为 `null` |
| `powered_mask`、`robot_mode` | `robot/system_status` 的原始整数值 |

## 新鲜度

顶层 `state` 表示 `hardware/servo_status` 的接收状态。`online` 表示已收到新鲜的伺服样本，即使其中个别电机掉线也可为 `online`。`idle` 表示停止，`reconnecting` 表示连接或重连中，`waiting` 表示等待首帧，`invalid` 表示帧格式无效，`stale` 表示样本超时。

伺服、控制器、系统三路是周期推送，按单调时钟独立计龄，默认超时为 1 秒。某路无效或超时只清空依赖它的诊断值，新鲜的逐轴状态继续显示。

EtherCAT 从站列表是**事件型**数据：iNex 只在订阅时（以及变化时）推送，现场 9 秒订阅中 10 帧都在首秒到达、之后没有。因此它不按超时判过期，连接期间沿用最近一次有效值，`sources` 中标 `event_driven: true` 并给出接收时刻和年龄。所有话题均停止提供有效帧时，Driver 会重连并重新订阅（会再收到一次从站列表）。断线、重新建立连接和停止都会清空缓存。

`received_at_ms` 和 `age_ms` 是伺服样本的接收时刻（Unix 毫秒）和年龄。样本过期时保留时间，无有效样本时均为 `null`。`timestamp_ms` 是生成快照的时刻。`sources` 按四个话题分别记录状态、接收时刻、年龄，以及无效帧的原因。

## 生命周期

停止时先停发布、再在锁外关闭 iNex 连接；画布定时发布与 joints、battery 共用单线程执行器，发布回调拿不到锁就跳过本次，不会因停止等待而阻塞其他卡。
