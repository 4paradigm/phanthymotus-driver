# Unitree G1 Driver

## 驱动概述

本驱动将 Unitree G1 的运动、手臂、音频、视觉和状态能力接入 Phanthy Motus Agent Core。驱动通过 MCP HTTP 提供卡片，通过 ROS 传输卡片数据，通过 Unitree SDK 访问本体服务。

默认 MCP 地址为 `http://localhost:15701/mcp`。驱动启动后向 Agent Core 注册；默认 Core 地址为 `https://localhost:15678`，可通过 `AGENT_CORE_URL` 指定。

驱动以 `python3 main.py` 独立启动时，将本进程 Python 线程切换间隔限制在 0.5 毫秒以内，减少解码占用解释器时对 1 kHz 反馈读取的影响。导入模块不会改动宿主进程。该设置可能增加线程切换开销，不保证实时性，也不改变反馈有效期、队列深度或动作保护阈值。

需要比较解释器原有调度时，在容器启动环境明确指定 `G1_FEEDBACK_SCHEDULING=system`，启动后核对日志中的切换间隔。该值仅保留原设置，不提高其他线程的优先级。移除变量并重新启动后恢复随包策略。先在隔离环境比较相同负载下的回调数和最大反馈时延，不能把云端结果视为 G1 本体测量。

随包 SDK 给有队列的事件订阅保留同等深度的 DDS 历史。低层状态、里程计和点云等调用显式选择只读最新帧。G1 的 `LowState_` 仅对 2092 字节、带标准小端 CDR1 头的固定格式使用批量解码。共享状态源在打开订阅前就用两组合成报文与随包 IDL 逐字段核对，避免在首帧到达后执行冷启动自检。只缓存格式是否匹配，合成报文不进入反馈缓存。其他入口直接解码仍会按需自检。结构不符、头部或长度不符、其他编码均走原解码器。更新 SDK 时需要保留随包接口 `ChannelSubscriber.Init(..., latest_only=True)`。不支持这一参数的旧版 SDK 不能直接替换，不能静默改用不同的反馈队列。核对 `SetReader` 仅在有回调、队列长度为正且没有显式 QoS 时设置 `KeepLast(queueLen)`。`Close()` 先中断队列，在锁外依次等待 `ch_take` 和 `ch_reader`，跳过调用线程自身，然后清理本订阅。更新后应重新运行 `tests/test_sdk_queued_reader.py`、`tests/test_low_state_cdr.py` 和 `tests/test_dds_receive_threads.py`。

看到 `low_state_cdr_layout_mismatch` 表示固定格式的批量解码自检未通过。每个进程只告警一次，后续沿用 SDK 的原始 IDL 解码器。请核对 SDK 版本并复查反馈时延和回调数量。其他编码正常使用原解码器，不触发这条告警。

独立导航进程的目标到达、障碍报错、停止或超时后，画布上的 `resume_nav` 会返回 `NO_ACTIVE_NAVIGATION` 和 `dispatched=false`。上次故障保留到新目标真正受理，以便异步通知和稍后的查询得到一致结论。仅对仍在跟踪的暂停目标，确认现场条件允许后才可手动恢复。不会自动恢复。

## 能力与卡片

默认配置见 [config.yaml](config.yaml)，市场卡片清单见 [driver.yaml](driver.yaml)。默认启用表示驱动会加载对应功能，实际可用性取决于设备和本体服务。

| 能力 | 卡片 | 默认状态与用途 |
|---|---|---|
| 运动与模式 | `loco`、`switch_mode`、`switch_mode_expert`、`motion_switcher`、`smart_motion` | 启用；运动指令、模式切换和打断控制 |
| 手臂动作 | `arm` | 启用；厂商预设手势和收臂 |
| 转腰 | `waist` | 默认加载，每次启动后停用。支持转腰、保持、相对转动与回正 |
| 双臂遥操 | `teleop_control` | 启用；接收设备输入，控制原厂 G1_23 固定假手双臂，提供对齐反馈及轨迹录制/回放；见[遥操使用说明](motion/README.md#使用) |
| 网页录制技能 | `g1_teaching` | 复用双臂遥操的录制和回放；在原执行卡完成检查、录制、试运行并保存普通 Skill；见[录制技能说明](../../common/skill_workbench/README.md) |
| 实时动作调速 | `motion_speed_control` | 调整正在执行的连续双臂示教轨迹，支持 0.5～2 倍速，实际范围受轨迹及关节限速约束 |
| 导航底盘 | `loco_servo` | 默认启用并空跑，接收 Navi 的单路速度流 |
| 连续控制 | `servo`、`servo_eef` | 关闭；分别接收关节目标和末端位姿目标，按需启用 |
| 音频与灯光 | `mic`、`tts`、`speaker`、`led` | 启用；麦克风输入、文本播报、音频播放和 LED 控制 |
| 视觉 | `camera_rgb`、`camera_depth`、`camera_distance`、`vision_capture` | 启用；RealSense 图像、距离、拍照和录像 |
| 雷达与空间服务 | `lidar_cloud`、`controlled_spatial`、`controlled_spatial_map` | 启用；点云、厂商 SLAM 空间操作及地图数据 |
| 本体状态 | `loco_state`、`loco_motion_state`、`motion_events`、`posture`、`imu`、`battery`、`joints`、`mainboard`、`model` | 启用；运动状态、姿态、电池、关节和模型数据 |
| 外接设备 | `ext_mic`、`ext_camera` | 启用；外接麦克风和相机 |

旧 `slam` 插件默认关闭。独立 `motion_control` 卡片入口已移除；双臂遥操使用 `teleop_control`。旧配置显式启用 `motion_control` 时，驱动会报迁移错误。

## 连接 Navi 底盘速度流

本驱动启用 `reject_raw_bounds`，先用 `validate` 检查原始帧。只读预检不占用优先级。实际仲裁成功后，即使设备回调拒绝执行，也不回滚序号或优先级。恢复时用 `rearm` 丢弃旧指令，下发前再用 `remaining_ms` 核对剩余时效。配套公共接口和文档见[驱动 #1062](https://github.com/4paradigm/phanthymotus-driver/pull/1062)。

对已经暂停的伺服卡再次请求暂停时，`last_stop_ret` 沿用上一次停车调用的返回值，不重复发出制动。空跑没有原厂回执时为 `null`。它不表示测得了停稳速度，也不替代导航的暂停回执。

1. 驱动启动时读取 `config.yaml`。启用 `plugins.loco` 后，在画布搜索 `loco_servo`。随包配置和缺少 `plugins.loco_servo.enabled` 的旧挂载默认空跑。缺少此开关却写了 `dry_run: false` 时会提示已忽略该设置。明确配置 `enabled: false` 时不注册。
2. 将 Navi 的 `cmd`（端口 0，`control/velocity`）单独接到底盘卡。不要接 `head_cmd`（端口 2，`control/head_velocity`）。在画布保持空跑，保存配置后立即生效。启动后检查 `info` 中的话题、`dry_run`、来源、序号与 `last_twist`。前后和横向速度用 m/s，偏航用 rad/s。空跑只验证和计数，不向 SDK 发运动或停车指令。
3. 10 Hz 时 Navi 的指令有效期为 200 ms，观测有效期为 500 ms。非零指令到达时，两者都须至少剩余 150 ms。实控下发前再检查一次，剩余不足即拒绝，有未结束的运动时请求停车。不会为凑够 150 ms 延长指令。可用 `info.last.reason` 检查拒绝原因。150 ms 沿用卡片配置下限，固件响应仍待验证。
4. 先在空跑下验证首帧从零限步、分轴归零、全零、暂停和过期。确认设备状态、安全条件和动作授权后才可手动关闭空跑。转实控需通过底盘仲裁，默认还要有新鲜的站立运控状态。仅转向可设 `rotate_only`，切回空跑会先请求停车。
5. 同一会话只接收同一来源的递增序号。暂停、恢复、修改开关和拒绝异常帧都不会清空已接收的序号。切换配置、恢复或重启时，同一毫秒生成的帧无法与旧帧区分，须等下一毫秒的新帧。若重启 Navi 使序号从 1 开始，先停止底盘卡，再重新接线启动两张卡。若停车回执异常，底盘交接和恢复都会被拒绝。确认现场后手动执行 `stop`，收到成功回执才能重启。

当前速度流的顶层或 `control_interface` 回显若携带坐标系、轴序或单位，必须与卡片声明一致。坐标系为 `base_link`，线速度为 `m/s`，角速度为 `rad/s`，描述中的时间单位为 `s`。消息内的 `stamp_ms`、`obs_stamp_ms` 和 `ttl_ms` 字段仍按毫秒填写。

启动时若提示 `input_format` 不匹配，请核对上游声明的格式是否为 `control/velocity`。若提示仅接一路，请核对连线数量和所选端口。

新版 Core 逐帧标记底盘格式和资源。拒绝末段为 `head_cmd` 的话题，已知头部来源 `mcp__actucore__navi_head` 和 `navi_head` 即使误标底盘也会拒绝。仅兼容旧版底盘来源 `mcp__actucore__navi`、`navi` 缺标记的帧。其他来源包括改名后的转发器，须在每一帧顶层同时带有 `format=control/velocity`、`resource=base`。描述回显不能代替逐帧标记，任何显式坐标系或资源冲突均拒绝。来源字符串无法认证发送者，仍须在画布核对实际端口。

父插件 `plugins.loco.enabled` 必须使用布尔值。误写成字符串（例如 `"true"`）或父配置不是对象时，启动日志提示配置错误，停用底盘、速度伺服、相对移动、转腰、智能运动、导航和建图卡。其他独立卡仍可加载。修正挂载后按现场授权重启。显式关闭父插件又强制启用依赖卡时仍报配置冲突。

驱动入口 `main.py` 负责读取、校验并规范化外部配置。插件构造函数只接收已经规范化的参数，直接传入非布尔开关会被拒绝，不能绕过驱动入口开启实动。

旧挂载缺少 `loco_servo` 时跟随布尔型 `loco.enabled` 注册，默认空跑。显式关闭、无效卡片对象或非布尔的卡片启用值不注册。配置中空跑、只旋转或站立检查任一开关不是布尔值，驱动会记录键名并以空跑、只旋转、检查站立启动。运行期间收到非法开关时拒绝该请求。导航安全停车未确认后仍禁止恢复。若随后发生通信超时，同一目标最多再由通信超时触发一次制动，不能靠这次回执解除原锁止。

导航下发后若 SDK 超时（例如 `3104`），或隔离进程没有返回匹配编号的有效回执，不能据此认定机器人未收到目标。看到 `nav_unconfirmed` 时停止派发，保留原动作编号，禁止通过换卡、重复发目标、自动恢复或重启来清除状态。在现场确认安全并获准停止后，通过原导航卡显式调用 `stop_nav`，核对新一次暂停请求得到整数 0 且返回 `stopped`。超时、旧回执或失败不解除锁止。若另有底盘停车故障，还要按对应故障处理。服务回执不能证明底盘已停稳。

速度下发前会重新检查帧龄、观测时效和单调时钟剩余期限，按较短期限限制 SDK 时长。剩余不足 150 毫秒时不会发出该速度。系统时间回拨不能延长已受理帧的期限。

撤除命名保护前，需在同一组 Core 与驱动版本上复核 Core #562 和驱动 #1082 对应的格式、端口声明。确认启动和每一帧都能识别底盘与头部，且在来源改名、端口对调、声明缺失或冲突时均不会误发底盘速度。仍需兼容无标记旧帧的版本保留这项保护。

随包配置和旧挂载缺少 `cmd_duration_s` 时均采用 0.3 秒，与 300 ms 看门狗一致。旧挂载显式设置的 0.15 至 1 秒仍可读取。`start` 和 `info` 同时返回配置值与实际时长上限 `cmd_duration_cap_s`。若超过看门狗期限，`cmd_duration_warning` 会提示配置值和实际上限。例如旧配置填 0.5 秒时上限为 0.3 秒，指令或观测剩余时间更短时，单帧时长还会缩短。恢复提示发出后会再检查有效期，提示本身不能证明已下发速度。

收到 `STOP_UNCONFIRMED` 后，查看 `loco_servo.info.stop_fault` 和最近一次停车回执 `last_stop_ret`。驱动运行期间，每次单独发起 `pause` 或触发运动中断、全部中断钩子，锁止中的伺服最多再请求一次 `StopMove`。即使这次收到整数 0，锁止仍保留。定时器、后续速度帧、配置和其他动作的交接检查不会自动重试。确认现场安全后，单独执行本卡 `stop`，它必须收到整数 0 才能解除锁止。随后仍需重新启动卡片。

停车故障锁止只在当前进程中保存。重启会丢失这段记录，不代表底盘已经停稳。请勿通过重启解除故障，必须先核实现场安全、实际速度和控制权。

`loco.stop_move` 即使收到未确认的伺服暂停回执，仍会继续独立停车。在底盘停车结果之外，检查 `servo_pause_error` 是否存在。若伺服已锁止，另一路停车成功也不解除锁止。

驱动传入 SLAM 客户端时，`loco.stop_move` 还会请求暂停导航。启用 SmartMotion 时，由持有导航状态的工作进程在同一停车请求内处理 `PauseNav`。未启用时由主进程直接请求。若明确未能入队，主进程会补发一次导航暂停。已入队但未收到回执时，导航暂停结果标为 `unconfirmed`，不重复发送。

通过 `controlled_spatial` 使用 SmartMotion 导航时，`nav_paused` 运动事件和首次暂停回执带原 `action_id`、`status=paused`、`terminal=false`。暂停仍占用底盘。`resume_nav` 确认后继续等同一编号，`stop_nav` 确认后取消该编号。暂停本身不调用 `/api/acp/complete`，Core 收到该接口的任意状态都会结束等待。若不再恢复，请在确认安全后明确停止导航，避免原任务一直等待至 Core 超时。

底盘的 `ret` 和 `state` 不能证明导航已暂停。请单独核对 `nav_pause`。首次请求成功会同时返回 `status=paused` 和整数 `ret=0`。若 `already_paused=true` 则沿用当前目标先前确认的状态，本次没有发送暂停请求，`ret=null`。若显示 `unconfirmed`，检查 `nav_pause.error`。缺少 `nav_pause` 时导航状态未知。超时后不要自动重发动作。

只读预检失败不占用序号或优先级。进入 `submit` 并完成仲裁后，即使等待 SDK 期间指令过期导致本地拒绝，已使用的序号和优先级仍保留。排障时检查 `last.verdict`、拒绝原因和实际停车回执，不要重放相同序号。

默认关闭旧版 `slam`，并让 `controlled_spatial` 在独立进程运行。若同时打开两张卡、关闭隔离并共用 SmartMotion，受控导航未结束时，从旧卡下发新坐标或标签会被拒绝。已暂停的目标仍在占用中。两张卡都能显式恢复或停止，恢复后用原动作编号继续等待，确认停止后只取消一次。暂停本身不会取消原动作。独立进程不共享该等待机制，不要用两个导航入口同时控制同一底盘。

恢复导航发出后，若倾斜急停与恢复请求交叠，或恢复回执丢失、超时、无效，即使此前暂停成功，也不能据此认为底盘可用。此时返回 `nav_unconfirmed`，保留原目标并拦截新的移动、导航与恢复。查询里即便还有上一次确认的 `nav_paused`，也要核对 `navigation.dispatch_unconfirmed`。现场确认安全并获准后按上面的停止顺序重新取得回执。不会自动重发恢复或停止请求。

隔离导航下发或恢复已进入通信队列时，同一 `controlled_spatial` 卡的手动 `pause_nav` 可以顺序等候，导航和暂停都返回前不接受新的运动。它不能抢占正在执行的厂商调用，也不能代替急停。交接尚未到达隔离通道时，暂停可能早于新目标生效，因此拒绝提前确认。若隔离通道回执丢失，暂停返回 `nav_unconfirmed`，仍需按上面的步骤重新确认停止。

SmartMotion 仅在收到整数 0 后确认暂停或恢复导航。障碍消失和替换目标均不会隐式调用 `ResumeNav`，恢复原目标需显式执行 `resume_nav`。等待导航完成时允许暂停、停车、查询和关闭，重复等待及其他新动作会返回 `busy`。暂停后等待返回 `paused`，不表示已到达。运动中的避障停车和原厂 SLAM 的停障处理保持有效。

保护停车未确认时，`get_state` 中的 `navigation.safety_stop_failed` 为真，底盘仍被占用。先确认现场安全并核对回执。若 `chassis_stop_failed` 为真，需先单独请求 `stop_move` 并确认底盘停车。再显式执行 `stop_nav`，确认目标已清除。任何 RPC 成功回执均不能证明机器人已停稳。

`emergency_stop` 和旧版 `switch_mode` 选择同一急停模式时，暂停失败或抛错后仍调用
`Damp`。分别检查 `servo_pause_error`、阻尼返回值 `ret` 和 `error`。阻尼请求成功不能证明
伺服流已经停发或机器人已停稳。

检查 `loco_servo.info` 时，`last.verdict=DROPPED` 表示过期、乱序等丢弃，单独累加
`dropped`。`REJECTED` 是控制器明确拒绝，`REFUSED` 是本卡联锁等拒绝，后两者计入
`refused`。先读 `last.reason` 定位原因。已有运动时，丢弃和拒绝仍执行原有制动保护。
`dropped_brake_requests` 只统计收到丢弃帧时因仍有运动而发起的停车请求。空闲丢帧、看门狗独立到期和其他拒绝不计入。请求数不能证明停车成功，请同时核对 `last_stop_ret` 和 `stop_fault`。

在 200 ms 指令和 500 ms 观测有效期下，非零帧的指令年龄最多 50 ms、观测年龄最多 350 ms。两项都按下发时刻判断。感知迟滞时可能反复制动，请通过 `info` 检查拒绝原因和状态。查询可能等候当前制动 RPC 返回，50 ms 为 SDK 配置超时，不能当成实际停稳时间。

SDK 回执不能证明实际停稳。当前仅有离线结果，真实画布、传感器、首帧动作、制动时延、停车距离和底盘交接均待现场核实。

## 转腰 `waist`

启用底盘速度卡时，首次转腰前还会请求暂停速度流。若暂停回执缺失、未确认或仍有停车故障，转腰请求会返回 `accepted=false`，不启动腰部控制线程。先检查 `loco_servo.info` 和实际停稳状态，再按上文处理故障。转腰结束不会自动恢复速度流。

仅支持 **23 自由度 G1、常规运控 FSM 500**。每次驱动启动后，先用 `start` 启用腰部卡。
**大角度转动前清空机器人四周，双臂会随躯干扫过。** 保持期间不要用遥控器行走，这种组合未经验证。
卡片能检查机身倾角，无法检测机器人被提起。

| `turn` 参数 | 范围与默认值 | 含义 |
|---|---|---|
| `yaw_deg` | −145° 至 +145° | 正值向机器人自己的左边转，负值向右。首次相对正直站立指定目标，不能为 0 |
| `duration_s` | 0.5 至 10 秒，默认 1.5 | 单程时间，只能放慢。余弦轨迹按 0.6 rad/s 峰值自动延长，零位移用时为 0 |
| `hold_s` | 0 至 10 秒，默认 1 | 到位后保持时间。填 0 时实测角可能仍在变化 |
| `keep` | 布尔值，默认 `false` | 设为 `true` 时忽略 `hold_s`，持续保持到回正、停止或故障；保持中再发 `turn` 时省略 `keep` 会继续保持，显式 `false` 则到位保持 `hold_s` 秒后回正并交还 |
| `confirm` | 每次都必须显式传布尔值 `true` | 确认机器人已站稳，腰和双臂活动范围内没有人或障碍物 |

[G1 URDF](motion/models/body23.urdf) 与 [servo_eef.WAIST_YAW_LIMIT](servo_eef.py) 的腰关节限制为 ±2.618 rad（约 ±150°）。
卡片两端各留 5° 余量。0.6 rad/s 沿用 Q1 的保守取值，不是硬件极限。
2026-12-25 在上海 G1 真机（提交 `d91d506`）自测了 12 次接管，左右均到 145°、峰值 0.6 rad/s：指令与实测最大相差 1.73°，机身最大倾斜 1.8°，双臂最大偏移 1.16°，到位稳定 0.3 秒后实测与目标最多差 0.36°；保持 145° 时 `docker stop` 整个驱动用 12.5 秒。
同日在提交 `2d79ff5b` 上用软件注入故障，在 10° 和 30° 保持时各测一遍：反馈中断、倾斜超过 25°、受阻超过 20° 时，约 2 秒把权重降到 0，腰随之回正，最快 20.6°/s；受阻超过 10° 时先限速回正再交还。交还得不到确认时（10°）报失败并拒绝再次转腰。机身倾斜没有变化。
**仍未在真机验证**：真实的受阻和倾倒（上述故障只改了读到的数值，没有外力），保持中切阻尼，超过约 1 分钟的保持，转着腰行走，以及保持中真实的遥操、示教认领和伺服卡（默认关闭）。

### 控制与完成时机

启动要求 LowState 和 FSM 反馈均在 0.1 秒内，`fsm_mode=0`，横滚和俯仰各不超过 8°，
腰和双臂每个关节的速度绝对值不超过 0.1 rad/s。卡片核对 23 自由度的电机使能状态，
因为权重也会接管其他机型的腰侧倾和俯仰。其他模式请先切回 500，尤其不要在 801 下接管，
[arm_sdk.py](arm_sdk.py) 记录了该模式下可能无法恢复行走的风险。

卡片先观察 `rt/arm_sdk` 0.5 秒，有其他非零权重就拒绝。首帧权重为 0，最多等 1 秒匹配订阅者，
失败则不接管。匹配计数是 DDS 原始总数，本驱动开着遥操监听者时要求至少 2 个订阅者，但无法确认其他订阅者的身份；该计数读取 SDK 内部字段，SDK 升级后若不匹配，会拒绝 `turn` 并报错，需要核对 [arm_sdk.py](arm_sdk.py) 的 `subscriber_count`。
之后以 100 Hz 发帧，2 秒内按进度平方升权重，腰和双臂保持接管时的实测角。
转腰期间双臂关节角保持不变。回正指回到**本次接管时的腰角**。回正后稳定 0.3 秒，
2 秒线性降权重到 0，再发 5 帧零权重，关闭通道。随后最多等 2 秒让 `fsm_mode` 回到 0，超时不算失败。

- 普通 `turn` 在保持、回正和交还后才报告 `completed`。结果中的 `target_yaw_deg` 是目标角，
  `transition_s` 是单程轨迹时间，`transition_completed` 表示指令轨迹已完成。可用 `measured_yaw_deg`
  核对回正前的实测角。关节状态过期或不完整时为 `null`，原因见 `measurement_note`。
- `keep=true` 到位稳定 0.3 秒就报告 `completed`，该快照中 `busy=false`。
  `status` 和 `info` 仍显示 `state=held`、`held=true`、`busy=true`，持续发帧，无时间上限。
  再发 `turn` 时把角度加到保持目标上，例如 +30° 后再转 −10° 会保持在 +20°。
  累计超过 ±145° 或上一条仍在转动时拒绝，原轨迹不变。
- `center` 从保持姿态限速回正，交还后报告 `completed` 和 `centered=true`。未保持时只返回说明。
  在相对转动中回正，会取消尚未完成的 `turn`。
- `stop_move` 和两种中断钩子都请求限速回正，未完成的 `turn` 报 `cancelled`。
  首帧前停止不发帧。升权重时停止，按当前权重缩短交还时间，跳过回正和稳定。
  `waist` 空闲时，`stop_move` 也停止 `loco` 和正在运行的 `loco_relative_move`。
  `stop` 停用卡片并只取消本卡任务。

### 身体互斥

保持时 `turn` 已经完成，Core 认为资源已释放。驱动仍占用底盘、腰和双臂，冲突会以工具错误返回。
保持时先用 `waist.center`，转动时等待完成或用 `waist.stop_move`（保持中的相对转动途中也可以用 `waist.center` 回正）。

| 卡片或控制者 | 腰部占用期间 | 转腰前 |
|---|---|---|
| `loco`、`switch_mode`、`switch_mode_expert`、`loco_relative_move`、`controlled_spatial`、`spatial` | 允许读取、停止和不驱动机器人的生命周期动作。两种切换卡的急停入口（`switch_mode` 的 `emergency_stop`、`switch_mode_expert` 的 `fsm_id=0/1`）始终放行 | 等待底盘空闲、相对移动结束、其他动作调用返回 |
| `loco_servo` | 可查询、暂停或停止，禁止启动与恢复 | 其余检查通过后自动暂停速度流 |
| `arm`、遥操、示教 | 拒绝执行手势、交还和新的遥操认领 | 先结束遥操或示教。手势完成后仍占用时先用 `arm release` |
| `servo`、`servo_eef` | 禁止启动与恢复 | 先用 `stop` 交还，暂停仍占用双臂 |

`switch_mode` 的 `emergency_stop` 与 `switch_mode_expert` 显式传入 `fsm_id` 为 `0`（零力矩）或 `1`（阻尼）的急停入口在转动和保持期间都始终放行；`switch_mode_expert` 未传 `fsm_id` 或传入其他模式仍拒绝。`loco.stop_move`、`loco_relative_move.stop_move` 和 `smart_motion.interrupt_motion` 也会请求腰部回正。
以后新增的卡只要声明会用到底盘、腰或手臂，腰部占用期间默认拒绝，只放行读取、暂停和停止。

### 故障与恢复

故障会停止推进轨迹，状态为 `failed`，未完成的请求收到 ACP `error`。保持期间发生故障可查 `status` 的 `message`。

| 触发条件 | 卡片动作 | 恢复 |
|---|---|---|
| 实测腰角与指令相差超过 10° | 从当前指令角限速回正。回程误差超过 20° 时停止回正，按下行渐退 | 清除障碍，检查腰部和双臂活动范围 |
| LowState 或 FSM 超过 0.1 秒未更新、数值无效、机身横滚或俯仰超过 25°、写入失败、切到 500 以外的平衡模式 | 保持最后指令姿态，无需反馈，按腰偏移量除以 15°/s 线性降权重，至少 2 秒。写入失败仍尝试交还 | 检查连接与姿态，用遥控器恢复常规运控 500，确认已站稳再操作 |
| 切到无平衡控制的 FSM 0 至 4，包括紧急阻尼 | 立即发零权重，不再回正 | 确认现场安全后用遥控器恢复站立和常规运控 500 |
| 零权重写入始终未成功 | 报告并记录“腰和双臂可能仍由 arm_sdk 控制” | 停止发布不会释放权重。先扶稳或吊住机器人，再用遥控器切到阻尼，确认安全后重新站起并恢复常规运控 500，再用 `start` 重新启用腰部卡；`start` 会核对 FSM 500 且 `fsm_mode` 为 0（以及反馈新鲜、机身直立、关节静止），通过后解除锁定，不必重启驱动 |

阈值依据：启动倾斜 8° 为估计值，转动中 25° 与 `loco_relative_move` 的 `tilt_threshold_deg` 一致，均未做倾倒实测；受阻 10° 为估计值（约为自测最大偏差 1.73° 的 6 倍，真机未做受阻试验），回程放宽到 20° 给已受阻的腰留出退回余量。

驱动关闭时先停腰部卡。回正、稳定和交还共用 12 秒，途中故障只用剩余时间，到期仍尝试写零权重。
另留 0.5 秒给线程退出，跳过等待 `fsm_mode`。部署保留 30 秒宽限期，供腰部和后续插件依次停止。

## 实时动作调速

主要入口是 `g1_teaching` 的「运行技能」表单：`SPEED_SCALE` 与资产 ID、执行确认等参数并列，范围 0.5～2，默认 1。通过 `preview` / `run` 传入相同的 `speed_scale`，便可从动作开始按所选倍速执行，无需使用实时调速。例如先用 `{"action":"preview","asset_id":"<资产ID>","speed_scale":0.5}` 预览，再按返回的 `execution_arguments` 完成原有确认后执行。修改倍速需重新预览，实际倍速受轨迹限速约束；移向起点和结束交权阶段使用原流程。

补充入口仍保留：运行中在同一张卡片选择「实时调速」，传入 `{"action":"set_speed","speed_scale":2}`；通过「查询当前倍速」或 `{"action":"speed_info"}` 获取状态。运行中调速不要求重新预览或重启动作。

同卡片的 `set_speed` 只调整该 teaching 服务当前执行的动作，以动作 ID 检查归属，不能修改其他控制器的执行。没有可调速动作时返回明确错误，不保存实时设置供下一遍使用；下一遍由该次 run 的 speed_scale 决定，不传则为 1。

当前 Core 按整个 teaching 工具声明的双臂资源对 Agent 调用做互斥，因此 Agent 在示教执行中调用同卡片 `set_speed` 可能等待动作结束。画布手动调用及直接 MCP 调用不受这个 Agent barrier 影响；Agent 需要运行中调速时使用下述独立 `motion_speed_control`。本驱动不修改 Core 调度代码，也不将整个 teaching 工具声明成无资源以绕过运动互斥。

先通过 `g1_teaching` 的预览和执行流程，或 `teleop_control.play`，开始执行已验证的录制。动作进入轨迹执行阶段后，可调用 `motion_speed_control`：

```json
{"action": "preset", "preset": "2x"}
```

也可用 `{"action":"set_speed","speed_scale":0.8}` 设置倍速，用 `{"action":"info"}` 查询当前状态。预设包含 `0.5x`、`0.75x`、`1x`、`1.05x`、`1.1x`、`1.25x`、`1.5x`、`2x`。

调整会在当前动作进度上平滑生效，不重新开始动作。返回值包含请求倍速、目标倍速、当前倍速及允许范围；超出当前轨迹允许范围的请求会被限制。没有可调速动作时返回 `no_adjustable_replay`。启动卡片只准备服务，不会执行动作。

第一版适用于通过连续性和速度校验的双臂录制；包含 `hold` 或未通过校验的轨迹继续使用原执行流程。移向起点和结束交权阶段不受调速影响。厂商预设手势、实时遥操输入、行走和全身运动不在此卡片的能力范围内。

## 构建

G1 使用 `unitree/g1/Dockerfile`，默认从 `bj-warehouse.tencentcloudcr.com/phanthy-motus/ros-base:latest` 安装系统库、数值依赖、Pinocchio wheel 和 CycloneDDS，再复制业务源码。普通 pip 依赖统一维护在 `requirements.txt`，Dockerfile 在编译 CycloneDDS 库后通过 `pip install -r` 安装，包括从源码安装其 Python 绑定。依赖步骤位于业务源码 COPY 之前，正常构建可复用 Docker 缓存。

在仓库根目录执行本地 ARM64 构建。与现有 build.sh 一样，构建上下文需要包含共享 common 目录：

```sh
G1_BUILD_CONTEXT=$(mktemp -d)
cp -R unitree/g1/. "$G1_BUILD_CONTEXT/"
cp -R common "$G1_BUILD_CONTEXT/common"
docker build --platform linux/arm64 \
  --build-arg PYPI_MIRROR=https://pypi.tuna.tsinghua.edu.cn/simple/ \
  -t local/g1:dev "$G1_BUILD_CONTEXT"
```

非 Docker 环境安装 requirements 前，也须先安装 CycloneDDS 0.10.5 库并设置 `CYCLONEDDS_HOME`；之后仍须按下一节安装带校验的定制 Pinocchio wheel。

`ROS_BASE_IMAGE` 可指定 ROS 基础镜像，`PYPI_MIRROR` 可指定 Python 包索引。原有 `./build.sh unitree/g1` 入口保持可用，但该脚本会按 `.env` 配置推送镜像。

镜像沿用数值库的线程默认值。IPOPT 对实际姿态求解仍限制为 65 毫秒 CPU 时间和 30 次迭代，
超时或不收敛仍拒绝动作。首次启动自检还包含数值库加载时间，详见下方反馈和自检说明。

### 重新生成 Pinocchio wheel

普通 PyPI `pin` wheel 不包含所需 CasADi 绑定。Dockerfile 通过 `PIN_WHEEL_URL` 单独安装预编译 wheel，并使用 pip 原生 URL 哈希校验 `#sha256=${PIN_WHEEL_SHA256}`；内容不匹配时构建失败。该 wheel 适用于 Linux ARM64、Python 3.10 和 glibc 2.35 及以上版本。已有依赖保持不变，pip 使用 `--no-deps`；安装后沿用版本和 CasADi 模型检查。开发环境先导入 `casadi`，再导入 `pinocchio.casadi`；缺失绑定时明确报错。

需要重新生成 wheel 时，在已安装相同数值依赖的 Linux ARM64 环境执行：

```sh
CMEEL_JOBS=1 CMEEL_RUN_TESTS=OFF \
CMEEL_CMAKE_ARGS="-DBUILD_WITH_CASADI_SUPPORT=ON -DBUILD_TESTING=OFF -DBUILD_EXAMPLES=OFF -Dcasadi_DIR=/usr/local/lib/python3.10/dist-packages/casadi/cmake" \
python3 -m pip wheel --no-cache-dir --no-build-isolation --no-deps --no-binary=pin \
  --wheel-dir /tmp/pin-wheel pin==4.1.0
```

当前默认 SHA-256 为 `bde8d1726200b93ee2fd291128ccc97d32123db6e1b49dfaa4b311cbfcaa28ef`，来源是2026-10-12已验证的 Linux ARM64 构建产物及当日构建记录；不是以当前下载内容重新确定的期望值。

重新发布时，先在验证后的原始构建产物上计算 `sha256sum` 并保存构建记录，再上传。构建时同时设置 `PIN_WHEEL_URL`（不带 URL fragment）和 `PIN_WHEEL_SHA256`。只换下载地址仍会使用原哈希并拒绝不同内容。`CMEEL_RUN_TESTS=OFF` 仅关闭依赖上游的打包测试，项目回归须单独运行。

## 安装与启动

在 Agent Core Web 界面的部署页选择 Unitree G1 Driver 和已发布版本，完成部署。驱动注册后，在 Canvas 中添加所需卡片。通用操作见[仓库部署说明](../../README.md#deploy-via-web-dashboard-recommended)。

本地开发需要先具备 ROS Humble、项目 ROS 消息包、Unitree SDK 和 G1 运行依赖。准备方法见[运行环境与构建说明](#构建)。在仓库根目录执行：

```sh
source /opt/ros/humble/setup.bash
source /ros_ws/install/setup.bash
export PYTHONPATH="$PWD${PYTHONPATH:+:$PYTHONPATH}"
python3 unitree/g1/main.py eth0
```

将 `eth0` 替换为连接机器人网络的实际网卡。将 ROS 消息包的 setup 路径替换为本机工作空间路径。启动前配置 ROS 环境，要求见“运行配置与限制”。

驱动默认读取同目录的 `config.yaml`；使用 `CONFIG_PATH` 可指定其他配置文件。`mcp_port` 设置 MCP 端口；`ros_namespace` 为空时使用规范化后的主机名。

## 运行配置与限制

- ROS 使用 FastDDS、domain `42` 和 `/opt/phanthy-motus/dds-local.xml`。部署模板设置 `ROS_DOMAIN_ID`、`RMW_IMPLEMENTATION` 和 `FASTRTPS_DEFAULT_PROFILES_FILE`；本地运行也需提供这些环境变量及配置文件。
- Unitree SDK 使用 CycloneDDS、domain `0` 和启动参数指定的机器人网卡。容器入口默认使用 `eth0`，可通过 `NETWORK_INTERFACE` 修改。
- G1 的 `LowStateSource` 独占 `rt/lowstate` 订阅，通过独立线程读取和解码，使用 `KeepLast(1)`。状态插件与手臂执行器共享缓存；重复或延迟样本不会刷新源数据时效。停止时先等待读取线程退出，再关闭订阅。
- [Driver SDK 适配层](sdk_adapter.py)通过原有 `ChannelFactory.CreateChannel` / `Channel.SetReader` 创建通道，不创建额外 DDS participant。G1 随包 SDK 增加可选 `Channel.IterRead`，由 LowState 独立读取线程和无监听器的其他反馈线程使用。升级随包 SDK 时须保留此接口，并重跑 `tests/test_dds_receive_threads.py`，同时核对两个接收通道、源帧和手臂快照均低于 100 ms。连续读取时复用等待对象，空闲 100 ms 后重新建立。停止时由读取线程先释放迭代器再关闭通道。旧 SDK 仍走有界单次读取。LowState、执行器 FSM 与 `rt/arm_sdk` 观察订阅均保留最新一帧；需要回调的反馈由 Driver 自有线程执行有界读取，停止后 join 并只关闭底层 reader 一次。随包 SDK 的排队订阅（包括 RPC 回复）每路增加一个 ch_take 线程读取和解码，再经原有有界队列交给 ch_reader，关闭时等待线程退出。未显式指定读取策略时，RPC、SLAM 事件和音频消息的 DDS 历史深度与回调队列容量一致，避免连续消息在解码前相互覆盖。状态和点云保留原接收策略。未排队的回调仍用原监听器。适配层仅过滤自身读取作用域内由 `StopIteration` 产生的空读告警，其他线程及真实异常日志保留。SDK 读异常可能只返回空值，安全判断仍依赖反馈时效，不能以订阅存在证明反馈有效。
- G1 数值进程首次自检时先用已知解的二元问题检查 IPOPT 后端，失败即拒绝就绪。该检查不含关节数据，也不写入求解历史。随后仍须在真实模型上按原 65 毫秒 CPU 和 30 次迭代上限完成测量姿态自检。
- 动作 99 的 no-reply 发送封装位于 Driver 适配层，发送成功不代表姿态完成；不改变现有 Reset/停止/交权状态机，也不让原本不发 99 的操作新增动作。
- [部署模板](deploy/service.yml)使用宿主网络并挂载设备和持久数据目录。相机、麦克风、雷达和空间操作分别依赖对应设备或厂商服务；卡片注册成功不代表已收到传感器数据。
- `servo` 和 `servo_eef` 默认关闭。启用前核对关节布局、夹爪和腰部配置，并阅读对应模块说明。驱动没有统一的多控制器仲裁，不要让多个控制源同时控制同一组关节。
- SDK 请求成功与实测动作完成是不同状态。检查返回结果和本体反馈；软件检查不能替代物理动作验收。

## 开发与验证入口

G1 的运行依赖见 [requirements.txt](requirements.txt)。[测试依赖清单](tests/requirements.txt) 单独固定两个云测用包。仓库根目录的 `tests/test_g1_led_cycle.py` 用 `jsonschema` 核对灯效参数，`tests/test_pico_feedback_dds.py` 用 `aiohttp` 跑带 TLS 的 WebSocket 回环。当前云测在构建出的镜像中直接收集这两项测试，未自动安装机型的测试依赖，因此 Dockerfile 暂时同时安装两份清单。镜像仍包含这两个包及其依赖。云测入口支持单独安装后，可删除 Dockerfile 中测试清单的 COPY 和第二个 `-r`，用同一轮构建核对这两项测试仍执行。

校准时只在当前模型上生成姿态。若首次只读显示结果超时，仅在空闲、没有控制权和输出、能够取得更新的有效反馈时再计算一次。结果返回后重查控制权，并按生成该姿态的关节反馈时间戳检查 200 毫秒上限。反馈过期、控制权改变或再次超时都返回错误。不会重放运动命令。

- [仓库构建流程](../../CONTRIBUTING.md#building-docker-images)：业务镜像构建与发布入口。
- [G1 专项说明](motion/README.md)：遥操使用、运行依赖、数值实现和隔离验证。
- [关节连续控制](servo.py)与[末端连续控制](servo_eef.py)：输入契约、硬件配置和执行限制。
- [G1 测试目录](tests/)：音频、视觉、状态和遥操测试；[共享测试目录](../../tests/)另含 G1 SDK、连续控制和导航测试。

测试环境要求和结果边界以对应测试说明为准。离线测试通过不代表设备、DDS 通信或机器人动作已验收。
