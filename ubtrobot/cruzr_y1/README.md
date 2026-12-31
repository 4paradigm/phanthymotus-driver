# UBTECH Cruzr Y1

框架和驱动运行在外挂 Jetson，通过有线网络复用原厂服务，不停止或重建机器人容器。仅 driver 仓库有改动，无框架/前端修改。

## 部署

- Jetson `eno1` 使用未占用的 `192.168.1.x/24`，不在该口设置默认网关；现场使用 `.77`。互联网走另一接口。
- 导航板 `.4`、运控板 `.112`、Android 交互板 `.111`；正常驱动无需 SSH 私钥。SSH 仅供操作员维护，私钥留在 Jetson 用户 `~/.ssh/`，权限0600，不放镜像。
- 使用 `deploy/service.yml`；MCP `http://localhost:15751/mcp`，**只监听127.0.0.1:15751**，不在eno1/Wi-Fi等LAN地址上接受直接MCP连接；同机host-network Core继续走localhost注册。父进程只加入 loopback DDS domain42；独立 reader 从 eno1/domain23 接收 `/odom`、`/imu`、`/scan`、可选 `/slam/pose`。
- reader RPC `127.0.0.1:18748` 只允许本机；原生 gRPC 动态端口从 Registry 发现，rosbridge 位于 `.112:9090`。不向外网转发这些端口。
- 接收进程按本机单调时钟检查 `/scan`、`/odom` 和 `/imu`。默认持续 5 秒没有新帧后，等有线链路和同网段地址可用再重建失效的订阅。三路都中断或地址变化时重建整个机器人侧 DDS 上下文，保留本地 RPC 和相机会话。连续未发现数据时重试间隔最长 30 秒。地图和可选位姿不参与断流判定。
- 重连不会延长旧数据的有效期。整组重建后如原厂时钟明显回退，需要多帧时间戳连续前进并与本机收帧间隔相符。用 `/health` 的 `sources_age_s`、雷达卡的 `clouds_published` 增量和 Navi 的 `lidar_age_ms` 核实恢复。订阅重建本身不代表导航已收到点云，也不提供断流停车保护。
- `CRUZR_Y1_ROBOT_INTERFACE/IP/DOMAIN`、`CRUZR_Y1_WORKER_URL` 可覆盖部署设置；源模型用 `plugins.model.urdf_path` 或 `CRUZR_Y1_URDF_PATH`，主进程与 reader 使用同一模型路径。

### 生命周期与升级

框架“开启智能控制”才对选中卡片 dispatch start；关闭调用 stop。运行时进程启动调用 Python start() 只注册，不自动采集或运动。ready/running 是生命周期确认，info 另报 loading/stale/error。

此版本工具接口有变化：旧 `arm` 换 `arm_gesture`，工业作业准备已合并到 `arm_gesture`（移除 `industrial_action` 卡），旧 `lift` 换 `lifting`，旧 `chassis_state` 删除并合并 `loco_state`。旧 `loco/nav/localization/camera_head/camera_depth` 节点也需换成当前卡片。刷新工具列表、删除过期节点并重新绑定。Jetson 源码热更新不替代镜像发布，重建旧镜像会丢失热更新。

## 卡片与参数

### base_drive — 与 Kuavo 5-W 的共有接口一致

- `move(vx,vy,vyaw,duration)`：本体 X/Y 速度 m/s，逆时针角速度 **deg/s**；未填写速度为0。duration 为0.1–10秒，或-1持续至stop_move。无避障。
- `move_relative(x,y,yaw,speed)`：相对机身位移，米；yaw为度，范围[-180,180]，合位移≤5m。speed为low/medium/high，对应限速30%/60%/100%。按有效odom闭环，到位阈值2cm/1°、稳定0.5秒，停车反馈后ACP完成；停滞8秒或总计120秒报错并请求停车。
- `stop_move()`取消本卡运动，不制动其他卡片导航。生命周期stop也走本卡取消。info读取状态与限速。
- 默认平移**合速度≤0.8m/s**、旋转≤1rad/s（约57.2958°/s）。硬件RPC、配置项 `max_angular_speed_rad_s`、base_servo及odom仍为SI弧度制，MCP角速度只转换一次。

[官方产品页](https://ihdev.ubtrobot.com/zh-cn/products/cruzr-y1/)标注额定速度1.5m/s。现场GetDeviceInfo和硬件配置报告X/Y=5m/s、角速度1rad/s，但配置同时注明出厂默认值待整机确认；不把5m/s作为已验证机械安全速度。0.8m/s低于产品额定值，但本轮没有实机运动验收。

### base_servo — Navi 连续速度控制

Y1 只注册一张连续速度执行卡 `base_servo`。Navi 负责目标跟踪与避障，`base_servo` 接收速度流，执行限速、停车、驻车转自主及底盘控制权交接。`base_drive` 继续负责定时、定距和定角度动作。

#### 旧画布与客户端迁移

升级前先停止上游任务，关闭智能控制，确认底盘停稳且已释放控制权，保存原配置快照。升级后刷新工具列表。同一台 Y1 的不同项目或终端不要同时控制底盘。

- **已有 `base_servo` 节点**　保留节点和 Navi 连线。打开左侧齿轮，核对空跑、启动时自动切换、仅转向和平移速度档位。原先使用 `custom` 的项目必须明确改选 `slow`、`normal` 或 `fast`，不能按原数值自动换算。保存并重新启动项目，让 Navi 重新读取控制接口。
- **旧配置中的数值和来源**　Core 按新卡片的配置表过滤旧画布里已经撤下的字段。直接调用的请求和自备部署文件的 `plugins.base_servo` 仍需移除 `max_linear_speed_mps`、`max_vy`、`wz_limit`、`linear_acceleration`、`angular_acceleration`、四个 `min_*` 字段、`footprint_half_length`、`footprint_half_width`、`turn_radius_m` 和 `footprint_source`。直接向驱动传入这些字段会导致整批配置被拒绝。原先单独限制横移、降低加速度或增大车身尺寸的项目，须先按下文核对新限制和整机外缘，确认适合现场后再启用实控。
- **使用过独立 `loco_servo` 的画布**　移除旧节点，将 Navi 的速度输出改接 `base_servo`。已有 `base_servo` 时直接复用，避免重复添加。驱动读取 `plugins.base_servo`，默认空跑，不会自动导入独立卡的配置。请对照原配置快照在左侧齿轮逐项核对并保存。
- **旧客户端**　先用 `config` 设置参数，再通过 `start` 传入速度话题。只要 `start` 夹带任一齿轮字段，哪怕与已保存值相同，驱动也会拒绝整个启动请求，保留原配置。这样可以避免忽略临时 `dry_run=true` 后意外按已保存的实控配置启动。没有画布实例时，实控仍需操作者单独执行 `resume` 并明确传入 `confirm_motion=true`。
- **旧部署配置**　保留 `plugins.base_servo` 的部署开关 `enabled` 和期望频率 `expected_hz`。两者不进入齿轮和 MCP `config`。保留 `plugins.base_drive` 的本机上限，若缺少平移或转向上限，相应轴沿用旧版 `base_servo` 的保守缺省值（0.10 m/s、0.20 rad/s）。随附配置已声明两项上限。统计信息请读取 `info.counts`，校验通过看 `validated`，底盘实际接受的新指令看 `applied`。

#### 接线与启动

1. 在左侧 Y1 工具列表搜索 `base_servo`，从工具旁的齿轮进入共享配置。第一次保留 `dry_run=true`。共享齿轮在项目运行期间锁定。需要持久保存时，先关闭智能控制，保存后重启项目。运行中的调整见下文。
2. 将 Navi 的 `control/velocity` 输出接到本卡。将 `loco_state` 的第二口 `state/odom` 接回 Navi，按导航任务接好目标和深度等感知输入。本卡自行旁听同一 Y1 的里程计。
3. 启动项目，点卡片右上角的「详情」查看模式、收帧、校验和输出速度。卡面只提供 `pause` 和 `resume`。调用 `info` 可查看完整的 `input_topic`、`control_interface`、限幅后的 `output` 与 `counts`。空跑不占用底盘，不调用准入、运动或停车接口。
4. 实控前先停止上游任务，确认现场安全。关闭空跑后有两种启动方式。默认启动后显示 `armed=false`、`awaiting_confirmation=true`，由操作者点击 `resume`。需要直接执行 Navi 时，在齿轮勾选「启动智能控制时自动切换自主模式」并保存。之后点「开始智能控制」即申请底盘实控。两种方式都要核对 `state=ready`、`armed=true` 和 `receiver.state=running`，再下发导航目标。无需执行 `base_drive`。
5. **自动切换是共享设置。** 已开启时，任何使用此共享配置的已连线画布都可能在启动时解除驻车，随即响应新速度。Core 手动启动和开机恢复发送相同请求，启用前请关闭项目自动启动，限制 MCP 客户端访问。驱动进程启动、配置重放和空跑本身不会解除驻车。项目关闭后驱动清除本次启动许可，下次由 Core 重放已保存的齿轮设置。
6. **停止导航后再执行**　Navi 取消目标，未直接调用本卡的 `pause`。等底盘停稳后可以点击 `resume` 重新检查模式，再在 Navi 下发新任务。若始终处于自主且本卡仍就绪，可直接下发新任务。普通避障零速和指令到期均不强制暂停。运动在途、停车未确认或仍在连续零速保护期时拒绝重建会话。
7. **暂停底盘后再执行**　`pause` 取消等待或暂停并解绑订阅，中断钩子也调用它。暂停底盘不会取消上游目标。恢复前先结束旧导航，确认现场安全，再点 `resume` 和新任务。关闭项目调用 `stop`，需重新开启智能控制。有过运动指令时，须收到停车回执且原厂状态报告 `moving=false` 才可交权。结果不明时保留占用，处理现场异常后重试暂停或停止。

#### 实控恢复与底盘模式

- 自动切换和实控 `resume` 使用同一套检查。先取得控制权，检查原厂工作流、导航和建图均空闲，未充电，系统和底盘无急停，底盘静止且无故障。推行、急停、未知状态均拒绝，驱动不会复位急停。
- 已自主时不发送切换指令。驻车时按[优必选底盘接口说明](https://ihdev.ubtrobot.com/zh-cn/guides/system-services/hardware-control/chassis/)调用一次全零速度的 `Drive`，看门狗不超过 100 ms。只有原厂状态时间戳推进、模式变为自主且安全检查仍通过，才创建新订阅。该准备请求独立于 Navi 指令计数。
- `mode_transition` 记录本次准入结果。`already_autonomous` 表示已自主，`parked_to_autonomous` 表示已确认切换。它不代表实时底盘状态。核对 `loco_state` 的 `chassis_mode` 和 `chassis_moving`。暂停或停止不会自动恢复机械驻车。
- `mode_check_required=true` 时保持占用且不接收速度。请求超时仍有可能已经解除驻车。先由现场人员核实安全和实际模式，再用 `pause` 或 `stop` 只读复核，不重发切换请求。切换写入结果未明且底盘仍回报同一健康静止快照时，单次操作最多读取 3 次，每次间隔 40 ms。只有读到更新的健康静止状态（驻车或自主）才能交还控制权。明确的固件拒绝不需要等待切换时间戳推进。
- 复核成功后，`info.mode_transition=stationary_rechecked`，`mode_recheck.mode` 和 `attempts` 记录复核时的底盘模式和读取次数。时间戳始终不变会报 `chassis_timestamp_unchanged`，时间倒退会报 `chassis_timestamp_regressed`。状态异常、失联或未更新时仍保留控制权，先排查原厂状态源，恢复后再复核。不要用其他运动卡尝试解锁。

#### 运行中调参和控制权交接

- **画布配置**　四项共享设置均在左侧齿轮保存。`pause` 和 `resume` 均无参数表单。旧版画布若在恢复时附带调参字段，驱动会拒绝该请求，请刷新画布。
- **启动后核对档位**　Core 先用 `config` 下发保存值，再用 `start` 传入实例和连线。核对 `base_servo.info` 中的 `speed_preset`、`vx_limit`、`vy_limit`、`wz_limit` 和 `control_interface.limits`。尺寸来源只在 `control_interface.footprint.source` 中声明。若档位与齿轮不同，先检查旧实例配置里是否还保存着同名字段。部分版本的 Core 会在发送 `config` 前优先采用实例值，驱动仅凭收到的配置无法识别来源。
- **重启后仍待确认**　`stop` 清除驱动内本次自动切换许可，不写回 Core 保存的设置。`pause` 只暂停当前会话。若下一次启动前没有收到重新启用自动切换的配置，实控将显示 `auto_arm_on_start=false` 和 `awaiting_confirmation=true`，不会继承上一项目的许可。核对当前画布和齿轮配置，确认现场安全后由操作者执行 `resume`。
- **调用约定**　`inputSchema.properties` 声明画布提供的 `instance_id` 和 `input_topic`。两者不进入齿轮配置或 `resume` 表单。画布在 `start` 时提供实例 ID 和连线，单实例执行 `resume` 时自动附带同一话题。实控恢复时若附带实例 ID，须与启动时记录的 ID 一致。
- **实控授权风险仍未消除**　按验收要求保留无参数 `resume`。已启动的画布实例存在时，可调用该卡的 MCP 客户端可以从 `info` 读取连线话题，并据此发起实控恢复。驱动无法验证是否由操作者点击，驻车时还可能切换到自主模式。只允许经操作者确认的客户端发起实控恢复，不要让智能体自动调用。强制区分调用来源仍需 Core 提供可信的授权信号。缺少画布上下文的旧客户端须本次明确传入 `confirm_motion=true`。该字段不写入配置，显式传入其他值无法恢复实控。
- **驱动即时调参**　通过 MCP 给 `base_servo` 发送 `{"action":"config","speed_preset":"slow"}` 等配置。相同配置不打断控制，无效组合整批拒绝。运行中仅收紧限制或切到仅转向时，驱动清队列并停车，实控须确认停稳，随后仅接收配置变更后的新指令。保留当前来源和序号校验，从零重新加速。等待在途写入超时或停车失败时保留旧设置和控制权，先处理故障并重试暂停。
- **切换空跑**　项目启动后仍在等待实控确认时，打开空跑可直接接收并校验指令，不占用底盘。已经手动暂停的卡片保持暂停。正在实控时切到空跑，先确认停稳并交还控制权，保持暂停。正在空跑时关闭空跑也会暂停。
- **需要重新确认的情况**　实控期间提高任一有效速度或加速度上限、关闭仅转向，都会暂停。例如从 `fast` 换到 `normal` 时，平移限速降低，但两项加速度上限都提高，仍需确认停稳后执行 `resume`。检查 `state` 和 `armed`，关闭空跑或保存设置不会自动取得实控权。
- **上游参数核对**　驱动立即按新设置限幅，已启动的 Navi 可能沿用旧参数。控制接口变更、上游回传声明不一致或请求超过轴上限时，`navi_restart_required=true`。保留原诊断字段名，所有速度来源均可核对。查看 `navi_contract` 中的状态、来源 `source` 和差异字段 `fields`，以及 `last_navi_limit_violation`。暂停或恢复本卡不会清除此提示。先保存设置，停稳后重启项目，核对上游读到的新声明。存在来源告警时，须由该来源后续有效指令回传一致的声明才显示 `echo_matched`。`unknown` 表示未拿到回传。回传核对只提供诊断，不放宽限速、代替实控确认或改写上游指令。
- **自动交接**　`base_drive.move`、`base_drive.move_relative`、`controlled_spatial.navigate_to_pose` 和 `controlled_spatial.navigate_to_tag` 通过参数及运动确认检查后，可以请求实控中的 `base_servo` 暂停。确认停止与释放后才能接管。相对移动在交接完成后读取里程计原点。交接期间拒绝第三方抢占，停车结果未知时不执行新动作。动作结束后伺服保持暂停，不重放旧速度。空跑只旁听。其他控制者和地图编辑沿用原有互斥规则。

#### 参数与协议

画布齿轮与 MCP 的 `config` 只接受以下四项设置。

| 配置 | 行为 |
|---|---|
| `dry_run` | 默认开启。只接收、校验并预览速度，不向底盘发送运动指令。 |
| `auto_arm_on_start` | 默认关闭。仅在 `dry_run=false`、已保存开关、实例 ID 有效且只连一路速度话题时允许启动申请实控。勾选后，即使请求未带 `confirm_motion` 也可申请实控，包括 Core 无人值守恢复项目。显式传入该字段时仅接受布尔值 true。卡片无法区分人工点击和自动恢复。 |
| `rotate_only` | 默认关闭，允许前后和横移。开启后两者均清零，只保留转向。与 `dry_run` 一起提供给 Navi。 |
| `speed_preset` | 选择平移合速度和加速度，默认 `normal`。前后与横移共用该档的平移上限。 |

**档位与 Navi 声明**

| 档位 | 平移合速度上限 (m/s) | 平移加速度 (m/s²) | 角加速度 (rad/s²) | 10 Hz 标称步长（平移 m/s、转向 rad/s） |
|---|---:|---:|---:|---:|
| `slow` | 0.15 | 0.3 | 0.6 | 0.03、0.06 |
| `normal`（默认） | 0.30 | 1.0 | 1.0 | 0.10、0.10 |
| `fast` | 0.50 | 0.3 | 0.6 | 0.03、0.06 |

- 平移合速度最多 0.80 m/s，转向最多 1.0 rad/s。`plugins.base_drive` 对应上限更低时取较低值。平移还受所选档位限制，因此随附配置下最高档为 0.50 m/s。档位不改变转向上限。斜向运动按比例缩小超出合速度上限的目标。
- 两项加速度随档位确定，不能单独设置。`control_interface.limits.max_delta_per_step` 按加速度除以期望频率声明标称步长。实际加速步长还受收发间隔和方向限制，显式零速直接归零。
- 前后、横移、原地转向和行进转向的最小有效速度均未标定。`min_vx`、`min_vy`、`min_wz`、`min_wz_moving` 固定为 0，不向 Navi 声明最小速度，不主动抬高小目标。[离线标定](LOCO_CALIBRATION.md)只报告候选值，不回写配置。
- `control_interface.footprint` 固定声明 `half_length=0.35`、`half_width=0.35`（米）和 `source=estimate`。内部 `turn_radius_m=0`，接口省略该字段，由 Navi 根据长宽推算。030 裸底盘实测半长 0.35 m、半宽 0.30 m。实控前需核对双臂、附件和载荷在导航姿态下的外缘和旋转范围。若估计尺寸不足以覆盖整机，不要按此声明通行。

输入为 Core 域 42 的 `std_msgs/String`。每次 `start` 必须由画布连线或客户端显式提供一个绝对 ROS 话题，可传 `input_topic` 或单项列表 `input_topics`。缺少速度源、接入多路或两个字段不一致时，空跑和实控均拒绝启动。停止后重新启动需再次提供话题。

协议为 `motus.control/1`，`mode=twist`，机身坐标系 `base_link`。六轴顺序为 `[vx, vy, vz, wx, wy, wz]`，只接受前后、横移和转向。转向使用 rad/s，区别于 `base_drive.move` 的度每秒。

`ControlSink` 校验消息、时效、来源和序号。默认期望 10 Hz，速度下发上限 20 Hz。非零指令取最新帧，合法零速立即锁存停车，后续运动不能覆盖。刷新沿用原速度和截止时间。硬件看门狗超时也终止旧帧刷新。

**持续停车后恢复**　连续两帧经校验的输出为零后，通常需要同一来源连续两条有效非零指令才恢复。两条指令的序号须相邻，发送和观测时间须晚于停车且递增。第一条只记录时序，保持零输出，不排队、不续发。第一条仍有效时才可按第二条重新限步起步。再次收到零速即取消待确认的起步。首次启动、单帧零速后的恢复沿用原流程。保护不依赖控制器名称或周期性的接口回显。

**换源接管**　不同来源的指令不能拼成两帧。保留更高优先级来源的即时接管，限于停车来源仍在看门狗窗口内、首次换源已通过 `ControlSink` 仲裁、优先级严格更高且指令和观测均晚于停车的情况。同源提高优先级、等优先级换源和超时后换源仍需双帧。来源和优先级由发布者填写，均不能证明操作者身份。

正常 10 Hz 下，持续停车后恢复约多等 0.1 秒。若帧过期、丢序或观测时间不更新，会继续等待。可从 `last_command.reason=awaiting_navi_restart` 和 `counts.restart_wait_frames` 区分等待和底盘拒绝。减少单帧起步会合并相邻停车段，不能据此认定前方障碍已消失。

**速度和加速度限制**　加速时按期望周期、接收间隔和距上次新指令下发的时间三者中的最小值计算，续发不重置计时。排队造成的短发送间隔不收紧减速预算。Y1 根据速度变化方向把平移加速度分配给前后、横移两轴。`ControlSink` 先逐轴限步，再检查各轴上限，限步后仍越界则拒绝整帧。换向时，逐轴限步后的平移合速仍可能超限。此时驱动修正合速，并用 `rebase` 将修正后的输出作为下一帧的起点，避免从未下发的速度继续加速。

**超限请求的处理**　`outside_limits` 仅提示上游的原始请求超过声明值。卡片不会因此提前丢弃指令。较新的非零请求可以替换待发指令，实控下经缩放和限步后可能起步或换向。连续超限的转向请求可能先执行数帧，随后因限步后仍越界而被拒绝。被拒绝的帧不续期，旧指令到期会停车，后续通过校验的新帧仍可重新起步。请按 `seq` 核对 `last_command` 和 `last_drive`。

若同一运动来源发送了序号更新的全零指令，但指令或观测已过期，卡片仍将其计为拒绝和过期，同时执行本地保护（`stop_reason=expired_zero`）。清空待发运动、取消当前续发，拦截该来源迟到的旧序号。已下发过速度且未确认停车时，先执行 Stop 并检查 `moving=false`。未下发运动时无需请求底盘停车。后续新速度仍须通过完整校验，停车保护不授予控制权。

过期零速保护由离线回归验证。真机收到正常零速指令不代表已触发 `expired_zero`。

#### 时限来源与待验边界

以下是协议和配置依据。实际有效期取指令、观测和接收看门狗剩余时间的最小值。[030 号机历史联测记录](LOCO_CALIBRATION.md)列出了旧版驱动的里程计、收帧、排队和底盘调用时延。新版接收与启停流程仍需真机复测，实际停稳时间和停车距离尚未独立测量。

| 时限 | 依据与检查方法 |
|---|---|
| 指令 TTL | [Navi 协商逻辑](https://github.com/4paradigm/phanthymotus/blob/ba1497597b15798c7829aa697de1c65f077b42da/actucore/plugins/control_stream/negotiate.py#L236-L255)取两个控制周期，至少 50 ms，最多到接收看门狗。离线回环 10 Hz 协商出 200 ms，降到 5 Hz 时为 300 ms。`base_servo` 通过 `rate.max_command_ttl_ms` 声明 300 ms 上限，超过上限的输入整帧拒绝。 |
| 观测与接收 | `control_interface.rate` 声明观测上限 500 ms 和接收看门狗 300 ms。前者与 Navi 默认观测窗口一致，后者在默认频率下相当于 3 个周期。时间戳最多允许超前 50 ms。 |
| 底盘 Drive | [base_drive 配置](config.yaml)默认 100 ms。最高写入频率 20 Hz，每 50 ms 最多刷新一次。`base_servo` 把本次配置值记在 `hardware_watchdog_ms`，worker 按实际剩余时长进一步缩短，少于 20 ms 不下发。成功回执的 `last_drive.watchdog_ms` 是发给厂商的时长，实际停稳时间需独立测量。 |

控制链的 worker 请求使用独立的 1 秒 HTTP 超时。暂停或停止时，驱动先取消待发指令，再最多等待 150 ms 获取 I/O 锁，停车后最多等待 200 ms 确认控制线程退出。传输超时不能证明底盘已停。若返回 `terminal_confirmed=false`，核查现场状态与回执，不要绕过控制锁直接调用 worker。

#### 用 info 定位速度问题

画布通过「详情」调用 `info`，仅展示摘要。诊断接口兼容 `read` 别名。核对 ROS 节点 `cruzr_base_servo` 和实控时的 `owner=cruzr_servo`。

- `stream_scope` 标记速度流数据的归属。尚无记录为 `none`，当前会话为 `current`，暂停、停止或出错退出后保留的计数、指令、回执和延迟统计为 `history`。历史记录下 `output=null`、`lease_remaining_ms=0`。确认停车和交权应分别查看 `stop_confirmed` 和 `chassis_reserved`，仅凭历史标识无法判断是否已停稳。
- `receiver` 显示独立 ROS 接收线程的状态、最近一次轮询距今时间和错误。轮询每次最多等待 50 ms，空闲时即使 Navi 没有发帧也会继续轮询。线程异常或超过 300 ms 未完成轮询时，伺服停止续发并对已下发的运动请求停车。故障后不自动恢复实控。先核对停车结果，再用 `pause` 或 `stop` 清理。接收线程退出后才销毁订阅，退出未确认时保留控制权。
- `stop_stats` 按本次会话分别统计归零次数、发给底盘服务的停车请求和停稳确认，字段为 `holds_by_reason`、`requests_by_reason`、`confirmed_by_reason`。`recent` 保存最近 8 次请求的时间、原因、指令序号、TTL、帧龄、排队与 Drive 耗时。`already_idle=true` 表示服务无需向原厂再发 Stop。上游零速、限步过零、禁用轴归零分别为 `zero`、`limited_zero`、`masked_zero`。归零或请求计数不能直接当作实体急停次数。恢复会建立新会话，跨会话可在 Y1 驱动日志按 `[base_servo.stop]` 查找每次请求及确认结果。
- `counts.received / validated / dry_run_frames` 分别统计对应会话接收、校验通过和空跑校验通过的帧数。`coalesced` 统计被更新运动帧替换的数量。
- `drive_calls` 统计发往 worker 的速度请求，包含刷新。`accepted` 只计成功回执，`applied` 只计成功的新运动帧。`rejected / expired / refused / rpc_errors` 分别跟踪输入拒绝、时效问题、后端拒绝和调用异常。时效拒绝也可能计入输入拒绝。`stop_calls` 是停车请求次数。
- `latency_stats` 在每次新建订阅后重新计数，每项各保留最近 512 个样本。查询时按最近秩计算 `p50 / p95 / p99`，同时给出 `count` 和 `max`。各时长单位为 ms，空窗口的分位数和最大值为 null。统计不参与限速、续发或停车判断。
  - `receive_age_ms` 为收到指令时的指令年龄，`observation_age_ms` 为校验时的观测年龄。两者依赖时间戳，时钟偏差可能造成负值。`wait_ms` 是收帧到校验的本地排队时间。这三项包含提交校验后被拒绝的过期帧，不包含被覆盖的待处理帧。
  - `validated_interval_ms` 是相邻两次校验通过的间隔，含有效零速，受排队影响。`drive_interval_ms` 统计连续运动段内相邻两次 Drive 请求的发起间隔，含刷新，归零后重新起算。`rpc_ms` 统计 Drive 请求耗时，含异常返回。核查断流或停车还要看 `stop_reason` 和逐帧记录。
- `last_command` 包含序号、观测及指令时间、接收时间、处理时间、排队耗时和限幅前后速度。`step_clamped` 表示共享限步生效，`vector_scaled` 表示合速约束生效。`last_drive` 显示最近一次请求、是否刷新、回执和往返时间。两者按 `seq` 关联。`stop_reason` 记录最近一次归零原因。若 10 Hz 时观测已过 420 ms，只剩 80 ms，下一帧到来前仍应停车。此时先排查上游延迟和时钟偏差。
- `measured` 是最近一条有效的 `motus.odom/1` 机身速度，未知轴为 null。缺少有效反馈或样本超过 500 ms 时整项为 null。按时间戳对齐时检查 `clock_verified`。空跑拟输出、厂商接受和实车运动是三项独立证据。
- 原厂 ROS 里程计保留原始时间和首次接收时间。源时间与外挂板首收时间偏差在 2 秒内时，直接以源时间发布 `stamp_ms`。未来帧、过期帧和无源时间的 ROS 帧拒绝发布。已验证的时钟不允许回退。偏差绝对值超过 2 秒但未超过 2.5 秒时也拒绝发布，避免在回退边界上把过期帧当成新帧。
- 对 030 上相差数月的两路时钟，读取进程使用已有的 `/scan` 或 `/slam/pose` 作为时间参照，无需增加画布连线。偏差绝对值超过 2.5 秒时，至少连续取得 3 帧里程计且跨度达到 100 ms 才可换算。最近 500 ms 内无有效参照，或任一有效参照的时差与里程计相差超过 500 ms 时，暂停输出。重建订阅、断流或发生时间跳变后需重新积累样本。
- 里程计与参照流从源时间到本机单调时钟的最小观测差用于估算基准。在首次接收时间中扣除高于基准的排队延迟后得到 `stamp_ms`。排队、读缓存和订阅处理共用 500 ms 预算。初始各流共有的固定时延无法从单向记录推算，`verified=false`，不据此认定板卡已同步。速度指令和看门狗时限保持不变。
- **里程计回放与待验项**　030 过门、第二轮人体导航和 12 月 31 日人体跟随共 1,302 帧。按归档时间从头回放，每组前 2 帧等待基准，其余 1,296 帧通过时效检查。前两组只复核时间字段。新镜像仍需按[验收记录](LOCO_CALIBRATION.md#时效与看门狗依据)核对板卡时钟、Navi 和伺服反馈。
- 030 的原厂 `/odom` 平移速度在多次不同航向的测试中与里程计坐标下的位移方向一致。随附配置和缺省值均为 `plugins.loco_state.ros_twist_frame: odom`，只对原厂 ROS `odom → base_link` 反馈按同帧姿态反向旋转一次，保留原始数据和角速度。错误坐标系、缺失速度或无效姿态会阻止该帧输出。升级旧配置时，若固件已经按机身坐标报告 ROS 速度，须显式选择 `body`。非 ROS 输入仍按机身坐标处理。通过 `loco_state.info.twist_conversion` 核对。
- 在 `loco_state.info.odom_clock`、相机 `metadata.timing`、雷达 `latest.timing` 查看 `stamp_skew_ms`（接收减源时间）。`source_offset_large` 表示绝对偏差超过 2 秒，`source_unverified` 表示偏差小但未校时，`receipt_only` 表示仅知道接收时间。跨板接收时延包含在偏差中。驱动保留原始 ROS 时间，不校准板卡时钟。匹配 030 标定的头部相机另行估算采集时间到 `host_realtime` 的映射，见下文「030 号头部相机动态外参」。

`base_servo` 与定距移动和原厂导航共用 Y1 的 `MotionGate`。实控订阅前需确认原厂导航空闲、底盘静止且处于正常自主模式。worker 按伺服会话和递增序号拒绝该会话中迟到的速度写入。主进程和 worker 需要使用同一版镜像。此机制仅约束本驱动链路，其他控制终端仍需现场协调。

### arm_gesture

`action`先选类别，画布按x-action-params显示该类别专属的预设下拉；只用驱动现有协议，不修改前端。类别为posture（16）、box_handling（39）、depalletize（22）、pick_place（45）、eef_cnc（15）、lift_planning（2）、maintenance（14），共153项，每项有中文名称，执行映射仍使用原厂avatar动作。

例如action=posture，posture_preset=avatar_home（双臂平举）；action=box_handling，box_handling_preset=put_avatar_carton。每次必须明确选择本类动作，禁止跨类值、任意ID或JSON。仅保留画布公开的分类入口；旧execute(gesture)别名和list已删除，旧工作流请改用类别及对应preset参数。新分类作业超时预算280秒，仍由现有290秒监视器和ACP终态管理。

153项中42项在下拉标注具体限制原因，执行前明确拒绝：维护/伺服/控制器操作、缺少参数接口的JSON动作、待确认兼容性的电动末端、规划示例及仿真命名项。另111项可映射原厂流程，不代表逐项实机验收或不依赖工位/视觉。x-preset-availability给出可执行状态与限制原因，驱动在占用MotionGate/创建线程之前校验。

[完整预设用途目录](PRESET_CATALOG.md)。原industrial_action仍合并在本卡，长短边准备目标确实不同。home显示为“双臂平举”，底层avatar_home双臂零角目标不变，非标定。新增resource/motion_presets.json为约20KB文本，Docker仅复制该运行目录，无新增依赖；切勿只更新cards.py而漏掉该文件。

### lifting — 与 Panther 参数一致

`set_position(position_m,confirm_motion)`、`home(confirm_motion)`、start/info/stop；运动请求必须显式传布尔值 `confirm_motion=true`。position_m为原厂关节绝对坐标（米），不是离地高度。home使用配置 `home_position_m`（默认0），不是硬件归零标定。

原生 `joint-torso-lift` 显式映射为 ROS/URDF `prismatic_joint`，scale=1、offset=0。硬件范围[-0.4,0.43]与URDF范围[-0.35,0.4]取交集，再取用户更窄限位；默认只允许**[-0.35,0.4]m**。工具和worker双重检查，0.42m被拒绝。自定义模型缺关节、非prismatic或限位无效时禁止控制。越界反馈可读取并标记within_limits=false，但不作为unchecked hold目标下发。未执行升降运动验收。

### chest_panel — 胸前盖板

`start`只读取反馈；`open`打开、`close`关闭、`stop_motion`取消本卡任务，`status/info`读取状态，`stop`关闭卡片。沿用本驱动的画布启停约定，与底盘/手臂/升降共用MotionGate，执行前检查原厂工作流空闲。只允许固定开合，不暴露舵机ID、任意角度或标定命令。

复用交互屏原厂`servo_chest_plate`的MoveTo(0.01/-0.01)，不是把这两个值宣称为实际角度。运控板`.112:3000`提供Servo和BinarySensor接口。下限位对应`open_limit_reached`，上限位对应`closed_limit_reached`；两个均未触发显示unknown，同时触发显示fault并拒绝执行。目标限位持续稳定1秒后完成，`completion_basis=factory_limit_stable_1s`仅表示达到原厂限位。正常到位不补发Stop，以免打断原厂机械收尾；观察期间不重复发送运动指令。8秒未到位/读取失败则请求Stop并报错，保留资源直到显式stop成功。原厂Servo在Stop后仍报告MOVING，position也反映指令值，因此不据此宣称静止或计算开度；`physical_stop_confirmed=false`表示没有可靠的静止反馈。取消确认的是Stop RPC已接受，不能替代机械防夹保护；开合时请保持运动区域无手或物品。

**现场验证：**下限位触发后用户确认完全打开。早期实现到上限位立即Stop，用户观察仍剩约1/4开口；原厂交互屏完整开关对照则能完全贴合，且日志没有到限位后补发Stop。已移除正常路径的Stop，异常/取消仍发送；修正后的MCP卡片完整开→关实测已由用户确认开合正常、完全贴合。限位信号不能独立证明盖板贴合或静止，继续明确返回`fully_closed_confirmed=false`和`physical_stop_confirmed=false`，不伪造角度/开度反馈。

Dockerfile只增加该卡片源文件，协议增加约1.2KB的Servo/BinarySensor裁剪描述，无新增依赖或apt/pip层。

### controlled_spatial — 与天轶对齐共有参数

- `start_mapping(map_name,password,confirm_motion)`、`stop_mapping(confirm_motion)`；两者会切换底盘模式，必须显式确认。开始前要求底盘静止、无急停/故障且模式已知，记录原模式；StartMapping成功后调用EnterFreeDrive并确认自由推行。原先已自由推行则不改变模式。保存完成后仅在仍为本卡切入的自由推行且底盘静止时，按原模式调用Stop（自主）或Park（停车），并确认恢复；其他端已改模式时不覆盖。模式切换超时不重放，保留建图/恢复状态供info及stop_mapping重试；地图已保存后恢复失败，重试不会再次完成或保存地图。不要在正被推动时完成建图。模式交接本轮仅离线验证；reader重启会丢失内存中的交接记录，不能自动认领/恢复重启前的原厂任务。
- `tag_place(name,description)`记录当前有效地图定位；`untag_place(name,password)`；`list_tags()`。建图期间也允许这三项操作：原厂Mapper必须返回新地图UUID，tag_place还要求TRACKING定位的UUID与其一致；不依赖新地图已出现在保存列表，也不把旧地图/odom位置存入新图。缺少UUID或有效定位时明确拒绝，打点后建图UUID变化或最终保存UUID不一致时保留数据并报错，不自动迁移坐标。点位直接按该UUID原子持久化，正常完成建图后保留；切图/删图仍须先结束建图，打点仍要求底盘资源空闲。
- `list_maps()`、`delete_map(map_name,password)`、`load_map(map_name)`；名称必须唯一，UUID由驱动解析。
- `navigate_to_tag(tag_name,speed)`、`navigate_to_pose(x,y,yaw,speed)`；x/y米、yaw弧度。speed为[0.1,1.0]比例，默认0.5，乘配置max_speed_mps（默认0.5m/s）。
- `stop_nav()`、`get_pose()`、`get_localization_quality()`、info/action_status。
- Y1补充 `relocalize(x,y,yaw,timeout_ms)`，初始位姿可选，timeout1000–120000ms。

离散运动入口在driver dispatch层严格验证调用方提供的 `confirm_motion is True`：底盘move/move_relative、lifting set_position/home、chest_panel open/close、所有arm_gesture类别、导航/重定位、建图启停；检查位于资源占用、工作线程和worker RPC之前。schema按动作声明该参数并要求true，无默认true；`false`、1、字符串及缺失均拒绝。stop/cancel/status/start就绪不要求该确认。`base_servo` 默认在 `start` 后需单独执行 `resume`。开启自动切换的已连线画布会在启动时申请实控。导航不再自发填confirm，工作流不再提供关闭确认的构造选项。地图worker的confirm仅保留为地图写入意图，不作为人工运动许可；受保护操作仍另校验部署密码。CanvasCard启停与loopback都不是身份认证，confirm_motion也不是密码或可信的人类身份凭证；调用方仍须按交互流程取得操作者确认，不能自动填true或默认启用。

受保护建图、删除地图/标记保留天轶的password参数，但**没有默认密码**。部署时在私有 `plugins.controlled_spatial.password` 或卡片共享配置中设置；未配置或清空时拒绝受保护操作。configSchema和输入字段均标记password/sensitive，不返回配置值作为schema默认，不在info或worker请求中携带密码。升级后应重新设置私有密码，清理旧画布中可能保留的旧值。导航与地图操作仍受资源互斥、原厂空闲/定位状态和真实终态约束。

Y1没有已验证的地图卸载、墙/轨道/区域/POI管理，以及天轶专用导航mode/strategy等映射，所以不复制不能执行的参数或伪造支持。仅对已实现的共同功能对齐参数语义。打点存Jetson `data/cruzr_y1/tags.json`，按真实地图UUID隔离，不改原厂路网/虚拟墙。定位未tracking时不以odom冒充地图定位；MAP_LOADING无效大坐标已过滤。现场尚无可用地图，本轮未建图、删图、打点、导航或重定位实机闭环。

原厂Navigation返回1027/navigation aborted by PNC只表示PNC中止，不能据此确定底层原因。失败工作流附带diagnostics：Navigator状态/err_code、Localizer、Mapper及底盘ObserveStatus；每项只读、短超时，读取失败标available=false，不覆盖原始错误，不自动复位或重试导航。诊断为失败后采样，不是失败瞬间的原子快照。

所有运动卡共用MotionGate；未知运动结果保留资源，恢复后可用action_status核对。原厂空闲检查不是原子硬件租约，仍需验证多控制端协作。不会调用udoke-containers.sh停止原厂容器。

### spatial_map — 仿天轶的地图可视化

独立actuator卡，`start/stop/info`、`list_maps()`、`select_map(map_name)`、`clear_trajectory()`；map_name为已有唯一名称，留空恢复跟随活动地图。选择仅改变显示，不调用load_map、不建图、不启动导航、不占运动资源。进程启动不发布，画布start后以2Hz输出 `/<ns>/controlled_spatial/map`，格式 `sensor/mapping`、ROS消息 `UInt8MultiArray`；与天轶一致的17字节`<fffBI`头、float32 XYZ点、长度前缀JSON元数据及显示yaw符号。点云最多80000点，轨迹最多400点，2秒刷新地图/点位，0.5秒刷新有效定位。

隔离reader订阅之前已发现的domain23 `/map`（标准OccupancyGrid，BEST_EFFORT/TRANSIENT_LOCAL、depth1）。网格经已有二进制RPC传到主进程，不以JSON/base64转发格值；最多400万格。按真实resolution、origin位置和yaw转换占用格，未知格不画障碍。原厂MapRepository提供地图名/UUID、尺寸、边界、标记和虚拟墙；叠加controlled_spatial存储的本地点位，点位采用天轶同尺寸圆柱（半径0.14m、高0.82m）和实心朝向箭头（长0.55m），独立预留最多20000点，地图抽样不稀释点位。只有TRACKING且map_uuid匹配的定位用于机器人位置及轨迹，不以odom替代。

**离线实现边界：**本轮按用户要求未连接实机。`/map`实际类型/QoS、原点和原厂地图尺寸的一致性、地图定位方向尚待验收；`grid_alignment_validated=false`。切换活动UUID后要求新接收的栅格序号及几何匹配，不给旧像素换地图标签；标准OccupancyGrid本身没有地图UUID，因此这是活动地图与几何关联检查，不是原子硬件快照。栅格缺失或不匹配时仍输出已知边界/点位，`info.latest.grid_available=false/grid_error`说明原因。选择非活动地图目前显示其边界和点位，不复用活动地图栅格，也不猜测原厂base_map路径/文件格式；离线地图底图导出待查。

定位不可用时`robot.pose_available=false`，不保存轨迹。现有mapping渲染器不读取这个标志，仍可能在原点显示默认箭头；协议头的0是显示占位，不能当实际位置，定位有效性以info为准。本轮不修改前端。未照搬天轶专属相机3D录制、外参/墙线编辑等未验证能力。

## 相机与传感器

### 地图与点位持久化

Y1地图本体由导航板原厂SLAM/MapRepository保存：stop_mapping调用CompleteMapping及SaveMap，驱动不把原厂base_map导出为Jetson上的STCM或SQLite。原厂底图的实际磁盘路径尚未核实，不能把Jetson数据目录当作地图本体备份。导航板地图数据被清除后，仅恢复tags.json不能恢复地图。

驱动点位默认在Jetson `/opt/phanthy-motus/data/cruzr_y1/tags.json`，按地图UUID分组、原子替换保存；此路径经service.yml同路径挂载到主机，重建容器不丢。CRUZR_Y1_TAGS_PATH可覆盖位置，覆盖时需保证对应目录也有持久挂载。spatial_map当前只读显示，不把实时OccupancyGrid、显示轨迹或地图像素缓存落盘；轨迹停止/重启后不保留。

与天轶不同：天轶把STCM地图导出到Jetson `/opt/phanthy-motus/data/maps/controlled_<map_name>.stcm`，地图索引及点位存 `/opt/phanthy-motus/data/controlled_spatial.db`，另有map-visuals等显示缓存。Y1复用原厂地图持久化，只在Jetson另存驱动点位；不共用天轶的数据库或文件格式。

`camera`是多实例卡，实例字段device_path/channel仿RealMan RM75；仅包含头部/双腕RGB-D；左右ToF及前后双目在camera_left/right。config仅保存配置；start(instance_id)开启，stop(instance_id)停止该实例，stop不带ID停止全部；同一物理流引用计数，最后一个实例退出才停止本驱动启动的流。

相机topic统一为 `/<ns>/<card>/<location>/<channel>`，全部使用英文/ASCII，不含画布实例ID。camera的位置为head、left_wrist、right_wrist；camera_left/right的位置为front、rear、tof，通道为rgb或depth。例如 `/<ns>/camera/head/rgb`、`/<ns>/camera_left/tof/depth`。实例ID只用于内部配置/启停；重复选择同一物理流共享一个采集、编码和发布者，停止其中一个不影响其他实例，最后一个退出才关闭。升级后需重新启停卡片以刷新topic_out，已有手动topic连线须重新绑定；不会修改画布。

- 头部/左右腕RGB-D支持rgb、depth；左右ToF仅depth，在对应camera_left/right中选择。
- **camera_left / camera_right** 为两张独立多实例sensor卡：device_path可选camera-chassis-front-stereo（前双目）或camera-chassis-rear-stereo（后双目），以及本侧camera-chassis-left-tof或camera-chassis-right-tof；没有channel字段。ToF自动输出image/depth-zlib到对应卡的/tof/depth，前后双目输出彩色。对前后双目，camera_left固定原厂VIEWPOINT_LEFT，camera_right固定VIEWPOINT_RIGHT，各自发布JPEG，路径为 `/<ns>/camera_left/<front_or_rear>/rgb` 和 `/<ns>/camera_right/<front_or_rear>/rgb`。例如两卡分别创建front实例，才能同时看到前双目左右目；再分别创建rear实例可看后双目。
- 前后双目SC1346只有left/right彩色流，**无depth流**。通用camera拒绝这两个设备ID。旧画布中的前后双目camera节点应移除，换成camera_left/right；不会自动迁移或改写画布。四路按需发布，停止一目立即结束该卡输出；原厂硬件停止单流会影响另一目，因此同一前/后双目保留本驱动拥有的硬件流，最后一目退出时才批量停止。不会停止继承的原厂流。
- 错误的设备/通道组合必须报错；拒绝配置后，该实例不能start，必须重新提交有效config。未配置实例也不能仅用instance_id启动，更不会默认回退头部相机。info不为未配置实例声明头部topic，避免误看缓存画面。旧camera中的ToF实例需删除，改为camera_left/right并选择本侧ToF设备；旧前后双目depth实例须修正或删除。
- 每实例采集与编码分线程、单槽最新帧，DDS best-effort/depth1。预览的原厂Image512k订阅在源头限制167ms/帧、queue_length=1（请求上限约6fps，多路实测约4–5fps）；关节仍100ms/10Hz。侧卡轮询6Hz，实际双目多路约3–4fps。
- 多路原图曾在15秒内由约2秒积压到8秒；250ms限流后七路同开不再增长到多秒。驱动目标轮询10Hz不代表原始相机或浏览器10fps。info含transport.subscription_throttle_ms/receive_age_s、frames_replaced和最近发布age_s；age_s不等于内容采集延迟。跨板时钟未校准，不将source/receipt差值当精确物理延迟。
- 多双目同开时曾使RGB-D接收积压4–5秒，单纯缩小/JPEG压缩未解决。最终修复为原生CaptureFrame的protobuf bytes直接通过本地二进制帧传输（小JSON元数据+原始字节），绕过protobuf→base64→HTTP JSON→base64解码，避免大字符串处理争用RGB-D接收进程。双目仍1280×720、JPEG质量85；未引入额外有损压缩/缩图/依赖。原厂RGB-D rosbridge保持兼容JSON路径。
- RGB-D从板端到Jetson仍使用rosbridge JSON，解码一次后走本地原图二进制传输；缓存帧用时间戳条件读取避免重复传图。未降低JPEG质量或源分辨率。
- 头部彩色实际640×360 YUY2，Pillow按BT.601转JPEG，无NumPy隐式依赖。JPEG按当前Core二进制预览要求保持偶数字节，使用合法COM段，不改前端。
- RGB-D的RGB和深度都为640×360，预览统一上下补60行至640×480，原像素不缩小、不裁剪，内参同步平移。深度为16UC1、image/depth-zlib。
- 左右腕部相机启动时如果标定缺失、尺寸不符或参数无效，仍可预览。`info.preview_only=true` 和 `message` 标明限制和原因，内参及畸变系数为空。标定恢复后若出现 `downstream_refresh_required`，需让下游重新读取声明。有效标定一经锁定，不再向同一话题发送标定冲突的帧。头部相机仍执行原有严格检查。
- ToF原生240×90，之前居中补黑边导致显示很小。现在最近邻放大到640×240、上下各补120行，保持8:3视场比例及原深度值；geometry_transform与内参同步变换。显示放大不会增加传感器细节。
- 实机原厂三组RGB-D均启用depth_registration，实际RGB/depth的K、D和frame一致，驱动不重复做D2C。独立最新帧不保证时间同步（采样曾相差48–475ms），动态物体仍可能错位。逐像素精度、跨板时钟及camera IMU外参未验证，计算接口仍为unavailable。参考[Tianyi PR519](https://github.com/4paradigm/phanthymotus-driver/pull/519)保留源/接收时间，不捏造外参或时钟映射。

| 卡片 | 输出 |
|---|---|
| imu | 最高30Hz data/json，向量和时间字段展开；全零协方差数组保留紧凑占位 |
| laser_scan | 首口为车体坐标系 `base_link` 点云，沿用 `sensor/pointcloud` 的小端 step=16/count 头和 float32 XYZI。第二口 JSON 和原生 LaserScan 保留雷达坐标系。 |
| loco_state | 扁平当前位姿展示及chassis_*状态（2Hz查询）；另一端口为Navi motus.odom/1，保留body速度和odom源时间 |
| joints | 按真实关节名展开position/velocity/effort/position_unit的data/json；同次测量另输出sensor/skeleton，未知值null |
| battery / estop | 原生电池SoC/charging及急停反馈，未知单位不猜测 |

estop分别读取系统EStopControl、底盘Chassis及已发现关节的ObserveStatuses。任一来源急停触发时estop=true；没有触发但有未观测来源时estop=null、available=false，sources/unknown_sources明确列出覆盖范围，不把未知解释为解除。当前原生关节安全API仅发现升降，双臂安全反馈仍未知；ROS关节位置不能代替急停反馈。fault同样不把缺失值当false。该卡只读反馈，不等于整机安全认证或硬件急停通路。
| model | 镜像内真实URDF，见resource/README.md，不附大体积mesh |

model 返回未经显示改写的 URDF，保留 prismatic 升降关节及原点；实时 skeleton 消息中 q 为米、手臂关节 q 为弧度。需要支持 prismatic 骨段和 URDF ZYX 旋转顺序的 Core（fix_joints_present）；不再将升降冻结为 fixed 快照或插入旋转补偿关节。升级后重新打开一次关节图加载原生模型，后续位置随实时消息更新，无需反复重载。

### vision_capture 拍照和录像

只添加 **`vision_capture`** 并开启智能控制即可。选 `Capture Photo` 或 `Record Video` 和视角后执行。无需添加或连线 `camera`，不调用运动或麦克风接口。启用卡片、查看列表和删除文件均不会开流。

| Camera | 参数值 | 对应原厂 RGB-D 设备 |
|---|---|---|
| Head | `head`（默认） | `camera-head-rgbd` |
| Left Wrist | `left_wrist` | `camera-left-arm-rgbd` |
| Right Wrist | `right_wrist` | `camera-right-arm-rgbd` |

- `Capture Photo`（`capture_photo`）获取请求后新收到的 RGB 帧。拍照和录像按需开流时最多等 5 秒首帧，复用已有 RGB 预览时最多等 3 秒，收到新帧即继续。可选 `image_name` 不含扩展名，留空自动命名，同名文件不覆盖。
- `Record Video`（`record_video`）每次录制一路无声 H.264 MP4，`duration_s` 为 1 至 30 的整数，默认 5 秒。`queued` 表示已受理，用 `action_id` 核对完成通知或 `info.last_recording`。`Cancel Recording`（`cancel`）取消当前录像并清理临时文件。
- `List Files`（`list`）倒序列出存档。`Delete File`（`delete`）的 `name` 填列表中的完整文件名，带 `.jpg` 或 `.mp4`。文件保存在 Jetson 的 `/opt/phanthy-motus/data/vision_capture/cruzr_y1/` 下，分为 `photos` 和 `videos`。

**取流与帧率**。保留 640×480 画幅和上下黑边。没有同视角 RGB 预览时，拍摄卡按需申请临时流，不发布 DDS 预览，完成、失败或取消后释放。单卡录像试用 33 ms 的 rosbridge 订阅间隔、30 Hz 轮询和 30 fps 编码。若所选视角已有 RGB 预览，复用该实例并按 6 fps 编码，既有预览仍为 167 ms 节流。录制期间新开的预览独立运行。停止拍摄不关闭用户预览。

**录像中断与恢复**。流停止或超过 1 秒没有新帧时返回 `CAMERA_UNAVAILABLE`，时限沿用原厂数据读取器的缓存过期设置，检查相机连接后可重试。若录像进度落后超过 1 秒，或单次写入 FFmpeg 超时（1 秒），返回 `RECORD_FAILED` 并说明原因，可降低负载后重试。6 fps 和 30 fps 分别设置进度容限，目前均按最短录像时长 1 秒控制，属于工程取值，未在 Jetson 上标定。

**真机复验**。单卡依次拍三张照片，核对各视角。对移动目标录 5 秒，检查受理回执 `target_fps=30`。结束后点 `List Files`，最近一次录像成功时对应文件会显示 `fps`（编码帧率）、`source_frames`（采到的不同接收帧数）、`source_fps`（该数量除以录像秒数）和 `repeated_frames`（重复使用的帧数）。统计只保存在当前进程最近一次录像结果中。5 秒视频即使编码 150 帧也可能含重复帧，需结合画面延迟判断，不能据此认定传感器达到 30 fps。再录一次并中途取消，确认未新增半成品且可继续拍摄。

## laser_scan 接入 Navi

把 `laser_scan` 第一输出口 `/<ns>/state/laser_scan/points` 接到 Navi 的点云输入。第二口 `/<ns>/state/laser_scan` 供查看原始距离和角度，`/<ns>/scan` 保留原生 LaserScan。旧版首口按雷达光心输出，升级后请移除消费者中额外的雷达到车身变换，避免旋转两次。

[优必选雷达说明](https://ihdev.ubtrobot.com/zh-cn/guides/system-services/hardware-control/lidar-sensors/)定义了光心坐标系、弧度角与米制有效量程。[Y1 设备标识](https://ihdev.ubtrobot.com/zh-cn/reference/cruzry1/hardware/lidar-2d/)为 `lidar-chassis-front`，实际 ROS 扫描帧为 `laser`。[随车关节模型](resource/cruzr_y1.urdf)的根节点是 `base_link`，没有雷达关节。雷达安装变换取自原厂 ROS 域的 `/tf_static` 或 `/tf`，只接受父帧 `base_link`、子帧 `laser` 的直接水平安装变换。驱动先转动每个有效点，再加安装平移，按[底盘坐标约定](https://ihdev.ubtrobot.com/zh-cn/guides/system-services/hardware-control/chassis/)输出 X 向前、Y 向左的点云。若原生帧已为 `base_link`，直接使用原值。

### 静态核对

1. 保持底盘静止，关闭运动控制。查看 `laser_scan.info`，确认 `clouds_published` 持续增长、`latest.points_frame_id=base_link`，并核对 `latest.mount_to_base` 的原始变换来源、米制平移和偏航角（弧度）。`scan_interface.rate_hz` 为配置的轮询频率。首口已经在车体坐标系，故 `scan_interface.mount_to_base` 声明 `x=y=yaw=0`、`source=chassis_sdk`。原厂雷达的物理安装偏移只在驱动中应用一次。
2. 用位置已知的静止物体核对前、左、右的点云方向和距离。确认 Navi 的 `inputs.lidar` 指向首口、`lidar_age_ms` 持续更新。旧版 Core 即使未转发 `scan_info`，点云坐标仍已转换，Navi 可能保留未验证安装位置的限制。
3. 缺失或无效的变换、过期的动态变换、未知帧和全无效量程都会暂停发布点云。`info.message` 说明原因，原始扫描仍可查看，新的有效扫描可恢复输出。没有点云时不能据此推断通道畅通。驱动不声明已验证整周覆盖。
4. 对比距离前先确认测量起点。点云的 X 是相对 `base_link` 原点的前向距离。减去雷达安装平移 X 可得相对光心的前向分量，斜向测距还要计入横向偏移。Navi 的车头净距另取决于所配置的车身长度和轮廓。估计值不能替代实测外廓。

若原始扫描缺少有效的 `frame_id`，`laser_scan.info.native_topic.frame_id_error` 会报告 `lidar_scan_frame_missing`。该帧仅保留 JSON 测距诊断，原生 LaserScan 和导航点云均不发布，`scans_published` 不增加。驱动不会用设备标识补写帧名，也不会沿用上一帧的变换。若帧名正常但暂时缺少 TF，原生扫描和 JSON 仍可发布。有效帧名和变换恢复后继续发布点云。

### Y1 相机标定核对

头部与腕部 RGB-D 按物理设备共享相机 ID，每个输出话题分别携带 `camera_info`。原厂 640×360 画面上下各补 60 行到 640×480，主点纵坐标相应增加 60。启动时最多等待 1.5 秒获取内参。只有尺寸、坐标系和内参通过检查才采用标定。缺失时保留输出分辨率并显示 `vendor.calibration_status`，不推测焦距。

核对 RGB、深度话题均来自同一物理相机，`camera_info[].vendor.calibration_status=ready`，深度的 `registration_to_color=registered`。原厂两路内参冲突时检查 `factory_rgbd_calibration_mismatch`。确认上游标定就绪后再让 VOP 和 Navi 读取声明，检查 `objects_frame=[640,480]` 和检测框归一化情况。配准声明只描述空间几何。

运行中的相机通过 `info.max_receipt_age_s` 声明发布前的帧龄上限。所有相机通道沿用 Y1 的 500 ms 观测窗口，检查从主机首次接收到编码完成、准备发布之间的时间。这个预算不包含上游采集与传输耗时，也不表示实测延迟。具有接收时间的帧若超过窗口或接收时间在未来，驱动丢弃该帧，报告 `error` 和 `sensor_receipt_stale_or_future`。下一帧成功发布后清除此错误。

#### 030 号头部相机动态外参

当前标定版本为 `cruzr_y1_030_handeye_20260428_v1`。仅当原厂头部相机的原始 640×360 尺寸、帧名、K 和 D 与 030 的出厂记录匹配时启用。光学参数匹配无法识别相机安装位置的变化。双腕、底盘相机和独立录像无需升降数据。

- 换机、拆装或更换相机后，先核对该机的原始 `CameraInfo`、手眼标定与升降关节坐标。即使内参相同，也要复核实际安装变换和地面高度。标定不同的设备需单独适配并验证，不能直接套用 030 的矩阵。
- 光学参数与 030 不匹配时，符合原有发布条件的图像仍可输出，深度通道不声明动态 `body_mount`。可在深度卡的 `info.body_mount_status.reason` 或彩色卡的 `info.capture_clock_status.reason` 查看 `head_calibration_not_matched`。

- 安装变换取自运控板 `/etc/walker/calibration/hand_eye_data/head_front_rgbd_transform.yaml`，与 `/etc/walker/calibration/motion/manipulation_configuration.yaml` 的 `head_camera` 一致。标定已包含光学轴旋转。D2C 深度的帧名沿用 `head_front_rgbd_color_frame`。
- 地面原点采用 URDF 和车轮网格推得的名义偏移 0.0292 m。光心高度为 `1.1773393864 + prismatic_joint + 0.0292` m。单一高度下的地面拟合仍有厘米级偏差，所以 `accuracy_validated=false`。应在不同升降高度静态核验地面和已知距离的障碍物，不能用这份声明替代避障验收。
- 两路预览共用相机独立订阅的 `/mc/joint_states`。用图像**原始采集时间**在相邻关节反馈间插值，间隔上限 80 ms，禁止外推。若图像时间领先最新反馈不超过 20 ms 且映射后不晚于接收时间，可等一次后续真实反馈，等待预算为 20 ms。已能配对的帧直接处理。最近反馈超过 120 ms、时间跳变或配对失败时舍弃该帧。关节小包的最小接收时差用于估算到外挂板时钟的偏移，保留原始 `metadata.timing.source_stamp_ns`。映射仍含单程延迟，`clock_mapping.verified=false`。未修改任一板的系统时间。原有接收帧龄检查之外，映射后采集帧龄也不得超过 500 ms。
- 启动后检查头部深度的 `body_mount_status.status=available`、`camera_info[].vendor.body_mount` 和 RGB 的 `capture_clock_status`。若下游启动时未拿到标定，待数据就绪后重新启动相关下游实例以刷新声明。画布沿用原有连线，Navi 自动订阅深度话题下的 `/body_mount`。外参先发，`stamp_ns` 与对应深度图的 ROS 头逐纳秒相等。失配时不沿用旧矩阵，恢复后用新的有效反馈重新配对。

### 雷达和里程计的时间与发布顺序

原厂 ROS 读取进程对 `/scan` 和 `/odom` 各保留最新一帧。驱动先完成低频底盘状态查询，再取最新轮式里程计。里程计先发给导航，再发画布预览。雷达先发经过坐标和时效检查的点云，再发原生扫描及 JSON。记录两路数据时不要假设 JSON 先到。预览失败不会重发已成功送出的点云。

工具发现和 `info` 均提供与话题对应的 `odom_interface`、`scan_interface`。导航启动后可核对 `navi.info.odom_timing.interface.topic` 是否为当前连接的里程计话题。若接口为空，说明本次启动没有取得声明。驱动不把 500 ms 有效期冒充实测传输延迟上限。当前点云格式不带时间戳，Navi 仍按收到点云的时间计龄，驱动不会擅自平移点云或更改时钟。

`odom_interface.vendor.stamp_policy.unverified_ros=source_or_relative_delay` 描述 ROS 里程计的选时策略。以每帧 `vendor.stamp_source` 为准。使用原厂时间时为 `robot`，使用外挂板接收时间估算时为 `received`。后者在 `vendor.timing.clock_mapping` 中标明 `method=ros_relative_delay`、参照流 `reference`、换算偏移 `offset_ns` 和额外延迟 `extra_delay_ns`。在 `info.odom_clock` 可查看近期选择。旧版同步读取接口仍沿用 `resolve_stamp_ms`。

雷达 `info.latest` 和第二口 JSON 提供下列诊断字段。它们仅用于复盘，缺失时不影响近点保留。

| 字段 | 含义 |
|---|---|
| `reader_to_cloud_ms` | 读取进程首收扫描至点云发布前的单调时钟间隔。不包含传感器内部延迟和后续传输时间。缺少首收记录或没有发布点云时为 null。 |
| `odom_pair` | 首次读取该扫描时已收到的轮式位姿。按两路源戳配对，要求源时间和本机首收时间差各不超过 100 ms。`exact` 表示同一源时刻，`interpolated` 表示按前后两个位姿插值，`previous` 表示只有较早位姿，无法配对时为 null。`before_ms` 和 `after_ms` 分别为距前、后位姿的源时间差。 |
| `proximity.isolated_returns` | 前 16 个孤立点的零基束号、车身坐标、光心量程、相对车头的光束方向（弧度）、原始强度及左右各 5 束中的有效束数和最远量程。整圈扫描跨首尾统计，强度缺失或数组不匹配时为 null。 |

### Y1 雷达点云的车身过滤

随附配置启用 `plugins.laser_scan.self_filter_enabled`。雷达按已校验的安装变换将点投影到 `base_link`，仅在首口点云中剔除同时满足 `abs(x) <= 0.35` 和 `abs(y) <= 0.35` 的点。方框包含边界和四角，中心在底盘原点。第二口 JSON 和原生 LaserScan 保留原始测距。

**侧面近障可能漏检。** 030 裸底盘实测半长 35 cm、半宽 30 cm。在前后 35 cm 内，两侧距中线大于 30 cm 且不超过 35 cm 的条带也会被过滤。即使回波来自真实物体，它也不会出现在这一路导航点云中。Navi 无法从点云恢复已删点，深度相机也可能看不到侧面。调整车身声明或障碍停车距离不会改变该方框。不能用点云中没有近点来断定侧面净空充足。

过滤在编码为 float32 前完成。边界外的点经舍入可能落到边界上，因此 `scan_interface` 不下发 `self_filter_box`，避免 Navi 再按同一方框剔除点。通过 `laser_scan.info` 的 `self_filter_enabled`、`self_filter_half_length_m`、`self_filter_half_width_m` 核对开关和尺寸，通过 `latest.self_filter.removed` 查看该帧剔除点数。

**近障验证**　`y1-base-link-box-350mm` 仅按点的坐标过滤，无法区分框内回波的来源。实控前在静止、关闭运动控制的条件下对照原始测距与点云，检查左右侧、斜角、细小物体和真实近障。若需恢复完整点云，将开关改为 `false` 后重新加载驱动。外部配置缺少该项或值非布尔真时不启用过滤。画布启动参数不能更改此开关。

| `laser_scan.info` 字段 | 含义 |
|---|---|
| `self_filter_enabled`、`self_filter_profile`、`self_filter_half_length_m`、`self_filter_half_width_m` | 启用状态、矩形过滤方案、半长和半宽（米） |
| `latest.self_filter` 下的 `active`、`candidates.left/right`、`removed` | 本帧是否启用、框内左右点数（中线归左）及实际剔除点数 |
| `latest.valid_points`、`latest.published_points` | 原始有效点数及首口发布点数 |
| `latest.proximity.nearest` | 本帧发布点中离车体原点最近的点，含原始束索引（从 0 开始）、前向 X、向左 Y 和中心距离（米） |
| `latest.proximity.isolated_count / isolated_beams` | 中心 70 cm 内、同帧发布点中 5 cm 内没有邻点的数量和前 16 个束号。邻点搜索覆盖统计边界以外的相邻点。 |
| `latest.proximity.unmatched_count / unmatched_beams` | 两帧间隔不超过 250 ms 且均有同时段里程计时，在里程计坐标下距上一帧近点超过 10 cm 的孤立点数量及前 16 个束号。无法比较时为 null。 |

近点统计仅供诊断。卡片不会按固定束号屏蔽测距或用旧点替代当前观测。Navi 的历史记忆、转向半径与这组诊断范围相互独立。

车身过滤后仍有有效点时，卡片发布剩余点云，包括只剩 6 米以外回波的帧。远近分类交给 Navi。原始扫描没有有效点时报告 `lidar_no_valid_returns`，有效点全部被车身过滤时报告 `lidar_no_returns_after_self_filter`。这两种情况都不发送空点云，恢复有效观测后自动继续发布。

点云发布和 `info` 的过期判断均从读取进程首次收到该帧时计时，取 `external_ros.max_age_s` 和 600 ms 中较短的时限。随附配置的通用读取时限为 1 秒，雷达点云使用 600 ms。序列化与进程间传输消耗同一份时间预算。

有效扫描到达时若点云发布器不可用，`laser_scan.info` 返回 `state=error` 和 `lidar_points_publisher_unavailable`。原生扫描和 JSON 预览继续，旧点云时效清空。若初始化中途失败，重试启动时只补建缺失的发布器。成功发布新点云后状态恢复为 `running`。

## ext_mic / speaker 主机桥

机器人按[官方说明](https://ihdev.ubtrobot.com/zh-cn/get-started/cruzr-y1-quickstart/connect-to-your-robot/)开启ADB并授权Jetson；主机需要 adb；外置 USB 采集工具在 ARM64 Jetson 上使用已有的 C 编译器静态编译（不增加容器依赖）：

```sh
adb connect 192.168.1.111:5555
bash ubtrobot/cruzr_y1/deploy/install_android.sh
systemctl --user status cruzr-y1-android.service
```

音频桥仅绑定127.0.0.1:18750，安装器生成32字节随机token，主机用户私有文件0600、systemd LoadCredential；driver复制件在数据卷cruzr_y1/audio.token（0600）。升级保留token，不进镜像或日志。HTTP要求Bearer、JSON-RPC2.0请求/响应ID和固定method/params白名单；不隔离同一用户或root。RPC及后台线程status错误仅返回固定错误码，不包含ADB命令、stdout/stderr或任意异常文本。本机诊断日志转义并限制200字符，HTTP处理路径脱敏令牌，subprocess只记退出码/超时等结构信息。

- speaker接标准AudioChunk单声道S16LE/16kHz（audio/pcm-16k）。参考Kuavo/Panther：回调仅入有界队列、独立线程、非阻塞写及短写处理、session/sequence、2秒租约。发送端预留约40ms，Android writer连续20ms供数，跨AudioChunk拼接样本，启动/恢复预缓冲最多64ms，空闲补数字静音，tinyplay三个20ms period，避免100ms网络节奏让短ALSA缓冲欠载。不缩放/削波原始PCM，单声道复制为rk809双声道；Core结束标记不播放。
- start按配置选择已验证输出路由并记住原值，stop/租约到期仅在仍由本卡保持时恢复；不覆盖其他端后续修改。info核对host进程，路由在start时验证；状态查询不再执行ADB、阻塞PCM push，不凭发送帧数宣称声学正常。
- `ext_mic` 替代未接通的内置 `mic`，输出 `/ext_mic/audio`（有 namespace 时添加前缀）。参考 Kuavo，每帧 1024 字节/32ms，QoS BEST_EFFORT depth=5，按需 start/stop，启动驱动不自动录音。不改模拟麦克风路由。
- 自动寻找唯一匹配的 USB 录音声卡，不写死 card2；当前 DJI Wireless Mic Rx 仅支持 S24_3LE、双声道、48kHz。系统 tinycap 不支持该 packed 格式，`deploy/usb_capture.c` 直接使用 Linux ALSA ioctl，95-tap Blackman-windowed sinc 抗混叠低通后降采样至16kHz、双声道平均转16-bit。滤波历史跨块保留，无额外增益。仅提交源码，静态工具由主机安装器编译后经 ADB 传入交互板，不进入驱动镜像。
- 采集只保留5块（160ms），超过250ms的桥接帧丢弃；两秒无人拉取自动结束。时间为Jetson读取完成时间，未校准USB硬件时钟。没有匹配设备或存在多个匹配设备时明确报错，不回退到未接通的模拟麦克风。
- 实机 DJI 说话对照已获得明显信号（约11秒，peak18273/RMS1732）；PCM幅度只用于诊断，声学清晰度仍需实际监听确认。
- 本机扬声器实测接在耳机输出：SPK无声，HP_NO_MIC和SPK_HP可听。桥默认选择HP_NO_MIC，可用主机环境CRUZR_Y1_PLAYBACK_ROUTE选择SPK/HP/HP_NO_MIC/SPK_HP；停止时仅在路由仍为本卡设置值时恢复原值，不改变系统音量。标准speaker卡PCM→DDS→主机桥→交互板5秒提示音已由操作员确认正常；TTS语音的最终听感需按实际源验证。

## ACP、依赖与验证边界

镜像构建时先验证 `tf2_msgs.msg.TFMessage` 可导入，再调用 `main.build_plugins({}, "build", None)`。`device.build_plugins` 在判断各卡开关前就导入 `base_servo`，同时加载 `loco_settings` 和 `loco_stream`。这一检查只验证模块及依赖能加载，不启动设备。离线清单测试另行检查 Dockerfile 是否复制了运行所需的源码。

ACP远程URL必须HTTPS，使用默认CA或 `AGENT_CORE_CA_FILE` 验证证书和主机名，拒绝重定向；不再使用CERT_NONE。默认loopback读取已挂载Core证书 `data/certs/cert.pem`，验证证书链；只对loopback跳过主机名匹配（现场证书无SAN）。缺少可信证书时失败，不回退不验证。仅支持显式loopback HTTP作为无TLS本机替代。

Dockerfile多阶段编译本地audio_msgs（约1MB，未实测）；运行镜像仅保留安装产物，不增加apt包。PyYAML用于配置，Pillow用于JPEG；gRPC/protobuf/WebSocket用于原生服务，估计wheel展开约19MB，实际ARM64镜像层增量未测。使用--no-cache-dir；本轮相机/音频/TLS修复不新增依赖。保留规范DDS host只读挂载及local轮转日志。

离线测试不需要硬件/SDK/GPU；协议来自本机固件0.10 protobuf元数据，见protocol/README.md。实机已验证传感器/状态、经用户同意的音频及胸前盖板开合；底盘、导航、手臂和升降未完成全面实机运动验收。完整记录见BOARD_INSPECTION.md。


音频PID清理使用 `adb shell -T sh -s`，通过stdin传入脚本，避免`adb shell`拼接远端命令与`sh -c`引号的双重解析。仅当PID为数字且/proc/<pid>/cmdline含本驱动流路径时发送终止信号，不终止无关进程。

共享运行时修改理由：`common/vendor_runtime.py`仅新增keyword-only的`listen_host`参数（默认空字符串，保留所有既有调用的通配监听），Y1显式传127.0.0.1实现MCP仅本机访问。复用原有注册/生命周期/HTTP实现，避免复制整个运行时；其他驱动未改调用，默认行为不变。该参数不新增依赖、构建层或运行产物；已有兼容测试覆盖显式回环与旧默认路径。

扬声器PCM回调使用独立短锁，不与状态HTTP查询争锁丢帧；任意偶数字节块先拼成连续PCM再切20ms，避免2048字节块尾补静音造成周期停顿。host status增加audio_bytes_written、underrun_periods（供数不足后补零的period数，并非硬件XRUN计数）、queued_chunks，供现场核对。保持16kHz/S16LE，不做增益或重采样。

原厂avatar_up/avatar_down两个升降预设已从菜单移除，不迁移到lifting；lifting保持原有set_position/home及模型限位。受限预设分别标注“待接入参数”“待确认末端兼容性”“维护功能暂未开放”“示例用途待确认”“仿真用途待确认”，不再统称未接通。

代码精简：移除未在画布公开的底盘drive/brake/park/enter_free_drive入口、旧手势execute别名和未使用的相机/技能独立schema；相机RGB与深度共用状态组装，YUY2转换查表只初始化一次。当前公开卡片、资源互斥、看门狗、最新帧、音频缓冲和故障清理保持现有契约。

## 离线测试

本驱动的测试集中在 `tests/`，不随 Dockerfile 复制到运行镜像。在仓库根目录运行：

```sh
PYTHONPATH=ubtrobot/cruzr_y1 python3 -m unittest discover -s ubtrobot/cruzr_y1/tests -p 'test_*.py'
```

测试不需要连接机器人；RPC 测试需要允许绑定本机临时 HTTP 端口。

spatial_map方向：现场点位P0=359.9636608889905、P1=266.1588220497117、P2=179.43387794941066确认Localizer/点位rotation为度。显示层固定将其转换并归一化为弧度（不按数值大小猜测单位），存储及原厂导航透传值不变；OccupancyGrid四元数仍按弧度解析。地图保持原厂右手坐标，点位箭头使用(cos(yaw),sin(yaw))；协议头发送-map_yaw，因为当前mapping渲染器映射(x,y)到(X,-Z)，并令锥体rotationY=-wire_yaw。四个基本朝向与非直角朝向的回归确认锥体和点位箭头一致。此检查只证明驱动/渲染器转换一致，不能代替原厂rotation与真机机头朝向的现场核对；定位无效时原点占位箭头不是实际朝向。

地图显示层：真机test1的OccupancyGrid包含25332个低占用已知格和1677个>=50占用格，原先仅画障碍点导致底图稀疏。现低占用格以z=-0.03显示底层，占用格以z=0.20显示障碍层，各最多30000点；未知格255不画。高度仅为现有高度着色renderer的显示分层，不是实际障碍高度，不修改原始占用概率/地图。info增加grid_floor_points/grid_occupied_points。

现场补充：导航板MapRepository的base_map为/download/image/<uuid>.png，已确认192.168.1.4:8080可只读下载，尺寸/原点与/map匹配。reader重启后/map可能不重放，现无可用实时栅格时按精确UUID读取该保存PNG，禁代理/重定向/任意URL，限制8MB/400万像素，匹配地图尺寸；PNG上下翻转到ROS格序，灰128未知、255自由、概率按(255-gray)/255还原。不改地图、不切图。这样无需重新建图即可恢复已存地图显示，也支持非活动保存地图；不新增依赖。

双目前/后 SC1346 的右目依赖左右目一起启动；只选右目时底层启用双目，仍只发布所选右目。释放最后一个使用者时只停止驱动拥有的流，不停止原厂已开启的流。

本轮实机回归：仅启右目的前/后双目均连续输出1280×720帧；外置USB麦克风经标准ext_mic卡连续输出240个1024字节AudioChunk，无丢帧；同时通过speaker卡播放6秒提示音并轮询状态，192000字节完整送达，两端采样队列为0，单次push RPC最大约4ms，操作员确认连续清晰。用户随后重新连接remote_mic→speaker，确认延迟明显降低；未给出精确端到端毫秒测量。

升降可视化需配套 Core fix_joints_present：Y1 使用 prismatic_joint，Panther 使用 body_joint；两者按 URDF origin + 旋转后的 axis × q 显示，底盘不动，上半身和手臂随升降整体平移。驱动不使用固定快照兼容旧渲染器。

本轮回归覆盖：直接MCP分发到已启动卡片时，缺失/非布尔确认不调用worker、不创建线程、不占资源；确认值透传导航，停止/取消保持可用。UI沿用通用布尔参数控件，不添加额外确认弹窗。

关节显示实时性：joints默认30Hz，原厂关节订阅节流33ms；相机预览节流仍为167ms。配套Core对sensor/skeleton采用DDS depth=1与WebSocket队列1，慢消费者丢弃旧姿态、保留最新姿态，不改变音频有序转发。现场发现Core已更新但driver仍为fixed快照，本轮同步为原生prismatic模型；更新后前端WS链路5秒收到137帧（约27.24Hz，间隔中位数33.4ms），此前约9.97Hz。此为传感器流率测量，不是升降动作/声学或跨设备时钟端到端延迟测量。升级后重新打开一次joints面板加载模型。

多卡并发优化：相机共享注册表只保护所有权和状态，不再覆盖慢的camera.start/stop远端RPC；不同物理设备/流使用独立锁，同一物理流仍由最后所有者负责停止。joints.latest直接读取reader缓存，不占用相机/网络线程池。JSON/图像/深度/雷达发布使用depth=1、BEST_EFFORT的浅队列，雷达按源stamp/sequence跳过重复帧；音频仍保留有序队列和连续供数，不使用latest-only丢音频。新增慢实例与独立流隔离回归，driver测试254项通过。

### Audio volume and load handling

`speaker.get_volume` / `set_volume` use a 0–100 percent PCM software gain:
100 preserves the original samples, 0 mutes. The setting lasts for the host
worker process and does not alter Android system volume. The verified rk809
mixer exposes routing controls only, so no hardware volume control is assumed.
`ext_mic` pulls up to five already available 32 ms frames per request without
waiting to fill a batch, retaining timestamps and discarding stale frames.
This reduces catch-up RPC overhead; it does not eliminate upstream capture,
DDS or frontend scheduling latency.

Discrete base motion uses a one-second worker timeout and a separate ordered
I/O lane. Cancellation sets its event immediately; if the lane remains busy
for 150 ms, stop reports an unconfirmed outcome and retains ownership. The
motion thread attempts stop after its in-flight drive returns. Drive requests
carry an expiry and hardware watchdog; ownership is released only after
stationary feedback confirms the terminal stop.

Status reads never hold the lock cancellation needs. `info` / `status` on
`lifting`, `chest_panel`, `speaker` and `base_drive` read card state under the
lock, release it, and only then issue the vendor RPC — the shared worker
timeout is 50 s and the canvas polls status while a joint is moving, so the old
ordering postponed a stop for as long as one stalled status call ran (measured:
3 s stall, 3 s stop). `lifting`'s hold RPC on the stop path is guarded like
`chest_panel`'s, so a failed vendor call returns a card state with
`terminal_confirmed: false` instead of escaping as a JSON-RPC error.

### Tests

```bash
python3 -m pytest ubtrobot/cruzr_y1/tests -q     # 261 tests, from anywhere
```

Give it its own pytest process — collecting it together with the root
`tests/` directory makes `test_mcp_binding`'s `import main` resolve to another
driver's `main.py`, the same hazard `phanthymotus` documents for
`perception/tests` versus `actucore/tests`.

`tests/conftest.py` puts this component and the repo root on `sys.path` (and on
`PYTHONPATH`, for the subprocesses `test_camera` spawns). These tests cannot
move into the repo-root `tests/` directory: that run flattens every driver onto
one `sys.path` and this component has modules named `device`, `camera` and
`cards` — `tests/test_s10_monitor_runtime.py` already imports a bare `device`.
