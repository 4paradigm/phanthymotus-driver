# UBTECH Cruzr Y1

框架和驱动运行在外挂 Jetson，通过有线网络复用原厂服务，不停止或重建机器人容器。仅 driver 仓库有改动，无框架/前端修改。

## 部署

- Jetson `eno1` 使用未占用的 `192.168.1.x/24`，不在该口设置默认网关；现场使用 `.77`。互联网走另一接口。
- 导航板 `.4`、运控板 `.112`、Android 交互板 `.111`；正常驱动无需 SSH 私钥。SSH 仅供操作员维护，私钥留在 Jetson 用户 `~/.ssh/`，权限0600，不放镜像。
- 使用 `deploy/service.yml`；MCP `http://localhost:15751/mcp`，**只监听127.0.0.1:15751**，不在eno1/Wi-Fi等LAN地址上接受直接MCP连接；同机host-network Core继续走localhost注册。父进程只加入 loopback DDS domain42；独立 reader 从 eno1/domain23 接收 `/odom`、`/imu`、`/scan`、可选 `/slam/pose`。
- reader RPC `127.0.0.1:18748` 只允许本机；原生 gRPC 动态端口从 Registry 发现，rosbridge 位于 `.112:9090`。不向外网转发这些端口。
- `CRUZR_Y1_ROBOT_INTERFACE/IP/DOMAIN`、`CRUZR_Y1_WORKER_URL` 可覆盖部署设置；源模型用 `plugins.model.urdf_path` 或 `CRUZR_Y1_URDF_PATH`，主进程与 reader 使用同一模型路径。

### 生命周期与升级

框架“开启智能控制”才对选中卡片 dispatch start；关闭调用 stop。运行时进程启动调用 Python start() 只注册，不自动采集或运动。ready/running 是生命周期确认，info 另报 loading/stale/error。

此版本工具接口有变化：旧 `arm` 换 `arm_gesture`，工业作业准备已合并到 `arm_gesture`（移除 `industrial_action` 卡），旧 `lift` 换 `lifting`，旧 `chassis_state` 删除并合并 `loco_state`。旧 `loco/nav/localization/camera_head/camera_depth` 节点也需换成当前卡片。刷新工具列表、删除过期节点并重新绑定。Jetson 源码热更新不替代镜像发布，重建旧镜像会丢失热更新。

## 卡片与参数

### base_drive — 与 Kuavo 5-W 的共有接口一致

- `move(vx,vy,vyaw,duration)`：本体 X/Y 速度 m/s，逆时针角速度 **deg/s**；未填写速度为0。duration 为0.1–10秒，或-1持续至stop_move。无避障。
- `move_relative(x,y,yaw,speed)`：相对机身位移，米；yaw为度，范围[-180,180]，合位移≤5m。speed为low/medium/high，对应限速30%/60%/100%。按有效odom闭环，到位阈值2cm/1°、稳定0.5秒，停车反馈后ACP完成；停滞8秒或总计120秒报错并请求停车。
- `stop_move()`取消本卡运动，不制动其他卡片导航。生命周期stop也走本卡取消。info读取状态与限速。
- **接管正在实控的 Navi 伺服**　操作员先检查场地和急停，核对本次动作目标和单位。画布动作面板不提供接管开关。经授权后，通过 Core 的 `POST /api/mcp/{mcp_id}/call` 调用 `base_drive`，在同一请求的 `arguments` 中指定 `action=move` 或 `action=move_relative`，并显式传布尔值 `confirm_motion=true` 和 `takeover_servo=true`。后者不写入配置、不从上次操作继承、不加入模型动作参数。缺确认或参数不合法时不会接管。未占用时沿用原来的运动确认要求。
- 交接先暂停伺服并退订，核对会话、写入序号和停车依据。若 reader 确认本次会话从未向原厂发送 Drive，包括首帧在发出前撤销，即使写序已前进也标记 `no_write`，不制动其他控制方。若 Drive 已发出或结果不明，须取得原厂 Stop 回执、停车后新的三轴静止采样和静止状态，才能标记 `confirmed_stop`。在 `base_servo.info` 中查看 `stop_basis`，单独的 `not_driver_owned` 不能证明已停车。
- 两种情况都要复查原厂空闲、底盘模式、急停、电量和本次交接开始后新收到的三轴零速反馈，核实新会话后再转移控制权。相对移动在交接后读取起始位姿。确认 `moving` 回执和同一 `action_id` 的完成通知，检查伺服仍为 `paused`。结束后不会自动恢复，实控恢复须重新确认。
- 交接中用 `stop_move` 取消待执行动作。返回 `terminal_confirmed=false` 时需核实状态。只有原 reader 会话仍在时，才可在现场确认后由操作员显式调用 `base_servo.stop` 核实或重试，已经交权的移动卡用 `base_drive.stop_move`。已有有效停车回执时，移动卡复核同一会话、停车序号、当前状态和有效的三轴静止反馈，成功后返回原回执的 `servo_id`、`write_seq` 和 `stop_basis`。这次复核不重复发出制动指令。
- **出现 `base_servo_reader_session_lost` 时立即按现场安全流程停车，核实底盘停稳和实际控制方。** 原 reader 已失去会话记录，即使新 reader 返回健康、零速，也不能证明原动作已停止。旧会话保留占用，重复点击停车无法恢复。禁止续动或用重启代替停车。请保留 `servo_id`、`reader_started_ns` 和动作编号，待现场确认安全、明确授权后由维护人员恢复驱动，重新核对反馈、控制权和本次动作授权。没有自动解锁、无条件制动或自动续动。
- 普通移动沿用原有停车等待，原厂状态尚未确认静止时每 50 毫秒复查，等待窗口为 5 秒。接管会话的 Stop 回执本身须有新鲜三轴静止反馈，此后的复核一旦出现重新运动、缺轴或回执不匹配，立即报错并保留控制权，不能依靠后续一次零速自动放行。交接失败后若报 `base_servo_paused_with_owner`，须先核对现场并按提示调用 `base_servo.stop`。
- 默认平移**合速度≤0.8m/s**、旋转≤1rad/s（约57.2958°/s）。硬件RPC、配置项 `max_angular_speed_rad_s`、base_servo及odom仍为SI弧度制，MCP角速度只转换一次。

[官方产品页](https://ihdev.ubtrobot.com/zh-cn/products/cruzr-y1/)标注额定速度1.5m/s。现场GetDeviceInfo和硬件配置报告X/Y=5m/s、角速度1rad/s，但配置同时注明出厂默认值待整机确认；不把5m/s作为已验证机械安全速度。0.8m/s低于产品额定值，但本轮没有实机运动验收。

### base_servo · 用 Navi 控制 Y1 底盘速度

接线时同时检查话题和帧的 `source`。配套 Core 的 Navi 在速度发布处使用固定前缀生成 `mcp__actucore__navi`。头部命令的来源另有 `_head` 后缀。只改订阅话题不会改变来源限制。出现 `unexpected_navi_source` 时核对是否选错输出或中继改写了来源，禁止将头部输出重命名后接入底盘。发送方如需变更协议标识，应先配套更新两端再做离线验证。

遇到旧序号也先检查静态声明。单位、坐标系、轴数或数值超限按 `rejected` 记录。声明和速度有效但序号不递增时，按 `dropped` 记录并提示核对发送方是否重启。两者都不能更新待发速度或延长旧指令的时效。

填入估算的车身尺寸时，必须标明 `footprint.source=estimate`，只用于 `dry_run=true` 的空跑。Navi 会采用所填数据并提示估值，低估尺寸会缩小避障范围。伺服卡拒绝将估值用于实控，包括空跑后改配置和再次启动。来源缺失或无效、几何数据不合法，或挂载配置同时指定估值和实控时，只关闭伺服卡并记录原因。修正配置并重启驱动后再检查画布注册。没有可靠尺寸且不做估算时保持随包的 `footprint: null`。

未测得原厂里程计静止噪声。首次制动若未能确认三轴为零，保留底盘占用与失败回执，不自动再次下发制动。操作员需先核查现场和反馈，再显式请求 `stop`，不得直接恢复运动。

保留既有画布卡名 `base_servo`，用途对应 `loco_servo`。这张卡只消费速度流，规划和避障由 Navi 处理。随包和缺少开关的旧挂载默认可搜索、空跑。旧挂载缺开关时只能空跑，实控必须显式启用 `plugins.base_servo.enabled`。开关只接受布尔值，类型错误时记录告警并禁用。明确配置 `plugins.base_servo.enabled: false` 后不注册。空跑不申请底盘、不查原厂服务、不发运动或停车请求。

**部署前核对实控条件**　随包 `plugins.base_servo.enabled: true` 已注册本卡，`dry_run: true` 默认空跑。**填写 `external_ros.odom_clock_error_bound_ms` 会解除一项阻止实动的保护。** 没有当前设备跨板时钟的核定依据时保持 `null`，不能用示例值、收包时间或假定的零误差代替测量。核定后也须取得本次实动授权，核对当次确认、控制权和原厂状态。注册卡片、填写配置、云构建或测试通过都不代表获得实动授权。

画布动作面板没有 `confirm_motion` 参数，无法直接启动或恢复实控。关闭空跑后仍需按第 4 步通过操作员入口逐次确认。

1. 将目标检测和深度接入 Navi，推荐同时把 `loco_state` 的 `state/odom` 输出接至 Navi。将 Navi 的 **cmd（端口 0，control/velocity）** 单独接到 Y1 底盘伺服。请勿接头部控制或显示端口。画布传入 `input_topic` 或单元素 `input_topics`，两者并存须一致。未指定时沿用 `/actucore/navi/cmd`。
2. 先在卡片设置中保持 `dry_run=true`，启动后查看 `info`。核对话题、空跑标志、`last.seq`、`last.source`、`last.verdict` 和限步后的 `output`。空跑时 `accepted_drive_calls` 不增长。按顺序检查非零、分轴归零、全零、断流、暂停和恢复。启动和恢复均拒绝同毫秒及更早的帧。暂停退订，恢复后仍要求序号递增。若 Navi 在暂停期间重启，`last.reason=non_increasing_seq` 时按 `last.hint` 先 `stop` 再重新 `start`。切换空跑须先停止，相同设置可重放。
3. 在随包 `config.yaml` 或部署挂载的 `plugins.base_servo` 修改频率和车身数据，驱动重启后重新启动 Navi 协商。平移、转向限速复用 `plugins.base_drive`，随包分别为合速度 0.8 m/s、角速度 1 rad/s。未查到可核实的 Y1 整车尺寸，`footprint` 默认留空。Navi 会提示使用通用估值，不能据此认定有足够净距。核定导航姿态、双臂和载荷最外缘后，可填 `half_width`、`half_length`、`turn_radius_m`（半宽、半长、旋转包络半径，米）及 `source`（`measured` 实测或 `vendor-spec` 厂商规格）。未标定的死区不声明。
4. 操作员经授权并核对场地和急停准备后，才可通过受控的 Core 工具调用入口 `POST /api/mcp/{mcp_id}/call` 调用 `base_servo`。`mcp_id` 为现场注册的驱动 ID。Core 先下发 `action=config` 设置共享的 `dry_run`，再单独传 `action=start` 和 `input_topic`。实控时操作员须在当次请求的 `arguments` 中随 `start` 或 `resume` 明确提交布尔值 `confirm_motion=true`。禁止把确认保存到配置或由模型代填。该值表达当次授权意图，不能验证调用人身份。无受控入口时保持空跑。底盘控制权冲突、原厂导航忙、底盘未处于正常自主模式、急停或故障、系统急停状态未知、正在充电、电量字段无效或为空、静止反馈不足均拒绝实控。电量检查要求 1–100% 且未充电，未获得厂商低电阈值。卡片不改模式、不自动解除保护，不执行重定位。
5. 实控时由镜像内 reader 自动读取原厂 `/odom`。每次 Drive 前重新读取和复核底盘状态、系统急停、电池、`nav_msgs/Odometry` 车体坐标系和前后、横向、偏航三轴实测速度。跨板时钟未核定时，保持 `external_ros.odom_clock_error_bound_ms: null`，实控将返回 `base_servo_odom_clock_unverified`。仅当原厂时间戳和 Jetson 已同步到 Unix 时间且有持续有效的最大误差依据时，在部署配置填入这个上界（毫秒）并重启驱动。不可从收包时刻反推偏移。按本卡观测时限，采样年龄加误差、单调时钟接收年龄均必须严格小于 500 毫秒和现场 `max_age_s` 限制。扣除误差后可能位于未来、停车后采样无法判明先后、时间戳缺失、数据无效或速度超限均拒绝。静止确认严格要求三轴为零。同一 `odom` 时间戳的车体坐标系或任一速度轴前后矛盾会报 `base_servo_conflicting_odometry`。重复帧不会刷新时效或解除冲突，须接收到严格更新且有效的新采样。
6. `pause` 或 `stop` 后若曾发速度，检查 Stop 受理、停车后新采样及原厂 `moving=false`。收到合法全零帧、暂停或停止时，先通知 reader 撤销正在检查的本会话写入序号。归零撤销成功后保持订阅，`last` 仍记录已接受的零帧，`last_drive.cancelled` 标明先前驱动请求被撤销。若非零 Drive 已发出，返回时立即尝试首次制动，无需等待下一次循环。若 Drive 已送达原厂或撤销通知未及时到达，仍须核对停车结果。若 Drive 仍在途，等候 150 毫秒超时会返回 `base_servo_io_busy` 并保留控制权。Drive 返回后会补发尚未发出的首次 Stop。已经尝试过的制动若失败，系统不自动重试。先核对现场。仅在原 reader 会话仍有效时显式调用 `stop` 确认或重试。会话丢失按上文现场停车流程处理，确认前不释放资源。查看 `last_measured` 的采样时间和测量值、`last_drive` 的请求序号和受理状态、`stop_confirmed` 及 `error`。重复启动或恢复失败后可查 `error`、`running` 与 `paused`。`applied` 统计软件通过帧，`accepted_drive_calls` 含重复刷新，看见受理不能认定实际运动或停稳。

**输入统计**　按 `info.last.verdict` 区分丢弃和拒绝。指令有效期已过、观测过旧、序号回退或优先级仲裁未通过计入 `dropped`。来源、接线、格式、单位及限值错误计入 `rejected`，启动或恢复前的帧也按协议拒绝。`applied` 表示本地接受的输入，包括生效的归零指令。待处理帧可能被更新的指令覆盖，不能把接收总数当成已处理帧数。对已接受帧的写入失败或撤销不会再计输入拒绝，查看 `last_drive` 和 `error` 核实。

**协议与验证边界**　使用共享 ControlSink 校验 `motus.control/1`、`twist`、`base_link` 六轴 `[vx,vy,vz,wx,wy,wz]`，只允许 vx、vy（m/s）和 wz（rad/s）。原始轴或合速度越界整帧拒绝。命令 TTL 超过 500 毫秒拒绝，实际有效期不超过 300 毫秒，观测年龄上限 500 毫秒，未来容差 50 毫秒。默认 10 Hz 限步，至多 20 Hz 刷新。有效零帧立即撤销待发速度。提前到达的分轴归零先整车停，下一个有效周期再从零限步。硬件看门狗至多 100 毫秒，按剩余有效期缩短。驱动与 reader 都串行化底盘写入，超时的旧请求不能越过同一会话后来的停车序号。

**在实控准入期间暂停或停止**　当 `start` 或 `resume` 还在等待原厂准入时，画布 `pause`（含中断钩子）和 `stop` 立即取消本次激活，返回 `base_servo_admission_cancelling` 和 `terminal_confirmed=false`。原厂请求返回前保留底盘占用，迟到许可不会建立订阅或发出 Drive。整个驱动退出时会等待准入收尾，再关闭录像和相机。

等原请求返回后，先核对现场状态和 `info.error`。迟到许可对应 `base_servo_activation_cancelled`，准入失败则保留实际原因。仅用 `pause` 取消 `resume` 时，原会话保持暂停，重新授权后可再次 `resume`。若取消的是首次 `start` 或期间调用过 `stop`，请用 `stop` 确认收尾，再次实控须经当次授权重新 `start`。成功停止或重新激活后，原错误清除。

**原厂请求时限**　Navi 伺服及接管后的显式移动均在每次 Drive 前重新检查原厂工作流和导航是否空闲，不复用上帧结果。原厂忙、状态未知或查询超时，均不再发出该帧 Drive。无伺服会话的普通移动仍沿用原有的 300 毫秒空闲检查周期。

控制线程按指令剩余有效期和 100 毫秒上限取较小值，传入单调时钟截止时间。reader 独立检查墙钟截止时间。相比原先命中空闲缓存的一帧，正常发送多出工作流服务发现、工作流状态、导航状态三次原厂请求。它们与当帧底盘状态、急停、电量读取及 Drive 共用剩余预算。每次请求前重算余量，低于 20 毫秒不再发起后续请求。不缓存急停、电量和底盘状态。硬件看门狗保留现场更短配置，并受实际发出时的指令余量约束。查询与发出命令之间仍可能发生原厂状态变化，已发送的请求仍按停车流程核实。

**部署风险与排查**　100 毫秒是软件预算上限，包含传到 reader 时已经消耗的时间。即使初始有完整的 100 毫秒，前置检查若超过 80 毫秒也不足以发起 Drive。真实原厂延时尚未测量，不能确认可维持默认 10 Hz。任一帧出现 `drive_expired` 都会让伺服进入暂停并记录错误。按第 6 步核实停车、排除超时原因后，操作员须先 `stop`，再经当次授权重新 `start`。不得为了恢复刷新率放宽时限、跳过检查或重复下发移动。

1. 先查看 `base_servo.info` 的 `error`、`paused`、`stop_confirmed` 和 `last_drive`。按 `seq` 对照输入帧，`write_seq` 区分同帧的写入尝试。若 `last_drive.timing.stage=driver`，说明驱动侧余量已不足，该次没有请求 reader。接管后的 `move` 或 `move_relative` 查看同一 `action_id` 终态的 `drive_timing`。只返回本次最近一次调用的诊断，不保留历史帧。
2. reader 用毫秒报告开始检查时的 `initial_ms`、检查至返回或失败的 `elapsed_ms`、此刻剩余的 `remaining_ms` 以及各阶段 `stages_ms`。阶段顺序为 `entry`（初始余量）、`workflow`（服务发现和原厂工作流）、`navigation`（原厂导航）、`chassis`（底盘状态）、`estop`（急停）、`battery`（电量）、`odometry`（里程计）、`drive`（发送前检查与调用）。耗时含本地处理。reader 开始前的排队和传输会减少 `initial_ms`，不计入 `elapsed_ms`。
3. `stage` 指最后进入的阶段。若报 `drive_expired` 或 `base_drive_expired`，该阶段发起请求前的余量已不足，再结合 `stages_ms` 找出此前耗时的步骤。例如 `stage=navigation` 且 `workflow` 耗时长，表示检查导航前预算已不足。不能用阶段名或返回时的剩余时间推断原厂是否收到 Drive。回执异常时 `accepted` 可能为 `null`，若 reader 未响应，耗时也可能未知。按第 6 步核实停车和控制权，勿把未知当成未发出或已停稳。

**时限依据**　以下为软件约束与保守估计，尚未测量原厂延迟、制动时间或安全距离。

| 参数与边界 | 采用依据 |
|---|---|
| 控制看门狗和命令有效期上限 300 毫秒 | 沿用原 Y1 伺服看门狗，与默认 10 Hz 的三个指令周期相同。即使发送方声明更长，实际租期也不越过该上限。 |
| 输入 TTL 上限和观测年龄上限各 500 毫秒，未来容差 50 毫秒 | 延续原 Y1 的协议校验，分别相当于默认频率下五个周期和 20 Hz 刷新时的一个周期。启动和恢复采用毫秒时间戳，舍弃边界同毫秒及更早的帧，避免旧命令重放。 |
| 原厂里程计年龄及停车后新采样等待各至多 500 毫秒 | 复用观测年龄上限，不以更宽的窗口确认停车。若 `external_ros.max_age_s` 更短则从严。静止容差无实测依据，三轴严格为零。 |
| 原厂看门狗上限和单帧请求预算各 100 毫秒 | 随包 `plugins.base_drive.watchdog_ms` 为 100，对应默认一个指令周期。硬件看门狗保留更短值。20 毫秒是驱动接受的看门狗下限，剩余租期更短时不再发起 Drive。 |
| 等待底盘写锁 150 毫秒、撤销通道 50 毫秒 | 写锁与既有移动卡一致，按一帧预算加一个 20 Hz 刷新周期限制阻塞。撤销请求单独限制在一个刷新周期，超时仍需停车核实。 |

时钟误差上界由本次部署配置提供。reader 启动时覆盖进程环境中的同名值，防止继承上一次部署的标定。时钟未核定或反馈过期时，核对错误中的原厂采样时间 `stamp_ns` 和 reader 当前 Unix 时间 `reader_unix_ns`。两值单位均为纳秒，只用于识别时间基准异常，不能把两者之差用作时钟标定。未测得静止噪声，三轴严格为零是保守拒绝条件，不能据此认定实车能满足。

停车和接管等待新里程计样本时，reader 允许另一条有效停车请求进入，拒绝新的速度写入和会话准入（`base_servo_feedback_pending`）。原厂已受理制动时，显式重试沿用这次制动的时间界限，重新检查当前状态与最新反馈，不重复发 Stop。先前的等待若被替代，不能再确认停车或完成接管（`base_servo_feedback_superseded`）。父进程的 150 毫秒写锁预算、reader 的反馈等待上限和实际制动时间分别计算。

reader 进程退出后由驱动监督重启。它与父进程位于同一容器，使用同一单调时钟。实控会话号 `servo_id` 是准入请求发出时的单调时钟纳秒数。新 reader 拒绝不晚于本实例启动时刻 `reader_started_ns` 的会话，包括交接中的前一会话和重放的准入请求。这两个时间只用于本机进程间排序，不用于跨板里程计标定。reader 重新可用不等于旧动作已停车。

在仓库根目录单独运行 `python3 -m pytest ubtrobot/cruzr_y1/tests`。新增用例使用合成数据和模拟原厂调用，未验证真机时钟、实际车身、速度反馈噪声、原厂调用时延、制动距离或双臂安全状态。硬件反馈变化及观察延迟可能导致保守拒绝。HTTP 超时不能撤销已到达原厂的请求。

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

离散运动入口在driver dispatch层严格验证调用方提供的 `confirm_motion is True`：底盘move/move_relative、lifting set_position/home、chest_panel open/close、所有arm_gesture类别、导航/重定位、建图启停；检查位于资源占用、工作线程和worker RPC之前。schema按动作声明该参数并要求true，无默认true；`false`、1、字符串及缺失均拒绝。stop/cancel/status/start就绪不要求该确认（base_servo实控start/resume仍按其原有规则）。导航不再自发填confirm，工作流不再提供关闭确认的构造选项。地图worker的confirm仅保留为地图写入意图，不作为人工运动许可；受保护操作仍另校验部署密码。CanvasCard启停与loopback都不是身份认证，confirm_motion也不是密码或可信的人类身份凭证；调用方仍须按交互流程取得操作者确认，不能自动填true或默认启用。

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
- ToF原生240×90，之前居中补黑边导致显示很小。现在最近邻放大到640×240、上下各补120行，保持8:3视场比例及原深度值；geometry_transform与内参同步变换。显示放大不会增加传感器细节。
- 实机原厂三组RGB-D均启用depth_registration，实际RGB/depth的K、D和frame一致，驱动不重复做D2C。独立最新帧不保证时间同步（采样曾相差48–475ms），动态物体仍可能错位。逐像素精度、跨板时钟及camera IMU外参未验证，计算接口仍为unavailable。参考[Tianyi PR519](https://github.com/4paradigm/phanthymotus-driver/pull/519)保留源/接收时间，不捏造外参或时钟映射。

| 卡片 | 输出 |
|---|---|
| imu | 最高30Hz data/json，向量和时间字段展开；全零协方差数组保留紧凑占位 |
| laser_scan | 仿Kuavo的sensor/pointcloud：UInt8MultiArray，小端step=16/count头+float32 XYZI；另有原始JSON与LaserScan |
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
