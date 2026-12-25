# UBTECH Cruzr Y1

框架和驱动运行在外挂 Jetson，通过有线网络复用原厂服务，不停止或重建机器人容器。仅 driver 仓库有改动，无框架/前端修改。

## 部署

- Jetson `eno1` 使用未占用的 `192.168.1.x/24`，不在该口设置默认网关；现场使用 `.77`。互联网走另一接口。
- 导航板 `.4`、运控板 `.112`、Android 交互板 `.111`；驱动只在表情卡片为运控板安装传送服务时登录运控板，用的是一把 SSH 私钥。私钥由用户在 face 卡片的设置窗口里填写，或者由部署挂载进容器（`/run/cruzr-driver/`，见“face”一节），不放进镜像。操作员维护用的私钥仍留在 Jetson 用户 `~/.ssh/`，权限0600，驱动不使用它。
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
- 默认平移**合速度≤0.8m/s**、旋转≤1rad/s（约57.2958°/s）。硬件RPC、配置项 `max_angular_speed_rad_s`、base_servo及odom仍为SI弧度制，MCP角速度只转换一次。

[官方产品页](https://ihdev.ubtrobot.com/zh-cn/products/cruzr-y1/)标注额定速度1.5m/s。现场GetDeviceInfo和硬件配置报告X/Y=5m/s、角速度1rad/s，但配置同时注明出厂默认值待整机确认；不把5m/s作为已验证机械安全速度。0.8m/s低于产品额定值，但本轮没有实机运动验收。

### base_servo

接Navi `control/velocity`，`start(input_topic,dry_run,confirm_motion)`，默认 `/actucore/navi/cmd`、dry_run=true。声明 `motus.control/1`，twist六轴[vx,vy,vz,wx,wy,wz]，仅执行vx/vy/wz。使用共享ControlSink校验序列、轴数、限幅、步长、观测年龄≤500ms、TTL≤500ms、未来容差50ms；300ms指令看门狗与100ms硬件看门狗。按expected_hz取最新命令，不重放暂停队列，不延长原指令TTL。pause停车、resume只收新指令；停车未确认保留资源。实控start/resume必须本次提供confirm_motion=true；原厂导航/工作流空闲，且ObserveStatus确认底盘自主模式、静止、estop=false/fault=false后才创建或恢复订阅。检查超时、缺失或拒绝不激活实控，dry_run不要求确认、不发硬件RPC。此为一次启动的人工确认加原厂状态准入，不是虚构的Y1运动使能API，也不是原子硬件租约；其他控制端并发协作仍需实机验收。

控制链使用独立1秒HTTP超时，不继承通用50秒worker超时。ControlSink看门狗回调仅清零本地指令、标记待停；Drive/Stop/ObserveStatus在控制锁外通过单一I/O通道顺序执行。stop/pause先标记暂停/终止，再至多等待I/O锁150ms；已阻塞则返回stop_outcome_unconfirmed并保留资源。获得通道后Stop和状态查询各受1秒传输超时限制，线程退出检查200ms；未确认停车/线程退出前不释放资源，需重试stop。info不等待生命周期锁；配置和resume不能绕过未完成停车。硬件Drive仍带100ms看门狗和绝对过期时间；HTTP超时并不能取消已经送到板端的RPC，不将超时解释为停车完成。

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

### face — 头部表情屏

`list`、`show(expression)`、`upload(file,name)`、`delete(target)`，以及 start/info/stop；另有 `config`，由平台在保存卡片设置时和每次启动卡片时调用，把设置窗口里填写的内容交给卡片，不需要手动调用。按名称让头部表情屏显示一段循环播放的动画，直到被替换。该卡片不产生机械运动，不需要confirm_motion。

**上传和删除所用的传送服务由驱动自己安装到运控板，不需要手工部署。** 卡片启动时，驱动登录运控板，把 `face-file-helper` 的程序放到维护账号的目录下并启动它，再取回它的口令。这一步在后台进行，不耽误 `start` 返回。

驱动登录运控板需要一把私钥。它有两个来源，按这个顺序使用：用户在卡片设置窗口里填写的，然后是部署时提供给驱动的。两者都没有时，`upload` 和 `delete` 返回 `face_helper_not_set_up:driver_key_missing`，`info` 的 `helper` 字段给出同一个原因。其他安装失败的情况也以 `face_helper_not_set_up:` 加原因的形式返回。安装传送服务只在后台进行，不占用上传和删除的调用时间：这两步发现传送服务还没准备好时会立即返回，`setting_up` 表示驱动正在后台准备，稍后重新调用即可。一次准备失败后，10 秒内不会再发起新的准备，这期间的调用会返回上次失败的原因；在卡片设置里重新保存私钥后，会立即再准备一次。`show` 和 `list` 不依赖传送服务，任何情况下都可用。两种来源的做法见本节末尾的“登录运控板的密钥从哪里来”。

- **表情的范围**：原厂的 17 个表情都使用英文原名：default（待机）、task_normal（任务进行中）、task_paused（任务暂停）、abnormal（异常提醒）、boot（开机）、charging、full_battery、low_battery（充电和电量），以及 black、white、red、green、blue、gray（纯色画面）和 color（彩条），这 15 个可以显示；e_stop（急停）和 fault（故障）不能手动显示。此外还有配置项 `plugins.face.custom` 里的名称，以及通过本卡上传的自定义表情。原厂表情都不能被覆盖或删除，自定义表情也不能使用这些名称。
- **查询名称**：`list` 返回全部可以显示的表情，每项包含名称、英文含义和来源（vendor、config、uploaded）；`info` 除表情屏状态外，返回相同格式的列表，以及传送服务是否就绪（`helper` 字段：`ready` 表示可以上传和删除，`setting_up` 表示驱动正在安装，`not_set_up:` 加原因表示安装失败），以及登录运控板所用的私钥来自哪里（`helper_key` 字段：`card_settings` 表示卡片设置里填写的，`deployment` 表示部署提供的，`none` 表示没有）。上传或删除之后重新运行一次 `list` 就能看到变化。
- **显示**：`show` 的 `expression` 是输入框，填入表情名称，例如 `task_normal`。只接受 `list` 列出的名称，其他名称返回 `expression_not_allowed`。e_stop 和 fault 由原厂在急停或故障时自动切换，手动显示它们会返回 `expression_not_showable`，这样头部屏幕上的急停画面只会来自真实的急停。任一安全来源报告急停或故障时拒绝更换表情，以免覆盖原厂的急停和故障画面。读不到安全状态时也拒绝：每个能读取的来源都必须明确报告没有急停；读不到的来源里，只有这台机器人从来无法读取的两条手臂可以例外，其他来源读不到时（例如底盘的状态变旧）一律拒绝。原厂的急停控制服务不提供故障信息，所以它只按急停状态判断。
- **上传**：`file` 是画布上传的 mp4 文件，`name` 是上传后的表情名称（小写字母、数字、下划线，1 到 32 个字符，不能与已有表情重名）；留空时按文件名生成。驱动在容器内检查文件：不超过 2 MB，只含一条 H.264 视频轨道（可以附带一条非视频轨道，例如音轨），画面为正方形且边长不超过 848 像素，时长不超过 10 秒；检查通过后才发给运控板。文件必须位于驱动容器的上传目录内，其他路径一律拒绝。mp4 的时长信息必须写在文件头中：分段存储的 mp4（例如用 frag_keyframe 选项生成）或时长为 0 的文件会被拒绝并返回 `face_file_duration_invalid`，需要重新导出为普通 mp4。上传成功后立即在表情屏上显示这个表情，急停或故障期间除外。文件已经写入表情屏之后，即使没有更换表情（包括急停期间，或切换显示失败），上传仍返回 completed、shown 为 false，并在 `warning` 字段里给出原因，调用方不需要重新上传。如果驱动保存表情列表失败，会把刚写入的文件从表情屏上撤回，并返回 `face_registry_write_failed`。上传的表情记录在外挂主机的 `/opt/phanthy-motus/data/cruzr_y1/face-custom.json`。上传和删除是同步调用，调用期间一直等待结果：真机上实测（2026-12-22），约 72 KB 的文件上传约 0.1 秒，删除约 0.12 秒。文件上限是 2 MB，接近上限的文件耗时没有实测过；如果上传或删除超过 30 秒还没有结果，调用以 `face_helper_unreachable` 结束，此时文件可能已经在表情屏上，用 `list` 核对。
- **删除**：`delete` 的 `target` 是输入框，填入通过本卡上传的表情名称。原厂表情和配置里的名称不能删除。删除后卡片会让屏幕回到 default：卡片无法得知屏幕当前显示的是哪个表情，所以每次删除后都会切换，即使被删除的不是当前显示的那个表情；急停或故障期间不切换。文件已经删除之后，即使没有回到 default，删除仍返回 completed，并在 `warning` 字段里给出原因。如果传送服务已经不记得这个名称，而表情屏上也没有这个文件，卡片会直接把它从列表中去掉，并在 `note` 字段中说明。
- `show` 和 `delete` 使用输入框而不是下拉框，因为画布只在创建卡片时生成下拉框，之后不会因为定义变化而重新生成（2026-12-22 阅读 Agent Core 的 canvas.js 确认）。输入名称加上 `list` 查询，上传或删除之后不需要刷新页面。

实现方式：

- **显示**：运控板硬件服务上的原厂接口 `rosanext.expression.grpc.Expresser`（Express、GetStatus、SubscribeStatus），设备ID为 `expresser_face`，地址固定为运控板 `192.168.1.112:3000`。运控板通过USB让表情屏播放 `/oem/resource/<名称>.mp4`。接口定义来自运控板硬件程序内嵌的 `rosanext/expression/grpc/expression.proto`，已加入协议文件。
- **上传和删除**：表情屏接在运控板的 USB 上，原厂没有提供向它传文件的接口，所以由运控板上的一个小服务 `face-file-helper` 转送，源码在 `face_helper/`。它以维护账号 `3rbadm` 的身份运行，监听 18760 端口，只接受带有口令的请求，只能向表情屏的素材目录添加或删除文件，并且只删除自己添加过的文件。显示和列出表情不需要它，只有上传和删除需要。
  - **传送服务的安装**（`face_helper_setup.py`，以及发送到运控板上执行的 `face_helper/face_file_agent.py`）：卡片启动时，以及查询状态发现还没有安装时，驱动检查运控板上的情况，每一步只在上一步发现没做好时才做。运控板上的程序不是本驱动带来的版本时，先结束由驱动启动的旧进程，再写入新的程序；没有驱动启动的进程在运行、并且 18760 端口空闲时，启动它，等它开始监听。传送服务的程序放在运控板维护账号的 `~/driver-face-helper/` 下，以该账号的普通后台进程运行，不建立系统服务，不改动原厂的任何程序和配置。运控板重启之后传送服务不会自己运行。下一次卡片启动或查询状态时，驱动会在后台重新启动它；这期间的上传和删除会立即返回，等后台完成后再调用一次即可。
  - **口令**：传送服务把口令保存在运控板维护账号的 `~/face-helper/token`，与它记录自己安装过哪些表情的文件放在一起。驱动取回口令后只保存在内存里，不写到外挂主机上。如果外挂主机上放有口令文件（默认 `/opt/phanthy-motus/data/cruzr_y1/face-helper.token`，路径由 `deploy/service.yml` 中的 `CRUZR_Y1_FACE_HELPER_TOKEN_FILE` 指定），驱动直接使用它，不再安装传送服务；这是早先手工安装方式留下的做法。口令文件无法读取或内容不正确时，上传和删除返回 `face_helper_token_unreadable` 或 `face_helper_token_invalid`，其他操作不受影响。
  - **已经用安装脚本装过的运控板**：18760 端口上已经有传送服务在运行时（例如早先用 `install.sh` 装成了系统服务），驱动不再启动自己的进程，直接使用那个服务。两种方式下传送服务使用同一个口令和同一份安装记录，所以之前上传的表情之后仍然可以删除。要改由驱动管理，执行一次 `sudo bash uninstall.sh` 卸载系统服务即可，之后不需要其他操作。卸载脚本只删除服务和它的程序副本，保留传送服务的口令和安装记录。
  - **登录运控板的密钥**：驱动登录运控板使用一把 SSH 私钥，按顺序取自两处。先是卡片设置里填写的，它保存在驱动的数据目录 `/opt/phanthy-motus/data/cruzr_y1/face-helper-login/ssh_key`，权限 0600，只有驱动能读。没有时，用部署时挂载进容器的那把（容器内 `/run/cruzr-driver/ssh_key`）。两个来源各用各的文件夹，在设置里填写密钥不会改动部署提供的那把。密钥文件的权限必须是 0600，否则 ssh 不使用它，驱动报 `driver_key_not_private`。每次登录都核对运控板的身份：先用部署时挂载的身份记录（容器内 `/run/cruzr-driver/known_hosts`），其次是驱动之前保存在数据目录 `cruzr_y1/face-helper-login/` 里的；两者都没有时，驱动在第一次连接时记下所连上的运控板的身份并保存，之后的每次连接都与它核对。也就是说，第一次连接信任所连上的运控板。要避免这一点，由部署提供运控板的身份记录（挂载进容器的 `known_hosts`），驱动就只登录这一台运控板。传送服务的地址由 `deploy/service.yml` 中的 `CRUZR_Y1_FACE_HELPER_URL` 指定，默认是 `192.168.1.112`。驱动登录运控板用的地址取自同一个配置，所以登录的一定是传送服务所在的那块运控板。驱动启动传送服务时，让它只监听运控板自己的这个地址。传送服务自己判断哪一台调试设备是头部表情屏，不需要按机器人设置序列号。它先找 USB 类型编号为 `2207:0011` 的设备，这是这一型号表情屏的 USB 类型；找不到时，找接在运控板 USB 口 `1-4` 上的设备，这是这一型号的机器人上表情屏所在的接口；仍无法确定时，只有恰好一台调试设备才使用它。运控板上一台调试设备都没有时，上传和删除返回 `face_helper_rejected:screen_not_found:no_device_connected`；有多台设备而都无法与表情屏对应时，返回 `face_helper_rejected:screen_not_found:none_of_the_devices_is_the_screen`。口令以明文经机器人内部网络传给运控板，与该网络上其他原厂服务的保护程度相同。上传和删除等待传送服务应答的时间上限是 30 秒，短于一次工具调用的 60 秒时限，所以传输过慢时报为失败，不会在调用超时后才完成。安装传送服务只在后台进行，不占用这两步的调用时间。2026-12-22 实测（72000 字节左右的文件）：上传约 0.1 秒，删除约 0.12 秒，因此这两步保持同步调用，没有使用 x-completion。传送服务删除文件时，只有读到表情屏的文件列表并确认文件已不在其中，才报告成功；读不到表情屏时报告失败并保留记录，以便重新删除。传送服务的程序和发送到运控板执行的程序随驱动镜像发布（在镜像的 `/work/face_helper/` 下），为此镜像增加了 `openssh-client`；安装脚本不进入镜像。
- **文件上传接口**：驱动接收画布上传文件的接口（`POST /file/upload`）由共享运行库 `common/vendor_runtime.py` 提供，默认关闭。本驱动在 `main.py` 里用 `run_driver(..., upload_max_bytes=...)` 打开它，上限是 4 MB，是表情卡片自身上限的两倍，这样过大的文件会由卡片给出明确的错误。其他使用该运行库的驱动不设置这个参数，仍然不接受文件上传，它们的行为与修改前相同。
- 原厂接口不检查名称：任何字符串都会被接受，并加上 `.mp4` 发给表情屏（2026-12-22 实测：不存在的名称、带扩展名的名称、空名称都返回成功）。因此卡片在调用前先核对列表，名单外的名称在驱动内拒绝。
- 原厂的 GetStatus 在显示表情后仍报告 `idle`（实测），不能用来确认显示结果；info 如实返回该值，卡片以 Express 是否返回成功作为依据。

登录运控板的密钥从哪里来：

**方式一：在卡片的设置窗口里填写。** 在画布左侧的卡片列表里，face 卡片的右侧有一个设置按钮（小齿轮）。用户点击它，在打开的设置窗口里填写私钥，不需要登录外挂主机。这个按钮在卡片拖进画布之前就有。

1. 找到能登录这台机器人运控板的私钥文件，也就是公钥已经登记在运控板维护账号上的那一把。
2. 用文本编辑器打开这个文件，复制全部内容。
3. 粘贴到设置窗口的“登录运控板的私钥”一栏，保存。粘贴时丢了换行没有关系，驱动会把它整理成规范的密钥文件。

保存后，平台把填写的内容交给卡片。驱动先用 ssh 检查它是不是一把可用的私钥：它不是私钥、内容损坏或设有口令时，返回 `face_board_key_rejected:` 加原因（`board_key_not_a_private_key` 或 `board_key_unusable`），并且不保存。可用的私钥保存在驱动的数据目录里，替换之前的那把。随后驱动在后台登录运控板并安装传送服务，结果用 `info` 查看：`helper` 为 `ready` 表示成功，原因为 `driver_key_not_authorized` 表示运控板不认识这把密钥。这一栏以掩码显示，打包分享方案时会自动留空，收到方案的人需要填写自己机器人的密钥。平台在每次启动卡片时会把保存的内容再发送一次，内容没有变化时驱动不会重新安装传送服务。要换一把密钥，在设置窗口里重新填写并保存。

**方式二：由部署提供。** 机器人接入平台时由平台准备好密钥，用户不需要做任何事。每台 Y1 一次，在 Jetson 上执行：

```bash
# 一把驱动专用的密钥，不设口令：驱动无人值守地使用它
ssh-keygen -t ed25519 -N "" -C cruzr-y1-driver -f ./driver/ssh_key
# 把公钥登记到运控板的维护账号
ssh-copy-id -i ./driver/ssh_key.pub 3rbadm@192.168.1.112
# 记下运控板的身份，驱动登录时只认这一台。也可以改用操作员已经信任的记录：
#   ssh-keygen -F 192.168.1.112 -f ~/.ssh/known_hosts > ./driver/known_hosts
ssh-keyscan -H 192.168.1.112 > ./driver/known_hosts
# 放到部署挂载的位置。默认路径需要管理员权限；也可以用环境变量 CRUZR_Y1_DRIVER_CREDENTIALS 指向另一个目录
sudo mkdir -p /opt/phanthy-motus/data/cruzr_y1/driver
sudo cp ./driver/ssh_key ./driver/known_hosts /opt/phanthy-motus/data/cruzr_y1/driver/
sudo chmod 600 /opt/phanthy-motus/data/cruzr_y1/driver/ssh_key
```

驱动容器以 root 运行，可以读取这样放置的密钥；若容器改用其他用户运行，密钥需属于该用户。

传送服务仍然可以用 `face_helper/install.sh` 手工安装成系统服务（`sudo bash install.sh`，需要管理员权限），再把口令文件复制到外挂主机；有了上面的做法之后，这一步不是必需的。卸载手工安装的服务用 `sudo bash uninstall.sh`，不会删除表情屏上的文件。

注意事项：

- 自定义表情占用表情屏素材分区的空间，该分区剩余约 10 MB。运控板系统升级不会影响它，但表情屏自身的升级会重写素材分区，自定义文件需要重新添加；添加前应备份 `/oem`。
- 实机状态（2026-12-22，container 模式）：显示内置表情、上传自定义表情、上传后立即显示、删除自定义表情都已在真机上通过画布验证，传送服务拒绝覆盖或删除内置表情；尚未验证的是 rosa 模式下的可用性、重启后自定义文件是否保留、急停时原厂的自动切换。
- 传送服务由驱动自动安装（2026-12-24 的改动）：2026-12-25 在真机上验证通过。没有私钥时，卡片报告未就绪并拒绝上传；在卡片的设置窗口里填写私钥之后，驱动更新了运控板上的传送服务程序并启动了它，之后的显示、上传后立即显示、拒绝显示 e_stop 和 fault、同名上传被拒绝、删除都通过，表情屏上的画面由现场确认并拍照。传送服务不在了之后的重新上传、运控板重启之后的恢复，目前只有单元测试覆盖。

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
- 每实例采集与编码分线程、单槽最新帧，DDS best-effort/depth1。原厂Image512k订阅在源头限制167ms/帧、queue_length=1（请求上限约6fps，多路实测约4–5fps）；关节仍100ms/10Hz。侧卡轮询6Hz，实际双目多路约3–4fps。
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

关节显示实时性：joints默认30Hz，原厂关节订阅节流33ms；相机节流仍为167ms。配套Core对sensor/skeleton采用DDS depth=1与WebSocket队列1，慢消费者丢弃旧姿态、保留最新姿态，不改变音频有序转发。现场发现Core已更新但driver仍为fixed快照，本轮同步为原生prismatic模型；更新后前端WS链路5秒收到137帧（约27.24Hz，间隔中位数33.4ms），此前约9.97Hz。此为传感器流率测量，不是升降动作/声学或跨设备时钟端到端延迟测量。升级后重新打开一次joints面板加载模型。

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
