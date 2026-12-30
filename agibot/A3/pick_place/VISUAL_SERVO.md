# A3 5 Hz 视觉伺服首轮验证

ADU 实测（单画布 VOP）：RGB HAL 约 30 Hz，压缩 RGB 在 domain 232/42 约 5.6 Hz，VOP 5.61 Hz，采集至发布平均 112.8 ms、最大 169.1 ms。VOP image_stamp 从 RGB header.stamp 传递。初始控制周期 200 ms，观测年龄上限 500 ms，单次虚拟 Cartesian 步长 5 mm、关节增量上限 0.02 rad；连续三次新观测位置误差不超过 5 mm 才报告虚拟收敛。均为离线试验参数，未认定为真机安全参数。

## 画布/回放顺序

1. 用 `offline` / `prepare` 加载已校验的 sample，右臂，确认 scene 和初始关节。使用真实录制样本时必须核对配准及标定。
2. `servo_prepare` 从该 sample 的原始关节和碰撞模型初始化虚拟状态。
3. 用 `stream_frame` 输入同一时钟域的 RGB 和已注册深度，用 `stream_observe` 提供同一 RGB 的 VOP image_stamp、目标和 profile。
4. `servo_step` 消费最近有效反馈；每 200 ms 或新观测到达时调用。`servo_status` 返回虚拟关节、误差、步数、状态。重复帧不推进；目标缺失或过期等待新观测；IK/碰撞失败终止；`servo_cancel` 取消。
5. 重复步骤 3、4，检查误差下降和 `converged`。`hardware_commands_sent=0`。回放时使用一致的虚拟 Unix 时钟。

本轮仅虚拟位置接近、保持初始末端方向。采集时相机相对于基座的外参假定固定；关节历史同步、动态相机位姿、实时 ROS ingress、手部视觉定位、抓握和真实伺服发送仍待实现验证。不能由虚拟收敛推出抓取成功或真机可动。

## 真机筹备

- 保留现场正在运行的 1921e07 部署及恢复方式；用本人分支新 PR 镜像，旧 e63b5ca 无真实执行功能。记录镜像 digest、容器配置和回滚命令。现场人员负责切换及监护，避免并行控制。
- 首先保持 hardware_execution_enabled=false，只验证 tools/list、inspect、stream_*、servo_*，检查 D457 RGB/深度和关节源时间戳，同帧注册及基座标定。用固定柔软轻物体，VOP 单实例，测丢帧、观测年龄与 IK 耗时。
- 原始回放轨迹的受监督真机执行与视觉伺服是两个不同能力。目前执行器不消费 servo 结果。参见 HARDWARE_COMPOSITION.md，确认 O10Hand 实测手型、关节单位、姿态、急停及空手低速路径。任何真机试验由 master 现场监督；先验证短路径和停止，再逐步接近软物体。
- 真机视觉闭环需先实现带 timestamp 的 ROS 适配、同一时刻关节状态、控制资源和安全停机/保持，并验证单段实际控制周期、跟踪误差、碰撞约束及失效超时。测试镜像默认保持硬件执行关闭。

## 自动观测与同步（第二轮）

`stream_joint` 接受 `{name, group}`，group 使用原来的 a3.joints/1 中单组结构，必须明确单位、手型布局/别名（需要时）。`stream_joint_match` 将五组关节状态按最新 RGB 的 image_stamp 匹配，每组最大 25 ms，等距候选拒绝；观测有效期 500 ms。已有 joint history 时，servo_step 缺少配对关节会等待。实测关节只用于同步诊断，虚拟机械臂仍由其自身模型状态推进。

`python -m agibot.A3.pick_place.ros_observe vision --config vision.json --seconds 30` 可在 ROS domain 42 读取已启动的 D457 RGB、深度和 VOP；`python -m agibot.A3.pick_place.ros_observe joints --config joints.json --seconds 30` 在 domain 232 读取五组原始 JointState。两进程均调用同一 driver MCP，只发送 stream_frame/stream_observe/stream_joint，均无运动动作。脚本需要在可导入该包与 rclpy 的环境运行，配置由现场给定；默认 MCP 为 127.0.0.1:15719。外部环境的 discovery/QoS 使用此前 ADU 验证过的配置，两个进程分别设置 ROS_DOMAIN_ID。脚本仅在 Windows 离线测试了消息转换和有界队列，ROS 实机端尚未运行。

vision.json 须提供 topics（键 chest_front_d457_rgb、chest_front_d457_depth、vop）、profile、provenance、target_label、place_id。provenance 和 profile 必须是当前相机真实配准与标定；脚本不会将未配准深度冒充已配准。joints.json 须提供 groups，arm/hand/neck/waist/leg 每项含 topic、unit，以及实际需要的 aliases、layout、trailing_positions。参考已有录制样本的字段，勿将样本的实测标定或单位未经确认直接套用到另一机器。输入桥每个来源只保留最新待发送消息，过载丢弃计数显示为 replaced；关联缺帧时等待，不复用不匹配的深度。

动态目标测试覆盖模拟位置变化、目标丢失后恢复、异常位置跳变、观测过期、停止和代理碰撞。目标超过 10 cm 单次跳变或会话超过 90 秒会终止虚拟伺服。该阈值仅为初版离线配置，需真实场地验收前复核。真实视觉伺服执行器仍待开发与受监督验证。

## 第三轮：抓取执行编排离线集成

新增 `servo_composed_prepare` / `servo_composed_step` / `servo_composed_status` / `servo_composed_cancel`。先 `offline/prepare`，再 prepare 编排，随后按 5 Hz 持续提供带源时间的观测并 step。编排复用 ExistingCardExecutor 的 arm_control/hand_control/mc_mode 调用契约；公开入口仅构造模拟卡片，不能调用真实硬件。依次张手、接近、抓取、闭手、抬升 25 mm、验证，输出模拟调用计数。每次发送前后检查右臂跟踪误差，超过 0.03 rad 终止；缺失视觉时经过碰撞检查后保持反馈姿态，持续 1 s 超时终止；取消阻止后续发送。发送间隔 200 ms 为离线检查目标，实际 arm_control 的 100 Hz 连续 DDS 指令由原卡片负责，真机存在发送窗口间隙和转入阻尼的问题，需先验证控制权与连续保持策略。

视觉验证以闭手后记录的目标表面点和末端位置为基准，抬升后要求新图像时间、目标类别一致、目标和末端位移一致且达到高度阈值；无对应移动给出 not_confirmed。该方法仍不能独立证明夹持，缺少手部身份跟踪和触觉/力反馈。模拟随手移动仅是合成反馈，请勿计为实际抓取成功。当前只验证抓取和抬升；放置/退回仍使用原离线全路径功能。

旧杯子样本实测离线编排在 tick 79 到达接近点，121 闭手后转抬升，141 进入验证，142 完成（约 28.4 s 虚拟时间）。重复真实静态图像得到 not_confirmed，合成随手移动的目标点得到 simulated_visual_consistent，两者真实硬件命令均为 0。真机需补充实测实时关节与完整体姿、目标身份、闭手前后碰撞几何、硬件连续保持/急停和恢复；不应把模拟手型或相同样本直接用于真实执行。

## 真实 arm_control 单步适配（默认关闭）

新增 servo_live_prepare / servo_live_step / servo_live_status / servo_live_cancel。前两项要求显式 confirm=SOFT_OBJECT_SUPERVISED，且卡片配置 hardware_execution_enabled 和 visual_servo_execution_enabled 都为 true。默认缺少开关时拒绝。prepare 需要已检查的右臂 sample scene、最新五组完整关节历史。step 要求同一图像时间的关节配对和当前小于 200 ms 的完整关节反馈，重算 IK/碰撞并发送现有 arm_control.send，duration_ms=200。错误和取消对本会话曾发送的 arm stream 调用 arm_control.stop，并区分 software_stop_confirmed 与 physical_stop_confirmed。会话锁阻止本卡其他计划操作。只做右臂接近，不闭手。

该适配已经用替代卡片完成离线测试，未连接机器人。当前 upstream 的 JointRepeatChannel 每次 send 会替换上次发送并重新取得锁，可能出现发送间隙和窗口后阻尼，尚不具备持续保持的实机验收。真实周期、软件停止确认、MDU 控制权和急停联锁仍需测试；不能启用自动连续抓取。PR939/944 尚未集成。测试过程中未更改机器人当前配置，也未构建新镜像；50cafb9 不含本轮新增接口。


## 画布视觉输入与目标配置

抓取卡片使用与 VOP 一致的 `topic_in`、`configSchema`、`start` 和 `info` 协议。
控制台在启动时将连接来源传为 `input_topics`，卡片通过驱动已有的 core ROS 节点订阅。
连接方式如下。

- RGB 相机输出 `image/jpeg`，连接 VOP 和抓取卡片的 RGB 输入。
- VOP 输出 `data/json`，连接抓取卡片的 VOP 输入。消息沿用 VOP 的 `image_stamp`、`timestamp`、`objects` 和像素 `bbox`。
- 深度相机输出 `image/depth-zlib`，连接抓取卡片的深度输入。

三个来源都必须接入。默认按 A3 话题的 `/objects`、`_rgb`、`_depth` 后缀识别角色，与连线顺序无关。
其他命名可在卡片设置指定 VOP、RGB 和深度话题。卡片拒绝缺失、重复或无法识别的来源。

卡片设置中的 `target_label` 填 VOP 类别名称，例如 `cup`。可选 `target_id` 用于同类目标消歧。
`place_id`、`profile_json` 和 `provenance_json` 沿用已有抓取 profile 与 RGB-D 配准来源结构。
修改话题后重新启动项目使订阅生效。修改目标后清除旧的视觉反馈。
运行时也可通过 `configure_target` 修改目标，其他卡片或 Skill 通过 MCP 调用 `target_info` 读取。

`info` 返回真实绑定的 `topic_in`、接收计数和 `vision_error`，`stream_status` 返回时间匹配后的视觉目标反馈。
启动订阅和改变目标均不会发送运动指令。配置缺失、配准校验失败或时间匹配失败时，错误由状态接口返回。
标定和配准仍使用已有几何校验。端口协议对齐不能替代现场几何参数的有效性验证。

离线测试通过模拟 core ROS 订阅，注入按相机及 VOP 源码构造的消息，覆盖配置、三路输入、目标几何结果、停止释放订阅和旧回调隔离。
机械臂及手部执行继续使用驱动内部现有卡片实例的 dispatch 接口。
