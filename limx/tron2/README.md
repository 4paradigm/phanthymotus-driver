# LimX TRON2 传感器、双臂、头部与夹爪控制驱动

为 Phanthy Motus 提供构型识别、电池状态、原生关节骨架、下肢运动及双臂/头部流式伺服，支持用标定的左臂或右臂进行视觉抓放和闭爪按压，保留原有RGB相机、双臂动作、夹爪和VOP人物跟随。运行于通过以太网连接TRON2的Jetson / ARM64主机。驱动版本：`0.26.0`；MCP仅监听`127.0.0.1:15791`。

| 卡片 | 类型 | 内容 | 数据流 |
| --- | --- | --- | --- |
| `joints` | sensor | 按ACCID选择DACH上肢16轴、WF轮足或SF足式10轴；独立model提供URDF | `/limx_tron2/state/joints`（sensor/skeleton） |
| `battery` | sensor | 1Hz发布soc、current、cycle；无效值为null | `/limx_tron2/state/battery`（data/json） |
| `ext_mic` | sensor | 外接 USB 麦克风，显式启动后每 32 ms 发布 512 个样本 | `/limx_tron2/ext_mic/audio`（audio/pcm-16k） |
| `speaker` | actuator | USB 扬声器播放或调节音量，仅占用 `mouth` | 输入 audio/pcm-16k |
| `loco_leg` | actuator | stand_up、sit_down、move、stop_move；轮足速度与时间控制 | 无 |
| `loco_servo_arm` | actuator | 双臂14轴、双夹爪2维与头部2轴；关节rad、夹爪0～1 | 输入control/joint |
| `pose` | actuator | salute/wave/welcome预设轨迹；挥手含右夹爪一次开合；整套ACP完成 | 无；详情显示共享双臂任务 |
| `gripper` | actuator | 选择左/右夹爪并设置目标开口，0mm闭合 | 无；详情显示所选侧反馈 |
| `camera` | sensor | 按需读取头部RGB，原始JPEG限10fps发布，不录像 | `/limx_tron2/camera`（image/jpeg） |
| `camera_left` | sensor | 左腕RGB校正图像，独立启停，限10fps | `/limx_tron2/camera_left`（image/jpeg） |
| `camera_right` | sensor | 右腕RGB校正图像，独立启停，限10fps | `/limx_tron2/camera_right`（image/jpeg） |
| `vision_capture` | actuator（只读） | 头部或双腕新鲜抓拍；单视角支持 `bbox` 原生像素裁剪 | MCP 直接返回 JSON 说明与 JPEG 图像，不发布话题 |
| `camera_left_depth` / `camera_right_depth` | sensor | 通过外部 RUA1 桥按需读取腕部深度 | `/limx_tron2/camera_left_depth` / `/limx_tron2/camera_right_depth` |
| [`vision_pick_and_drop`](pick_place/README.md) | actuator | DACH 桌面抓放；`observe` 也会运动，须先完成所选臂的标定 | 主动臂腕部 RGB、深度和同一 RGB 的 VOP 检测结果 |
| [press](#press) | actuator | 按同一次观察的像素点闭爪垂直按压或点按，再回撤并返回 | 同侧腕部深度和 RGB，不使用 VOP |
| `arm_control` | actuator | move自定义目标、raise_to_workbench两段式抬臂、reset逆向两段式安全复位并自动校验；ACP完成通知 | 无 |
| `move_head` | actuator | 俯仰-60～45°（上正）、偏航-88～88°（自身左正）绝对目标；ACP确认到位 | 无 |
| `head_visual_follow` | actuator | 平滑人物跟随；不跟随模式含暂停与头部复位；ACP会话跟踪 | 左侧输入 `/limx_tron2/camera/objects`（data/json） |
| `model` | resource | 随DACH/WF/SF构型选择官方URDF，供平台自动加载 | 无 |

夹爪卡片说明见 [夹爪卡片使用说明](GRIPPER.md)。只填写side（left/right）、opening_mm（0至85mm）、speed、force；没有action/close/recover选项。驱动按底层值=毫米数×94/85名义换算，0mm闭合。非法输入在占用任务和发送前拒绝，两侧独立管理；合法指令仍保留未到位或断连保护。

头部卡片使用步骤、坐标系和完成判定见 [头部控制说明](HEAD.md)。pitch_deg和yaw_deg均须明确填写，单位为度；驱动仅在显式move时发送两轴MoveH。头部与双臂/夹爪互斥，不改变原arm_control的14项目标或自然垂下home。

传感器通过Motus本机ROS2总线发布JSON：joints声明sensor/skeleton，旧joint_state入口保留兼容。默认每0.5秒查询关节并发布缓存，实际频率受厂家响应影响。robot_status不再作为卡片或ROS2 topic公开，但通知中的连接、固件、模式等仍供内部运动校验；值不变不表示这些信息没有用途。

`battery`直接复用厂家状态通知：soc为0～100%的电量，current为厂家原始有符号电流（按设备使用方提供的单位标注为mA，正负约定未确认），cycle为非负充电循环数。缺失、断线、过期值不伪装成0。旧joint_state话题仍兼容，默认使用joints；骨架流包含joints数组及可用时的真实imu_quat四元数，模型由独立model资源提供，不伪造IMU姿态。

## 人物头部视觉跟随

同一个 TRON2 驱动和 `127.0.0.1:15791/mcp` 提供 `head_visual_follow`。
使用现有 Perception Stack VOP，不增加自建 YOLO、独立容器或额外端口；不修改 Core、VOP 或公共前端。

### 画布与操作

1. 连线为 TRON2 头部 `camera` → `vop` → `head_visual_follow` 左侧输入端。
   静态声明和 info 都返回解析后的 `/limx_tron2/camera/objects`、`data/json` 输入。
   开启项目只建立只读订阅，不启用头部运动；跟随执行前要求连线注入该头部对象话题并有新鲜检测。
   不接受左右腕相机或其它对象话题。
2. ACTION 选择 `Follow`（`follow`），在 `Speed` 选择 `0.5×`、`1×`、`2×` 或 `4×`，点击“执行”启用。默认 `1×` 保持原跟随行为。
   运行中换档后再次点击“执行”，在同一ACP会话内平滑调整速度，不重建控制器或重置目标。
   不传 `speed` 的重复调用保留当前档位，新会话省略时使用 `1×`。优先选择靠近图像中心的人，
   至少两个不同的新鲜结果确认后跟随；空间关联不等于身份识别。
3. ACTION 选择“不跟随模式”（`not_follow`）时显示“不跟随操作”：
   - “暂停跟随”（`pause`）停止发送新目标，等待最后受理目标取得持续新反馈的静止验证。
   - “头部复位”（`reset`）先暂停并确认前一会话停稳、完成回调，再经原 `move_head` 路径转至 pitch=0°、yaw=0°，验证到位后报告复位结果。
   暂停不依赖仍然有效的 VOP 连线；断流时也能请求暂停。暂停不是硬件急停。
4. 跟随过程中，至少3个有效新检测结果且持续1.5秒确认无人后平滑回正，随后继续等待人物。
   检测错误、过期、重复结果和短暂遮挡不会被当作“无人”。

### 平滑闭环与边界

仓库宇树实现中未找到可直接复用的独立头部跟随；G1 手臂伺服、R1 底盘伺服不属于这个执行器。
头部调度借鉴官方 [TRON2 head_scheduler.py](https://github.com/limxdynamics/tron2_env/blob/ec84cead9c4dab658b7253f94a2eab73d5e9b62d/src/tron2_env/motion/head_scheduler.py)：
只使用两轴 `request_moveh`，按最新视觉结果更新目标，每次命令等待其匹配ACK，连续跟随时不再等待每个小目标完全静止。
这是视觉闭环、短时 MoveH 目标流；不宣称厂商提供了原生连续电机 ServoH，也不使用全身16轴 ServoJ或向双臂发送保持目标。

控制计算周期20ms，头部命令不高于10Hz；实际频率受ACK和模式核对耗时限制。
`0.5×`/`1×` 的单个目标时间窗仍为250ms，`2×` 为125ms，`4×` 为100ms（原传输校验的下限）。
高档位的新目标相对当前反馈最多领先3.5°，限制时将规划位置同步到受限目标，防止规划积累；
不会为追求倍速而放宽原4°反馈误差保护。状态字段 `speed_limited_by_feedback` 表示最近目标是否因此受限。
人物中心观测滤波与角速度/加速度/加加速度限制分开处理。`Speed` 同时缩放期望角速度与平滑器的速度、加速度、加加速度上限，
包括跟随会话内确认无人后的自动回正；不改变暂停、手动 `Reset head` 或检测/发送频率。
`1×` 俯仰指令速度最高8°/s、偏航最高12°/s；`0.5×` 为4/6°/s，`2×` 为16/24°/s，`4×` 为32/48°/s。
这些是软件期望速度上限，不是测得的硬件速度；实际速度仍取决于厂家MoveH执行、反馈及ACK，保护触发时停止而不绕过。
降档保留平滑器状态，逐步减速，不瞬间截断已有速度。下拉框使用字符串 `"0.5"`、`"1"`、`"2"`、`"4"`，兼容现有画布枚举提交方式；
默认1倍排在首项，避免旧画布忽略默认值而自动选中慢速。直接调用也兼容对应数值；非法跟随倍率在绑定或变更运动前拒绝。
其它模式忽略隐藏的速度字段，避免过期表单值阻止暂停/复位。所有档位均保持原
角度范围 pitch=-55°至30°、yaw=-45°至45°。循环延迟后不追发积压目标；反馈落后已发送目标超过4°即停止累积新目标，
这4°是反馈误差保护，不是单次转头幅度上限。

VOP 使用原生 `objects[].name/position/confidence`，只接受置信度至少0.55的人物。
`position` 是−1至1的二维中心位置，向右/下为正，不据此编造人脸框、躯干或标定。
VOP发布时间、可选处理耗时、本地接收时间只用于新鲜度/重复检查，不证明硬件时钟同步；`measurement_time_verified=false`。

跟随全程占用原头部动作所有权，与双臂、预设动作和夹爪互斥。每次发送前仍检查运行模式、连接、
控制代际、头部所有权、机械臂参考姿态和观测有效性。机械臂改变、其它动作、反馈或ACK不明时不重试、不自动复位。
暂停/复位的受理响应不等于物理停止或复位成功。最后跟随目标要求至少3个推进的新反馈、持续0.5秒静止并到位，
复位使用原有到位验证器；失败或未知发送保留保护。

### 完成协议与验证

持续跟随使用既有后台 ACP：`background=true, timeout=0, silent_completion=true`，
返回唯一会话 `action_id`；“不跟随”控制操作也有独立ID及预计时长，实际终态通过原验证TLS的ACP回调报告。
回正/等待人物不是整次会话完成。`head_motion` 只显示当前所有者，`last_head_motion` 保留历史结果，二者不混同。
回调失败保留 `blocked_reporting`；不能把请求受理、ACK或缓存结果当作到位。

主对话已完成组件296项离线回归，另有真实本地MCP/ACP HTTP端到端场景覆盖连线跟随、连续目标、暂停和复位。
这些都是模拟机器人数据的离线验证；没有发送实机运动，不能替代现场平滑性、连线和模式操作验收。
人物跟随需启用 `joints`（或兼容的 `joint_state`）、`camera`、`move_head`、`head_visual_follow`。

构建仅在原 TRON2 镜像中复制五个 head_follow Python 模块及导入检查，不增加模型、apt/pip依赖或其它容器。
运行离线回归：`python3 -m unittest discover -s tests -v`。

## 读取边界与字段说明

传感器后台仅发送request_get_joint_state。arm_control仅在显式move/raise_to_workbench/reset调用时发送request_movej（需要避让工作台时分两段按序发送并逐段验证到位）；move_head在显式move时发送一次request_moveh；显式启用人物跟随后，跟随模块占用同一头部通道发送带ACK关联的两轴MoveH最新目标流；夹爪卡片仅在显式读取状态或跟踪开合动作时查询夹爪，显式开合只发送一次所选侧的指令。pose仅在显式选择英文动作后自检、必要时先回原home并确认，再回正头部，以ServoJ执行预设轨迹；挥手在右肩旋转三轮后保持手臂、右夹爪开合一次，再回原home。没有模式切换、拖动示教或自动演示循环。

- 名称由机器人返回。`names` 缺失或为空时，`labels` 使用 `joint_index_0` 等索引，`labels_are_indices: true`；不推测关节名称及身体部位对应关系。
- `q` 按厂家关节接口的弧度值保留；`positions_deg` 仅进行弧度到度的换算。`dq` / `tau` 原样保留，缺失时为 `[]`。
- 左右夹爪通过安装点上的固定双指轮廓显示，跟随对应手腕运动。默认显示闭合，状态是静态示意，不表示当前实际夹持状态；夹爪卡片查询的相对开口度未接入骨架动画。附加display_hand_gripper_*节点只供渲染，全部fixed，不增加16关节反馈数量，不改变原始运动学或控制限位。显示间距/指长为示意尺寸，不是标定的实物外形、TCP或碰撞模型。
- 骨架使用Motus既有joints协议和model资源。名称缺失时按官方SDK索引顺序映射到URDF：左臂0–6、右臂7–13、头部俯仰14/偏航15；URDF文本中头部关节顺序相反，不使用文件遍历顺序。若厂家提供名称则按名称匹配，不支持的关节数或名称返回空骨架和不可用诊断。没有可用IMU姿态时省略可选imu_quat；不能发送空数组，因为平台会将其解构成四个undefined值、破坏根节点旋转。模型来源和Apache-2.0归属见resource/SOURCE.md；只保留厂家运动学，不包含网格资产。
- 厂家的 `UNKNOW` 等状态字符串原样保留；缺失字段为 `null`。
- 厂家关节时间戳的时钟及单位尚未验证，因此 `robot_timestamp` 仅作为原始值保留，`measurement_time_verified` 为 `false`。接收年龄不能证明测量数据的真实年龄。
- 默认超过5秒没有对应数据则`available: false`、`sample_status: stale`、缓存`data: null`。骨架发布空joints与不可用状态。断连时立即清空。

关节传感器start/stop兼容单实例生命周期，不启动/停止机器人，也不停止后台采样。info读取缓存，不额外请求机器人。camera的start/stop实际开启/释放只读视频连接。公开传感器及 arm_control/pose/move_head/gripper/head_visual_follow/loco_leg/loco_servo_arm/vision_capture/vision_pick_and_drop/press/speaker 动作卡片和 model resource；不提供独立robot_status/reset_pose卡片或助手卡片。

兼容Agent Core自动注入的instance_id和_trace_id：最长128字符、无控制字符，不参与机器人请求或回显。关节传感器通过内部info查看当前原始缓存。

## USB 音频（可选）

两张卡默认启用，但驱动启动、卡片发现和 `info` 都不访问 ALSA。`config` 的 `device` 留空时，按方向选择第一张同时出现在 `/proc/asound/cards`（`USB-Audio`）和 `arecord -l` 或 `aplay -l` 中的设备，排除板载 HDA / APE。多设备时可分别指定 `P10` 或 `plughw:CARD=P10,DEV=0`，不要填写声卡序号。先 `stop` 再切换设备；拔出后通过 `info.last_error` 查看原因，重新插入后再次 `start`，无需重建容器。

- `ext_mic.start` 发布 `audio_msgs/msg/AudioChunk`，格式为 16 kHz 单声道 S16_LE，每帧 1024 字节，QoS 为 BEST_EFFORT、KEEP_LAST 10、VOLATILE。未接 USB 麦克风时返回 `state: error`，不影响其他卡片。
- 将 TTS 或远程麦克风的话题接到 `speaker`，`start` 需要 `input_topic`，`stop` 释放订阅和播放进程。兼容 `pcm_16k_16bit_mono`，每条消息上限 256 KiB。TTS / 文件流最多缓存 3000 ms；`/remote_control/mic` 最多缓存 288 ms，积压时跳过静音帧。音频使用独立 ROS 节点和执行线程，可与运动并行。
- `speaker.get_volume` 读当前播放音量；`set_volume` 接受整数 `volume`（0～100），非零时解除支持开关的控件静音。Poly Sync 10 通过 `PCM,0` 调音，`plughw` 将 16 kHz 单声道转换为设备原生 48 kHz 双声道。

## 配置

`config.yaml` 控制轮询间隔、超时、接收过期阈值及各卡片是否启用。至少启用一张。部署环境可覆盖：

| 环境变量 | 默认值 | 用途 |
| --- | --- | --- |
| `TRON2_ROBOT_URL` | `ws://10.192.1.2:5000` | 厂家 WebSocket（仅接受端口 5000） |
| `TRON2_SERIAL` | 空 | 可指定序列号锁定目标；为空则从首次合法通知学习，并在本次进程的重连期间固定该序列号 |
| `TRON2_AGENT_CORE_URL` | `https://phanthy-motus:15678` | Compose 中的 Core 地址，传入容器的 `AGENT_CORE_URL` |
| `TRON2_CA_CERT` | `/opt/phanthy-motus/data/certs/cert.pem` | 宿主 Core 信任证书文件，挂载至 `/certs/core.pem` |

生产部署建议明确设置 `TRON2_SERIAL`。序列号和证书只在部署主机配置，不提交到仓库。自动学习模式在进程重新启动后重新学习，不提供跨重启身份锁定。

## 构建与部署

从仓库根目录使用标准流程构建：

```bash
bash build.sh --mirror none limx/tron2
```

`driver.yaml` 的 `build_context_extras` 将仓库 `common/` 加入构建上下文。Dockerfile 在实际 `/work` 布局下检查入口和 ROS2 模块导入；这项构建检查不连接机器人或创建 DDS participant。

PR 构建完成后，使用机器人评论给出的新镜像 / Try it 链接部署到同机 Motus。`deploy/service.yml` 由 Core 提取并合入统一 Compose，镜像占位符 `__IMAGE__` 由平台替换。

部署前确认：

1. 主机已能通过机器人网口访问厂家 WebSocket；保留机器人原有主控制器。
2. 挂载当前Core生成的实际DDS文件，不能把缺失文件误挂为目录。驱动使用FastDDS和loopback数据总线，默认只接受ROS_DOMAIN_ID=42。已有Core采用非标准域的专用现场，部署须先核对实际Core，再显式设置相同的ROS_DOMAIN_ID及TRON2_CORE_DOMAIN_ID（0至232）；只修改ROS_DOMAIN_ID会被拒绝。文件缺失或域号不匹配则拒绝创建participant。
3. Core 信任证书是实际文件。HTTPS 保持证书及主机名验证；`TRON2_AGENT_CORE_URL` 的主机名必须与证书 SAN 匹配。需要时使用证书包含的主机名，并相应调整 Compose 的 `extra_hosts`；不要关闭 TLS 验证。
4. MCP 端口 15791 未被其他本地原型占用。

本机保存的 home 目录只读挂载到 `/config/tron2`。为支持 USB 热插拔，按 Helios 方案只读挂载 `/dev:/dev:ro`，设备 cgroup 仅额外允许 ALSA 字符设备 `c 116:* rw`，并保留容器私有 `/dev/shm`。不挂载 PulseAudio 或 Docker socket，不使用 privileged 或 GPU runtime。容器保留只读根文件系统、`cap_drop: [ALL]`、`no-new-privileges` 和临时 `/tmp`；ROS2 日志写入 `/tmp/ros-log`；`restart: always`。

如果同机部署过早期复位原型，先备份其文件，再停止旧服务以释放 15791，并在 Motus 设置中移除旧复位服务注册及画布卡片。本驱动注册名称为 **LimX TRON2 Sensors and Arm Control**；不会自动删除旧容器、旧注册或已保存的姿态文件。

## 网页查看与验收

在 Jetson 宿主运行只读检查，或从仓库运行同一脚本：

```bash
sudo docker exec embodied-limx-tron2 python3 /work/check.py
# 或：python3 limx/tron2/check.py
```

脚本等待就绪，检查Core注册、joint_state骨架sensor、可选camera/arm_control、`vision_capture` 只读声明、音频卡的契约及缓存 `info`（不录音、不播放、不调音）和model类型、骨架格式和URDF名称，验证生命周期及关节接收时间更新。它不调用move/raise_to_workbench/reset，也不验证真实运动。

升级后刷新Motus，移除画布上的旧robot_status、reset_pose、joint_angles、battery_state实例，重新添加joints以更新缓存的渲染格式。相机、骨架与运动卡片按需添加；视觉跟随卡片单独放置，只需camera与VOP连线；model由骨架组件自动读取，不需要手动执行或连接。开启后从监控查看joints的当前构型骨架。监控和查看数据流均加载同一model资源；升级后应重新加载组件以更新缓存。断连/过期发布空joints列表和不可用诊断，原始info缓存data为null。恢复并收到新关节回复后更新骨架。已保存画布不会随tools/list改变而自动删除旧实例；部署工具不得在未确认时覆写整张画布。

`GET http://127.0.0.1:15791/health` 返回卡片状态：启用关节时，机器人连接且这些已启用传感器全部有最近接收数据为HTTP 200。可选camera的idle/断流不会阻塞它们或机械臂任务。只启用相机时，所有已启用相机都有最近成功发布的JPEG才就绪，否则为503。配置必须启用至少一张传感器，禁止仅开启arm_control却将空样本集合当成就绪。`registered_mcp_id` 单独表明 Core 注册是否完成；机器人可读与 Core 已注册是两项独立条件。

## 开发测试与验证范围

```bash
python3 -m pip install -r limx/tron2/requirements.txt
python3 -m unittest discover -s limx/tron2/tests -v
python3 -m pytest tests/test_dockerfile_copies.py -q
```

测试包含真实本机 HTTP / WebSocket 服务、请求关联及超时、序列号约束、重连、断连清空、过期数据、卡片生命周期、ROS2 JSON 发布的模拟验证和镜像入口布局。测试不驱动实体机器人。

发布后使用check.py核对当前源码版本、骨架与动作声明、Core注册及实时关节；使用--camera核对三路实际DDS图像。该检查不会执行运动，不能代替move/raise_to_workbench/reset的实际动作验收。

## arm_control 动作

按x-action-params显示每个动作所需参数；实际运动使用厂家TRON2 MoveJ接口。

| ACTION | 参数 | 行为 |
| --- | --- | --- |
| move | joint、time（默认8秒） | 14项绝对目标，左7右7，rad，不包含头部 |
| raise_to_workbench | time（可选，2.0～60.0秒/段，默认4.0秒） | 抬臂至官方工作台就绪姿态（`WORKBENCH_READY_Q`）；低位/自然垂下时先经侧向过渡位（`WORKBENCH_INTERMEDIATE_Q`）抬升避开桌沿，再水平移至工作台上方 |
| reset | 无 | 回到自然垂下目标并自动校验到位；若当前双臂位于工作台上方/前伸位，先水平退回侧向过渡位（`WORKBENCH_INTERMEDIATE_Q`）并确认到位，再下落至自然垂下位 |

自定义move继续接受数组或≤4096字符的JSON数组文本，不接受NaN/Infinity、bool、数字字符串、头部角度或超限值。

`arm_control` 的运动与 `vision_pick_and_drop`、`press` 双向互斥。`raise_to_workbench` 仅允许在已识别的 DACH（`upper_limb`）上执行，`reset` 也仅在此构型启用工作台绕行。

`raise_to_workbench` 与 `reset` 基于 `resource/tron2_dach.urdf` 正运动学与关节角判定是否经过侧向过渡位：
- `raise_to_workbench` 在自然垂下或低位姿态下走两段（先 `_second_joint`，确认正向 MoveJ ACK 及连续推进静止反馈到位后再发 `DEFAULT_INIT_JOINTS`）；若已在侧向过渡位或已在工作台上方，则单段直达 `WORKBENCH_READY_Q`。
- `reset` 同时检查当前姿态与目标姿态（含 `home.json` 自定义目标），当任一臂需要在低位/垂下区与前伸/工作台区之间跨越时，均自动经侧向过渡位（`WORKBENCH_INTERMEDIATE_Q`）分两段执行（例如从工作台上方回垂下位，或从自然垂下位前往前伸/工作台目标），避免直接穿越桌面；若同处于垂下区、同处于工作台上方、已在侧向过渡位或已在目标1°内，则保持单段直达。
- 两段式执行使用单一父 `action_id` 与单一终态 ACP 回调（`tool=arm_control`），在 `arm_control.info` / `/health.arm_motion` 暴露 `routed_via_intermediate`、`stage`、`stages_total`、`target_pose`。第一段失败、超时、反馈丢失或收到生命周期 `stop`/退出时绝不发送第二段，运动状态不明时保持 `blocked_requires_operator_check` 并通过 ACP 报告 `error`。

reset优先使用现有`/config/tron2/home.json`（宿主`/opt/phanthy-motus/data/tron2`只读目录挂载），沿用tron2-arms-reset-pose-v1、14项rad、标准顺序、序列号与固件绑定并保留`pose_sha256`；文件存在但损坏、超限、结构错误或序列号/固件不匹配时仍严格拒绝（`motion_sent=false`）。仅当`home.json`文件不存在且当前已识别为DACH（`upper_limb`）上肢构型时，`arm_control.reset` 回退至内置自然垂下目标（`home_source=builtin_dach_default`，`info.home` 标注 `configured=false, fallback_available=true`）；`pose` 卡片仍严格要求有效 `home.json`。升级不重新采集或覆盖home，也不从历史home文件回拷。

发送任何move/raise_to_workbench/reset前，除连接、近期状态、构型与目标身份/限位及互斥检查外，还要求厂家SDK 3.1要求的上层developer_mode、working_mode_valid=true、collision_enable_valid=true且collision_enable=true、compliant_enable_valid=true且compliant_enable=false。compliant_enable表示柔顺/拖动状态，本驱动不在该状态下发位置MoveJ；不是要求把柔顺模式开启。字段缺失、无效、非严格布尔值或其他模式全部拒绝，返回motion_sent=false。*_valid作为厂家字段可用性/有效性门槛，不被当作独立安全认证。驱动只拒绝不合适的运动，不自动切换模式、开启保护或关闭拖动；内部info.motion_readiness给出拒绝原因。模式要求见[厂家SDK 3.1](https://www.limxdynamics.com/zh/documents/847884267345285120)，controller_mode等其他模式拒绝，不宣称穷举厂家所有可执行模式。

pose执行前自动回home和arm_control.reset每段共用时长max(8,ceil(最大关节变化度数/5))/1.2秒，相比旧复位规则提速20%，最短约6.67秒，单段超过60秒拒绝。所有目标仍校验[厂家SDK限位](https://www.limxdynamics.com/zh/documents/847884267345285120)。头部、夹爪不发命令，不进行通用环境碰撞规划。

ACTION仅公开move、raise_to_workbench、reset。info/start/stop由平台内部生命周期和诊断使用，不显示为可选动作；start返回ready，stop返回idle（两段式首段执行中会阻止发送第二段），均不发送运动，也不是机器人急停。pose/pose_name/preview/list/verify_at_home已删除，旧调用会拒绝。只有显式move/raise_to_workbench/reset发送request_movej并等待GUID/序列号匹配的ACK；初始accepted响应不表示到达，arrival_verified为false，并提供唯一action_id。三个动作声明x-completion（200秒上限，覆盖两段最坏耗时）和共享资源arm_l/arm_r；动作完成由后台反馈验证和ACP回调跟踪，不以ACK代替完成。

check.py只调用生命周期/信息和model资源，不执行运动。源码和模拟接口通过不代表网页渲染、实际运动到位或PR审批已经通过。正式镜像由上游PR Review Agent的/request_bot_review发布；部署后仍需现场验收。

## 动作完成协议（ACP）

MCP用于卡片发现与tools/call请求，ACP（Action Completion Protocol）用于异步动作完成跟踪。
这是仓库README_dev.md规定的配合方式：保留/mcp、x-completion及唯一action_id，在实际验证结束后POST /api/acp/complete，不能将MCP路由简单改名为ACP。
平台日志中的MCP_CALL finish是Agent结束当前推理轮次的工具调用，不代表机械臂跳过ACP。move、raise_to_workbench和reset的受理/终态结果均标明completion_protocol=acp。

reset自动复位检查与动作完成跟踪为同一个过程，无需另调verify_at_home。reset的初始结果为reset_verified=false、at_home=null；运动结束后的连续新反馈通过后，ACP completed结果携带reset_verified=true、at_home=true、最大角度误差、容差、样本数和本次home摘要。
未通过验证时通过ACP报告error、reset_verified=false、at_home=null，并保留错误原因；不能把失联或缺少反馈时的未知位置声称为已复位。复位目标固定为发送时已验证的home，不在动作途中重新加载或覆盖文件。

- move、raise_to_workbench、reset返回唯一action_id；awaiting_ack/moving期间同一个驱动实例保留双臂所有权，第二个动作拒绝，不依赖Core的资源标签作为唯一锁。HTTP调用方断开不会取消正在发送的物理命令，也不会释放所有权。
- 从ACK结束后保守等待完整time/duration_seconds，再检查至少3个不同的新关节回复，跨度至少0.5秒；14项误差均≤1度、相对首个样本变化≤0.2度，有dq时额外要求每项原始值绝对值≤0.05（未将dq单位认证为rad/s）。位置稳定性直接由q判断。厂家名称重排时先映射至官方索引；不能用同一缓存样本或命令目标伪造到位。
- 到位后POST /api/acp/complete：action_id、status=completed、result.arrival_verified=true及误差/样本数，tool=arm_control。初始响应仍是受理；通过arm_control.info或/health的arm_motion可查看最终状态。该验证基于连续新收到的关节回复，厂家测量时间戳仍未验证，不代表路径碰撞规划或独立运动安全认证。
- 超出预计时长再加10秒仍未满足条件、反馈过期、断连或连接更换，报告status=error、arrival_verified=false。发送/ACK结果不明时仍返回跟踪ID并检查反馈，不重发MoveJ；厂家明确拒绝或发送前拒绝不生成已受理动作。
- ACP使用与注册相同的已验证HTTPS证书上下文，禁止重定向、不读取ACCESS_TOKEN、不关闭TLS验证；同一终态payload最多尝试3次，每次最多3秒，退避0.5/1秒。两段式最坏发送/ACK、双段各60秒动作、验证和回调仍小于arm_control声明的200秒上限（move_head保留120秒上限）。
- 只有验证成功且回调送达才释放本地所有权。反馈验证失败或回调无法送达会保留blocked_requires_operator_check，阻止新的运动。失败通知和Core超时不会物理停止机械臂；现场确认停止、处理原因后再重启驱动。内部start/stop不会清除该状态，stop仍不是急停。
- 进程正常关闭时终止验证任务并报告error，说明运动可能继续；不发送停机、复位或第二条运动命令。进程强制退出无法保证回调，Core保留arm_control的200秒超时兜底。

Dockerfile 在独立阶段用 colcon 构建 `audio_msgs`，运行镜像按 dpkg 状态补齐 python3-pip、ca-certificates 和 alsa-utils。镜像导入检查和启动入口均加载 `/audio_ws/install/setup.bash`。

`requirements.txt` 中的 `aiohttp` 和 `PyYAML` 是既有的 HTTP/WebSocket 和配置解析依赖。`pick_place/geometry.py` 使用 `numpy>=1.21,<2` 进行标定和 RGB-D 投影。ROS Humble 基础镜像 `release.261214.4490f01` 预装了 NumPy 1.21.5，pip 可直接复用，无需再安装约 59 MB 的 NumPy 1.26.4 wheel。

基础镜像不含 `PIL`，因此新增 `Pillow>=10,<13`，供 `vision_capture` 按单视角 `bbox` 以原生像素裁剪 JPEG。复用系统 NumPy 后，ARM64 镜像增量约 22 MB；未复用时增加 81 MB（753 MB → 834 MB）。

## press

`press` 使用空载闭合的夹爪受控按压或点按按键、开关、卡扣、桌面触控区等目标。仅用于 DACH 上肢构型和静止桌面，当前只支持沿 `-Z` 垂直下压。

与抓放卡共用[同一份标定文件](pick_place/README.md#设备配置)，由 `arm` 指定主动臂（`left` 或 `right`）。另有两项可选值：`press_offset_m` 是目标表面到接触时主动臂 TCP 的有符号 Z 偏移（−0.08 至 0.20 m，默认 `grasp_offset_m`）；`press_close_mm` 是空载闭合开口（0–82 mm，至多 `open_mm - 3`，默认 0）。请用实际闭爪姿态标定接触点；默认值不保证安全。

两卡用 `configSchema` 和 `action: "config"` 独立设置[运营参数](pick_place/README.md#卡片调参)。按压卡可调整观察姿态、桌面和 TCP 下限、夹爪速度和力度及上述两项按压参数。显式传空串或 `null` 恢复宿主值，变更后重新观察。配置不可修改设备身份、主动臂、相机及手眼标定或运动许可；宿主标定无效时禁止运动。

根据上海 `DACH_TRON2A_379` 的 10 Hz 双流实测抖动，停稳后使用帧龄小于 3 秒、RGB 与深度时间差不超过 500 毫秒的输入。仅适用于静止场景，见[同步和安全阈值依据](pick_place/README.md#安全阈值依据)。

1. 左臂接 `camera_left_depth` 和 `camera_left`，右臂接 `camera_right_depth` 和 `camera_right`。只接所选侧的两路，再用 `start` 订阅。先确认现场可安全停止、双爪空载且路径无人无障碍，再确认运动。
2. `observe` 会移动双臂并按需闭合主动臂夹爪。等待 ACP 成功，用本次观察的同侧腕部 RGB 选点；回执提供 `observation_id` 和图像尺寸，不附照片或检测结果。观察仅可使用一次，30 秒失效。另一张视觉运动卡获准执行后须重新观察。
3. `press` 使用 `point_x`、`point_y`（图像中心为 0，范围 −1 至 1，向右、向下为正）；建议传回 `observation_id`。下压 `press_depth_mm` 为 1–10 mm（默认 4），停留 `hold_s` 为 0.1–3 s（默认 0.5），接近高度 `approach_m` 为 0.03–0.12 m（默认 0.05）。`observe` 与 `press` 每次均需 `confirm_motion=true`。

允许目标表面相对名义桌面为 −10 至 +250 mm，扣除下压深度后仍须满足 `Z ≥ table_z_m − 0.010 m`。主动臂 TCP 不得低于 `table_z_min_m`。这是位姿控制，不是力控。`press_verified=false` 表示未验证目标是否响应。取消或停用不自动张爪、也不保证脱离接触；若锁定，人工确认已停稳、脱离接触、双爪空载且安全后，再用本卡 `recover` 和 `confirm_recovery=true` 申请只读回检。

## 只读抓拍 `vision_capture`

`list_cameras` 列出头部（`head`）、左腕（`left_wrist`）和右腕（`right_wrist`）的流状态。`start`、`info`、`stop` 不启停相机。`capture_photo` 可用 `camera` 选择一路或 `all`（默认），也可用 `cameras` 指定多路。图像按返回的 `images` 顺序排列，不写盘，不抢占伺服或抓放任务，不发送运动指令或 ACP 回调。

活跃流只取请求后收到的新帧；空闲时向固定相机地址发起一次有超时的只读 GET，取帧后关闭。不会回退到缓存图；多路并行不代表硬件同步，接收时间也不是传感器曝光时间。

单视角可传归一化 `bbox: [left, top, right, bottom]`，从左上角起算，范围 0～1，宽高各至少 0.02。例如 `{"action":"capture_photo","camera":"left_wrist","bbox":[0.5,0.5,1,1]}` 截取右下四分之一区域。裁剪按原生像素向外取整后编码为 JPEG，便于放大查看门框或小按钮，不插值放大。

## 头部与左右腕RGB摄像头

camera、camera_left、camera_right使用三路独立中继和DDS topic。默认均可发现但进程启动不打开视频连接。刷新Motus，把需要的相机卡片拖到画布，开启智能控制，从监控或查看数据流观看，无需与arm_control连线或填写URL。Core显式start连接对应厂家源，stop只释放该相机连接，info只读，不影响其他相机或关节后台采样。不自动执行任何机械臂、头部、夹爪运动。

| 卡片 | 厂家源topic | Motus输出topic | 只读现场尺寸 |
| --- | --- | --- | --- |
| camera（头部） | /camera/top/color/image_raw/compressed | /limx_tron2/camera | 640×480 |
| camera_left（左腕） | /camera/left/color/image_rect_raw/compressed | /limx_tron2/camera_left | 848×480 |
| camera_right（右腕） | /camera/right/color/image_rect_raw/compressed | /limx_tron2/camera_right | 848×480 |

固定读取同一TRON2_ROBOT_URL主机HTTP59001：`/stream?topic=<表中厂家源>&quality=80&rotate=0`。左右腕使用现场ROS2发布并有连续有效帧的image_rect_raw，不将其他话题名称套用到这三路源。厂家的camera_service状态不是每路实时帧证据；话题存在/有发布者也不能代替实际帧验收。保留厂家left/right标识，现场可分别在对应镜头前放纸核对左右画面，不发运动命令。

只接入三路RGB，不发布depth/标定/metadata，不支持PTZ、录制或调用者指定URL/topic。流式中继不解码转码原始JPEG（只有 `vision_capture` 的 `bbox` 裁剪使用 Pillow），复用既有aiohttp与ROS sensor_msgs/CompressedImage，声明image/jpeg供平台现有CameraRenderer显示。每路header.frame_id分别为tron2_head_camera、tron2_left_wrist_camera、tron2_right_wrist_camera；stamp是中继接收/发布时间，不是已验证的厂家测量时钟。原有Core和loopback domain42总线配置不变。

每路限10fps（实际受厂家源影响）、4MiB/帧、宽高各≤4096；三路各自depth=1、best-effort/volatile，独立任务/连接/锁/代际标记。校验JPEG封装、头部尺寸、SOF/SOS分段，不宣称完整熵解码。拒绝非200、重定向、非MJPEG、压缩HTTP编码及非法帧。整帧限3秒，断流清空available/尺寸/接收时间并按1秒间隔重连；首次start限8秒且要求成功发布一帧，并发start共用该路连接，stop能中断该路等待。一路断流不会停止另外两路或机械臂任务。health.cameras独立列出各路状态，旧health.camera保留头部；普通关节就绪不受可选相机idle/断流影响。只启用相机时则要求所有已启用源可用。

旧平台图像组件可能保留最后一帧；静止图像不能证明连接正常，需查该路info.available与接收年龄或重新打开面板。普通check.py只验证发现/协议/info，不改变既有视频启停。显式视频验收开启全部已启用源：

```bash
sudo docker exec embodied-limx-tron2 /bin/bash -c 'source /opt/ros/humble/setup.bash && exec python3 /work/check.py --camera'
```

检查每路计数持续增长，并用实际本机DDS订阅逐topic收到至少两帧合法JPEG（每topic只缓存两帧，整体限5秒），打印各路名称/尺寸，保留连接供平台查看；不保存图像或发送运动。完成后停止对应卡片/画布释放连接。Mac诊断SSH隧道仅用于开发读取，不是Jetson平台正常视频链路的一部分。

测试使用合成MJPEG，覆盖启停/并发/中断等待、断流清空/重连、无效响应/畸形/截断/超限/停滞帧、RPC元数据与禁止运动；左右腕分开输出/独立停止、失败不影响其他源/JSON就绪，以及三路CompressedImage原始二进制、独立frame_id/单帧队列。只读隧道现场诊断确认三路同时连续视频，左停止后头部/右继续发布；实际图像/现场标识不进入仓库或公开PR。源/中继测试不能代替新镜像部署后的DDS/Core/平台验收。

预设动作卡片的使用、起始姿态、停止与验证范围见 [POSE.md](POSE.md)。pose与arm_control复用同一双臂执行器；不扩展arm_control的公开动作，不更改原始home。


## 构型与连续控制

启动后按实际notify_robot_info.accid识别DACH/WF/SF；未知构型不根据关节数量猜测。DACH、WF有现场观察，SF只有文档与模型测试。默认卡片为battery、joints、loco_leg、loco_servo_arm及已有上肢卡片。旧画布中的leg_loco/arm_servo需重新添加为loco_leg/loco_servo_arm。

- loco_leg：stand_up先进入STAND准备，再进入WALK平衡；sit_down先发零速度后请求折叠。完成依据发送后收到的厂家status。move参数vx为m/s、[-3,3]（正前负后），vyaw为deg/s、约±90（正左负右），duration为-1持续移动、0停止或0.1～60秒，默认2秒。无横移，结束另发约1秒零速度。start/stop是生命周期，不自动起立/坐下；需要停车用stop_move。不宣称精确距离、转角或物理停稳。
- loco_servo_arm：将标准control/joint流接到输入口，motus.control/1、joint_position、18维目标，采用官方tron2_env启用头部的DEFAULT_LAYOUT_WITH_HEAD：索引0～6左臂(rad)、7左夹爪(0～1)、8～14右臂(rad)、15右夹爪(0～1)、16头部pitch(rad)、17头部yaw(rad)。消息包含seq、stamp_ms、obs_stamp_ms、ttl_ms、source、priority、mode、dof、values。时间戳为Unix毫秒。建议30Hz，最大50Hz；Driver从实测姿态插值，目标300Hz发送官方ServoJ。应用速度上限0.5rad/s、加速度1.5rad/s²，不是电机额定极限或硬实时保证。夹爪0表示闭合、1表示全开，按官方实现乘100并取整，独立发送request_set_limx_2fclaw_cmd（双侧速度100、夹持力50，无量纲）；ServoJ仍只发送16个关节角。夹爪输入应用步长与速度上限2归一化开口/秒；目标仅在变化时发送，最多跟随声明的expected_hz频率，等待ACK不阻塞关节输出；ACK不代表到位。原单侧gripper卡片的0～94开口限制保持原样，本流式接口按官方0～100协议执行。
- 伺服生命周期start及已启动时info返回state=ready，stop返回state=idle；暂停状态由paused布尔字段表示，内部运行标志保持独立。公开config动作接收dry_run布尔参数，与configSchema一致；切换后暂停，需显式resume。伺服start仅订阅；pause清空目标并暂停，resume接受新目标，stop释放订阅。dry_run=true只校验、不发电机指令；切换空跑设置后需resume。200ms断流、目标过期停止后续输出。ServoJ无成功ACK，提交数不表示到位。双臂/头部/夹爪显式动作优先并暂停整路流，不自动回零。没有增加确认弹窗或持久保护文件。

通用下肢入口使用厂家SIT/DAMPING/STAND/WALK状态。启动或重连后从实际反馈绑定当前机型、序列号与固件版本，不限定某台设备或固定版本。UNKNOW准备姿态采用机型级宽松折叠范围：膝关节索引3、8均在[-2.95,-2.0]rad，不限制髋关节和轮累计角；范围是应用判据而非厂家机械限位。有效且静止反馈首次匹配时记录本连接准备姿态，仅用于识别，不作运动目标；断线清除，下次连接重新采集。不会将任意开机姿态或摔倒状态自动标为准备。

接口依据：[官方SDK指南](https://www.limxdynamics.com/zh/documents/847884267345285120) §3.6.4、§3.8；模型来源见resource/SOURCE.md。Core与Perception无需修改，无新增运行依赖。

### 本地验证

从仓库根目录执行（Python含aiohttp、PyYAML）：

```bash
PYTHONPATH=.:limx/tron2:limx/tron2/tests python3 -m unittest test_battery test_joints test_loco_leg test_loco_servo_arm -v
```

普通测试不需要机器人；DDS专用项默认跳过，仅在私有网络/IPC隔离容器中设置TRON2_TEST_PRIVATE_DDS=1、ROS_DOMAIN_ID=TRON2_CORE_DOMAIN_ID=213及独立FastDDS profile时运行。它使用真实DDS与真实ServoJ组包、模拟机器人WebSocket，不打开机器人连接。物理运动效果仍需独立验收。

下肢生命周期stop会取消并等待起立、坐下和行走任务；行走沿原有路径尝试零速度收尾。停止期间拒绝新下肢动作，退出时先完成同一收尾再断连接。任务结束不等同物理停稳，已提交厂家动作无法撤销，未确认结果保留为unconfirmed，不自动重发。

18维输入布局依据：[官方layout.py](https://github.com/limxdynamics/tron2_env/blob/main/src/tron2_env/layout.py)、[官方夹爪归一化适配](https://github.com/limxdynamics/tron2_env/blob/main/src/tron2_env/end_effector/gripper.py)、[官方WebSocket默认参数](https://github.com/limxdynamics/tron2_env/blob/main/src/tron2_env/transport/websocket.py)。本卡片声明的gripper_l/gripper_r分组与其他Motus混合关节卡片一致。旧16维上游须更新dof、values与布局，不能简单在尾部追加夹爪值；不猜测18维数据的排列。暂停、断流、过期或关闭会清空关节与夹爪目标并等待两个输出任务退出；已受理的夹爪运动不能通过停止发包撤销。

自动识别的ACCID按机器人连接保存：断线时清除自动学习的身份与构型，重连后依据新notify_robot_info重新识别，避免机器人重启换装后Driver仍拒收WF状态。显式配置的serial锁保持不变，同一连接中不接受身份变化；不重放断线前动作。


准备姿态使用stand.py内置机型级宽松规则并读取当前连接参数，无需设备专用标定文件。显式TRON2_STARTUP_PROFILE仍可覆盖规则以兼容既有部署。

### 电池扩展、持续移动与下肢显示坐标

电池发布顺序以soc开头，保留current（mA）、cycle，并按固件实际通知补充bms_voltage（原始电压）、bms_current_valid（电流有效标志）、bms_current_updated_at（厂家更新时间原值）、bms_temp1～5（五路原始温度，倍率未确认）及其他bms_扩展字段。不存在的扩展字段不伪造；未知倍率不换算。该通道仅覆盖现有notify_robot_info可读字段，不额外启用底层SDK或修改机器人网络。

move.duration=-1持续发送最新设定速度，直到stop_move、生命周期stop、断连或模式异常；0停车，0.1～60定时。持续模式立即返回continuous=true，不创建等待150秒完成的ACP任务；不自动重试，停止后尝试零速度收尾。无限时长不意味着允许断线后自动恢复移动。


### 准备姿态显示旋转与偏航传输诊断

下肢骨架通过官方上层接口`request_enable_imu {enable:true}`启用传感器推送，接收`notify_imu.data.quat`，按厂家与R1/Go2一致的`[w,x,y,z]`顺序输出到`/limx_tron2/state/joints`的`imu_quat`字段。格式仍为`sensor/skeleton`，数据为`{joints:[...], imu_quat:[w,x,y,z]}`。Core现有骨架组件直接将四元数应用到模型根节点，Perception无需转发或改接口。关节q/dq/tau和厂家URDF保持原生值，不再叠加准备姿态静态旋转，因此准备、起立、行走使用同一姿态链路，无需动作触发切换模型。

订阅每条机器人连接只请求一次；启用被拒绝时不阻断关节和电池读取。仅下肢使用厂家文档3.8.8接口，上肢不发送未证实支持的接口。四元数须为4个有限数且范数在0.5～1.5内，随后归一化；零四元数、布尔值、无效值不输出。超过1秒未收到IMU或断连时省略imu_quat，不输出空数组、虚构姿态或继续发送过期值。厂家euler注释为度，但当前实测数值疑似弧度，故不使用euler转换。首次升级需刷新骨架视图，清掉旧model缓存。

vyaw采用现场提供的轮足标定关系：厂家z=1.5对应90deg/s，因此z=vyaw/60；输入范围±90deg/s。此为设备使用方提供的标定，并非官方新增单位定义。原先rad/s直传换算已取消，45deg/s现在对应厂家z=0.75。duration仍为发送时长，不保证精确转角。

定时模式最后一帧的发送等待不超过剩余时长；结果附vendor_z_command、commanded_vyaw_deg_s、nonzero_frames、zero_velocity_frames、command_stream_seconds及angle_control=false，用于区分发送超时、停止延迟与物理响应。command_stream_seconds是本地非零到首个零速度的组包时段，不是测得的运动时间或转角。不自动重发失败动作。

偏航排查：accepted返回vendor_z_command，Driver每次动作仅记录一条带action_id的开始日志和结束时序日志，用于识别画布/LLM多次调用；日志不是实际转角测量。当前设备2.4.6固件下45°/s、2秒约150°的反馈尚未由真实角速度/姿态数据复核，未据此写入0.6等统一补偿，未进行真机转向测试。

本次转向标定结果中vendor_z_command为厂家原始z，commanded_vyaw_deg_s为卡片设定速度；不再把厂家z标为rad/s。该关系与此前45deg/s指令实测72.6deg/s的记录不一致，需在当前设备上重新实测确认，不宣称已完成物理精度验收。

最新现场标定：旧映射下vyaw=22.5、duration=4实际约转360°，对应厂家z=1.5、平均90deg/s，因此当前改为z=vyaw/60，输入范围±90deg/s（厂家z仍为±1.5）。22.5deg/s改发z=0.375。该关系由单次总转角估算，包含起停过程，不宣称精确转角或稳态标定已经验证；不再采用此前z=vyaw/15关系。
