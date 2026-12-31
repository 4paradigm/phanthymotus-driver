# PiPER grasp_anything 离线与只读抓取预览

根据配准的 RGB-D 数据估计直立杯、小球或长方体的形状，选择夹持位置、方向和开度，预览从初始关节姿态到带物提起的过程。离线命令和可选画布卡均保持 `executable=false`、`executed=false`，无执行动作。

## 腕部相机长方体预览与独立空抓测试

画布接同一腕部相机的 RGB 和 Depth，选择已完成手眼标定的机械臂。沿用 `wrist_pose` 的配准、静止检查和基座坐标变换。新增两个只读动作，均不向机械臂发指令。

1. `box_preview` 连续检查三帧，在水平桌面上拟合单个直立长方体。用深度估算长宽高和长边方向，不按颜色筛选。返回 `BOX_PREVIEW` 时保存完整结果。尺寸用 mm，关节角用度。方块顶面不完整、场景有其他障碍或姿态变化过大时应检查视野。接触点和 `contact_joints_deg` 仅用于诊断，未验证接触轨迹。
2. 现场按安全操作规程清空工作区后，将上一步 JSON 对象作为 `reference` 传给 `empty_preview`。它只使用原物体作为虚拟目标，重新检查三帧桌面和当前关节。目标周围 130 × 130 mm 的窗口分成 13 × 13 格，任一格深度不足或桌面高度异常都会拒绝。近距离深度缺失也会触发 `EMPTY_TABLE_NOT_CONFIRMED`，不能用补零或旧帧代替。当前仅支持各边不超过 60 mm 的小物块和 TCP 在目标附近的短路径。
3. 仅 `EMPTY_PREVIEW` 可供独立测试程序复核。检查 `outbound_deg`、`hover_mm`、`start_pad_mm`、`min_pad_mm` 和开合宽度。最低高度是简化指垫模型的估计，模型不覆盖相机、线缆、另一只机械臂或人员。深度窗口不能证明整个工作区安全。

独立的 `agilex.piper.grasp_anything.air_grasp` 模块会驱动真机，限右臂 `can_a`。默认无运动权限。仅允许现场已确认急停可用、全程监护、工作区清空、独占设备并核准路径时在隔离测试环境运行。需要显式运动权限、预览 JSON 路径、`--serial`、起点实测指尖离桌高度 `--measured-pad-mm` 和 `--confirm-empty-clear-supervised`。可选 `--exit-teaching` 复用已有的原位保持退出示教检查。不会自动使能、回零或重置。预览须来自可信本机，10 分钟有效，按时间戳一次性使用。

执行前重新计算 IK、模型间隙和关节路径。起点高度偏差超过 8 mm 或扣除偏差后模型余量小于 35 mm 则拒绝。关节插值目标速度 3°/s，夹爪力矩指令 0.2 Nm。回开到位后才沿原路径返回。中止或夹爪未确认到位时不自动重试或返回，电机可能仍带力。软件中止不能代替现场急停。重新测试需重新观察和确认。

离线回归用 `python -m pytest -q tests/test_piper_box.py`，无需真机。

## 第三阶段模拟反馈验证

从仓库根目录运行。依赖见下方离线运行说明。此入口只读计划，使用合成反馈，不连接驱动、CAN、相机或 ROS，也不新增画布执行动作。

```shell
python -m agilex.piper.grasp_anything.simulate --output ../stage3
python -m agilex.piper.grasp_anything.simulate --case cup_detour --scenario slip --output ../slip
python -m agilex.piper.grasp_anything.simulate --plan result.json --output ../imported
python -m pytest -q tests/test_piper_grasp_feedback.py
```

用浏览器打开输出目录下的 `index.html`，选择工位和反馈类型，拖动时间轴对照开度、力矩、末端与物体高度。`summary.json` 汇总终态，各工位的 JSON 保存有效采样 `trace` 与中止后的停稳采样 `stop_trace`。无可行路径时不读取反馈。每个可行场景有 1 组正常和 18 组异常反馈。默认 7 个可行场景加上 3 个规划拒绝，共 136 组。正常组通过数和异常组误报数应分开统计。

[模拟器](simulate.py) 按计划路点生成关节、开度、力矩及物体位移，在数据中注入异常。[判定器](feedback.py) 只读取反馈和计划，不读取异常类型。按 20 Hz 的测试时钟逐个检查路点，时间轴不代表控制器速度。仿真物体位移来自规划值加故障注入，未接真实视觉跟踪，也没有模拟摩擦或夹持动力学。

| 阶段 | 模拟判据与中止条件 |
| --- | --- |
| 闭合 | 从预张开实际收窄至少 4 mm，距预计接触开度不超过 2 mm，力矩绝对值在 0.25–1.2 N·m 内。连续 0.2 秒的开度和力矩极差分别不超过 0.4 mm 与 0.15 N·m 才记录 `contact_confirmed`。空夹、卡住或超时均不提起 |
| 提起 | 用关节反馈重算 TCP，检查轨迹跟踪与物体三维随动。无视觉证据或时间戳停止更新时报告 `FOLLOW_UNKNOWN`。末端和物体一起到达目标才记录 `lift_verified` |
| 保持 | 持续复核开度、力矩和随动满 1 秒才记录 `hold_verified`。例如 `slip` 中末端升高 72 mm 后物体下降 6 mm，保留提起记录，抓稳判定失败 |
| 异常 | 中止后只检查后续静止反馈，至少 0.2 秒才能确认停稳。失联、持续运动均不确认停稳。进入闭合后保留 `holding_object_possible`，异常时要求恢复，禁止自动释放。正常完成或规划被拒时 `stop_confirmed` 为空 |

所有阈值均为测试假设，不能用于真机控制。真实工位仍需只读核对配准、工具、双指开度与力矩采样、目标跟踪和时间戳。实际动作执行器、运动许可、取消停稳链路和真机验收不在模拟器内。所有结果保留 `simulated=true`、`executed=false` 和 `executable=false`。

## 第二阶段只读卡

驱动默认注册 `grasp_anything`。旧部署如果通过 `CONFIG_PATH` 挂载了 [config.yaml](../config.yaml)，请检查是否仍有显式的 `enabled: false`。改为 `true` 后重启驱动，刷新工具列表。注册卡片不会自动打开相机或使能运动。

### 在画布选择手臂

在抓取卡配置的 **Preview arm** 中选择 **Right arm (can_a)** 或 **Left arm (can_b)**。本工位默认右臂。选臂只决定这张卡的关节、夹爪反馈与规划基座，独立的 `arm_control` 和 `joints` 仍使用驱动顶层 `can_interface`。画布选择不会发送切模式、使能、夹爪或运动指令。

1. 保存选臂配置后用 `info` 核对 `arm` 与 `can_interface`。调用 `read_arm` 读取所选机械臂的关节、控制模式、夹爪及故障，不需要相机标定。接口不可用时拒绝，不切换到另一臂。和顶层接口相同时复用监控快照，其他 SocketCAN 接口按需启动 PiPER 反馈接收，切换或停止时关闭这个接收器。
2. 在 `grasp_anything.arm_interfaces` 配置左右臂的实际总线。`default_arm` 指定启动选项。`calibration_arm` 指定下方原有测量数据所属的手臂，两者独立。另一侧的基座变换、标定版本、工具、开度范围、桌高及固定障碍须在 `arm_calibrations.left` 或 `arm_calibrations.right` 中单独设置。共用相机时沿用相机参数。
3. 换臂会清除已有观测，请重新 `observe`。每个结果都标明手臂和总线。一次只预览单臂，模型不包含另一臂的实时碰撞几何。当前仍不支持真机执行。
4. 旧单臂配置没有指定 `arm_interfaces` 时，原有接口作为默认反馈源。在本工位若需要 `arm_control` 和 `joints` 同样绑定右臂，将部署的顶层 `can_interface` 显式配置为 `can_a`，重建容器后核对。仓库保留通用驱动的 `can0` 默认值。

### 画布接线

选择下表中的一组，启动两张上游卡，将输出拖到抓取卡对应输入，启动抓取卡。两张上游卡与抓取卡须来自同一 PiPER 驱动实例。通过画布连接后无需手填 `rgb_instance`、`depth_instance`。

| 来源 | RGB image 输入 `image/jpeg` | Depth image 输入 `image/depth-zlib` |
| --- | --- | --- |
| 同一台腕部 Dabai DC1 | `ext_camera` 选 rgb | 第二张 `ext_camera` 选 depth |
| 同一台外置 RealSense | `ext_camera` 选 rgb | 第二张 `ext_camera` 选 depth |
| 独立彩色和深度卡 | `piper_camera_live` | `piper_camera_depth` |

画布在 `start` 传入两条 `input_topics`，顺序不限。驱动按发布话题读取同一进程内的源数据，不另开 USB 或订阅其他驱动。禁止混接两组来源。对同一设备只运行一组。调用 `info` 核对 `topic_in`、`frames_ready`、`skew_ms`、`missing_configuration` 和可选的 `reason`。running 表示已绑定，帧就绪与标定另行检查。重接或 `stop` 立即清除旧观测，不停止上游。无画布连线的旧版直接调用仍可在配置里指定两张 ext_camera 的实例 ID。

- 外置双实例共用 SDK 同帧组。两张卡选择同一台相机，在抓取配置中填写相同的字符串 `serial`，不带 realsense:// 前缀。沿用 SDK 彩深配准，设备时间域须一致，时间差不超过 50 ms。仅支持零畸变或标准 Brown–Conrady 彩色内参。
- 独立卡沿用[相机部署要求](../README.md#external-realsense-ext_camera-and-legacy-piper_camera_depth)，需开启 `camera.live.enabled`、`PIPER_CAMERA_ENABLED=1` 和 `PIPER_DEPTH_ENABLED=1` 并正确映射设备。`camera.depth.serial` 须与抓取配置的 `serial` 一致。填写与 `camera.device` 一致的固定 `live_rgb_device`、`live_rgb_size`（宽、高）、针孔彩色内参 `live_rgb_K`（3×3）和实测深度光学系到彩色光学系的 `color_from_depth`（4×4，平移 mm）。仅适用无畸变或已校正的针孔图像。取主机时间差不超过 50 ms 的新鲜帧，按深度内参反投影再投到彩色平面，重叠保留最近表面。未覆盖的像素保留为零，工作区内有孔洞会拒绝规划。

### 腕部相机标定和定位

选择同一台 Dabai DC1 的两张 `ext_camera` 卡，分别接入 RGB 和 Depth。在 `grasp_anything` 中选择相机所在的手臂。切换手臂时也要切换两条输入。该流程只读取反馈，不发送控制命令。

1. 固定 10×7 格棋盘，测量实际格长。每个姿态停稳后调用 `{"action":"wrist_sample"}`，将返回的 `sample` 对象单独写入 JSONL，每行一个。每行包含 54 个内角点、六个关节角（度）、时间及设备标识。至少采集 12 个不同的清晰姿态，覆盖两个以上转轴、不同高度和视野位置。整个过程保持棋盘和底座固定。
2. 在仓库根目录或驱动镜像的 /work 中执行下方命令。示例格长为 20 mm。程序每四组留出一组，其余数据用于估计彩色内参、求解 link6 到相机的手眼关系并联合优化。输出矩阵 `link6_from_camera` 将彩色光学系的毫米坐标变换到 link6。求解器检查不同轴的旋转激励、重投影 RMS（≤1 px）、固定棋盘中心最大偏差（≤10 mm）和朝向最大偏差（≤3°）。这些检查衡量一致性，不能替代工位绝对精度验证。
3. 检查留出误差后，将通过检查的文件放入驱动的持久化 `data_dir`，文件名为 `wrist_right.json` 或 `wrist_left.json`。标定绑定臂、CAN 和序列号，移动相机安装座或更换镜头后应重新标定。标定文件和样本留在工位。
4. 调用 `{"action":"info"}` 查看 `frames_ready`。调用 `{"action":"wrist_pose"}` 获取当前 `base_from_camera`，或使用 `{"action":"wrist_pose","pixel":"[320,240]"}` 在原始 640×480 RGB 图像中定位指定点。返回 `depth_mm` 和 `base_xyz_mm`。未标定、错臂、反馈过期、手臂移动、中心深度无效或邻域突变时拒绝输出。
5. 腕部定位不依赖桌高和夹爪配置。完整 `observe` 和 `preview` 仍要求实测 TCP、开度范围、桌高及完整有效的工作区深度。不要为通过检测而把无效深度补成桌面。

```shell
python -m agilex.piper.grasp_anything.handeye samples.jsonl --square-mm 20 --output wrist_right.json
```

画布仍发布原始两路图像。卡内从 DC1 读取出厂内参和深度到彩色的外参，用未填边的 640×400 深度投影到去畸变的彩色图，重叠时取最近的有效深度。读取时差是主机接收时间差，无法证明硬件曝光同步。仅支持停稳后定位。每次使用新帧前后的关节反馈检查静止状态，计算 `base_from_link6(q) @ link6_from_camera`。此矩阵与固定相机配置相互独立。

### 观测与预览

1. 确认两路相机的序列号、标定和工作区相符。相机绑定失败时先排查上游卡是否已启动、设备是否被占用、配置文件是否随镜像更新。
2. 填入实测标定版本 `calibration_id`、彩色光学系到基座的 `base_from_camera`、桌面高度 `table_z_mm`、指垫中心 `tcp_mm` 和实测开度范围 `opening_mm`。当前仅支持与模型 TCP [0, 0, 125.8] mm 各轴差不超过 0.1 mm 的工具。请勿用仿真值代替测量。可设置校正后的工作区 `crop_xywh` 和固定障碍 `obstacles_mm`。
3. 确认共享监控已有静止空爪的关节和夹爪反馈。卡片只调用 `read_monitor_snapshot()`，不连接 CAN，反馈超过 0.5 秒、相机帧接收超过 0.6 秒、控制忙或设备报错均拒绝。取实测、部署及模型开度的交集，轨迹还须满足运行时关节限位。
4. 调用 `observe` 获取编号图 `image_jpeg_base64`、区域列表、原始工作区尺寸 `shape_hw` 和一次性 `observation_id`。15 秒内提交 `preview`。选择编号、工作区像素点或区域框之一。外部检测框需转换到校正、裁剪后的工作区，附与该帧匹配的十进制字符串 `image_stamp_ns`（RGB 发布戳）。当前支持调用方传入同帧检测框，未自动订阅 VOP。预览图已缩放，像素参数按 `shape_hw` 换算。
5. `clear` 或新一次观测会丢弃旧快照。预览前后复查相机会话、实例代次、标定、起始反馈和深度。任一关节变化超过 0.005 rad、开度变化超过 0.5 mm 或任一像素深度变化超过 4 mm 均拒绝。保留严格的完整深度要求，工作区内任意深度孔洞、噪声或遮挡可能导致拒绝。阈值仅经过模拟数据测试。

以下请求分别调用同一张卡。用实际返回的 ID 和目标编号替换示例值。

```json
{"action":"observe"}
```
```json
{"action":"preview","observation_id":"<id>","target_id":1}
```

输入未通过时返回 `REJECTED` 和原因。规划结果含 `view.overlay` 与 `view.points`。将本卡可信的 `PREVIEW` 或 `NO_FEASIBLE_PATH` 结果对象按原样保存为 JSON，即可离线回放，无需连接硬件。

```shell
python -m agilex.piper.grasp_anything --plan result.json --output ../replay
python -m pytest -q tests/test_piper_grasp_card.py tests/test_piper_grasp_anything.py
```

在 Linux 上运行完整注册和相机测试。合成回归以同帧数据比较卡片与离线规划，无法验证真实相机配准、USB 带宽、夹持或实体净空。

## 运行

在仓库根目录使用 Python 3.10–3.12 和独立虚拟环境。依赖版本与 [PiPER requirements](../requirements.txt) 一致。环境准备好后可断网运行。

```shell
python -m pip install numpy==1.26.4 opencv-python-headless==4.11.0.86 pytest
python -m agilex.piper.grasp_anything --output ../preview
python -m pytest -q tests/test_piper_grasp_anything.py
```

用浏览器打开 `../preview/index.html`。页面内嵌图像、点云、机械臂网格和完整路径，复制单个 HTML 文件即可回放。默认停在夹爪闭合时，点击「回放」从起点开始。拖动画面旋转，滚轮缩放，拖动时间轴检查各阶段。「抓取特写」和「目标点云」可对照指垫与观测表面。「定位最小采样间隙」定位到该时刻的 TCP，右侧显示对应碰撞对。

蓝线为到达预抓位的路径，绿线为接近，紫色标出闭合方向，橙线为带物提起。可保存当前三维视图 PNG 或下载计划 JSON。拒绝规划时只能查看诊断，画面显示一个受阻姿态或初始姿态。

单独运行一个合成场景，或用保存的输入重新规划时，可调整提起高度（1–200 mm，默认 72 mm）。

```shell
python -m agilex.piper.grasp_anything --case cup_detour --lift-mm 60 --output ../detour
python -m agilex.piper.grasp_anything --input ../preview/cup/scene.npz --output ../replay
```

## 复核自适应行为

以下结果对应内置合成工位、默认起点和提起高度。规划器只接收帧数据，样例名称、几何类别和真值尺寸均不作为选抓输入。

| 场景 | 应观察到的行为 |
| --- | --- |
| `cup` → `cup_detour` | 对直径 54 mm 的直立杯斜侧抓取。加入侧挡块后，原方案的掌壳会碰挡块，接近方位从 0° 改为 −39°。10 个候选中全程通过数由 6 降至 2 |
| `ball` → `ball_moved` | 对直径 48 mm 的球俯抓。球心移动约 (27, 115, 0) mm，夹持中心跟随移动 |
| `ball_detour` | 球心不动，单侧挡块阻挡原来的左指垫。保持俯抓，闭合轴转动 90° |
| `box` → `box_rotated` | 沿 94 × 38 mm 长方体的短边夹取。物体旋转 43° 后闭合轴跟随转动 |
| `cup_overhead` | 空爪可接近，提起时杯身包围盒会碰到悬空挡板，拒绝整条路径 |
| `cup_blocked` | 挡墙封住所有采样方向，逐个列出冲突 |
| `too_wide` | 短边约 78 mm，预张开超过 70 mm，返回 `WIDTH_EXCEEDED`，不截断宽度 |

## 输入与输出

每个场景保存原始输入 `scene.npz`、彩色图接触点投影 `overlay.png` 和 `plan.json`。外部输入使用不含 Python 对象的 NumPy NPZ 文件。导入后输出目录名为 `custom`。只支持单个完整目标、俯视或近俯视的固定针孔相机和以水平桌面为主的静态场景。

| 数组名 | 形状与约定 |
| --- | --- |
| `rgb` | H × W × 3，uint8，RGB 顺序，用于叠加显示 |
| `depth_mm` | H × W，uint16，沿相机光轴的毫米深度，已对齐到彩色像素。不接受零深度 |
| `mask` | H × W，布尔值或 0/1。由调用方选定，单一连通域，至少 40 像素，不能贴图像边界 |
| `K` | 3 × 3，已去畸变、无倾斜的相机内参，焦距与主点单位为像素 |
| `base_from_camera` | 4 × 4 刚体变换，左乘相机系齐次列向量得到基座坐标，平移单位 mm |
| `obstacles_mm` | 可选，N × 6，基座系内已知的轴对齐障碍盒，每行为最小 XYZ 和最大 XYZ。用于补充悬空夹具等未进入图像的结构 |

桌面相对基座高度须在 ±100 mm 内，至少 60% 的非目标点位于桌面高度的 2 mm 范围内。桌面以上 2 mm 的非目标连通区域从桌面向上包围，水平和顶部各外扩 2 mm。样例侧挡块来自深度图，悬空挡板来自工位布局。使用自定义数据前需自行确认配准、手眼变换、掩码和遮挡情况，单帧无法证明视野外的空间为空。

- `scene` 保存拟合中心、尺寸、长边方位角、桌面高度和障碍盒。坐标系为 `base_link`，位置与开度用 mm，角度用 rad，姿态四元数顺序为 xyzw。
- `candidates` 逐项记录接触点、预抓位、接近向量、闭合轴和开度。`ik_path_found` 表示是否得到完整关节解，宽度超限时为 `null`。`feasible` 还要求全程通过碰撞检查。未通过时保留原因、阶段和可用的碰撞对与姿态。
- `ranked` 是可行候选按评分降序排列的下标。`selected` 是选中下标。JSON 从 0 计数，界面从 1 编号。`closest` 记录采样的最小分离量及碰撞对，选中候选另含回放时间。该值是简化形体的采样结果，不能视为实物净空。
- `PREVIEW` 的 `path` 包含时间、阶段、六轴角、开度、TCP 位置与姿态。回放在线性插值关节角和开度后重算正运动学。`NO_FEASIBLE_PATH` 仅表示本轮候选均被淘汰，`selected` 为空，`path` 为空数组。输入不合格时命令行报错退出。

## 模型与边界

[场景拟合](scene.py) 用杯沿、球面残差或矩形顶面估计形状。[抓取候选](candidates.py) 分开采样工具 +Z 接近方向与 Y 闭合轴。直立无把杯的抓点在杯高 58% 处，球和长方体取几何中心。指垫每侧预留 5 mm，预抓点距离接触点 65 mm。

[运动学](kinematics.py) 沿用 PiPER 画 8 项目的 URDF 运动链与几何雅可比逆解，加入完整姿态约束和阻尼迭代。默认关节起点为 (28, 55, −65, 18, 50, −12)°，虚拟 TCP 位于 link6 的 +Z 方向 125.8 mm 处。[规划器](planner.py) 依次计算预张开、到达预抓位、接近、闭合和提起，检查接近与提起段的关节跳变和腕部奇异。只在全程可行的候选中比较采样间隙、关节限位余量和关节行程。

[碰撞检查](collision.py) 从画 8 仿真的连杆胶囊扩展到掌壳、活动手指、指垫和持物模型。用关节变化的位移上界自适应细分插值区间。模型间隙要求大于 1 mm，无法确认的区间也淘汰。闭合和提起时允许指垫接触目标，提起时目标随末端刚性移动，允许离桌初始支撑及 0.25 mm 数值误差。杯身以外接盒近似，可能保守拒绝。时间轴仅用于展示。

参考了 [Franka FR3 的场景与夹爪检查](../../../franka/fr3/pick_place) 和 [RealMan 的输入与配准](../../../realman/rm75_6f_v/pick_place)。运行时不导入其他驱动。[显示网格](arm_display.json) 复用画 8 仿真简化的 PiPER 网格，仅用于显示。模型来源及许可见 [piper_ros 记录](../resource/SOURCE.md) 和 [MIT 许可](../resource/LICENSE.piper_ros)，许可也随 HTML 一起导出。

本阶段没有标定真实 TCP、实测开度或工位，未验证带把杯、透明材质、严重遮挡和多目标分割。模型假设闭合后无滑移，未模拟材料、摩擦、夹持力、动力学或实际抓稳。不得将回放数据直接下发至机器人。
