# vision_pick_and_drop（Panther）

Panther Driver 的 ACTUATOR 卡片，接口与 RealMan RM75 的同名卡片一致
（`realman/rm75_6f_v/pick_place/README.md`）：`observe` 拍一张可用于抓放的 RGB-D 照片，
`grab_to` 按照片中的目标点搬运，`grab_by` 按照片方向移动指定毫米，`cancel` 中止。
另有 RM75 没有的 `pick`（只抓，夹着不放）和 `place`（只放），用于把物体带到另一张桌子，见“带到别处”。
相机是头部 Orbbec Gemini 2，执行臂默认是右臂和右夹爪（`config.yaml` 的 `side`）。
默认 `grasp_mode=side`：手指水平朝前，从物体靠机器人一侧在半高处平推进去夹取；平着伸手腕会碰到别的东西时换个方向，
再不行就让手指斜向下（10°、20°、35°），把手腕抬高；
`grasp_mode=top` 从正上方竖直抓取。启动、配置和页面刷新不会触发运动。

为什么默认侧抓：Panther 肩膀只比 74 cm 的桌面高约 37 cm（升降 0.62 m 时），手要竖直朝下，
手腕得弯到限位附近，按随包 URDF 的限位只有离桌面约 5 cm 的一小片能到；手指水平朝前时，
桌面前方 x 0.5～0.7 m、y −0.1～−0.3 m 的大部分位置都能到（离线 IK 扫描）。

## 画布数据流

```text
camera_depth ─────────────────→ vision_pick_and_drop 输入 1：深度图像
camera_color ─┬───────────────→ vision_pick_and_drop 输入 2：RGB 图像
              └→ VOP ─────────→ vision_pick_and_drop 输入 3：物品列表
大模型 ── MCP / ACP ───────────↔ vision_pick_and_drop
```

RGB 和深度必须是本 Driver 的 `camera_color`、`camera_depth` 输出：两者已由 Driver 配准、
去畸变到同一个 640×480 针孔相机，内参取自 Driver 自己的 `camera_info` 声明，
相机位姿按拍摄时刻的 TF 计算（与 `camera/body_mount` 同一规则）。连接其他相机会被拒绝。
VOP 须订阅同一 RGB，物品列表主题为 `<RGB 主题>/objects`。卡片按 `/rgb`、`/depth`、`/objects`
识别三路输入，不依赖连线顺序。

画布数据在 Agent Core 的 DDS 域（42，Fast DDS），Panther 进程在机器人域 0（CycloneDDS）。
与 `base_servo` 相同，卡片启动一个子进程在域 42 订阅三路输入，经有界队列转给主进程。
停止卡片只结束这个子进程，不会停用相机或影响其他订阅者。

## 执行契约

与 RM75 相同：

- `observe`、`grab_to`、`grab_by`、`pick`、`place` 每次都必须显式传 `confirm_motion: true`，否则返回
  `CONFIRMATION_REQUIRED`，不占用机械臂。
- 通过检查后立即返回 `state: "running"` 和 `action_id`，后台执行，结束时通过
  `${AGENT_CORE_URL}/api/acp/complete` 上报 `completed`、`error` 或 `cancelled`。
  上报使用 Panther Driver 现有的完成通知（与 `arm_control`、`head` 相同）。
- 输入 Schema 声明 `x-completion.actions` 为五个运动动作、`x-is-dangerous: true`、
  `x-resource: ["arm_r", "hand_r"]`（左臂时为 `arm_l`、`hand_l`），中断钩子调用 `cancel`。
- 每张照片只供一次 `grab_to`、`grab_by`、`pick` 或 `place`，首次下发设备命令即消费；在规划阶段被拒绝时保留照片，
  可以修正参数后重试。无照片时返回 `OBSERVATION_REQUIRED`。

## 与 RM75 的差异

| 项目 | RM75 | Panther |
| --- | --- | --- |
| 相机 | 腕上 RealSense，SDK 读标定并 `align(color)` | 头部 Orbbec，Driver 已配准，读 Driver 自己的内参 |
| 坐标 | 固定安装映射 + X/Y 补偿 | 拍摄时刻 TF：`body_link ← 相机光学系`，无需补偿 |
| 运动 | 控制器笛卡尔 `rm_movel` | 实机 URDF 上的数值 IK + `FollowJointTrajectory` 多点轨迹 |
| 抓法 | 从正上方 | 默认侧抓（手指水平、物体半高处）；可选从正上方 |
| 下降深度 | 配置的固定距离 | 由深度测出物体高度：侧抓在半高，top 指尖到顶面下 `grasp_depth_mm`，离桌面至少 10 mm |
| 夹爪 | 力度寄存器 | 无力控：按测得宽度张开，合到“宽度 − `squeeze_mm`”，没碰到就小步继续合 |
| 夹到判断 | 不判断（`grasp_checked=false`） | 按手指停住的位置和受力判断 |
| 观察位 | 每次移到配置关节角 | 可选；为空时不动手臂 |
| 分开抓和放 | 无 | `pick`、`place` |

代码来源：`geometry.py` 的请求坐标函数和 `inputs.py` 的静止窗口快照逻辑抄自 RM75（FR3 另有一份），
已经出现差异（`pixel` 单独拆出、深度用严格的 `decode_depth` 解码、`resolve_topics` 接受 Driver 自己发布的话题）。
把与机型无关的部分移到 `common/` 需要同时改 RM75 和 FR3，留给单独的 PR。

## observe

0. 先读升降高度和底盘里程计，任一项没有新鲜读数就返回 `BODY_STATE_UNAVAILABLE`，不动手臂、不拍照；
   拍完保存前再查一次。没有这两项基准，就无法发现拍照后机身被移动过。
1. 配置了 `observation_joints_deg` 时，先占用手臂并移到观察姿态；为空时不动手臂，
   使用者须保证手臂不挡住桌面。
2. 等三路输入就绪。头部、手臂各关节变化不超过 0.2°、升降不超过 1 mm 视为静止，
   否则重新开始静止窗口。静止窗口、VOP 首个在途结果丢弃、RGB-D 0.2 s 内配对的规则与 RM75 相同；
   和 RM75 一样按 DDS 发布时间戳（本机墙钟，和 VOP 结果的时间同一个钟）判断新鲜度、配对 RGB-D 和 VOP；
   图像头里的时间是机器人 ROS 时间线（`ros_domain_0`，与墙钟的对应关系未核实），只用来在 TF 里查拍摄时刻的相机位姿，
   不与墙钟比较。
3. 把静止后最近 20～25 帧深度合成一张：每个像素取至少 20% 的帧看到过的最近表面。
   透明瓶子的深度会连续几帧消失、露出后面的桌子，偶尔还有悬在瓶前的反光，只用一帧或取中值都会丢瓶身。
4. 保存一份 RGB、合成后的深度、物品列表、内参、拍摄时刻相机位姿、升降高度和底盘里程计位姿，
   只存在内存里。

第 2～3 步最多等 `observe_timeout_s`（默认 20 s）。超时返回 `OBSERVATION_TIMEOUT`，结果里的
`diagnostics` 说明卡在哪一步：

- `window_restarts`：静止窗口被打断的次数，分 `robot_moved`（关节/升降变化超限）、
  `inputs_not_fresh`、`scene_changed`（画面里有东西在动）；
- `largest_motion`：每个头部/手臂关节和升降在两次检查之间的最大变化（°/mm），
  用来判断是真在动还是反馈本身抖动超过 0.2° / 1 mm；
- `rgb_frames_checked`、`vop_results_after_settle`：静止后检查过的 RGB 帧数和收到的 VOP 结果数；
- `vop_results_unpaired`：VOP 结果没配上 RGB-D 的原因（0.2 s 内没有 RGB、没有深度、静止后的深度还不到 20 帧、结果已超过 1 s）；
- 输入一直没就绪时是 `inputs_missing`。

结果包含 `observation_id`、`captured_at`、`width/height`、`objects`、`count`、`objects_timestamp`、
`synchronization` 和 `camera_pose_source`。`camera_pose_source` 为 `configured_cad_estimate` 时，
相机安装偏移用的是 `config.yaml` 里的值，见下文“换机器人”。

## 位置坐标

与 RM75 相同：四个位置参数都使用最近一次观察照片的中心归一化坐标 `[-1, 1]`，照片中心 `(0, 0)`，
X 向右、Y 向下为正，可以直接填 VOP 的 `position`。

`grab_by` 的 `delta_x`、`delta_y` 是桌面上的毫米位移，方向取照片的右方和下方在桌面上的投影：
头部相机朝前下方看时，**`delta_y` 为正表示向机器人靠近，为负表示远离机器人**；
`delta_x` 为正表示向照片右方。

`rotation_deg` 可选，表示放置时夹爪绕竖直轴相对抓取时转过的角度，俯视正值顺时针。

## 规划（动作前全部算好）

搬运在发出第一条设备命令之前完成全部计算，任何一项不满足都返回 `code: "REJECTED"`，不运动：

1. 拍照后底盘移动超过 10 mm 或 1°、升降移动超过 3 mm（目标是相对机身测得的）；
   现在读不到升降或里程计，或照片里没有这两项基准，也一律拒绝。
2. 在保存的深度中拟合桌面（RANSAC，法向与竖直夹角不超过 10°）。
3. 从抓取点向外找连通的、高出桌面的区域作为物体，求俯视轮廓最窄方向，得到宽度、长度和高度。
   物体须与周围物体分开（区域不能伸到 75 mm 选择半径的边界），夹持宽度在 3 mm 到“全开宽度 − 10 mm”之间。
   - top：最窄方向作为闭合方向，物体须高出桌面至少 15 mm。
   - side：接近方向从肩膀指向物体，再左右各转 20°、40°，以及顺着物体长边（偏离肩膀方向不超过 40° 时）。
     闭合方向水平、垂直于接近方向，夹持宽度和沿手指方向的深度都按该方向量轮廓；夹持最窄的方向先试。
     手指竖起来的那一边（`finger_width_mm`）下缘离桌面至少 8 mm、上缘低于物体顶面 5 mm，
     所以物体至少要高 `finger_width_mm`/2 + 13 mm（27 mm 宽的手指约 27 mm）。指尖伸过物体中心最多 30 mm、不超过远侧面前 5 mm，
     且物体近侧面离手指根部（`finger_length_mm`）至少 5 mm；放不进手指的方向跳过。
4. 放置点：`grab_to` 取目标像素射线与桌面的交点，`grab_by` 由抓取中心加位移。放置区域必须在照片内、
   可见，且除被搬运物体本身外没有高出桌面 15 mm 的东西。
   `grab_to` 的目标像素若落在高出桌面 15 mm 以上的物体上（如纸盒顶面），就按该处高度放在它上面：物体底面范围内
   至少 95% 要看得到且与该处高度相差不到 10 mm，周围 15 mm 内没有更高的东西，顶面高度不超过
   `approach_height_mm` − 20 mm；不满足就拒绝。照片看不出承托物稳不稳、能不能承重，由调用方判断。
5. 手指路径（区域里除被搬运物体外有至少 10 个可见深度点挡路，就换下一个方向；所有方向都被挡时返回
   “The open fingers would hit something … mm high …”）。手指斜向下时，手指下缘按同样的坡度往后升高。被高物体挡住、相机看不到的地方无法检查。
   - top：检查两根手指经过的竖直区域（沿闭合方向从开口到开口外加手指厚度，横向为手指宽度，各放宽 4 mm）。
     抓取时是张开下降的路径，放置时是从夹紧张开到全开的范围；高过指尖即挡路（beside the object / at the placement）。
   - side：检查手掌扫过的水平通道：沿接近方向从指尖往回到“退让距离 + 手指长 + 30 mm 手掌”，
     宽度为张开宽度加两侧手指厚度，各放宽 4 mm；高过手指下缘即挡路（in front of the object / at the placement）。
     指尖不越过物体远侧面，所以物体背后看不见的地方不会进入。
6. 手腕和小臂：从肘到手指根部按圆柱算（见“阈值依据”），全程每个路点都和照片里看到的桌面、物体比对，
   任何地方不足 10 mm 就换下一个方向，都不行时返回 “The wrist or forearm would hit something … mm high”
   或 “… would hit the table”。横移时夹着的物体、关节空间运动时张开的手指也一起算。
   照片里机器人自己的手臂按拍照时的关节角去掉；被别的东西挡住、相机看不到的地方无法检查。
   俯角按 0°、10°、20°、35° 依次试，前一个俯角有能用的方向就不再往下试。
7. 在实机 `/robot_description` 上，从 `body_link` 到夹爪连接件逐段求逆解，直线段每 1～2 cm 一个路点，
   相邻路点关节跳变超过 0.2 rad 视为需要翻转构型，拒绝。
   - top：预备姿态 → 抓取点上方（关节空间）→ 竖直下降 → 抬起 → 在接近高度直线水平移动 → 竖直下降 → 抬起
     → 回预备姿态。闭合方向有两个对称解；接近圆形的物体再多试几个方向。
   - side：预备姿态 → 物体前方退让点上方（关节空间）→ 竖直下降到抓取高度 → 水平推进 → 抬起 → 水平移动
     → 竖直下降 → 水平退出 → 抬起 → 回预备姿态。退让距离是“指尖伸入量 + 物体半深 + 30 mm”；
     夹爪上下翻转 180° 夹法相同，两种都算；宽度相同的方向（圆形物体各方向都一样）里取总时间最短的，
     手腕不会无故翻半圈。
   路线计算在单独的进程里做（`planning.py`）：在驱动进程里会和相机、桥接线程抢 Python 解释器锁，
   0.13 s 的计算要拖 10 s 以上。
   两段关节空间运动（预备姿态 ↔ 抓放点上方）按 20 份采样，指尖离桌面不足 30 mm 就拒绝。
8. 每个路点都按 Driver 的限位（随包 URDF 与实机 URDF 的交集）检查，速度不超过
   `arm_control.max_speed_deg_s` 和本卡片的 `joint_speed_deg_s`。

## 搬运流程

1. 移到预备姿态 `ready_joints_deg`。**厂商休息姿态下手太低，张开夹爪会顶到底座**，
   所以必须先抬臂再开合。
2. 张开到“物体宽度 + `open_margin_mm`”（不超过全开）。
3. top：移到抓取点上方 `approach_height_mm`，竖直下降。
   side：移到物体前方退让点上方 `approach_height_mm`，竖直下降到物体半高，再水平推进到指尖刚过物体中心。
4. 夹到“物体宽度 − `squeeze_mm`”对应的位置，等手指停稳，判断是否夹到；没碰到就每次再合 2 mm，
   碰到即停，最多再合 20 mm（`abort_on_missed_grasp=false` 时不小步合拢）。
5. 竖直抬起，水平移到放置点上方（可按 `rotation_deg` 转动夹爪），竖直下降到物体底面离桌面
   `place_release_height_mm`，张开；top 竖直抬起，side 先沿原方向水平退出再抬起。
6. 回预备姿态，合上空夹爪。卡片不负责回到厂商休息姿态（它在 URDF 限位之外）。

整个动作只切换一次控制器（`dual_arm_forward` → 该侧 `joint_trajectory`），结束后恢复。
动作期间 `arm_control` 不能移动同一手臂；`arm_control` 的 `stop` 和中断也会停止本卡片的轨迹。
手臂被本卡片占用期间，驱动同时锁住机身（轨迹是相对 `body_link` 算的）：
`base_drive`、`base_servo`、导航和 `lifting` 的运动命令都被拒绝，停止命令照常可用；占用时底盘或升降
正在被别的卡片使用，则本卡片不开始。若机身仍被驱动以外的来源移动（底盘超过 10 mm 或 1°、升降超过 3 mm），
或里程计、升降读数不再新鲜，驱动取消当前轨迹、不再发后续段，结果 `code` 为 `BODY_MOVED_DURING_ARM_MOTION`。

## 带到别处：pick 和 place

`pick` 做搬运的前半段，`place` 做后半段，规划、避障、夹到判断和上面相同。卡片只管抓和放：
两步之间移动底盘用导航或底盘卡片，先后顺序由调用方（skill）安排。

- `pick`：抓起 → 预备姿态 → 携带姿态 `carry_joints_deg`（为空时就停在预备姿态），再确认一次仍夹着才算完成。
  仅支持 `grasp_mode=side`。全程物体相对原来的倾斜不超过 40°，在桌面上方时最低处离桌面至少 10 mm，
  做不到就换抓取方向，都不行就在运动前拒绝。没判断到夹住一律报 `GRASP_NOT_DETECTED`，不受 `abort_on_missed_grasp` 影响。
- 完成后交还手臂控制器，底盘、升降可以动；夹爪保持最后的命令位置继续夹着。
- `place`：必须在新位置重新 `observe`。目标点规则同 `grab_to`，但按 `pick` 时记下的“物体在手里的位置”计算，
  所以底盘、升降变了，物体仍竖直、底面中心落在目标点上；手的俯角保持抓取时的角度。放下后水平退出、抬起、回预备姿态、合爪。
  预备姿态下物体要越过的是新桌面，桌面比原来高很多时会被拒绝，可先用 `lifting` 调升降再 `observe`。
- 拿着物体时：`observe` 不动手臂（忽略 `observation_joints_deg`）；`grab_to`、`grab_by`、`pick` 返回 `HOLDING_OBJECT`。
  手指已松开（人工或夹爪卡片张开过）时自动清除记录，可以重新抓。
- `place` 动手臂之前读夹爪反馈：手指比夹住时张得更开、或既没被挡住也没有反力，就返回 `OBJECT_LOST`，手臂不动；
  读不到反馈则返回 `REJECTED`，仍按拿着处理。`pick` 收回途中掉落同样返回 `OBJECT_LOST`。
- `pick` 夹住之后被取消或出错，仍记着手里的物体，`info` 的 `holding` 可查（尺寸、抓取时间、`still_held`）。

限制：

- 记录只在内存里，**驱动重启就没了**，之后再 `pick` 会先张爪，物体会掉。重启前先放下或取走。
- 移动途中没有持续监测，掉落要到 `info` 或 `place` 时才发现。
- 拿着期间不要用其他卡片动这只手臂。规划不检查手臂与机器人自身的碰撞，换携带姿态后先空手低速走一遍。
- `carry_joints_deg` 还没有实测值；预备姿态下手伸在底盘前方，过门、转弯和贴近人时要留出这段距离。

## 夹爪

OmniPicker 的命令只有 0（开）～1（合）的位置，没有速度和力；`close` 会以厂商固定的力一直夹紧，
2026-12-04 测试时 6 cm 的矿泉水瓶被夹扁。本卡片因此按宽度下发位置。位置与开口宽度的关系
（右夹爪 2026-12-04 实测，全开 97 mm，空夹合到底停在 0.927）：

```text
width_mm = 44.5 + 53.8 × cos(0.22 + 2.51 × position)
```

曲线穿过 0→97 mm、0.316→73 mm（7.3 cm 硬物）、0.67→27 mm（2.7 cm 硬物）、0.927→0 mm 四个点，
空夹 `set 0.5`（约 50 mm）目测一致。换夹爪后在 `config.yaml` 的 `gripper_curve` 里重新标定。

夹到判断，满足一条即为夹到，结果写在 `grasp.method`：

- `finger_stop_position`：手指被物体挡住，停住位置比命令至少开 0.012（约 1.5 mm）；
- `finger_effort`：软物体会让手指走到命令位置，但有反力，停稳后受力 ≥ 0.12。命令位置大于 0.90 时
  手指自己快碰到一起，受力不作数。

深度测出的透明瓶子偏宽（照片测得 55～68 mm，手指约到 52 mm 才压到瓶腰），所以第一次合拢没碰到时要小步继续合。
一直没夹到且 `abort_on_missed_grasp=true` 时，原地张开、抬起、回预备姿态、合爪，返回
`code: "GRASP_NOT_DETECTED"`。比矿泉水瓶更软的物体可能一直压到上限仍判为没夹到，可以关闭该配置。

读不到夹爪反馈（话题过期、没有数据或数值无效，3 秒内凑不出稳定读数）时无法判断是否夹到，
不论 `abort_on_missed_grasp` 怎么配都不搬运，返回 `code: "GRIPPER_FEEDBACK_UNAVAILABLE"`：
- 预备姿态张爪后就读不到：停在预备姿态，没碰过物体。
- 合爪后读不到：在抓取点原地张爪把物体留在原处，抬起回预备姿态，不合爪。因为张爪也无法确认，
  `holding_object_possible` 保持 true、`recovery_required=true`，需人工确认夹爪是空的。

夹爪反馈的位置和受力在零附近时会出现 `-32.76x`，像是小的负值被厂商节点错误解码，尚未与厂商确认。
本卡片把 `[-0.1, 1.1]` 以外的位置当作无效样本忽略，负的受力按 0 算。

## 结果

成功时 `result` 包含 `pick_pixel`、`place_pixel`（`grab_to`）、`pick_body_mm`、`place_body_mm`、
`object_width_mm/length_mm/height_mm`、`gripper_open_width_mm`、`gripper_close_width_mm`、
`grasp`（命令位置、停住位置、受力 `effort`、`detected`、`method`）、`grasp_checked`、`transfer_completed`、`return_completed`、
`stage`、`last_completed_stage`、`holding_object_possible`、`release_completed`、`recovery_required`、
`observation` 和 `observation_required`，含义与 RM75 相同。

`pick` 的结果没有放置和搬运相关的字段，多 `pick_completed`；`place` 的结果有 `place_pixel`、`place_body_mm`、
`place_surface_height_mm`（承托面比桌面高多少）、`place_completed`。两者都有 `holding`：动作结束后卡片是否认为手里还有物体。
`pick` 成功时 `holding=true`、`recovery_required=false`：拿着物体是预期结果，不需要人工处理。

`recovery_required=true` 表示夹爪里可能还有物体（已闭合、尚未在放置点张开），
须人工确认并安全处理后再开始新任务，不要直接重新观察或从头重试。

动过手臂的动作（`grab_to`、`grab_by`、配了观察姿态的 `observe`）结束时都会把手臂切回原来的控制器，
结果里的 `controllers_restored` 表示是否切回成功。切回失败时动作一律按 `error` 结束，`ok=false`，
`restore_error` 写明原因，照片作废（需要重新 `observe`）；原本成功的动作返回
`CONTROLLER_RESTORE_FAILED`，原本已失败或已取消的动作保留原来的 `code`、`recovery_required`。
同时驱动锁住双臂：之后本卡和 `arm_control` 的任何手臂动作都返回 `ARM_CONTROLLER_FAULT`，
直到人工检查后执行 `arm_control recover`，由驱动把控制器切回并重新读取状态核实无误才解锁。
`arm_control` 自己的动作切回失败也会同样锁住。

## 配置

| 配置 | 默认值 | 含义 |
| --- | --- | --- |
| `joint_speed_deg_s` | 5 | 最快关节速度，1～30 °/s，且不超过 `arm_control.max_speed_deg_s` |
| `linear_speed_mm_s` | 15 | 直线升降和水平搬运速度，5～100 mm/s |
| `ready_joints_deg` | `config.yaml` 的值 | 预备姿态 8 个关节角（°）。为空时拒绝搬运（`CONFIG_REQUIRED`） |
| `observation_joints_deg` | 空 | 观察姿态；为空时 `observe` 不动手臂 |
| `carry_joints_deg` | 空 | 携带姿态；为空时 `pick` 抓住后停在预备姿态 |
| `grasp_mode` | side | 抓法：`side` 手指水平侧抓，`top` 从正上方竖直抓 |
| `approach_height_mm` | 100 | 抓取/放置点上方的接近和抬起高度 |
| `grasp_depth_mm` | 25 | 仅 top：指尖在物体顶面以下的深度 |
| `squeeze_mm` | 5 | 第一次夹紧命令比物体窄的毫米数，3～15；再小就夹不住，也判断不出是否夹到 |
| `open_margin_mm` | 35 | 下降前张开比物体宽的毫米数 |
| `place_release_height_mm` | 3 | 放置时物体底面离桌面的高度 |
| `abort_on_missed_grasp` | true | 没夹到时返回而不继续搬运 |
| `observe_timeout_s` | 20 | `observe` 等静止 RGB-D 和 VOP 结果的最长时间，5～60 s |
| `observe_after_transfer` | false | `grab_to`、`grab_by` 之后是否再拍一张照片（同 RM75） |

`config.yaml` 的 `vision_pick_and_drop` 段保存硬件相关的值：`side`、`base_link`、`tip_link`、
`tool_offset_m`（夹爪连接件到两指尖中点）、`joint_zero_deg`（各关节读数到 URDF 角度的零位差）、`arm_mount_xyz_m` / `arm_mount_rpy_deg`（手臂实际安装位置相对 URDF 的偏差）、`gripper_curve`、`finger_thickness_mm` / `finger_width_mm`
（手指沿闭合方向的厚度和横向宽度：12-17 实测厚 10 mm、宽 27 mm）、`finger_length_mm`
（指尖到夹爪掌心，12-24 由深度图量得 98 mm，决定侧抓能伸多深、多深的物体放得进手指）、
以及 `grasp_mode` 和三个姿态的默认值。

## 画布里保存的配置

Agent Core 会在 Driver 重启后把画布上保存的配置写回卡片，盖过 `config.yaml`。画布里如果存着旧的姿态
（例如 8 个 0），`observe` 会真的把手臂移过去。换镜像后先打开卡片配置核对：`ready_joints_deg` 是上面测得的值，
`observation_joints_deg` 不需要时留空。

## 换机器人

`config.yaml` 里的姿态、偏移和零位是 2026-12-23 在一台 Panther 的右臂上测的。换一台机器人、换夹爪或拆装过相机后要重测：

1. **预备姿态**：用 `arm_control` 低速找一个夹爪可以安全开合、手离开底座和桌沿、又不挡头部相机视线的姿态，
   填入 `ready_joints_deg`。8 个关节都必须在 URDF 限位内（厂商休息姿态的 `joint_ra0` 约 −64°，
   超出 −39.9° 的下限，不能作为目标）。
2. **相机、关节零位、手臂安装位置和工具点**：先用几张不同低头角度的桌面照片定 `camera.estimated_body_mount`
   （含 `head_chain` 的零位），以拟合出的桌面水平为准。再让手沿实际搬运会走的范围（低处和抬高、左右都要有）停十几个位置，
   各记一张配准深度图和关节读数，把手的点云互相配准，拟合 `joint_zero_deg`、`arm_mount_*` 和 `tool_offset_m`。
   只在一小块地方拍照会拟合出只在那里准的值：12-23 那组在桌子右侧偏约 1 cm。
3. **手指尺寸和开口曲线**：`finger_*_mm`、`gripper_curve`。合爪前后物体不应左右移动，否则先查第 2 步的标定。
4. 首次搬运用默认低速，物体单独放在桌面上，旁边留人能随时停止。

没测准之前把 `enabled` 改为 `false`。

## 阈值依据

| 阈值 | 值 | 依据 |
| --- | --- | --- |
| 手指尺寸 | 厚 28（含外侧连杆）、宽 27、长 98 mm | 12-24 深度图实测；宽度为 12-17 实测 |
| 手腕、小臂外形 | 小臂半径 60、腕 48、手 44 mm，另留 10 mm | 12-24 手臂悬在桌面上方时的深度图：97%～99% 的点在这个半径内，余下是腕侧的线缆。同一天抓纸盒旁的瓶子时手腕离盒顶只有 5 mm，此前只检查手指和手掌 |
| 夹爪开口曲线 | `gripper_curve` | 12-04 右夹爪实测 4 个点；12-17 实测全开内侧约 100 mm，与曲线约 98 mm 相符 |
| `tool_offset_m`、`joint_zero_deg`、`arm_mount_*` | 见 `config.yaml` | 12-24 用桌面上方 18 个姿态的手部深度图和两次搬运里 64 帧掌面标志一起拟合，手的位置误差约 2 mm、最大 3 mm（12-23 那组值在同样姿态下平均 6 mm、最大 10 mm）。侧抓手指离桌 8 mm、物体顶面下 5 mm、关节运动中指尖离桌 30 mm、top 指尖离桌 10 mm 都以它为准，运行时不会再测指尖实际位置 |
| 圆形判断 `ROUND_MISFIT_RATIO` | 2.4 | 近侧轮廓像圆弧还是像方盒一角：11 段瓶子录像的比值 0.5～1.8，720 个模拟方盒 ≥ 3.1（加 3 mm 噪声时 9 个误判为圆） |
| 深度合成 | 20～25 帧，20% 分位 | 12-23 对同一瓶连续 80 帧：瓶身上半在约一半帧里消失，瓶前 5 cm 的反光约 7 帧出现。中值在约三分之一的窗口里丢瓶身，直接取最近会留下反光。仍不完整时规划阶段拒绝，重新 `observe` 即可 |
| 机身漂移 | 底盘 10 mm / 1°、升降 3 mm | 估计：1° 在手臂最远约 0.6 m 处约 10 mm，与底盘 10 mm 相当；升降 3 mm 小于侧抓 8 mm 的桌面间隙。拍照检查和轨迹中检查共用 `spatial_inputs.body_drift` 这一份值 |
| 关节跟踪误差中止 | 1.5° | 估计：满臂展时指尖约 15 mm；第一次低速搬运时按实际跟踪误差收紧 |
| 夹到判断：位置 | 指令与停住位置差 ≥ 0.012 | 按 12-04 曲线，中段约 1.5 mm 指尖行程：是稳定判据 0.003 的 4 倍，小于 `squeeze_mm` 下限 3 mm |
| 夹到判断：受力 | ≥ 0.12，命令位置 ≤ 0.90 | 12-23 右夹爪实测：空手在 0～0.90 停稳后都 ≤ 0.05，合到底 0.3～0.5；夹半瓶水的软瓶子在 0.484、0.498、0.513 处为 0.06、0.11、0.135 |
| 圆形物体前的反光 | 视线落在物体上才算反光，按看得到的最宽半径加 4 mm 判断 | 12-24 纸杯底半径 61 mm、杯口 72 mm，只按杯底算时杯口旁 14 个假点被当成障碍 |
| 手持物体后方的假点 | 离物体侧面 80 mm 内、视线擦过轮廓 10 mm 内不算障碍 | 12-24 夹着透明瓶子拍照：瓶后 34～50 mm 处有 41 个假点，视线最多偏出轮廓 8 mm，曾使 `place` 每个位置都被拒。代价：紧贴在手持物体后方的真东西也会被忽略 |
| 携带时倾斜、离桌 | ≤ 40°、≥ 10 mm | 估计，上限本身未实测。真机照片离线计算：从抓取点收到预备姿态，瓶子倾斜 7.4°；12-24 真机抓起后夹 60 s，手臂漂移 0.04°、未掉 |
| 途中松开 | 手指比夹住时多张开 0.03 | 估计，按开口曲线中段约 4 mm |
| 小步合拢 | 每步 2 mm，最多 20 mm | 透明瓶子测宽 55～68 mm，手指约 52 mm 才压到瓶腰 |

## 生命周期

`cancel` 中止当前动作：正在执行的轨迹被取消、控制器恢复、不自动松爪。`stop` 中止并停止输入子进程，最多等当前动作 15 s 收尾，超时返回 `stopping`。
重新观察、配置变化、输入重新绑定或输入来源变化都会使当前照片失效。

ACP 完成在带 `action_id` 的 MCP 回复写出之后才上报：返回的 `action_id` 带 `response_mark`，公共 MCP 处理器（`common/vendor_runtime.py`）写完回复后调用卡片的 `response_sent`。Agent Core 只从这条回复登记待完成动作，提前到达的完成会被丢弃；没收到回调（旧运行时）时最多等 2 s 后照常上报。
