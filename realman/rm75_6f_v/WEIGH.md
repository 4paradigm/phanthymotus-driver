# RM75 视觉称重

在 Motus 画布中使用 `weigh` 卡片的 `weigh` 动作执行抓取称重。

## 画布

- 同一台相机的深度图接输入 1，RGB 接输入 2，并将这路 RGB 同时接入 VOP。VOP 物品列表接输入 3。
- 称重卡和抓取卡各自管理视觉订阅，停用一张卡时另一张仍可接收数据。两张卡同时启用会分别解压深度帧，增加 Jetson 的 CPU 占用。只做称重时，仅需给称重卡连接这三路输入。
- 将 `remote_message` 接到 `decision_core`，从决策核心的绿色执行端连接到 `weigh` 卡片。本流程无需再调用独立的 `observe` 或 `grab_to`。
- 确认夹爪空载且本次运动获准，路径包括从当前姿态到观察位。无需提前到达观察位。决策模型不得自行代填确认或失败后自动重试。

| 动作 | 参数与结果 |
|---|---|
| `read` | 传 `action_id` 核对本次结果，成功时把 `summary` 原样传给 `task_done`。校准状态保留在无参 `read()` 的 `calibrated` 和 `last_measurement.calibrated` 中 |
| `prepare` | 可选。传 `confirm=true`，检查配置、视觉输入和六维力读数。成功返回 `state=ready`、`moved=false`，不运动、不保存零点 |
| `weigh` | `target` 填 VOP 标签或物品键。每次运动须显式传 `confirm_motion=true`。可传 `wait_s` 等待目标出现，取值 0 至 30 秒，默认 0 仅取一组新帧 |
| `reset` | `confirm=true` 清除历史。持物异常时还需现场人员确认已处理且空爪，显式传 `palm_empty=true`。驱动核验静止后才解锁，停止失败仍需现场维护。 |

四个公开动作直接使用 RM75 单臂。停止卡片会中止正在运行的称重。可直接调用 `weigh`。它先移动到观察位，随后拍照并查找目标。即便没有目标，也会执行这段移动。等待时间从到达观察位开始计算，目标缺失、同名目标不唯一或等待超时均不下探。

若 `vision.target_mode=vop_label`，可通过 `remote_message` 发送「用 weigh 称桌上的橘子，目标是 orange，放回后报告克数。」若为 `configured`，把 `orange` 换成 `vision.targets` 中对应的键。现场人员可以在同一条指令中明确授权本次运动。

收到 `state=running` 后，将返回的 `next_call` 原样作为同一张卡下一次调用的参数。任务仍在运行时等待终态，不重发抓取。卡片仅保留当前或最近一次任务，编号不匹配、重启或重置后返回 `unknown_action`。回调通知由平台接收，不能当作工具名调用。

称重仅占用 `arm`。平台的运动中断和全局中断通过 `stopmotion` 停止当前称重，保留视觉订阅。停用卡片时，`stop` 同时关闭视觉订阅。完成通知不含克数，等同一编号的 `read` 成功后再播报。

卡片自动到观察位拍照，定位目标后在上方张爪、去皮。下探到位后记录闭爪前的实际末端位姿，夹起并升回去皮位置称量，再回到记录的抓取位姿，到位后松爪。抓取卡确认夹爪张开后，机械臂上抬、采集补偿读数并回程。张开反馈只能确认夹爪位置，无法确认物品已经脱离，卡片不再通过腕力判断是否可以回程。只有称重有效且回程到位后才用抓取卡的夹持力收爪。确认闭合后，`read(action_id)` 返回 `gripper_closed=true`。取消、故障或无有效称重结果时不追加收爪动作。

结果中的 `position` 是范围为 [-1, 1] 的归一化图像坐标，`position_normalized=true`。`pick_z_mm` 和 `release_z_mm` 分别为闭爪和松爪前的基座坐标系末端高度，单位为毫米。仅当 `status=completed` 且 `ok`、`valid`、`returned` 均为真时使用顶层 `mass_g` 宣告整轮成功。`returned` 表示机械臂已回程。

回程后只发送一次收爪命令，连续 4 次反馈符合位置、速度和状态要求才确认闭合。若收爪失败，`read(action_id)` 返回错误，不提供播报克数。无参 `read` 仍在 `last_measurement` 保存此次测量供排查，`vision.last.result` 中保留最后一次可用的 `closed_position`、`closed_speed` 和 `closed_dof_state`。若 `recovery_required=true`，停止自动流程并由现场人员处理。

## 测试记录

2026-12-29，在 Jetson 和睿尔曼 RM75-6F-V 上使用 PR 镜像 `release.261228.df4071c` 完成运动中断和称重测试。工位按 VOP 标签选择目标，参考视觉抓取卡 `vision_pick_and_drop` 的默认设置。

13:10:48 以 10% 速度启动空爪称重任务 `weigh_50173924f4f54ee2a4147c1451c6bf16`，13:10:49 在 `move_to_observation` 阶段通过 MCP 调用 `stopmotion`。机械臂缓停，未进入抓取阶段。

13:10:50 按任务编号读取结果，`status=cancelled`、`valid=false`、`recovery_required=false`。缓停后间隔 0.55 秒读取两次关节角，最大变化为 0.008°。称重卡空闲（`busy=false`），视觉订阅保持有效（`vision.inputs.fresh=true`）。

14:04:34 在 PhanthyMotus 画布执行 `weigh`（`target=orange`），14:05:22 完成，耗时 48 秒。14:06:06 调用 `read`，返回 **68.2 克**。机械臂已回程，夹爪已合上。

PR #1040 的 RM75 驱动镜像通过 450 项自动化测试。实测后加入的全零补偿读数处理由 `test_zero_compensated_force_is_valid` 验证。

2026-12-27 PhanthyMotus 活动日志节选（`read` 返回字段）

```json
{
  "action_id": "weigh_7dfbaa3c4b0b44cbbddf2b653e99c33e",
  "state": "weighed",
  "status": "completed",
  "object": "orange",
  "mass_g": 68.2,
  "calibrated": false,
  "scale_source": "default",
  "ok": true,
  "valid": true,
  "returned": true,
  "gripper_closed": true
}
```

## 当前源码校验

下表按本版 `realman/rm75_6f_v/` 目录下各源文件的 Git 原始内容计算 SHA-256。

| 源文件 | SHA-256 |
|---|---|
| `device.py` | `8d649ed03d97ac552c5992e23d79e2f7399fdafdd10ce5cd8b89dc2c060e98f1` |
| `rm75_weigh.py` | `a5b81d45d27bbe3e97b0a0cd5846e28554526d7e7d99eae1a292ea5fac537ec3` |
| `wrist_scale.py` | `ae91c393c571c8bcfa533ebd033d56b80bff105e54b9ea06356e26574a2d435f` |
| `numeric.py` | `090821f1eb47b1cbd8d9e45f4cff3f7b50cb69485fbcc61e25fd0cd3e5abde30` |
| `pick_place/transfer.py` | `e5a1e20c4749ac591c344a5b235283526e26ead0d07e4f47fa4772efa53b7b6c` |
| `pick_place/gripper.py` | `1135eab43e14a05709ee9a58d15736c40c865abfb605a4d3afcc6a304ad53f1c` |
| `pick_place/motion.py` | `931fa12862bcfc07d40d7dc69800a0f64842451210ba7eb4b3ebad3da5e9373f` |
| `pick_place/inputs.py` | `ed7f50ac294aeaef5fc4987f38c081ca3e44aa23906399052bb6492005f13266` |
| `pick_place/__init__.py` | `05db7cadd7b0c53db65a9ddedcf834ab98e93199c515fa7adeb8aacea71ec6c4` |
| `pick_place/observation.py` | `94f47d910ab61e6ef6f7a32cea36d4e7b46547b4a98927f5312f2c0313469a0f` |

## 参数来源

`weigh` 是异步运动动作，零点限于本次任务。请用 `read` 的 `vision` 查看视觉与任务状态，`last_measurement` 查看最近的有效结果。

SDK 以 `ctypes.c_float * 6` 返回六维力数据。`common/vendor_runtime.py` 的 `jsonable` 将 `ctypes.Array` 转为数值列表，避免 SDK 返回值在序列化时丢失各轴读数。

每次称重通过 `motion_config()` 读取抓取卡的运动配置快照。两张卡各自向 `pick_place.observation.make_observation()` 传入本次图像、检测结果、位姿和控制器地址。观察关节角、运行速度、X/Y 补偿、夹持力和抓取下降距离在抓取卡设置。称重放回使用本次闭爪前记录的位姿，普通搬运继续使用 `place_descent_mm`。任务中途修改只影响下次称重。

放回时，实测抓取位姿与规划位置的 XY 坐标可能有偏差。放回下探和松爪上抬前，机械臂须在起点 1 mm 内停稳，同时与目标竖直路径的 XY 偏差不得超过 2 mm。这里的 2 mm 是沿用抓取卡运动中横向偏差上限的工程估计。到位时 XY 偏差仍须在 1 mm 内。

在抓取卡齿轮中设置「本卡片运行速度」。当前称重卡取该设置、工位上限 `safety.max_speed_percent` 和驱动上限 10% 中的最小值，观察、水平、升降和回程共用这一速度。工位上限默认为 10%。无参 `read` 返回实际采用的 `speed_percent`。

在 `config.yaml` 的 `weigh.vision` 中按实测值配置以下项目，默认关闭。不得用示例位置或臆测开度代替现场验证。

- 默认使用当前绑定的相机和控制器，每次任务开始后固定两者。可用 `camera_serial`、`endpoint` 指定设备。识别置信度沿用 VOP 设置。
- `targets: {}` 或省略 `targets` 时，直接用 VOP 返回的名称，如 `orange`。若配置了物品列表，则只接受列表中的键，例如 `targets: {橘子: {label: orange}}` 对应 `target=橘子`。列表外的目标返回 `unknown_target`。
- 每个物品只需 `label`。启用 `enabled` 后沿用抓取卡的深度计算、夹爪反馈和末端位姿检查。
- 到达观察位后先检查夹爪，再取图。从取得快照到下发首条抓取移动指令，目标选择、深度解码和位姿反馈共用 1 秒，超时返回 `stale_scene`。
- 本工位按夹爪向下、传感器 Z 轴竖直的安装条件计算。每组取 `force_data` 的 Z 分量中位数，以及七个关节角各自的中位数。空载组与持物组的最大关节角差不超过 1° 时可用作基线。两组都可用时按时间插值，一组可用时采用这一组，两组都不可用时照常放回和回程，返回 `baseline_pose_mismatch`。同一批读数也记录了 `zero_force_data` 的 Z 分量。补偿力较稳、净力方向一致且与原始估计的差异在实测波动范围内时，采用补偿结果。日志用 `force_source` 记录采用的来源。未校准时 `calibrated=false`，结果仅作估算。
- `prepare` 的 `force_check` 提供两组静止读数，不保存零点。画布未启用时仍可读取，外层 `inputs_unavailable` 表示视觉尚未就绪。内层 `below_resolution` 表示力差未超过采样波动，`unstable` 表示空载窗口波动较大。

## 静置与复采

`wait_s` 上限 30 秒是限制找物等待时间的工程估计。回程后最多检查 12 次空爪闭合反馈，相邻检查间隔 0.15 秒，按连续 4 次达标留出反馈波动余量。该上限也是工程估计，不重复发送闭爪指令。

`read(action_id)` 返回 `mass_g`、`calibrated`、`scale_source` 和 `warnings`。未校准时摘要用“约”并取整到克，数值字段保留原读数。

1° 姿态容差、下表的静置时间和采样间隔为工程估计。0.30 N 是复采阈值，实际分辨能力随当轮波动和漂移变化。整轮运动时限由 `safety.max_motion_seconds` 设置，默认 300 秒。慢停后和 `reset` 解锁前各用 5 秒核验静止状态，时限为工程估计。

| 阶段 | 到位后额外等待 | 每组样本 | 两次仍不稳定时 |
|---|---:|---:|---|
| `tare` 张爪去皮 | 从抓取力连续读回的首次匹配开始计 0.5 秒 | 15 | 下探前退出 |
| `loaded` 持物称量 | 0.5 秒 | 15 | 按原抓取位姿放回，不报告克数 |
| `release` 松爪抬升 | 从抓取力连续读回的首次匹配开始计 1 秒 | 15 | 保持张爪回程，不报告克数 |

抓取时沿用 `vision_pick_and_drop` 的默认等待时间，闭爪指令返回后至少等待 1 秒再抬升。`read` 返回 `settle_s`、`samples_per_window` 和 `max_span_n`。首次抓前去皮的相邻读数之间等待 0.05 秒，去皮复采、持物和放回后采样等待 0.1 秒，设备通信耗时另计。`wait_s` 只影响等候视觉目标的时间。

本工位历史空载数据按 15 次滑动窗口复算，三轴最大跨度约 0.275 N，采用 0.30 N 作为初始复采参考。张爪去皮看三轴跨度，持物和松爪后采样仅看 Z 轴极差。超出参考值就在原位复采一次，不重复抓放。

持物读数分别减去前后两组基线，得到两个 Z 轴力差。采用两组基线时，检查力差方向一致，且较小的绝对力差超过采样波动和基线漂移。只采用一组时，检查对应力差超过采样波动。检查失败时返回 `below_resolution`。夹爪接近全开、全闭或仍在运动时返回 `grip_unconfirmed`。两种情况都保持张爪回程，不报告克数。

无参 `read` 的 `vision.last.result` 保存已完成的 `tare`、`loaded`、`release` 采样摘要。若发生复采，第一次的读数与原因在 `resampled`。`baseline_joint_error_deg` 记录两组空载分别与持物时的最大关节角差，`baseline_source` 记录采用的基线。检查 `delta_before_n`、`delta_after_n` 和 `noise_n` 可比较前后负载差和当轮波动。收爪反馈次数和最长连续达标次数分别为 `close_checks` 和 `close_best_run`。取消后不返回有效测量值。
