# Adam Pro 视觉转头

`camera_head → VOP → Navi.head_cmd → head_servo`。Navi 根据连续检测结果输出双轴角速度，Adam 用现有的 DDS 写线程更新颈部位置。无需深度、手眼标定或机械臂 IK。

**首个有效的非零速度会接管整条 31 轴 `rt/lowcmd`。** 其余 29 轴保持接管时的实测位置目标，含双腿。这个控制模式没有动态平衡能力。请按 [PNDbotics 真机开发说明](https://wiki.pndbotics.com/robot/quick_development/) 在可靠悬挂、静止的开发者模式下验证，现场人员掌握实体急停。确保悬挂系统能防止机身旋转，人员远离关节活动范围。停止行走、动作、手动上身控制和外部 LowCmd 程序。驱动内的互斥无法排除其他进程或外部控制器。

## 构建

在驱动仓库根目录运行。下面的本地 ARM64 构建按 `driver.yaml` 引入共享的 `common/`，使用 `--load`，无需推送镜像。构建机须有 Docker Buildx 和基础镜像访问权限。

```bash
ctx=$(mktemp -d) &&
cp -R pndbotics/adam/. "$ctx/" &&
cp -R common "$ctx/common" &&
docker buildx build --platform linux/arm64 --load \
  -t pndbotics-adam:head-servo -f pndbotics/adam/Dockerfile "$ctx"
```

按现有 Adam 部署流程使用该镜像，保留 [service.yml](deploy/service.yml) 的 ZED、pyzed、ROS 2 和 DDS 环境。不要同时启动两个 Adam 驱动。确认运行配置是 `variant: pro`，启用了 `camera`、`state`、`estop`、`arm` 和 `head_servo`。驱动和 ActuCore 需时间同步。

`plugins.head_servo.enabled: true` 和手动头部卡片一样，控制驱动启动时是否注册卡片。设为 `false` 或沿用缺少此项的旧挂载配置时，画布无法发现或配置它。默认注册便于连线，启动驱动时不订阅速度也不接管。每个画布实例的 `allow_full_body_hold` 默认为 `false`，未授权的 `start` 不预留资源。

## 连线和首次验证

1. 把 Adam `camera_head` 的 `image/jpeg` 接到 VOP。将 VOP 的检测结果 `data/json` 接到 Navi。确认图像方向正确，检测结果持续更新，目标类别与下方 `target` 一致。
2. 把 Navi 的 `head_cmd`（输出索引 2，`control/head_velocity`）接到 Adam `head_servo` 的唯一输入。底盘 `cmd` 不接线。需要支持该输出和 `rotate_to` 的 Navi 版本。
3. 确认现场条件后，在 `head_servo` 齿轮中勾选 `allow_full_body_hold`，保存并启动画布。该配置默认关闭，按画布实例生效。画布负责发送 `config` 和带实际话题的 `start`。启动仅预留驱动内资源并订阅。未收到非零速度前，`info` 应显示 `running`、`reserved=true`、`lowcmd_active=false`、`writes=0`。检查 `input_topic`、`actual_deg`、`feedback_age_ms` 和 `emergency_stop=false`。
4. 让目标先在画面中央，向 **Navi** 发起一次连续对准。以实际检测名替换 `person`。

```json
{"action":"rotate_to","target":"person","actuator":"head","continuous":true,"search":false}
```

5. 先小幅左右移动目标，再上下移动。向右时 `wz` 应为负，向下时 `wy` 应为正。对照视频、`rate_rad_s`、`target_deg`、`actual_deg` 和其他关节反馈，验证偏差在缩小。若偏差持续增大、机身或其他关节出现异常运动，立即中止，核对相机翻转与两轴机械方向。居中后速度应归零，允许存在静摩擦和稳态偏差。
6. 依次验证目标离开、重新进入、`pause`、`resume` 和停止上游速度流。丢失目标且禁用搜索时关注 Navi 的零速输出。断流后应在当前指令或观测有效期届满时停止积分。不要通过拔掉机器人通信线测试断流。
7. 结束时先停止 Navi 跟随，再对 `head_servo` 发 `stop`。核对 `idle`、`reserved=false`、`lowcmd_active=false` 和写入计数不再增长。头部不会自动回零。确认实体状态后再切换控制器。

## 控制和恢复

- 接收 `std_msgs/String` 中的 `motus.control/1`、`twist` 六维速度。前四项必须为零。按 [Adam Pro 关节顺序](doc/14_body_joint_motor_order.md)，`wy` 对应索引 16 的 `neckPitch`，`wz` 对应索引 15 的 `neckYaw`。正方向按 Navi 的向下、向左约定接入，现场首次验证需核对符号。
- 共用 `arm_control` 的 50 Hz 写线程、PD 参数和 0.5 rad/s 速度上限。每帧速度变化最多 0.1 rad/s，显式零速立即生效。首版主动跟随范围为 **Pitch ±45°、Yaw ±55°**。[产品手册](doc/01_product_overview.md) 给出的两轴范围均为 ±60°，此前 Adam Pro 仿真模型的俯仰范围约为 ±50°（±0.873 rad）。每轴按较小的范围预留 5°。实测角越界检查和手动 `head_control` 仍沿用 ±60°。接管时若已超出主动范围但仍在实测允许范围内，仅允许向内转动，避免跳到边界。
- 目标最多继续超前实测角 5°，约合上限速度下 175 ms 的运动量。超过两倍超前量的偏差会报错。无需在中间点逐一到位。
- 首次接管和中断后重新接管要求各轴速度绝对值不超过 0.15 rad/s，避免把运动中的整机定在单帧姿态。驱动还会拦截非零电机状态码，请按现场固件含义核实具体码值。
- 指令 TTL 最大 500 ms，看门狗 500 ms。普通跟随的 300 ms 观测上限从 Navi 接收检测结果算起，**不含相机曝光、采集、VOP 推理及它们到 Navi 的传输延迟**。有效期取指令剩余 TTL、观测剩余时间和看门狗三者的最小值。到达时观测已过 260 ms，则最多再用 40 ms。达到 300 ms 的帧直接丢弃。零速、指令过期和 `pause` 在写入周期以相应轴的实测角取消残留超前量，保持位置。新鲜指令可结束断流保持，人工暂停后需 `resume` 和新帧。
- 接管前若 DDS 尚未发现接收端，丢弃本次速度并清零限速基准。`info` 显示等待接收端及新指令，匹配成功后仍需新帧才会接管，无需 `resume`。
- 接管后 DDS 失配、LowState 的 tick 超过 150 ms 没有变化、实测角越界、急停触发或状态未知、写入失败等会暂停并抑制后续写入。急停读数复用现有 PAC 缓存，默认 2 Hz、5 秒过期。软件暂停不能代替实体急停。检查 `fault` 和 `reason`，确认现场状态恢复且整机静止后使用 `resume`。收到新非零帧才会从最新全身实测值重新接管。
- `stop` 先作废订阅，正常情况下沿用 1.5 秒上身 Kp 衰减，末帧保留原有腿部增益和阻尼。写入失败时资源仍预留，`info` 显示 `releasing`。恢复通信并确认整机静止后重试 `stop`。中断后使用新反馈发送末帧，避免重放旧目标。不要另开写入器抢占。
- `stats` 统计当前接收会话的协议处理，`writes` 统计本次启动以来 DDS 写入成功的帧数，`actual_deg` 来自有效的实测反馈。写入成功与 `idle` 均不能证明实体到位或其他控制器已经接手。

## 阈值依据与验证范围

[Adam Pro 现场记录](https://github.com/4paradigm/phanthymotus-driver/pull/1001#issuecomment-7942062802) 中的镜像为 `release.261222.f890307`。现场已观察到单次对准、连续跟随和低速间歇运动。下面的统计取自历史采集，仅描述采样窗口。快照间的峰值可能遗漏。下文单独对照低速时的目标和原始反馈。

| 采样指标 | 样本数 | P99 | 最大值 | 控制行为 |
| --- | ---: | ---: | ---: | --- |
| Pitch 目标与实测角绝对差 | 500 | 2.545° | 3.269° | 同向积分最多超前 5° |
| Yaw 目标与实测角绝对差 | 500 | 3.166° | 3.705° | 同上 |
| 低速 Pitch 绝对差 | 66 | 2.637° | 2.782° | 同上 |
| 低速 Yaw 绝对差 | 151 | 3.164° | 3.348° | 同上 |
| LowState 最近一次 tick 变化距今 | 500 | 33.55 ms | 54.5 ms | 超过 150 ms 暂停写入 |
| 静止时每帧全身 31 轴的最大绝对角速度 | 306 | 0.10850 rad/s | 0.11042 rad/s | 超过 0.15 rad/s 暂停，静止后需恢复 |

- 跟随统计合并 2026-12-22 的 `adam_head`、`adam_neck` 两段约 20 秒的记录（SHA-256 前缀 `41c068fcd9e2`、`431126b8c86b`）。分别取 300、200 条 `head_servo.info` 快照，在同一快照内比较 `target_deg` 和 `actual_deg`。低速子集按各轴 `0 < abs(rate_rad_s) <= 0.1` 筛选。各表项 P99 采用线性插值。两段快照均未报告 `fault`。
- 选择的 5° 超前量比观察到的最大偏差多约 1.3°。反馈停在原处时，持续积分会停在超前上限。写入前若上一目标与最新实测角相差超过 10°（两倍超前量），暂停整包写入并保留控制权。这个余量用于区分普通滞后与显著偏离。历史样本没有覆盖触发点。
- 反馈时限 150 ms 比实测反馈年龄峰值多 95.5 ms。静止样本另取自 2026-12-17 三次 `adam_loco_pose` 采集（SHA-256 前缀 `6f265b6477d2`、`6032f8a36720`、`7eb18ee9bf69`）。每次 102 帧，前后 `idle`、无控制者、写入数未变，单次各轴角度跨度均小于 0.0065°。0.15 rad/s 比观测峰值高约 0.04 rad/s，仅用于从反馈建立全身保持目标时。
- 按首尾计数差除以时间差，两段 Navi 发布频率分别为 10.02、10.03 Hz，LowCmd 写入频率为 42.48、42.19 Hz。300 ms 取约三个实测 Navi 周期。在核对的 ActuCore `b17abd6` 中，普通非零视觉跟随的 `obs_stamp_ms` 取 Navi 收到 VOP 检测的时间，零速帧使用当前时间。该预算覆盖此时间戳之后的等待和传输。已有日志无法计算相机曝光到 Navi 的端到端 P99。

### 低速间歇运动的历史证据

在 `adam_neck_20261222_150651_666973.jsonl` 里，Yaw 出现了**持续有速度指令、实测角先滞后再追赶**的过程。下表用 `head_servo.info` 的请求时刻定位，时间以本次采集起点为零。目标角来自卡片快照，写入数只统计本地 DDS 写入成功。

| 时间段（秒） | Yaw 速度（rad/s） | 目标角 | 实测角 | 写入计数 |
| --- | --- | --- | --- | --- |
| 4.206–4.908 | −0.0492 至 −0.0450 | 11.972° → 10.197° | 13.053° → 13.016° | 688 → 716 |
| 5.008–5.108 | −0.0552 | 9.831° → 9.533° | 12.970° → 10.151° | 721 → 725 |
| 5.709–7.412 | 0 | 恒为 10.062° | 10.072° 至 10.082° | 752 → 823 |

第一段的 8 个快照中目标持续递减，每次写入计数增加 3 至 5 帧，最大角差 2.82°。第二段目标只变化 0.30°，实测角变化 2.82°。两段均未看到零速、看门狗触发或 5° 超前限制。按 `tick - 400 × t` 将两组交错的 LowState 分开核对，4.20–4.95 秒内两组 Yaw 跨度均约 0.038°，5.00–5.14 秒内均约 2.97°。零速段 18 个快照里目标不再积分。

独立的手动 `head_control` 记录（`20261222_162233_045439/frames.jsonl`，SHA-256 前缀 `57e652643176`）同时包含 LowCmd 和 LowState。以 `test_8` 的 `begin` 为零点，2.00–3.25 秒内 54 帧 Yaw 目标从 24.764° 连续递减到 22.113°，两组实测角变化均小于 0.15°。随后 0.35 秒，16 帧目标变化 0.87°，实测变化约 2.78°。这段未使用 Navi 和伺服积分，Kp、Kd 始终为 40、1。

这两段记录说明，连续递减的位置目标也能伴随间歇响应。离线测试用固定低速和滞后反馈检查每拍目标增量，并验证显式零速取消超前后目标保持不变。现有证据支持低速跟踪滞后，无法单独区分静摩擦、底层控制响应或传输因素。跟随日志缺少逐帧 LowCmd，不能排除快照之间的短暂异常。新版需同步记录输入速度、实际发出的 LowCmd 及 LowState，重点检查零速保持时有无目标跳变。

### 合并前的真机验证

**新版的真机验证仍待完成。** 现场复核时请在同一台设备上记录实际部署的提交、镜像摘要和对应日志，逐项核对连续跟随、暂停与恢复、停止时上身 Kp 衰减和末帧、静止接管速度与反馈年龄。跟踪异常抑制和故障后重新接管目前只有离线验证，需结合安全测试台或已有异常记录复核。不要人为阻挡颈部、断电或拔线制造故障。测量端到端时延还需同一帧的采集、检测、Navi 接收及驱动接收时间戳和同步的时钟。

## 离线回归

在驱动仓库根目录运行。测试使用本地模拟输入和写入器，无需 ROS 2、机器人或厂商 SDK。`tests/test_adam_driver.py` 检查默认注册、协议和未授权启动。完整运动逻辑另由驱动目录的测试覆盖，生产镜像不包含测试文件。

```bash
python3 -B -m pytest -q pndbotics/adam/test_head_servo.py
python3 -B -m pytest -q -W error::pytest.PytestUnhandledThreadExceptionWarning pndbotics/adam tests/test_adam_driver.py
python3 -B -m pytest -q tests/test_control_sink.py tests/test_control_rotation.py tests/test_common_lifecycle.py
python3 -B -m pytest -q tests/test_dockerfile_copies.py -k adam
```
