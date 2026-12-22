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

按现有 Adam 部署流程使用该镜像，保留 [service.yml](deploy/service.yml) 的 ZED、pyzed、ROS 2 和 DDS 环境。不要同时启动两个 Adam 驱动。确认运行配置是 `variant: pro`，启用了 `camera`、`state`、`estop`、`arm` 和 `head_servo`。旧挂载配置需补上 `plugins.head_servo.enabled: true`。驱动和 ActuCore 需时间同步。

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
- 首次接管和中断后重新接管要求各轴速度绝对值不超过 0.15 rad/s，避免把运动中的整机定在单帧姿态。这个阈值、超前量和跟踪异常阈值是初始工程参数，需结合实机数据复核。驱动还会拦截非零电机状态码，请按现场固件含义核实具体码值。
- 指令 TTL 最大 500 ms，观测年龄上限 600 ms，看门狗 500 ms。有效期取剩余时间的较短者。零速、指令过期和 `pause` 在写入周期以相应轴的实测角取消残留超前量，保持位置。新鲜指令可结束断流保持，人工暂停后需 `resume` 和新帧。
- LowState 的 tick 超过 150 ms 没有变化、实测角越界、急停触发或状态未知、DDS 失配、写入失败等会暂停并抑制后续写入。急停读数复用现有 PAC 缓存，默认 2 Hz、5 秒过期。软件暂停不能代替实体急停。检查 `fault` 和 `reason`，确认现场状态恢复且整机静止后使用 `resume`。收到新非零帧才会从最新全身实测值重新接管。
- `stop` 先作废订阅，正常情况下沿用 1.5 秒上身 Kp 衰减，末帧保留原有腿部增益和阻尼。写入失败时资源仍预留，`info` 显示 `releasing`。恢复通信并确认整机静止后重试 `stop`。中断后使用新反馈发送末帧，避免重放旧目标。不要另开写入器抢占。
- `stats` 统计当前接收会话的协议处理，`writes` 统计本次启动以来 DDS 写入成功的帧数，`actual_deg` 来自有效的实测反馈。写入成功与 `idle` 均不能证明实体到位或其他控制器已经接手。

## 离线回归

在驱动仓库根目录运行。测试使用本地模拟输入和写入器，无需 ROS 2、机器人或厂商 SDK。

```bash
python3 -B -m pytest -q pndbotics/adam/test_head_servo.py
python3 -B -m pytest -q pndbotics/adam tests/test_adam_driver.py
python3 -B -m pytest -q tests/test_control_sink.py tests/test_common_lifecycle.py
python3 -B -m pytest -q tests/test_dockerfile_copies.py -k adam
```
