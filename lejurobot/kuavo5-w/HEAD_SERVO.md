# Kuavo 5-W · head_servo 接线与验收

参考 [天轶 PR #790](https://github.com/4paradigm/phanthymotus-driver/pull/790)。首次联调保持底盘静止，暂停导航，确认头部朝前。初始参数是试验值，尚未在乐聚真机标定。

**适用型号与公开数据核对（2026-12-22）**：本卡只支持经典 **Kuavo 5-W v63 / 20 关节**布局（下肢4 + 双臂14 + 头2）。官方现行 main `ab6a716e` 的 `kuavo_v63/kuavo.json` 给出头关节末两项 `[-30,30]`、`[-25,25]`°，`robotHeadMotionData.msg` 和 SDK `control_robot_head.py` 也写 `joint_data=[yaw,pitch]`、同样范围；公开 `biped_s63.urdf` 的 `zhead_1_joint` 轴 `+Z`（yaw 正向左）、`zhead_2_joint` 轴 `+Y`（原始 pitch 正向下），`/sensors_data_raw` 的 q[18:20] 是 yaw、pitch，rad。官方当前文档同时包含 **MaxA（24 DOF）和 MaxB（36 DOF）**，它们关节顺序/行程不同，不是本卡的兼容目标；不同 5-W 批次不得直接套用本卡。当前官方一般接口文档把 `yaw` 写成 ±88°，而 `ControlDataManager` 的通用 clamp 也是 ±88°（模型/电机层另有限位），这比 v63 的 ±30° 宽；本卡坚持 v63 配置的保守 ±30°，不会放宽到 ±88°。官方示例中速度正负的中文“右转/左转”注释与公开 URDF 右手定则不一致，方向仍以 URDF 轴 + 上机小角度实测为准。

1. 从驱动仓库构建并部署包含本次修改的 Kuavo 5-W 镜像。若沿用旧配置，在 `plugins` 下加入 `head_servo: {enabled: true}`，重启驱动。单独复制 Python 文件不会注册卡片。
2. 在画布将上游 `control/head_velocity` 输出连到 `head_servo`，保留齿轮中的 `dry_run: true`。话题由连线提供。**空跑是只读的**：控制器软件暂停时也能启动并计算目标，不需要先使能，不发任何运动命令；它要求有效的 20 关节反馈且实测在软限位内，运行时仍占用 head 所有权。需要真机输出时，卡片要求控制器**已经**是确认使能的 BaseArm 模式 3；本卡不自动使能/切模式（可先用现有 `head` 卡做一次已确认的使能动作，再 `start(dry_run=false)`）。暂停态直接 live start 会返回可操作的 error。
3. 以 15 Hz 输入 `std_msgs/String` JSON。每帧更新 `seq`、`stamp_ms`（Unix 毫秒）及实际观测时间 `obs_stamp_ms`。示例生成式：

```python
frame = dict(schema='motus.control/1', mode='twist', dof=6, source='head_test',
             priority=50, seq=seq, stamp_ms=now_ms, obs_stamp_ms=capture_ms,
             ttl_ms=150, values=[0, 0, 0, 0, 0, 0.05])
```

4. `info` 中 `applied` 应增长，`target_deg` 为 `[yaw, 原始pitch]`，上例应增加 yaw。`wy` 正为低头，`wz` 正为左转，单位 rad/s。空跑不向厂商发布。若 `last_error` 非空，先排查控制模式、反馈时间和连接。输入有效期上限 300 ms，观测年龄上限 400 ms，关节反馈上限 150 ms。
5. 有现场操作员监护时再切 `dry_run: false`。先分轴低速短脉冲，核对实际方向与残差。yaw/pitch 软限 ±20°/±15°，目标最多领先实测 2°。验证全零、断流、pause 和切回空跑：应先清 `/cmd_head_vel`，再向 `/robot_head_motion_data` 发当前实测角度。确认实机停稳，发布成功不代表到位。
6. `pause` 后可用 `head`，待手动动作结束再 `resume`。`stop` 断开输入并恢复默认空跑。`info` 包含 `actual_deg`、`feedback_age_s`、`counts` 和最近 `last`；TTL/零速/stop 成功保持记为 `last.verdict=HOLD`，拒绝/丢弃原因保留在 `last_error` 直到下一次成功应用。若 `hold_unconfirmed: true`，立即由现场人员确认停机，恢复反馈后重试 pause/stop；若连接代次已更换，确认控制器安全后重启驱动。不要在依赖固定头部外参的导航中启用跟随。

仓库根目录离线验证：`python -X utf8 -m pytest -q lejurobot/kuavo5-w/tests/test_head_servo.py`。
