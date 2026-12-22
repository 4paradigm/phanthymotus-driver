# Kuavo 5-W · head_servo 接线与验收

参考 [天轶 PR #790](https://github.com/4paradigm/phanthymotus-driver/pull/790)。首次联调保持底盘静止，暂停导航，确认头部朝前。初始参数是试验值，尚未在乐聚真机标定。

1. 从驱动仓库构建并部署包含本次修改的 Kuavo 5-W 镜像。若沿用旧配置，在 `plugins` 下加入 `head_servo: {enabled: true}`，重启驱动。单独复制 Python 文件不会注册卡片。
2. 在画布将上游 `control/head_velocity` 输出连到 `head_servo`，保留齿轮中的 `dry_run: true`。话题由连线提供。空跑也占用 head，需要已确认控制使能、BaseArm 模式 3、有效的 20 关节反馈。卡片不自动使能或切模式。
3. 以 15 Hz 输入 `std_msgs/String` JSON。每帧更新 `seq`、`stamp_ms`（Unix 毫秒）及实际观测时间 `obs_stamp_ms`。示例生成式：

```python
frame = dict(schema='motus.control/1', mode='twist', dof=6, source='head_test',
             priority=50, seq=seq, stamp_ms=now_ms, obs_stamp_ms=capture_ms,
             ttl_ms=150, values=[0, 0, 0, 0, 0, 0.05])
```

4. `info` 中 `applied` 应增长，`target_deg` 为 `[yaw, 原始pitch]`，上例应增加 yaw。`wy` 正为低头，`wz` 正为左转，单位 rad/s。空跑不向厂商发布。若 `last_error` 非空，先排查控制模式、反馈时间和连接。输入有效期上限 300 ms，观测年龄上限 400 ms，关节反馈上限 150 ms。
5. 有现场操作员监护时再切 `dry_run: false`。先分轴低速短脉冲，核对实际方向与残差。yaw/pitch 软限 ±20°/±15°，目标最多领先实测 2°。验证全零、断流、pause 和切回空跑：应先清 `/cmd_head_vel`，再向 `/robot_head_motion_data` 发当前实测角度。确认实机停稳，发布成功不代表到位。
6. `pause` 后可用 `head`，待手动动作结束再 `resume`。`stop` 断开输入并恢复默认空跑。若 `hold_unconfirmed: true`，立即由现场人员确认停机，恢复反馈后重试 pause/stop；若连接代次已更换，确认控制器安全后重启驱动。不要在依赖固定头部外参的导航中启用跟随。

仓库根目录离线验证：`python -X utf8 -m pytest -q lejurobot/kuavo5-w/tests/test_head_servo.py`。
