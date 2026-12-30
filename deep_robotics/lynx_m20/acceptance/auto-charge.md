# M20 Pro 桩前充电实机验证记录表

现场独立核实 BMS 电流极性，与后台判定对照，保留容量、双槽电流、采样时刻及判定过程。

每次测试记录设备编号、固件、完整提交、镜像 tag 和 digest、部署时间、操作员、电流极性及配置。只在现场授权、有人监护、控制权独占、原厂急停可用且前后区域清空时执行。异常时停止测试并按现场规程处理。

每行附带时间戳的原始日志，包含工具入口、参数、回执、Charge、HES、MotionState、导航状态、两槽电流与接收年龄、phase、busy 和错误码。区分预期与实测。未执行的项目保留待测。

## 双动作版本实测与本轮验证范围

团队山猫 M20 Pro，UTC 2026-12-30 17:31:36 启动容器。设备编号、固件、操作员姓名及独立极性标定未记录。以下为[现场记录与日志节选](https://github.com/4paradigm/phanthymotus-driver/pull/1058#issuecomment-8229339093)，非完整协议抓包。

- [实测提交 5b9bea6e734c30d4ffb8620654bc28ea6ee6ab9b](https://github.com/4paradigm/phanthymotus-driver/commit/5b9bea6e734c30d4ffb8620654bc28ea6ee6ab9b)，与回滚提交 edc6dfa6 文件树一致。[构建记录](https://github.com/4paradigm/phanthymotus-driver/pull/1058#issuecomment-8228645670)。
- 镜像 `bj-warehouse.tencentcloudcr.com/phanthy-motus/drivers/deep-robotics/lynx-m20:release.261230.8ad6f12`，摘要 `sha256:8c50167aa56a538ffe8b0a34882f78f8f922744d7f25766871c0a3e182643e3e`。
- 配置为 `legacy_enabled: false`，未显式设置 `enabled`，直充默认开启。状态流报告 `current_sign=1`。未保存完整 basic_server 配置和逐次调用参数。

```text
17:32:41.578 verifying -> cancelled_request
17:32:43.212 cancelled_request -> exiting
17:32:59.203 exiting -> idle
17:33:51.694 idle -> docking
17:34:20.226 docking -> verifying
17:35:04.212 verifying -> charging
17:45:21.732 charging -> unknown
17:45:26.593 unknown -> cancelled_request
17:45:27.727 cancelled_request -> exiting
17:45:44.233 exiting -> idle
17:45:48.559 idle -> docking
17:46:17.725 docking -> verifying
17:46:32.220 verifying -> charging
```

操作者确认第二次退桩前在充电中触发软急停，直接执行 `cancel`，未手动站起。仅凭 unknown 无法判定急停来源。未采集急停瞬间 HES、姿态及导航原始帧。显式禁用新卡后旧卡退桩仍待验证。

## 验收矩阵

下表观测来自上述基线。本轮新增的通知未在该镜像内运行，需用新镜像核验 Agent Core 收到的事件，尚未正式验收。

| 场景 | 需要核对的结果 | 观察、时间与日志 |
| --- | --- | --- |
| Pro 默认部署 | 只显示 dock 和 cancel，confirm 默认未选，字符串、数字和缺省确认均不得写入 | 待测 |
| 状态流 | 核验 2 Hz 数据、正负方向、满电与过期样本，证据不足不报告 charging | 17:39:47 和 17:40:03 采样均为 Charge=2，双槽电流从 0/0 A 变为 0/0.56 A，evidence_lost 恢复为 charging。满电、负向及过期样本待测 |
| 互锁 | 在隔离输出下核验 Charge=1/2/3 拒绝运动、导航、定位和休眠，停止和急停仍可用 | 待测 |
| 已启动的速度流 | 隔离运动输出后模拟外部进桩反馈，核对原生轴控、原生速度和 ROS 2 速度流均沿原通道发三帧零速，记录 motion_stopped 及 reason=charging，解锁后不续发旧指令 | 待测 |
| 进桩与退桩 | 分别勾选确认，记录手动站立、进桩、充电、退桩、实际离桩和互锁释放 | 首次退桩约 17.6 秒回到 idle。进桩到 verifying 约 28.5 秒，到 charging 约 72.5 秒。未独立计时物理离桩 |
| 外部进桩后复核中断 | 隔离运动输出，模拟外部进桩、急停及现场解除。空闲复核期间分别模拟推送过期、控制模式异常、导航重启、再次急停和待确认姿态指令。核对空闲反馈恢复后仍拒绝运动和 dock，重新确认 cancel 后只有两路新反馈均安全才解锁。迟到的进桩反馈下另验人工确认退桩 | 待测 |
| 异常互锁恢复 | 隔离输出模拟进桩超时和回执丢失。确认 Charge=0 后执行 cancel，核对 recovering 无下行写入，只有两路确认后新反馈均安全才解锁。单路更新、迟到进桩、急停和反馈中断时保持互锁 | 待测 |
| 退桩超时 | 隔离输出分别模拟 TCP、ROS 2 与外部退桩，记录 60 秒边界、持续 Charge=1/2/3 及断线恢复。核对 unknown、无重发、无自动解锁及后续人工确认行为 | 待测 |
| 启动超时 | 隔离输出核对 60 秒后新空闲反馈触发 unknown，保持互锁且无重发 | 待测 |
| 急停与恢复 | 记录现场解除和新反馈，核验两动作都不自动起立、不重放旧请求，未站立禁止进桩 | 直接 cancel 后 1.13 秒进入 exiting，17.64 秒回到 idle。再次进桩成功，17:47:29 采样 Charge=2，0.23/0.74 A，soft_estop_latched=false。其余边界待测 |
| 推送中断 | 隔离输出分别核验 1002/6、1002/7 过期或缺失，记录进退桩拒绝原因、断线期间互锁及恢复后的状态，确认未自动重发 | 待测 |
| 进桩完成通知 | 对照 dock 回执 action_id 与 Agent Core 事件。仅 charging 报 completed，取消报 cancelled，异常或等待 180 秒未确认报 error。核对无重复事件、无额外运动指令。通知等待与 60 秒底盘检查独立 | 新镜像待测 |

## 历史实测

**历史基线。** [2026-12-29 团队山猫 M20 Pro 实机日志与仪表盘采样](https://github.com/4paradigm/phanthymotus-driver/pull/1058#issuecomment-8188474065) 对应 `224768d4`、[镜像 release.261229.2f37dc2](https://github.com/4paradigm/phanthymotus-driver/pull/1058#issuecomment-8188265012)。北京时间 22:12:17 启动。容器内 auto_charge.py 与该提交逐文件校验一致。下述时间均来自驱动阶段日志，不包含未记录的原始请求参数。反馈中断恢复改动尚未上机。

**上一版记录。** [2026-12-29 实机日志与 11 次回读](https://github.com/4paradigm/phanthymotus-driver/pull/1058#issuecomment-8187147164) 对应团队山猫 M20 Pro、提交 `b1793c8b`、[镜像 release.261229.3a2eb7b](https://github.com/4paradigm/phanthymotus-driver/pull/1058#issuecomment-8186456585)。容器于北京时间 21:23:11 启动，容器内 auto_charge.py 的 SHA-256 与该提交一致。该次记录没有设备序号、确切固件版本、仓库 digest 或操作员信息。后续代码改动仍待同版复测。

| 项目 | 核验内容 | 观察与日志 |
| --- | --- | --- |
| 进桩 | 桩前确认后进桩，记录 Charge 变化、充电标志和净电流，核对 charging | 224768d4 于 22:16:17.538 进入 docking，22:16:47.098 进入 verifying，22:16:54.086 进入 charging，耗时约 36.55 秒。22:17:40–44 五次采样 Charge=2、HES=0、MotionState=4，三次 charging、两次 evidence_lost，末次双槽 +0.73/+1.07 A。 |
| 进桩（历史） | 前一版本的姿态拦截及电流证据 | b1793c8b 部分验证。21:24:18 因 MotionState=0 拒绝进桩。21:24:48.894 原厂 2/24 回执 ErrorCode=0。21:29:29–50 两组采样均为 Charge=2、HES=0、MotionState=4、attempt=1，双槽 SOC 98%/98%。5 次 charging，净电流 +0.45～+1.13 A；6 次 evidence_lost，其中 3 次电流为零，3 次数据过期。未记录首次达到 Charge=2 的时刻。 |
| 互锁 | 进桩、充电、退桩期间检查运动、导航、定位和休眠被拒绝，记录 motion_command_blocked（reason=charging），对照隔离输出确认无下游写入 | 待测 |
| 退桩 | 分别记录 cancel 与旧卡 stop_charging，确认后方净空、实际离桩、新空闲反馈及互锁释放时间 | 224768d4 于 22:13:48.902 进入 cancelled_request，22:13:50.084 进入 exiting，22:14:04.109 回到 idle，约 15.21 秒。日志未区分调用入口，双入口分别复测和物理净空确认仍待补。 |
| 通信异常 | 隔离输出验证反馈过期、回执超时和断线期间不自动重发、不误解锁 | 待测 |
