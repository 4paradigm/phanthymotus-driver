# Helios 末端连续伺服

## 联调分支：画布测试

选择数据源动作 `read_timing`，无需切模式或勾选确认。`pending_action_id` 非空时当前动作仍未结算；`last_action` 仅表示最近已结算的实动，须与 ACP 的 `action_id` 核对。`last_action.timing` 来自同一接收会话；会话变更或停止超时无法关联时不附带统计。切换预览不清除记录，进程重启后不保留。

画布中 `eef_test_source.stop_sending`（停止发送）取消当前测试和预览，仅停止后续发包。接收端使用 `servo_eef.pause`，画布关闭卡片时会请求退订。

仅在联调分支，Bot 不指定目标时默认构建最后一阶段 `servo-validation`，镜像包含两张卡，并在构建时核对目录、接口及默认状态。该分支仅供隔离验收，勿合并或发布。显式构建 `production` 和正式分支均不含两张卡。联调镜像默认禁用 ServoL，只有经授权的隔离验收部署可显式设置 `HELIOS_SERVO_EEF_ENABLED=1`。在数据源的 `receiver.timing` 或接收端 `info.timing` 查看本会话指标。

1. 先单独使用 `eef_test_source`，选 `preview` 并执行 `run_test`。在 `info` 中查看 `sample` 和 `sent=0`；预览不发布消息。
2. 在受控验收环境确认 `receiver.enabled=true`，连接 `eef_test_source` 的 `control/eef` 输出到 `servo_eef` 的输入。无需回接状态线，源卡从同一进程读取选定臂的实际 TCP。
3. 选择测试模式，启动两张卡。启动源卡只准备话题。确认 `receiver.side` 和实际手臂一致，接收端为 `waiting` 且已有 `actual_tcp`。`run_test` 仅用于预览和时间戳拒绝测试，不能执行保持或微动。
4. 先分别验证 `missing_obs` 和 `stale_obs`，查看 `receiver.command_rejection` 是否对应缺失和过期。切换用例前停止两张卡并重新启动，避免混用旧状态。
5. `hold` 的独立动作 `execute_hold` 会申请真实控制权并进入 ServoL，仅限现场具备停机条件时使用。测试源在准备阶段暂停发包。接收端确认开始跟随后，测试源回送新鲜实测位姿 2 秒，再停止发包。源卡 `stop_sending` 只停止发包，主动停机使用接收端 `pause`。

`execute_hold` 和 `execute_micro_z` 每次都要求本次调用明确传入布尔值 `confirm=true`。首次响应中的 `action_id` 只表示受理。`stopping` 表示等待停止结果；同一会话停止确认后才可通过 ACP 返回 `completed`。核对 `receiver.stop_confirmed` 和实际停稳情况；`acp_error` 表示回执未确认送达。

### 单次微动 `micro_z`

仅在现场人员已验证保持、停机和急停，确认选臂、`world +Z` 实际方向、工具及整个机械臂的运动净空后使用。网页停发不是急停。联调结果不能替代正式镜像验收。

选择 `micro_z` 并启动两张卡。`run_test` 只预览起点 `origin` 和最高目标 `peak`（米）。核对后 15 秒内独立执行 `execute_micro_z`。等待 ServoL 运行后，目标沿 `world +Z` 用 25 秒抬高 25 mm，再用 25 秒返回，保持起点目标 0.5 秒后断流。目标轨迹的峰值速度约为 1.57 mm/s，姿态保持固定，往返只执行一次。`peak_actual_mm` 为采样到的最大 Z 增量。现场应按预览中的 25 mm 目标幅度核对整条机械臂和工具的净空。

起点变化、反馈过期、时序或跟踪异常时停止发包，不自动回程。需核对实际停稳和接收端停止确认；再次执行要重新预览。

## 运行条件

**未发布，待真机验收。** 标准镜像不打包此卡，目录和 MCP 均不注册，设置 `HELIOS_SERVO_EEF_ENABLED=1` 也无法启用。以下描述候选单臂 ServoL 接口。250 ms 看门狗、250 ms 指令 TTL 上限和 500 ms 观测年龄上限仅是待测值，不是获准上线的安全限值。

## 画布和数据

ServoL 只向选定臂发送目标（左臂 `part=1`，右臂 `part=2`）。按 iNex `robot_rpc_guide.md` 的分区表及 `RobotSystemStatus` 定义，`robot_mode` 和 `powered_mask` 分别反映实际激活分区与上电状态。画布选臂不会切换控制器分区。`info` 中的 `head_check` 表示当前检查来源：

- `planner`：有独立头部规划器，检查其状态。已有规划器消失会阻止运行。
- `head_unpowered`：会话中未出现独立头部规划器，且头部未上电（`powered_mask` 的 bit 3 为 0）。整机分区也可单独选臂，例如 `robot_mode=3`、`powered_mask=7` 时选右臂只发送 `part=2`，不依赖头部速度。
- `joint/state`：头部已上电且缺少头部规划器时，要求两轴反馈连续三帧静止并持续监测。`head_reason` 记录拒绝原因。

仍需在独占验收环境中确认选臂上电、躯干和双臂规划器空闲且启动前 `global_active=0`。SDK 分区定义不证明多个控制客户端可以并发运行。

模型和中断钩子使用 `pause`，停稳后仍保留输入订阅，可用 `resume` 继续。画布关闭卡片时通过生命周期 `stop` 请求停止和退订。清理期间响应 `stopping`，可通过 `info` 查看最终的 `stop_confirmed`。Core 的画布等待时限为 5 秒，超时后驱动会继续清理。退订后需重新 `start`。

每条指令必须携带 `obs_stamp_ms`，即生成该指令所依据的观测采集时间（Unix 毫秒）。缺少该字段或观测已过期（有效期 500 ms）时，驱动拒绝指令。不要用指令生成时间 `stamp_ms` 代替采集时间。

- 卡片设置选择左右臂，连接上游的 `control/eef`。驱动先读状态，收到有效目标后才申请 iNex 控制权并进入 ServoL。
- `motus.control/1` 的 `mode` 为 `eef_pose`，`dof` 为 7，`values` 的顺序为 `[x,y,z,qx,qy,qz,qw]`。位置用米，姿态用单位四元数，坐标系为 iNex 整机基座 `world`。设备在 HMI 中应已准备好选定臂、静止且处于关节位置档或笛卡尔位置档。若选定臂只留下空闲的 ServoL 模式，卡片取得控制权后会先清回空闲规划档，再进入新会话。模式切换会等待控制器连续上报两帧匹配的规划档和位置档。准备阶段显示 `preparing`，确认后重新发布实测 TCP 并等待新指令。结束时恢复进入前上报的位置档。
- `state/joint` 的输出描述见 `info.state_interface`。`fields.values` 描述消息的 `values`：按 `joint_names` 排列的七轴关节角（弧度）。`fields.eef` 描述消息的 `eef`：实测 TCP，复用 `info.control_interface` 的顺序、单位和坐标系（`world`，米，四元数 `xyzw`）。比较指令和反馈时，用指令的 `values` 对比反馈的 `eef`。iNex HMI 1.0.9 的 `joint/state` 和 `cartesian/state` 样本没有控制器采集时间，`stamp_ms` 为驱动的反馈接收时间（Unix 毫秒），可在描述中查看 `stamp_source`。
- 驱动从最多 50 Hz 的连续目标中只保留未处理的最新一条。
- `info.safety_envelope` 给出相对会话起点的 50 mm 和 15° 位姿包络，以及相对最近一次下发目标的 20 mm 和 10° 跟踪误差阈值。主动暂停、目标过期、反馈丢失或超出边界时退出跟随。驱动请求停止、核对停稳并退出 ServoL 后才确认停止。暂停后需要 `resume` 和新指令。

进入 ServoL 后，若 250 ms 内未收到首条有效目标，或已接收的指令或观测到期，驱动立即进入停止流程。`info.watchdog_reason` 记录超时原因，`stop_confirmed` 单独记录停止确认结果。

## 时序记录与部署验收

画布动作 `read_timing` 无需参数，不启动或恢复伺服。`timing` 是当前会话统计，`last_session` 保留最近一次有收包且已结束的会话（含错误）。空会话不覆盖历史；进程重启会清空记录。没有历史时返回 `null`。

`info.timing` 按会话记录解析为对象的接收包（含拒绝包）：`received`、最大间隔 `max_interval_ms`、最近及最大指令和观测年龄（`command_age_ms`、`observation_age_ms` 及 `max_` 前缀）。年龄依赖发送端与驱动时钟同步。`halt_to_feedback_ms`、`last_send_to_feedback_ms` 分别从制动请求和最后一次 SDK 发送返回计至三帧停稳反馈，缺失不可当作 0。还须独立记录现场实际停稳时刻、设备时钟误差和停机距离。

标准部署沿用 30 秒 Compose 宽限期，未注册此卡，无 ServoL 退出路径。联调候选实现以首次关闭请求为起点共享 24 秒等待期限，包含锁等待、工作线程和清理，末尾预留 5 秒给会话关闭。该时间是软件等待预算；任务取消、SDK 阻塞和其他卡片退出仍需实测。`run-pr-image.sh` 调用 Compose，不代表 Core 停止、升级或回滚也采用相同外层超时。

发布前必须记录实际部署器最短强杀时限、SIGTERM 至停稳、模式恢复、租约释放、DDS 和进程退出的最坏耗时，覆盖反馈丢失、SDK 阻塞和重连。证明全部退出路径在外层期限内留有余量，按实测延迟和允许停机距离确定控制限值，并增加阈值前、等于和超过阈值的离线测试后再恢复发布。

## 真机验收记录

### 右臂保持，2026-12-16（联调镜像，单次样本）

Helios-2.1，`release.261216.7be00b1`，`execute_hold`，动作编号 `helios-teach-daa9b9abd7f44503918f4e5139e5fc43`。依据：画布 `action_complete`、`read_timing.last_action` 及现场人员反馈。ACP 为 `completed`，`stop_confirmed=true`。现场观察右臂未移动，HMI 恢复关节位置控制，无故障报警。此前两份快照间约 51 mm 的变化，操作员说明是手动调整躯干所致，不计入本轮保持位移。

| 指标 | 记录 |
| --- | ---: |
| 测试源发送 / 驱动接收 | 43 / 43 包 |
| 最大指令年龄 / 最大观测年龄 | 2 / 169 ms |
| 全会话最大收包间隔 | 2099.59 ms |
| 制动请求至停稳反馈 | 1898.98 ms |
| 最后一次 SDK 发送返回至停稳反馈 | 2129.32 ms |

该镜像未分阶段统计，无法追溯最大间隔发生在哪一阶段。保持时没有可见运动，不能据此推算运动中制动时间或距离。未记录镜像摘要、现场 SDK 与固件版本、时钟误差和负载分布；限值保持待验收。

新版 `read_timing` 保留 `max_interval_ms` 全会话口径。`prepare_duration_ms` 从开始申请租约计至模式确认并发布新反馈；`first_stream_wait_ms` 为之后等待首包的时间。`stream_received` 和 `max_stream_interval_ms` 仅统计准备完成后的接收包，含被拒绝的包。`sdk_sent` 和 `max_send_interval_ms` 统计 SDK 发送成功返回的次数及最大间隔，不代表实际运动。少于两次时不报告对应间隔。

### 待完成的验收

| 项目 | 需要核对的结果 | 状态 |
| --- | --- | --- |
| SDK 发布 | iNex SDK 1.0.3 的 `examples/motion/07_servol_lowfrequency/python/lowfrequency.py` 以 `OSC_AMP_M` 向 Z 叠加米制位移，再由 `pack_servo_l` 按 XYZ 和 `wxyz` 写入报文。用正式镜像核对实测位移方向、米制尺度、四元数顺序及选臂 | SDK 示例已核对，实机待验证 |
| 规划器确认 | 规划器反馈与实测 TCP 运动一致 | 待验证 |
| 时序 | 测量指令到达间隔、指令到达时的年龄和观测年龄，记录测试时长、负载、分位数及最大值。用超时样本核对当前 250 ms 看门狗、250 ms 指令 TTL 上限和 500 ms 观测年龄上限，记录最后有效指令至停稳的时间 | 有效阈值待实测确认 |
| 停止 | 暂停、断流及反馈丢失时，核对实际停稳、停止确认与控制权释放顺序 | 待验证 |
