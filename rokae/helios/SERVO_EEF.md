# Helios 末端连续伺服

## 联调分支：画布测试

画布中 `eef_test_source.stop_sending`（停止发送）取消当前测试和预览，仅停止后续发包。接收端使用 `servo_eef.pause`，画布关闭卡片时会请求退订。

本分支在同一个 Helios 镜像中注册 `eef_test_source` 和 `servo_eef`。正式分支的旧镜像没有测试源。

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

`servo_eef` 订阅 Motus `control/eef`，连续跟踪选定手臂的 TCP 位姿。第一版使用 iNex SDK 1.0.3 的单臂 ServoL，支持左臂或右臂。标准部署和直接运行均默认关闭，只有显式设置 `HELIOS_SERVO_EEF_ENABLED=1` 才允许启动。真机验收完成并记录结果前，仅在受控验证环境中启用。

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

如果 SDK 工作进程断开，驱动先通过 HMI 制动并确认停稳。仍需清除 ServoL 模式时，驱动在原租约内重建 SDK 连接，再核对停稳和模式退出。Compose 关闭时，ServoL 收尾与其他卡片并行，超时或停机未确认时会记录原因。Core 的容器停止操作会覆盖 Compose 的宽限期，使用它之前应在画布确认停稳和退订完成。

## 镜像依赖

`servo_eef.py` 在加载时导入 `common.control`。Dockerfile 将 `__init__.py`、`descriptor.py`、`rotation.py` 和 `sink.py` 复制到 `/driver/common/control/`，提供控制描述、姿态计算及指令校验。即使卡片默认关闭，加载驱动也需要这些模块。镜像仅增加少量 Python 源码，不新增软件包、基础镜像或大型制品。

## 真机验收记录

离线回归只验证打包、选臂、断流、反馈丢失和停止调用顺序。以下项目均待使用 PR 镜像在真机上验证。验收时记录日期、镜像摘要、SDK 和固件版本、选定手臂及日志依据。

| 项目 | 需要核对的结果 | 状态 |
| --- | --- | --- |
| SDK 发布 | iNex SDK 1.0.3 的 `examples/motion/07_servol_lowfrequency/python/lowfrequency.py` 以 `OSC_AMP_M` 向 Z 叠加米制位移，再由 `pack_servo_l` 按 XYZ 和 `wxyz` 写入报文。用正式镜像核对实测位移方向、米制尺度、四元数顺序及选臂 | SDK 示例已核对，实机待验证 |
| 规划器确认 | 规划器反馈与实测 TCP 运动一致 | 待验证 |
| 时序 | 测量指令到达间隔、指令到达时的年龄和观测年龄，记录测试时长、负载、分位数及最大值。用超时样本核对当前 250 ms 看门狗、250 ms 指令 TTL 上限和 500 ms 观测年龄上限，记录最后有效指令至停稳的时间 | 有效阈值待实测确认 |
| 停止 | 暂停、断流及反馈丢失时，核对实际停稳、停止确认与控制权释放顺序 | 待验证 |
