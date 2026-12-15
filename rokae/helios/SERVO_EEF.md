# Helios 末端连续伺服

`servo_eef` 订阅 Motus `control/eef`，连续跟踪选定手臂的 TCP 位姿。第一版使用 iNex SDK 1.0.3 的单臂 ServoL，支持左臂或右臂。标准部署和直接运行均默认关闭，只有显式设置 `HELIOS_SERVO_EEF_ENABLED=1` 才允许启动。真机验收完成并记录结果前，仅在受控验证环境中启用。

## 画布和数据

当 `plan/status` 从会话开始就不含 `head` 时，`planner_states.head` 仍显示 `missing group`。此时 `head_check=joint/state`，驱动检查两轴实测位置和速度，要求连续三帧静止并持续监测。`head_reason` 记录未通过的原因。曾经出现的头部规划器消失、未知规划器组、关节反馈缺失或过期均阻止执行。`global_active` 在启动前必须为 0。关节静止检查不证明没有排队任务，仍需在独占验收环境中核对控制器状态。

画布动作 `stop_and_disconnect`（停止并断开）结束跟随并断开输入订阅。`pause` 保留订阅。断开后需重新 `start`；`idle` 仅表示卡片空闲，实际停稳应另核对 `stop_confirmed` 和现场状态。

每条指令必须携带 `obs_stamp_ms`，即生成该指令所依据的观测采集时间（Unix 毫秒）。缺少该字段或观测已过期（有效期 500 ms）时，驱动拒绝指令。不要用指令生成时间 `stamp_ms` 代替采集时间。

- 卡片设置选择左右臂，连接上游的 `control/eef`。驱动先读状态，收到有效目标后才申请 iNex 控制权并进入 ServoL。
- `motus.control/1` 的 `mode` 为 `eef_pose`，`dof` 为 7，`values` 的顺序为 `[x,y,z,qx,qy,qz,qw]`。位置用米，姿态用单位四元数，坐标系为 iNex 整机基座 `world`。设备在 HMI 中应已准备好选定臂、静止且处于关节位置档。
- `state/joint` 的输出描述见 `info.state_interface`。`fields.values` 描述消息的 `values`：按 `joint_names` 排列的七轴关节角（弧度）。`fields.eef` 描述消息的 `eef`：实测 TCP，复用 `info.control_interface` 的顺序、单位和坐标系（`world`，米，四元数 `xyzw`）。比较指令和反馈时，用指令的 `values` 对比反馈的 `eef`。`stamp_ms` 为反馈接收时间（Unix 毫秒）。
- 驱动从最多 50 Hz 的连续目标中只保留未处理的最新一条。
- 会话内的目标限于启用时实测 TCP 周围 50 mm 和 15°。主动暂停、目标过期、反馈丢失或超出边界时退出跟随。驱动请求停止、核对停稳并退出 ServoL 后才确认停止。暂停后需要 `resume` 和新指令。

进入 ServoL 后，若 250 ms 内未收到首条有效目标，或已接收的指令或观测到期，驱动立即进入停止流程。`info.watchdog_reason` 记录超时原因，`stop_confirmed` 单独记录停止确认结果。

## 镜像依赖

`servo_eef.py` 在加载时导入 `common.control`。Dockerfile 将 `__init__.py`、`descriptor.py`、`rotation.py` 和 `sink.py` 复制到 `/driver/common/control/`，提供控制描述、姿态计算及指令校验。即使卡片默认关闭，加载驱动也需要这些模块。镜像仅增加少量 Python 源码，不新增软件包、基础镜像或大型制品。

## 真机验收记录

离线回归只验证打包、选臂、断流、反馈丢失和停止调用顺序。以下项目均待使用 PR 镜像在真机上验证。验收时记录日期、镜像摘要、SDK 和固件版本、选定手臂及日志依据。

| 项目 | 需要核对的结果 | 状态 |
| --- | --- | --- |
| SDK 发布 | 厂商端正确解释 ServoL 模式、目标位姿和选臂 | 待验证 |
| 规划器确认 | 规划器反馈与实测 TCP 运动一致 | 待验证 |
| 停止 | 暂停、断流及反馈丢失时，核对实际停稳、停止确认与控制权释放顺序 | 待验证 |
