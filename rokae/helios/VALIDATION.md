# 验证范围

## 自动验证

2026-11-19，初版关节、电池、力矩回归共 37 项通过；本次另增加运行时模型发现、大小限制、同源检查及错误模型回归，`scripts/check_service_yml.py rokae/helios` 通过。执行命令见 README。测试使用本地模拟 WebSocket、固定协议样本和真实 Driver 代码，不需要连接或移动机器人。

## 已有调试验证

现有调试版在 Helios-2.1 上验证过 MCP 注册和模型调用、20 轴关节与独立状态流、双电池数据接收、卡片订阅停止和恢复。逐轴名称与厂家模型一致。Core 前端回归另验证运动学、模型请求、取景和电池历史详情。

这些结果仅说明调试实现的数据链路可用，不代表当前时刻所有卡片都在线，也不是 bot 构建镜像的验收。历史机器日志、画布布局和操作记录保存在开发工作区，不随 Driver 镜像发布。

## 手臂控制真机验证

截至 2026-12-10，现场测试人员已确认珞石 Helios-2.1 的 `arm_control` 通过真机画布验证。标准部署默认启用原生 iNex 运动通道。

现场使用的 ARM64 镜像为 `bj-warehouse.tencentcloudcr.com/phanthy-motus/drivers/rokae/helios-2.1:release.261210.425daeb`，构建提交为 `425daeb`。[PR #703 Bot 构建记录](https://github.com/4paradigm/phanthymotus-driver/pull/703#issuecomment-7573523997)

## 头部位置控制真机验证

2026-12-23，测试人员在 Helios-2.1 上使用 ARM64 镜像 `release.261223.985a69d`（提交 `985a69d`）验证了 `head`。报告记录 `move_pos` 转到目标姿态并返回正常回执，`look_at` 转向符合预期，画布下方显示 yaw −90°～90°、pitch −30°～40°。报告未记录具体目标角度和测试方向。[真机测试记录](https://github.com/4paradigm/phanthymotus-driver/pull/1019#issuecomment-7981231117) · [Bot 构建记录](https://github.com/4paradigm/phanthymotus-driver/pull/1019#issuecomment-7981248184)

本地 WebSocket 模拟覆盖租约被收回、其他会话接管和租约查询超时。已提交的头部动作在这些情况下仍会发送头部分区制动，使用当前规划器和头部关节速度反馈确认停稳。测试也覆盖规划器省略空闲分组，以及 ACP 动作受理、终态和错误回传。

2026-12-23，现场在画布下发目标 yaw 90°、pitch 0°，约 4 秒后执行 `cancel`。操作人员观察到头部停动。日志显示取消已受理，随后 ACP 因 iNex 制动回执缺少驱动预期的状态码而报告 `error`。镜像标签未随日志记录。

2026-12-23，现场使用 ARM64 镜像 `release.261223.a8b123b`（提交 `5ac553d`）复测画布 `cancel` 通过。16:23:17，`head` 受理 yaw 90°、pitch 0° 的目标，动作 ID 为 `helios-teach-d15c1a84dc154b2681c93708c522edc4`。16:23:21，`cancel` 返回 `cancelling`，操作人员观察到头部停稳。16:23:22，同一动作的 ACP 终态为 `cancelled`，表明驱动完成停稳与 iNex 租约释放检查。16:23:39，卡片状态为 `ready`，`last_result` 保留同一动作的取消终态。[Bot 构建记录](https://github.com/4paradigm/phanthymotus-driver/pull/1019#issuecomment-7985252638)

本次现场验收覆盖画布上的指定角度、预设方向、手动取消，以及头部运动中停止驱动容器。Core 中断钩子使用模拟测试覆盖。

2026-12-24，现场在 Helios 真机上使用镜像 `release.261224.9ef583e`（提交 `9ef583e`）复测画布。12:38:49，`move_pos` 的目标为 yaw 60°、pitch 0°，ACP 返回 `completed`。12:39:02，`look_at forward` 回到 yaw 0°、pitch 0°，返回 `completed`。再次向 yaw 60° 运动时，12:39:09 发出 `cancel`，回执为 `cancelling`，操作人员观察到头部停稳，同一动作在 12:39:12 返回 `cancelled`。[现场复测记录](https://github.com/4paradigm/phanthymotus-driver/pull/1030#issuecomment-8020830424) · [对应镜像构建](https://github.com/4paradigm/phanthymotus-driver/pull/1030#issuecomment-8020640924)

画布空字段、运动确认和头部关节位置模式校验由本地回归覆盖。头部与手臂、腰部共用 iNex 状态判读和关节反馈解析。本地按同样输入对比实测版 `9ef583e` 和本轮重构，`move_pos`、`look_at forward`、手动取消和租约丢失四种模拟场景的 iNex 请求序列和动作结果均一致。

2026-12-24，现场在 Helios 真机画布上用镜像 `release.261224.b76766f`（提交 `b76766f`）确认了 `look_at` 四个方向的实际朝向。目标依次为 `left`（yaw +45°、pitch 0°）、`right`（yaw −45°、pitch 0°）、`up`（yaw 0°、pitch −20°）、`down`（yaw 0°、pitch +20°）。四项均符合预期，ACP 分别在 14:21:14、14:21:42、14:22:36、14:23:00 返回 `completed`。[真机复测记录](https://github.com/4paradigm/phanthymotus-driver/pull/1030#issuecomment-8023421105) · [对应镜像构建](https://github.com/4paradigm/phanthymotus-driver/pull/1030#issuecomment-8023195768)

提交 `3fbaba8e` 的启动回执异常分支仅经过本地模拟。发送运动指令后，如果启动回执缺失、报错或状态不明确，驱动对头部分区发送 `robot/halt` 并以新鲜反馈确认停稳。只有回执明确带有整数 `motion_active: 0` 才会跳过制动。回执报错且无法排除运动时，也进入已实测版手动取消所用的制动清理路径。

驱动在头部运动中关停的场景由本地 iNex 模拟覆盖，包括头部分区制动、停稳、释放租约和等待 ACP 终态投递。

现场在 Helios-2.1 上使用镜像 `release.261228.1f14b3e`（提交 `c652eaefb`）验证了运动中关停。13:06:32，画布受理目标 yaw 90°、pitch 0°，动作 ID 为 `helios-head-c8f48054d916465ebe1aff06b9e5d899`。头部仍在运动时执行 `docker stop -t 30 embodied-rokae-helios`，现场观察到头部停稳，画布于 13:06:36 收到同一动作的 `cancelled` 终态。停止命令实际耗时 1.450 秒，容器状态为 `exited`，退出码为 0，现场提供的驱动日志中未出现关停超时告警。现场确认重启容器后可重新取得 iNex 控制权。[对应镜像构建](https://github.com/4paradigm/phanthymotus-driver/pull/1030#issuecomment-8138249379)

到位超时按实测起点到目标的最大单轴行程计算。默认速度为 50%，按 100% 速度的估计值 25°/s 折算。默认配置下，180° 行程的等待时间为 38.8 秒（10 秒加两倍预计行程时间）。本地模拟验证了 180° 行程超过 20 秒仍可完成、超过配置上限会制动，以及到位容差和运动中故障的处理。−90° 到 +90° 的全行程耗时仍待真机测量。制动应答后等待 3 秒是给头部减速和刷新反馈预留的工程估算。现场日志只记录了从发出取消到收到 ACP 终态的总耗时，未单独测量制动应答到头部停稳的间隔。

## 正式验收记录项

- 评审 bridge Core 的共享网络覆盖配置，并使用 bot 指定镜像替换旧实例。
- 配套 Core 前端分支评审和部署。
- 真机画布截图，分别核对关节、双电池、过期、重连及独立开始 / 停止。
- 当前源码和镜像已移除厂家模型，改为运行时读取用户机器人现有模型；旧 PR 提交曾含模型，移除不代表历史内容已经撤回。
- Master / 老师验收及合并。

## 单臂示教验证

- **点位示教真机运动**：点位示教卡在 Helios-2.1 独立 Driver 上完成过左臂两点回放，末点七轴最大实测误差 0.00042°。
- **轨迹示教真机验证**：已在 Helios-2.1 核对左右臂七轴 SDK / HMI 软限位与速度上限，并完成左臂半速按录制节奏回放（覆盖 200 ms 反馈过期保护触发与恢复，再次回放末点七轴最大误差 0.0527°）。
- **静态部署核对**：已使用 PR 构建镜像在 Helios-2.1 核对容器运行、MCP 10 项工具注册与 `on_interrupt_*` 钩子、两张示教卡 `idle` 状态、既有 SQLite 点位/序列/轨迹读取及升级前后校验和一致。
- **本地回归**：自动测试覆盖拖动录制、编码器时间对齐、首尾裁剪、8% 自动回起点、暂停/续播/变速、5° 跟踪与过期保护、两卡互斥、途中停止、失去操控权、ACP 回调时序与子进程日志隔离。
- **待完成真机运动验收**：8% 速度回起点、新编码器时间戳重新拖动录制与回放（含暂停、续播、变速与中止），须现场人员确认运动空间并监护急停后执行。
