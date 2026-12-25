# 验证范围

## 自动验证

2026-11-19，初版关节、电池、力矩回归共 37 项通过；本次另增加运行时模型发现、大小限制、同源检查及错误模型回归，`scripts/check_service_yml.py rokae/helios` 通过。执行命令见 README。测试使用本地模拟 WebSocket、固定协议样本和真实 Driver 代码，不需要连接或移动机器人。

## 已有调试验证

现有调试版在 Helios-2.1 上验证过 MCP 注册和模型调用、20 轴关节与独立状态流、双电池数据接收、卡片订阅停止和恢复。逐轴名称与厂家模型一致。Core 前端回归另验证运动学、模型请求、取景和电池历史详情。

这些结果仅说明调试实现的数据链路可用，不代表当前时刻所有卡片都在线，也不是 bot 构建镜像的验收。历史机器日志、画布布局和操作记录保存在开发工作区，不随 Driver 镜像发布。

## estop

### Helios-2.1 实机只读记录

以下报文直接采自机载 iNex，采集时间早于下方 Driver 镜像复测。

2026-11-27 收到的急停通知。2026-11-30 在同一个 4 秒采样窗口内，`safety/estop_status` 和 `robot/system_status` 各收到 40 帧，平均各约 10 Hz（约 100 ms 一帧）。留存的急停样本同样为零掩码。急停和上电沿用同一 iNex 服务的关节超时策略，默认 1 秒无有效数据即过期，约对应 10 个平均发布周期。采样计数不能说明最大帧间隔。

```json
{"jsonrpc": "2.0", "method": "safety/estop_status", "params": {"estop_active": 0, "phase": 0, "source_mask": 0}}
```

2026-11-30 查询控制服务运行时间。探针使用整数 ID 17，回复原样返回该 ID。Driver 使用整数 ID 1，仅匹配本次请求的 ID。

```jsonl
{"jsonrpc": "2.0", "id": 17, "method": "system/uptime", "params": {}}
{"id": 17, "jsonrpc": "2.0", "result": {"system_uptime_s": 21168}}
```

2026-12-01 在同机临时 Core 和 ARM64 Driver 上复测 [`release.261130.1256eb4`（提交 `1256eb4`）](https://github.com/4paradigm/phanthymotus-driver/pull/642#issuecomment-7274000106)。对照 iNex 的 `source_mask=0`、`powered_mask=0`，卡片返回如下。随后监控流的 `work_time` 增至 1117 秒。卡片停止后清空数据，重启后恢复，切换地址后 3 条连接均迁移并可切回。

```json
{"is_estop": false, "is_power_on": false, "is_remote_estop": false, "state": "online", "work_time": 1115}
```

### 上电位依据与实机样本

2026-11-30 核对机载 iNex 的 `web_ui_component/resources/js/app.js`。在 `onSystemStatus` 中，第 82 行标注 `powered_mask` 的位 0、1、2、3 分别为左臂、右臂、躯干、头部，第 87 行读取该字段。急停卡用 `0x0F` 判断这四个部件是否有任一上电。

2026-12-01 的 Helios-2.1 只读探针从 `robot/system_status` 的 `params` 中提取并保存了以下两个字段。当时现场 Compose 文件指向 `release.261201.c1dfe12`（`c1dfe12`）。这是直接读取 iNex 的历史摘录，未经过本 PR 的卡片。

```json
{"powered_mask": 8, "activity": 0}
```

按上述 HMI 定义，`8` 仅置位头部，对应 `is_power_on=true`。此样本与前述零值覆盖了两种输入，没有逐一实测双臂和躯干上电，也不能据此推断急停来源。

### 急停来源位依据与验证边界

在机载 iNex 1.0.9 的 `safety_component::on_update` 和 `EstopDetector::build_source_mask` 中核对了输入与掩码的对应关系。软件急停请求对应位 0（`0x01`），硬件状态字的位 12 和位 11 分别对应来源位 1（`0x02`）和位 2（`0x04`）。整体急停以 `estop_active` 为准。

留存的实机报文只能验证未触发状态。非零掩码用例是合成测试，仍需将带有已知来源的非零原始通知与同一时刻的卡片输出逐项对照，并记录镜像和提交。上述历史复测不覆盖后续提交。

## 手臂控制真机验证

截至 2026-12-10，现场测试人员已确认珞石 Helios-2.1 的 `arm_control` 通过真机画布验证。标准部署默认启用原生 iNex 运动通道。

现场使用的 ARM64 镜像为 `bj-warehouse.tencentcloudcr.com/phanthy-motus/drivers/rokae/helios-2.1:release.261210.425daeb`，构建提交为 `425daeb`。[PR #703 Bot 构建记录](https://github.com/4paradigm/phanthymotus-driver/pull/703#issuecomment-7573523997)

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
