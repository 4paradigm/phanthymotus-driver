# 验证范围

## 自动验证

2026-11-19，初版关节、电池、力矩回归共 37 项通过；本次另增加运行时模型发现、大小限制、同源检查及错误模型回归，`scripts/check_service_yml.py rokae/helios` 通过。执行命令见 README。测试使用本地模拟 WebSocket、固定协议样本和真实 Driver 代码，不需要连接或移动机器人。

## 已有调试验证

现有调试版在 Helios-2.1 上验证过 MCP 注册和模型调用、20 轴关节与独立状态流、双电池数据接收、卡片订阅停止和恢复。逐轴名称与厂家模型一致。Core 前端回归另验证运动学、模型请求、取景和电池历史详情。

这些结果仅说明调试实现的数据链路可用，不代表当前时刻所有卡片都在线，也不是 bot 构建镜像的验收。历史机器日志、画布布局和操作记录保存在开发工作区，不随 Driver 镜像发布。

## 手臂控制真机验证

截至 2026-12-10，现场测试人员已确认珞石 Helios-2.1 的 `arm_control` 通过真机画布验证。标准部署默认启用原生 iNex 运动通道。

现场使用的 ARM64 镜像为 `bj-warehouse.tencentcloudcr.com/phanthy-motus/drivers/rokae/helios-2.1:release.261210.425daeb`，构建提交为 `425daeb`。[PR #703 Bot 构建记录](https://github.com/4paradigm/phanthymotus-driver/pull/703#issuecomment-7573523997)

## 正式验收记录项

- 评审 bridge Core 的共享网络覆盖配置，并使用 bot 指定镜像替换旧实例。
- 配套 Core 前端分支评审和部署。
- 真机画布截图，分别核对关节、双电池、过期、重连及独立开始 / 停止。
- 当前源码和镜像已移除厂家模型，改为运行时读取用户机器人现有模型；旧 PR 提交曾含模型，移除不代表历史内容已经撤回。
- Master / 老师验收及合并。
