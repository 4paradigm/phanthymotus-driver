# PrimeBot Q1 飞书编号通知卡片

在 Motus 画布的 **PrimeBot Q1 Front Desk Notify** 中选择 `frontdesk_notify`。
访客请求人工接待时，由前台技能调用 `notify`，向预先配置的飞书会话发送带办理编号的通知。

## 部署配置

在部署环境中配置以下变量。飞书应用需要开通机器人能力、具备向目标会话发消息的权限，且机器人可以向该会话发消息。

| 环境变量 | 用途 |
| --- | --- |
| `Q1_FRONTDESK_FEISHU_APP_ID` | 飞书自建应用的 App ID，以 `cli_` 开头 |
| `Q1_FRONTDESK_FEISHU_APP_SECRET` | 飞书自建应用的 App Secret，保存在部署环境中 |
| `Q1_FRONTDESK_FEISHU_CHAT_ID` | 接待人员所在的飞书会话 ID，以 `oc_` 开头 |

MCP 监听 `127.0.0.1:15796`，和 Motus Core 部署到同一台主机。发送记录保存在宿主机的
`/opt/phanthy-motus/data/q1-frontdesk-notify/notifications.db`，容器重建后仍按办理编号去重。
从已有的本地前台服务迁移时，可用 SQLite 备份将其 `notifications.db` 迁到此位置，以保留历史编号。

## 调用与验收

1. `{"action":"info"}` 检查部署变量是否齐全。返回 `ready` 代表本地配置就绪。
2. `{"action":"notify","case_id":"Q1-TEST-0001"}` 向目标会话发送一条标注「模拟通知，无需到场」的消息。
   更换编号可开启一次新的测试。正式接待使用独立的办理编号，长度为 8 至 32 位。
3. 核对飞书消息和 `status=sent`、`message_id`。重复调用同一编号应返回 `duplicate=true`，会话中只有一条消息。
   `unknown` 表示投递结果不明，可人工核对飞书会话，避免重复呼叫接待人员。

## 镜像基础

此卡片是独立 HTTP 服务，不创建 ROS/FastDDS participant；HTTP 接口、飞书通知和 SQLite 去重均使用 Python 标准库，无额外系统或 Python 包依赖。复用 PrimeBot Q1 的 ROS 镜像会额外带入 ROS、FastDDS 和机器人 SDK，因此仓库中没有适合复用的轻量服务镜像。

镜像使用固定版本和 manifest digest 的 Python 3.12 官方 slim 多架构镜像，以避免浮动 tag 改变构建输入。Orin 对应的 ARM64 基础镜像压缩层约 43.5 MB；完整镜像还包含本卡片和 shared runtime 文件。

在仓库根目录运行本地测试：

```bash
python -m unittest discover -s primebot/q1_frontdesk_notify/tests -v
```
