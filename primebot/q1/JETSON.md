# Jetson 板外 expression 适配

本轮仅准备代码和配置，未连接 Jetson、未部署，不更改机器人或 Core。

保留常驻 ROS 2 客户端，后台发现 Q1 的 PlayEmotion 服务；play/reset 同步返回请求接受情况，不发送虚假的“动画已完成”ACP。无 GPU、NPU、VOP 或 perception/actucore 依赖。

专用 jetson_main.py 只注册 expression，不启动 battery；容器名 embodied-primebot-q1-expression，端口 15778，与 joints 的 15788 分开。Dockerfile 已复制该入口，须重新构建镜像，旧 PR 镜像不可直接执行新入口。

在 primebot/q1/deploy 下准备 .env：

```dotenv
Q1_EXPRESSION_IMAGE=填入包含本轮代码的新镜像
AGENT_CORE_URL=https://127.0.0.1:15678
Q1_ROBOT_DDS=/Jetson实际路径/robot-dds.xml
Q1_CORE_DDS=/Jetson实际路径/dds-local.xml
```

config.jetson.yaml 的域 ID 需与现场匹配，默认机器人域 0、Core 域 42。Q1_EXPRESSION_SERVICE 可覆盖官方服务名（例如使用获支持的服务网关时）；接口类型仍须为 aimdk_msgs/srv/PlayEmotion。robot-dds.xml 不能只有回环地址，必须覆盖 Jetson 到 Q1 的实际网络。Core DDS 配置单独使用。

```bash
docker compose --env-file .env -f compose.jetson.yaml config
docker compose --env-file .env -f compose.jetson.yaml up -d
```

默认支持 Core 与 Driver 同在 Jetson，因为共享运行时注册的 MCP URL 为 localhost。若 Core 远程部署，必须额外配置可路由的注册地址和 Core DDS，不是只改 AGENT_CORE_URL 就完成迁移。

明日先用 info 确认跨设备发现与 service_ready，再在现场确认播放是否可见。不能把 ready 或 accepted 当作动画完成；没有反馈时不自动重复播放。当前 11 项离线测试通过，未在 Jetson 上构建或真机验证。
