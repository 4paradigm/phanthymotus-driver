# Jetson 板外 joints 适配

本轮仅准备代码和配置，未连接 Jetson、未部署、未改 Core 前端、未切换机器人模式。

## 数据路线

Jetson 和机器人是不同 Linux 主机，不共享 iceoryx。Jetson 专用 Compose 明确设置 `Q1_JOINT_TRANSPORT=ros2`，不启动本板 iceoryx 读取器，也不挂载本板 /tmp 或共享 PID/IPC。保留原机载部署入口及其双通道逻辑。

前提是 Q1 或机器人侧只读桥接确实在网络发布 JointStateArray 与 Imu。若官方模式只有机内 iceoryx，这份 Jetson 代码不能自行从网络取出共享内存；必须先确认官方遥测导出，或另接机器人侧只读桥接。不能为了读状态擅自开启低层运控、关闭团队正在使用的官方控制器。

## 原版 Core 实时骨架

恢复 `model` 资源，但只返回运动学骨架，不加载或返回 STL、visual、collision、inertial，不改前端。操作者在 Jetson 本地提供有权使用的官方 URDF，目录以只读方式挂载到 /models/q1，文件名 q1_v3.urdf。

资源返回的 robot 名为 q1_kinematic_skeleton，避免触发此前定制前端按 q1_v3 加载实体资源的特例。原版 Core 直接使用 URDF 层级与 sensor/skeleton 中按名称匹配的关节角度。没有本地骨架文件时 model 返回明确缺失错误；不能把通用静态回退人形当作实时 Q1 骨架。

## 配置

本分支 Dockerfile 已加入 skeleton_model.py 与 jetson_main.py，须重新构建镜像，旧 PR 镜像不含这些文件。专用入口只注册 joints/model，不注册 battery。独立注册名称、命名空间与端口防止与 expression 混淆。

在 primebot/q1/deploy 下准备 .env：

```dotenv
Q1_JOINTS_IMAGE=填入包含本轮代码的新镜像
AGENT_CORE_URL=https://127.0.0.1:15678
Q1_ROBOT_DDS=/Jetson实际路径/robot-dds.xml
Q1_MODEL_DIR=/Jetson实际路径/official-q1-model
```

修改 config.jetson.yaml 的 robot_domain_id 与 core_domain_id 为现场实际值，默认 0 和 42。必要时设置 Q1_JOINT_TOPIC、Q1_IMU_TOPIC 接入只读桥接话题；消息类型必须仍为 aimdk_msgs/JointStateArray 和 sensor_msgs/Imu。

robot-dds.xml 供厂商网络使用，应允许 Q1 和 Jetson 的实际网卡/地址通信，不能套用仅回环的 Core 配置。Core 的 DDS 文件固定挂载宿主机规范路径 /opt/phanthy-motus/dds-local.xml，不能换成任意来源，否则可能把 DDS 流量放回局域网。

```bash
docker compose --env-file .env -f compose.jetson.yaml config
docker compose --env-file .env -f compose.jetson.yaml up -d
```

默认目标拓扑为 Core 与两个 Driver 同在 Jetson。通用运行时注册 MCP URL 使用 localhost；若 Core 在别的主机，当前配置不能仅替换 AGENT_CORE_URL 就认为可用，还需适配注册地址、Core 数据域网络和鉴权，明日先确认。

## 跨设备时间

源新鲜度仍使用厂商 header.stamp 对比本机时间。Jetson 与 Q1 必须时钟同步且使用兼容的时间基准；否则应报告 stale/clock 异常，不能关闭检查冒充实时。不自动估计时间偏移，因为这会掩盖持续重发的旧样本。

## 明日验证

确认 Jetson 型号、JetPack/Ubuntu、ARM64 镜像、Core 位置、IP/网卡与 DDS 发现、Q1 网络遥测出口和时钟。先检查真实源时间戳持续更新，再验证 22 关节 live、IMU 朝向、模型跟随与断流状态。当前未进行 Jetson 真机或完整 WebGL 验证。

本地 27 项离线测试通过，包括完整模型输入被剥离成纯运动学资源、缺失模型、Jetson 不使用机内共享内存等合同。
