# Helios-2.1 Pose 人体关键点卡片

此目录保存 Pose 源码及 Helios 的独立感知服务配置。运行在 Helios 本机，
处理 Helios 相机图像，不调用 G1，也不发送底盘、机械臂或头部运动指令。
本次只加入仓库，不会自动部署或修改机器人画布。

## 文件与依赖

- `pose.py`：完整的 `PosePerceptionPlugin`，提供人物框、COCO-17 关键点及输出话题。
- `config.yaml`：只启用 Pose；12 FPS、规则动作分类、关闭手部额外模型。
- `Dockerfile`、`compose.yaml`：复用目标机器人已缓存的 JetPack 6.1 感知运行环境。
- `start.sh`：兼容源码安装和 apt 安装的 ROS 初始化路径。
- `verify_bundle.py`：隔离检查配置、依赖及卡片注册，不加载模型或订阅相机。

Pose 属于感知层，因此由独立的 Perception MCP 服务加载，**没有**放进
Helios 状态驱动的 `main.py`。只运行原有 `./build.sh rokae/helios` 不会加载 Pose；
需要另行构建本目录。`pose.py` 依赖 `plugins.vision_runtime`、`pose_action`、
`pose_stgcn`、手部辅助模块、`utils`、ROS2 消息及 TensorRT，不能单文件直接运行。

默认基础镜像是目标 Helios 已缓存的：

```text
local/phanthy-motus/perception:jp61-combo-vop-action-gesture-overlay-20261201
```

这是本地镜像名称，不能假设其他机器能从公网拉取。换机时先导入兼容镜像，
或通过 `HELIOS_POSE_BASE_IMAGE` 指定包含上述模块的 JetPack 6 感知镜像。
不能用 G1 的 JetPack 5 / TensorRT 8 镜像或 engine 替代。

## 后续部署方式

在 Helios 上检出此分支，进入本目录后执行：

```bash
docker compose config
docker compose build
docker compose up -d
docker compose logs --tail 80 helios-pose
```

普通账号需要 Docker 权限时，在命令前加 `sudo`。部署前确认：

1. 默认基础镜像已存在，NVIDIA Container Runtime 可用。
2. MCP 15720 / WebSocket 15721 端口未被另一感知服务占用。
3. Core、相机 Driver 与本服务共享 host 网络、ROS domain 42 和同一 DDS 配置。
   如果 Core 使用隔离的容器网络，需相应调整本服务的网络命名空间。
4. `/opt/phanthy-motus/models` 可写且有足够空间保存匹配本机 TensorRT 的模型。
   构建、推理和模型下载尚需在目标机器人上验证；首次启动可能需要下载 engine。

## 画布连接与测试

1. 启动本服务后，在平台发现的感知工具中添加 `pose` 卡片。
2. 将 Helios 相机的 `image/jpeg` 输出连接到 Pose 输入，先启动相机再启动 Pose。
3. 从相机卡片 `info.topic_out` 读取实际话题，**不要**写死 G1 的相机地址。
4. 查看骨架叠加图，并检查 `persons`、`bbox`、`keypoints` 是否随画面变化。

对于相机输入话题 `<camera_topic>`：

| 输出 | 类型 | 用途 |
|---|---|---|
| `<camera_topic>/poses` | `data/json` | 人物与动作摘要 |
| `<camera_topic>/poses/skeleton` | `sensor/pose2d` | 人体框、像素关键点；用于后续视觉跟随 |
| `<camera_topic>/poses/overlay_img` | `image/jpeg` | 人体骨架叠加预览 |

检测坐标属于输入图像像素，使用时读取 `image_size`。本目录只提供检测卡片，
还不包含 Helios 底盘视觉跟随执行器。

## 已验证范围

在 Helios 已缓存的默认基础镜像内，以无网络临时容器验证了：只启用 Pose、
`PosePerceptionPlugin` 及其依赖可导入、`pose` 工具存在、Compose 配置可解析。
未启动常驻 MCP 服务、未进行模型下载或相机推理、未部署或改动画布。

## 来源

Pose 原始项目：<https://github.com/4paradigm/phanthymotus/tree/main/perception>。
本次源码取自目标 Helios 已缓存的上述感知镜像，与其辅助模块配套；未改写检测算法。
提取时镜像 ID：
`sha256:96efa339cce9aacf8b829203e7519f7ce555e8c8d714f5787c413257cf05c938`。
`pose.py` SHA256：
`d767ddeb36f0a8ca81396505ec37367c6faeb242939b9d95ff54e3186f880662`。
沿用项目 Apache-2.0 许可证，参见仓库根目录 `LICENSE`。
