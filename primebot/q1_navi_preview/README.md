# Q1 navi

`navi` 是 PrimeBot Q1 的视觉导航预览 processor。它使用 `vop` 的目标检测、`visual_depth` 的深度图和里程计生成导航决策，将标准 `motus.control/1` 速度预览及调试画面发布到本机 DDS。此 Driver 只提供预览，不包含底盘控制消费者，也不会直接驱动 Q1。

## 接线和预览

1. 将同一张 `camera_rgb` 输出接到 `vop`、`visual_depth` 和 `navi`；RGB 直连用于调试图叠加。
2. 将 `vop` 的 `data/json` 检测输出、`visual_depth` 的 `image/depth-zlib` 和 `loco_state` 的 `state/odom` 接到 `navi`。
3. 启动画布，调用 `list_visible_objects` 查看目标 key，随后调用 `navigate_to` 观察导航决策；查看 `/primebot_q1/navi_preview/view` 和 `/primebot_q1/navi_preview/plan`。
4. 检测 JSON 必须提供 producer capture `timestamp`（Unix 秒）或 `stamp_ms`；深度图必须带有效 ROS `header.stamp`。导航卡用参与决策输入中的最早时间填写 `obs_stamp_ms`，缺少时间戳时不发布速度帧。请确认各生产者与消费者的系统时钟同步。
5. `control/velocity` 输出是供下游使用的规划流，不代表实机驱动能力。启动时需由画布提供兼容的下游控制描述符；若使用独立 `loco_servo` 消费者，它需单独部署，不属于本 Driver 或 Q1 bundle。硬件控制、互斥与安全验证需按该消费者自己的说明执行；本卡自身不调用底盘控制接口。

距离精度需通过静态测量验证。Driver 注册和 ACP 回调访问 `AGENT_CORE_URL` 时，HTTPS 默认校验证书；自签名 Core 可通过 `AGENT_CORE_CA_BUNDLE` 指定信任 CA。仅在本地调试且明确接受中间人风险时，才将 `AGENT_CORE_INSECURE_TLS=1` 作为显式临时选择。
## 策略来源和镜像

`vendor/plugins/navi` 和 `vendor/plugins/control_stream` 来自 `4paradigm/phanthymotus` 提交 `fff8bdbb9a3d3cf832d2cf37f35d50f21385c806` 下的 `actucore/plugins`，附带上游 Apache-2.0 许可证。来源、目录映射和更新步骤记录在 [`vendor/UPSTREAM.md`](vendor/UPSTREAM.md)。`preview.py` 固定预览话题和消息格式，并通过共享 MCP 运行时提供卡片接口。构建时直接使用这份源码快照。

镜像复用仓库的 `ros-base`。构建补装基础镜像中缺少的 ROS 消息、Fast DDS 和 NumPy。Dockerfile 会先在选定的 `ros-base` 中执行 `import cv2`：已提供 OpenCV 时跳过 wheel，且不安装仅供构建安装 wheel 使用的 pip；缺失时才按需安装 pip 和带 ARM64、AMD64 校验值的固定版本 Headless OpenCV wheel，构建日志会明确显示采用了哪条路径。OpenCV wheel 只在构建日志确认基础镜像缺少 `cv2` 时才会带来额外镜像体积；已记录的约 77 MB 体积差应结合该构建日志确认是否走了此分支。叠加图通过 Headless OpenCV 编码。推理继续由感知卡执行，因此预览镜像无需 GPU 运行环境或模型文件。ARM64 本地构建时可用 `UBUNTU_PORTS_MIRROR` 指定可访问的签名 Ubuntu Ports 镜像。`build.sh` 通过 `PYPI_MIRROR` 传入 Python 包镜像，默认使用 PyPI。主镜像安装失败时，自动尝试清华镜像。本地构建可用 `PIP_INDEX_URL` 指定唯一的包索引。每个索引的 OpenCV 安装限时 180 秒，并开启 pip 进度输出。Orin 上实测 ARM64 镜像大小约 813 MB，所用 `ros-base` 约 736 MB。MCP 使用本机 `15787`，DDS 使用域 `42` 和 Motus 的回环配置。

```sh
python -m unittest discover -s primebot/q1_navi_preview/tests -v
python scripts/check_service_yml.py primebot/q1_navi_preview
```
