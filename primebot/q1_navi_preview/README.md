# Q1 navi

`navi` 是 **PrimeBot Q1 Navigation** 下的视觉导航 processor，沿用山猫 S10-Pro 画布中 ActuCore `navi` 的操作方式。它使用 `vop` 的目标检测和 `visual_depth` 的深度图计算接近、转向和避障决策，并将计划速度和调试画面发布到本机 DDS。导航目标由画布操作指定。

## 接线和测试

1. 将同一张 `camera_rgb` 的输出接到 `vop`、`visual_depth` 和 Q1 的 `navi`。RGB 直连用于调试图叠加。
2. 将 `vop` 的 `data/json` 检测输出、`visual_depth` 的 `image/depth-zlib` 和 `loco_state` 的 `state/odom` 接到预览卡。
3. 启动画布，调用 `list_visible_objects`，将可见物体的 `key` 填入 `navigate_to` 的 `target`。
4. 将 `navi` 的 `control/velocity` 输出接到 `loco_servo` 的同格式输入；导航启动后先运行 `loco_servo` 的 dry-run 模式查看 `info`，确认输入新鲜且速度受限。
5. 实机验证前，确保 Q1 已通过 `loco` 卡进入 WALK 并站稳；在 Q1 和 `loco_servo` 两个容器的部署环境中都显式设置 `Q1_ENABLE_LIVE_SERVO=1`，然后在 `loco_servo.start` 传入 `dry_run=false`、`confirm_hardware=true`。先在空旷区域低速验证，并保持急停可用。停止导航或 servo 卡会发零速度；上游停止发帧后 Q1 的 500 ms 租约会归零。
6. 查看 `/primebot_q1/navi_preview/view` 叠加图和 `loco_servo.info` 的输入/输出状态。到达或中止时调用 `stop_navigation`；测试结束停止两张卡。

导航流使用 `control/velocity`，载荷为标准 `motus.control/1` 六维 twist。未连接下游底盘接口时仍可看决策，但不会驱动硬件。模型默认标定和镜头视场兜底适用于初始验证，距离精度需静态实测。实机速度入口默认关闭，需两个部署容器分别启用环境门及画布确认。

## 策略来源和镜像

`vendor/plugins/navi` 和 `vendor/plugins/control_stream` 来自 `4paradigm/phanthymotus` 提交 `fff8bdbb9a3d3cf832d2cf37f35d50f21385c806` 下的 `actucore/plugins`，附带上游 Apache-2.0 许可证。来源、目录映射和更新步骤记录在 [`vendor/UPSTREAM.md`](vendor/UPSTREAM.md)。`preview.py` 固定预览话题和消息格式，并通过共享 MCP 运行时提供卡片接口。构建时直接使用这份源码快照。

镜像复用仓库的 `ros-base`。构建补装基础镜像中缺少的 ROS 消息、Fast DDS、NumPy 和 pip。Dockerfile 会先在选定的 `ros-base` 中执行 `import cv2`：已提供 OpenCV 时跳过 wheel；缺失时才安装带 ARM64、AMD64 校验值的固定版本 Headless OpenCV wheel，构建日志会明确显示采用了哪条路径。OpenCV wheel 只在构建日志确认基础镜像缺少 `cv2` 时才会带来额外镜像体积；已记录的约 77 MB 体积差应结合该构建日志确认是否走了此分支。叠加图通过 Headless OpenCV 编码。推理继续由感知卡执行，因此预览镜像无需 GPU 运行环境或模型文件。ARM64 本地构建时可用 `UBUNTU_PORTS_MIRROR` 指定可访问的签名 Ubuntu Ports 镜像。`build.sh` 通过 `PYPI_MIRROR` 传入 Python 包镜像，默认使用 PyPI。主镜像安装失败时，自动尝试清华镜像。本地构建可用 `PIP_INDEX_URL` 指定唯一的包索引。每个索引的 OpenCV 安装限时 180 秒，并开启 pip 进度输出。Orin 上实测 ARM64 镜像大小约 813 MB，所用 `ros-base` 约 736 MB。MCP 使用本机 `15787`，DDS 使用域 `42` 和 Motus 的回环配置。

```sh
python -m unittest discover -s primebot/q1_navi_preview/tests -v
python scripts/check_service_yml.py primebot/q1_navi_preview
```
