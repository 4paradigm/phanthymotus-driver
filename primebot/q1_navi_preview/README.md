# Q1 navi

`navi` 是 **PrimeBot Q1 Navigation Preview** 下的视觉导航 processor，沿用山猫 S10-Pro 画布中 ActuCore `navi` 的操作方式。它使用 `vop` 的目标检测和 `visual_depth` 的深度图计算接近、转向和避障决策，并将计划速度和调试画面发布到本机 DDS。导航目标由画布操作指定。

## 接线和测试

1. 将同一张 `camera_rgb` 的输出接到 `vop`、`visual_depth` 和 Q1 的 `navi`。RGB 直连用于调试图叠加。
2. 将 `vop` 的 `data/json` 检测输出、`visual_depth` 的 `image/depth-zlib` 和 `loco_state` 的 `state/odom` 接到预览卡。
3. 启动画布，调用 `list_visible_objects`，将可见物体的 `key` 填入 `navigate_to` 的 `target`。
4. 查看 `/primebot_q1/navi_preview/view` 的叠加图和 `/primebot_q1/navi_preview/plan` 的 `planned_twist`。`info.last` 显示当前决策和原因。测试结束可执行 `stop_navigation`。

预览的计划流格式为 `data/json`，消息 schema 为 `motus.navi_preview/1`。山猫 S10-Pro 的实机执行由 `loco_servo` 接收连续速度。Q1 当前的驱动没有对应的接收卡，此组件运行预览模式，并拒绝底盘控制接口。底盘静止时，持续发布前进计划可能触发 ActuCore 原有的无位移检测。模型默认标定和镜头视场兜底适用于接线、可视化和策略验证，距离精度需要静态实测。

## 策略来源和镜像

`vendor/plugins/navi` 和 `vendor/plugins/control_stream` 来自 `4paradigm/phanthymotus` 提交 `fff8bdbb9a3d3cf832d2cf37f35d50f21385c806` 下的 `actucore/plugins`，附带上游 Apache-2.0 许可证。`preview.py` 固定预览话题和消息格式，并通过共享 MCP 运行时提供卡片接口。构建时直接使用这份源码快照。

镜像复用仓库的 `ros-base`。构建补装基础镜像中缺少的 ROS 消息、Fast DDS、NumPy 和 pip。叠加图通过 Headless OpenCV 编码，所用 wheel 固定版本及 ARM64、AMD64 校验值。推理继续由感知卡执行，因此预览镜像无需 GPU 运行环境或模型文件。ARM64 本地构建时可用 `UBUNTU_PORTS_MIRROR` 指定可访问的签名 Ubuntu Ports 镜像。`build.sh` 通过 `PYPI_MIRROR` 传入 Python 包镜像，默认使用 PyPI。主镜像安装失败时，自动尝试清华镜像。本地构建可用 `PIP_INDEX_URL` 指定唯一的包索引。每个索引的 OpenCV 安装限时 180 秒，并开启 pip 进度输出。Orin 上实测 ARM64 镜像大小约 813 MB，所用 `ros-base` 约 736 MB。MCP 使用本机 `15787`，DDS 使用域 `42` 和 Motus 的回环配置。

```sh
python -m unittest discover -s primebot/q1_navi_preview/tests -v
python scripts/check_service_yml.py primebot/q1_navi_preview
```
