# Q1 navi

`navi` 是 PrimeBot Q1 的视觉目标导航 processor。它融合 `vop` 目标检测、`visual_depth` 深度图和里程计，生成标准 `motus.control/1` 机身速度流，并发布导航调试画面。它面向可见目标的局部接近与避障，不是基于地图的全局路径规划器。底盘执行由独立且带安全门控的 `loco_servo` 卡完成；`navi` 不直接调用 Q1 底盘接口。

## 画布接线与测试

1. 将同一张 `camera_rgb` 输出分别连接到 `vop`、`visual_depth` 和 `navi`；接入 `navi` 的 RGB 用于调试图叠加。
2. 将 `vop` 的 `data/json`、`visual_depth` 的 `image/depth-zlib`、`loco_state` 的 `state/odom` 分别连接到 `navi` 对应输入。
3. 将 `navi` 的 `control/velocity` 输出连接到单独部署的 `loco_servo` 卡的 `control/velocity` 输入。`navi` 的速度输出话题为 `/primebot_q1/navi/plan`，调试图为 `/primebot_q1/navi/view`。
4. 先以 `dry_run=true` 启动 `loco_servo`，再启动 `navi` 和传感器卡。调用 `list_visible_objects` 查看目标 key，调用 `navigate_to` 指定目标；在 `navi` 和 `loco_servo` 的 `info` 中检查输入新鲜度、目标距离、速度输出和接收计数。空跑不会让机器人移动。
5. 检测 JSON 必须带采集时间 `timestamp`（Unix 秒）或 `stamp_ms`，深度图必须带有效 ROS `header.stamp`；各 Driver 的系统时钟必须同步。缺失或过期观测时，导航不会继续发布非零速度。
6. 只有在空跑验证通过、试验区域清空且现场操作员可立即急停时，才考虑实机模式。Q1 `loco_servo` 和 Q1 控制 Driver 必须分别配置 `Q1_ENABLE_LIVE_SERVO=1` 及同一份私有 `Q1_SERVO_BRIDGE_TOKEN`（至少 32 字符）；画布启动 `loco_servo` 时显式设 `dry_run=false` 和 `confirm_hardware=true`。随后重启/启动 `navi`，确认它收到该下游接口描述符，`info.preview_only` 才会变为 `false`。如果配置或安全状态不确定，保持空跑，不要启用实机。
7. 停止任务用 `stop_navigation`，停止执行卡用 `loco_servo` 的 `stop`；现场急停仍是独立且优先的停止手段。速度限制和软件门控不能替代低速、有人监护的真机验收。

距离精度需通过静态测量验证。

## Agent Core TLS

本组件的注册和 ACP 回调访问 `AGENT_CORE_URL` 时都默认校验证书和主机名。其他调用共享注册函数的旧 Driver 保持原有行为；本组件不要求全仓库同步迁移。

标准部署先启动 Agent Core，由 Core 在宿主机 `/opt/phanthy-motus/data/certs/cert.pem` 生成公开证书。导航容器默认只读挂载这个文件，不挂载私钥，且不会在证书缺失时创建目录冒充证书文件。默认使用 `https://phanthy-motus:15678`，容器内将 `phanthy-motus` 指向 `127.0.0.1`，以匹配标准自签名证书的名称。标准部署无需手动编辑 compose。

非标准 Core 部署可用 `AGENT_CORE_CA_HOST_PATH` 指定宿主机上的 CA 文件，并用 `AGENT_CORE_URL` 指定与服务端证书匹配的地址。Core 证书更换后重新创建导航容器，以重新挂载并加载证书。仅在本地临时调试且明确接受中间人风险时，才使用 `AGENT_CORE_INSECURE_TLS=1`。

## 策略来源和镜像

`vendor/plugins/navi` 和 `vendor/plugins/control_stream` 来自 `4paradigm/phanthymotus` 提交 `fff8bdbb9a3d3cf832d2cf37f35d50f21385c806` 下的 `actucore/plugins`，附带上游 Apache-2.0 许可证。来源、目录映射和更新步骤记录在 [`vendor/UPSTREAM.md`](vendor/UPSTREAM.md)。`preview.py` 固定导航输出话题和消息格式，并通过共享 MCP 运行时提供卡片接口。构建时直接使用这份源码快照。

镜像复用仓库的 `ros-base`。构建会记录每个复用的系统包，只为缺失项执行 APT 安装：NumPy 用于深度栅格和导航计算；`sensor_msgs` 提供深度图和 JPEG 视图的 `CompressedImage`；Fast DDS RMW 用于域 `42` 的回环 DDS 通信。`rclpy` 和 `std_msgs` 由 ROS base 提供，后者承载 JSON 输入和速度命令流。镜像构建末尾验证 ROS 消息导入、Fast DDS 包发现和实际 JPEG 编码；这不是实机 DDS 联调。

[仓库的 ARM64 基础镜像核查](../../agilex/piper/IMAGE_ACCOUNTING.md)确认，摘要 `sha256:82d45949e7c3fd85e6baf4a2b24b384a3ec020a5e237c5f801bc2f2269ca649f` 已提供 `ros-humble-sensor-msgs`、`ros-humble-rmw-fastrtps-cpp` 和 `python3-pip`，因此在该摘要上不会重复安装这些包。替换基础镜像时，以该次构建的复用/安装日志为准；不能把一个摘要的包清单当作 `latest` 的保证。可在不连接机器人或 Core 的情况下复查：

```sh
docker run --rm --network none --entrypoint /bin/bash \
  bj-warehouse.tencentcloudcr.com/phanthy-motus/ros-base@sha256:82d45949e7c3fd85e6baf4a2b24b384a3ec020a5e237c5f801bc2f2269ca649f \
  -c 'source /opt/ros/humble/setup.bash; dpkg-query -W python3-numpy python3-pip ros-humble-sensor-msgs ros-humble-rmw-fastrtps-cpp; /usr/bin/python3 -c "import cv2; print(cv2.__version__)"'
```

调试图用 OpenCV 解码 RGB JPEG、绘制叠加并编码输出；推理仍由感知卡执行，不引入 GPU 或模型依赖。基础镜像的 `cv2` 可导入时直接复用，无需额外 wheel 或 pip。缺失时才使用 [`opencv-requirements.txt`](opencv-requirements.txt) 中带 ARM64、AMD64 哈希的固定版本 Headless OpenCV wheel；该文件只维护这条回退路径，不是通用 requirements。已有使用感知镜像提供 OpenCV 的预览方案，但该基础同时带有 Jetson 推理依赖，不用于这张独立 ROS Driver。若之后发布带 OpenCV 的版本化轻量共享 base，可用 `ROS_BASE_IMAGE` 指定它，无需修改此 Driver 的依赖安装逻辑。

此前 ARM64 `ros-base` 约 736 MB，安装回退依赖后的预览镜像约 813 MB；约 77 MB 是当时测得的**镜像总增量**，不是 wheel 的下载大小。ARM64 构建可通过 `UBUNTU_PORTS_MIRROR` 指定签名 APT 镜像；`PYPI_MIRROR` 控制 wheel 主索引，失败后回退清华镜像，`PIP_INDEX_URL` 可指定唯一索引。MCP 使用本机 `15787`。

```sh
python -m unittest discover -s primebot/q1_navi_preview/tests -v
python scripts/check_service_yml.py primebot/q1_navi_preview
```
