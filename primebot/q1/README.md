# 启元 Q1 探索版

`battery` 是只读传感器卡。在 Motus 画布添加「启元 Q1 探索版 → battery」后，打开「查看数据流」可查看实时电池读数。驱动启动后，卡片每 0.5 秒向 Core 发布一次 JSON，默认话题为 `/primebot_q1/battery`，格式为 `data/json`。

数据来自 `/aima/hal/bms/state`（`aimdk_msgs/msg/Bms`）。画布 JSON 的 `battery` 对象包含以下字段。

| 指标 | 字段 | 单位 |
| --- | --- | --- |
| 荷电状态（SOC） | `percentage` | %，直接取自 BMS 剩余容量百分比 |
| 电压、电流、输出功率 | `voltage_v`、`current_a`、`power_w` | V、A、W，电流为负表示放电 |
| 电池温度 | `temperature_c` | °C |
| 剩余容量 | `remaining_capacity_mah` | mAh |
| 完整循环次数 | `cycle_count` | 次 |
| 累计充放电容量 | `cycle_total_capacity_mah` | mAh |
| 厂商电池状态位 | `status_bits` | BMS 原始位掩码 |

`info` 返回卡片状态、输出话题与最近读数。driver 默认持续发布电池数据，Motus 的系统动作 `stop` 和 `start` 可以暂停和恢复发布。`battery.state` 为 `waiting` 表示等待首个样本，`live` 表示样本在 5 秒以内，`stale` 表示最后读数已过期。`age_s` 给出样本年龄。 已保存的旧画布需要将 `status` 卡换成 `battery`，并将下游连接指向 `/primebot_q1/battery`。

## ARM64 Docker 部署

Apple 芯片 Mac 和 Linux ARM64（Jetson／板载机）使用同一套 Ubuntu 22.04 / ROS 2 Humble 驱动镜像。先启动同一台部署主机上的 Motus Core，并接通 Q1 的机器人网段。主机需要 Python 3、Docker 和 Docker Compose v2。在驱动仓库根目录运行：

```bash
python3 primebot/q1/deploy/q1.py build
python3 primebot/q1/deploy/q1.py start
python3 primebot/q1/deploy/q1.py status
python3 primebot/q1/deploy/q1.py stop
```

`build` 在首次部署或更新驱动源码时运行，生成 `primebot-q1:local`。已有 ARM64 驱动镜像时，可用 `start --image <镜像名>`。启动后，`status` 显示 Core 注册情况和最近的电池样本。看到 `registered` 和 `live` 后，在 Motus 画布添加 `battery` 卡片并打开「查看数据流」。`stop` 停止 Q1 服务，Core 继续运行。

- **Apple 芯片 Mac**使用 Docker Desktop。启动命令同时管理宿主机的 DDS 转发、容器内的 UDP 转发和 driver。见 [Mac 有线联调说明](tests/mac/README.md)。
- **Linux ARM64** 上，Core 和 Q1 driver 都使用主机网络，driver 直接通过 Q1 网段读取厂商 DDS。脚本默认读取主机的 `/opt/phanthy-motus/dds-local.xml`，并连接 `https://localhost:15678`。若本机 Core 使用 HTTP 或 XML 在其他位置，可运行 `start --core-url http://127.0.0.1:15678 --core-dds /实际路径/dds-local.xml`。团队的 Linux 部署流程也可继续使用原有 [部署配置](deploy/service.yml)。

镜像编译启元 SDK 提交 `618d995d4362f981ab5945624f8be9343c2cb68b` 的 `aimdk_msgs` 包。构建从[启元开发者社区](https://dev.primebot.com/download)下载官方 v1.1.8.0 SDK，校验 ZIP 的 SHA-256，仅将 `aimdk_msgs` 放进编译工作空间。相同 ZIP 的镜像地址可用构建参数 `Q1_SDK_URL` 指定。colcon 和 rosidl 生成消息接口，`nav_msgs`、`sensor_msgs` 是厂商包声明的消息依赖，Fast DDS 和 PyYAML 分别用于通信与加载驱动配置。机器人读取进程在域 0 使用厂商 DDS 配置，Motus 侧在域 42 使用 Core 的 DDS 配置。Core 通过 `http://localhost:15748/mcp` 访问驱动。驱动沿用 X2 的 Motus 公共运行时。[启元消息源码](https://github.com/PrimebotTech/primebot-q1-sdk/tree/618d995d4362f981ab5945624f8be9343c2cb68b/aimdk_msgs) · [X2 驱动](../../agibot/AimDK_X2/main.py)

在已接入 Q1 的 Linux ROS 环境加载启元工作空间后，可用下列命令核对原始 BMS 消息。

```bash
timeout 5 ros2 topic echo /aima/hal/bms/state --once
```

启元官方快速入门给出开发者模式、Ubuntu 22.04 / Humble 环境、网线直连和 BMS 读取步骤。电池消息字段与状态位可查接口手册。[SDK 快速入门与集成指南](https://github.com/PrimebotTech/primebot-q1-sdk/blob/main/docs/zh/SDK快速入门与集成指南.md) · [接口说明](https://raw.githubusercontent.com/PrimebotTech/primebot-q1-sdk/main/docs/zh/接口说明.md)

本地集成测试及真机验证范围见[验证记录](验证记录.md)。

## 扬声器卡 `speaker`

在画布将 `remote_mic`、`remote_audio` 或 `tts` 的 `audio/pcm-16k` 输出连到 `speaker`。卡片订阅 ROS 2 `audio_msgs/msg/AudioChunk`，将 16 kHz 单声道 S16LE 转为 Q1 播放端需要的 48 kHz 单声道 S16LE。

- `start` 使用画布传入的 `input_topic`。 `stop` 解除订阅、丢弃驱动内待播放音频并关闭连接。
- `get_volume` 和 `set_volume` 读取或设置当前后端的扬声器音量。设置范围为 0–100 的整数。
- `info` 返回输入话题、收到的 16 kHz 样本数、写出的 48 kHz 样本数、丢弃计数和播放端错误。Pulse 模式还会显示协商的缓冲时长。

接入 `/remote_control/mic` 时，DDS 深度为 2，驱动最多排队 3 个 32 ms 音频块，丢弃等待超过 80 ms 的块。Pulse 模式在订阅前打开播放流，并按可写空间分段提交 PCM。实时写入等待耗尽时丢弃该块中未写完的采样，下一块继续使用当前连接。文件和 TTS 输入按原播放节拍发送。

镜像同时编译 Motus `audio_msgs` 与启元 `aimdk_msgs`。默认使用 SDK 音量服务和 TCP PCM 播放端 `127.0.0.1:6001`。Mac 部署脚本采用 `--robot-ip` 指定的机器人地址。其他异机部署时设置 `speaker.host` 或容器环境变量 `Q1_SPEAKER_HOST`。[启元 SDK 音频接口](https://github.com/PrimebotTech/primebot-q1-sdk/blob/618d995d4362f981ab5945624f8be9343c2cb68b/docs/zh/接口说明.md)

在使用 PipeWire 的 Q1 运控板上，可启用板载 Pulse 播放与音量控制。先用 `pactl list short sinks` 核对本体扬声器名称，再以音频服务用户运行部署脚本。

```bash
export Q1_PULSE_PLAYBACK_SINK=alsa_output.platform-ad82128b-sound.stereo-fallback
python3 primebot/q1/deploy/q1.py start
```

部署脚本挂载当前用户的 Pulse 运行目录。若 `native` socket 在其他目录，设置 `Q1_PULSE_DIR`。容器需要拥有该服务的连接权限。通过其他部署工具启动时，挂载该目录，设置 `PULSE_SERVER` 和 `Q1_PULSE_PLAYBACK_SINK`。

Docker 构建校验 SDK 压缩包的 SHA-256，并通过 `zipfile --extract` 解包。生成的 ROS 消息库裁剪了运行不需要的符号，SDK 源码和临时编译文件在同一个构建层清理。板载播放使用 `libpulse0`，音量读写使用 `pulseaudio-utils` 提供的 `pactl`。

构建 `primebot-q1:local` 后，在仓库根目录运行以下命令。测试覆盖电池数据发布、扬声器卡的 MCP 生命周期、PCM 数据传输和音量读写。

```bash
docker run --rm --network none --platform linux/arm64 \
  -v "$PWD/primebot/q1/tests:/work/primebot/q1/tests:ro" \
  primebot-q1:local bash -ec 'source /opt/ros/humble/setup.bash && source /q1_ws/install/local_setup.bash && source /audio_ws/install/local_setup.bash && /usr/bin/python3 -B -m unittest discover -v -s /work/primebot/q1/tests'
```
