# PrimeBot Q1 Explorer Bundle

`battery` is a read-only sensor card. Add **PrimeBot Q1 Explorer Bundle → battery** on the
canvas and open its data stream to see live battery readings. From driver startup the card
publishes JSON on `/primebot_q1/battery` (`data/json`) every 0.5 s.

Readings come from `/aima/hal/bms/state` (`aimdk_msgs/msg/Bms`). The `battery` object holds:

| Reading | Field | Unit |
| --- | --- | --- |
| State of charge | `percentage` | %, the BMS remaining-capacity percentage |
| Voltage, current, output power | `voltage_v`, `current_a`, `power_w` | V, A, W; negative current is discharge |
| Battery temperature | `temperature_c` | °C |
| Remaining capacity | `remaining_capacity_mah` | mAh |
| Full cycles | `cycle_count` | count |
| Cumulative cycled capacity | `cycle_total_capacity_mah` | mAh |
| Vendor status bits | `status_bits` | raw BMS bitmask |

`info` returns the card state, output topic and latest reading. `stop` and `start` pause and
resume publishing. `battery.state` is `waiting` before the first sample, `live` while the
sample is at most 5 s old and `stale` after that; `age_s` gives the sample age.

## Deployment

Deploy from the web console, which merges [the service fragment](deploy/service.yml) into the
host's Compose file. The driver uses host networking: the BMS reader runs in its own process on
DDS domain 0 with the vendor Fast DDS profile and reaches the robot network directly, while the
card publishes on domain 42 through the host's loopback profile. Core reaches the driver at
`http://localhost:15748/mcp`.

The image builds the `aimdk_msgs` package of the official PrimeBot SDK v1.1.8.0 (commit
`618d995d4362f981ab5945624f8be9343c2cb68b`), downloaded from the
[PrimeBot developer site](https://dev.primebot.com/download) and checked against its SHA-256.
Build argument `Q1_SDK_URL` points to a mirror of the same ZIP.

To check the raw BMS message on a host connected to the Q1 with the vendor workspace sourced:

```bash
timeout 5 ros2 topic echo /aima/hal/bms/state --once
```

See the [SDK quick start](https://github.com/PrimebotTech/primebot-q1-sdk/blob/main/docs/zh/SDK快速入门与集成指南.md)
and [interface reference](https://github.com/PrimebotTech/primebot-q1-sdk/blob/main/docs/zh/接口说明.md).

## Tests

`tests/test_battery.py` runs inside the driver image with a local BMS publisher on isolated
domains 87 and 88; it needs no robot. From the repository root:

```bash
docker run --rm --network none \
  -v "$PWD/primebot/q1/tests:/work/primebot/q1/tests:ro" \
  <driver image> bash -ec 'source /opt/ros/humble/setup.bash && source /q1_ws/install/setup.bash &&
    /usr/bin/python3 /work/primebot/q1/tests/test_battery.py'
```

`mic` 是内置麦克风传感器。默认输出 `/primebot_q1/mic/audio`，可以在 Motus 画布连到 Perception ASR。驱动通过 PulseAudio 读取 48 kHz 八声道 S16LE，将第 5、6 路混成单声道并重采样。发布的 `audio_msgs/msg/AudioChunk` 为 16 kHz 单声道 S16LE，每帧 1024 字节，端口格式为 `audio/pcm-16k`。

板载 Linux 部署默认将宿主机的 `/run/user/1000/pulse` 挂载到容器的 `/run/q1-pulse`。若实际路径不同，在 Compose 环境中设置 `Q1_PULSE_RUNTIME_DIR`。宿主机需已有对应的录音源和 PulseAudio 访问权限。若音频服务在另一块板且已配置官方 TCP 录音模块，设置 `Q1_PULSE_SERVER=tcp:<音频板地址>:4713`。卡片的 `info` 可查看等待、采集、停止或错误状态。 [Q1 官方录音说明](https://github.com/QyroTech/qyro-q1-sdk/blob/main/docs/zh/接口说明.md#tcp音频录制)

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

### sound_direction

只读输出官方语音触发时的原生 DOA 角度（0–359°）。无需左右样本。驱动只读跟踪板上的 agent.log，从启动时的文件末尾读取，不保存音频或语音文本。新事件显示两秒；其余时间显示 no_event，数据源不可读时显示 unavailable。该角度沿用固件坐标系，尚未验证机身左右对应关系。普通拍手不属于该接口。Mac 远程部署需另行提供本机可访问的固件日志源。

### robot_mic（Orin 监听机器人本体）

将 `robot_mic` 加入画布，在监控台打开它的输出，点击「▶ 播放实时音频」。
卡片经厂商 PulseAudio 原生 TCP 录音接口读取机身内置阵列，将第 5、6 路混成单声道，
输出到 `/primebot_q1/robot_mic/audio`。端口格式为 `audio/pcm-16k`，消息为
`audio_msgs/AudioChunk`，与 remote mic 使用相同的 16 kHz S16LE 播放格式。
需要转写文字时，可另接 ASR。

默认音源为 Q1 运控板有线地址 `tcp:10.1.1.100:4713`。部署前确认 Orin 能访问运控板上已启用的录音服务；
其他路由可在部署环境设置 `Q1_ROBOT_MIC_SERVER=tcp:<运控板可达地址>:4713`。
连接失败时查看卡片 info 的 error；服务恢复后重新启动卡片即可。已有 mic 仍使用原来的 PulseAudio 配置。
