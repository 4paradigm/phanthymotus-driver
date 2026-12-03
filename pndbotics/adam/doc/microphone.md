# Adam Pro：DJI Mic Mini 2 麦克风

把 DJI Mic Mini 2 的 **USB-C 接收器**插在 Adam Pro 头部的 Jetson（AI 计算模块）USB 口上，发射器与接收器无线连接。接收器以 USB Audio Class 设备出现，系统里没有专用驱动，插上即可用。

卡片把接收器采集到的音频统一转成平台约定的 `audio/pcm-16k`：

```
/{namespace}/mic/audio   audio_msgs/msg/AudioChunk   16 kHz / S16LE / 单声道
```

在画布上连接 `mic → ASR`，按 ASR 卡片配置说话，或切到直接转写模式说一句话，确认 ASR 有输出。

## 为什么要在卡片里做重采样

DJI 接收器对外是 **48 kHz 立体声**，而感知层（ASR / VAD）要的是 **16 kHz 单声道**。卡片用 ffmpeg 完成转换和分帧（每帧 1024 字节 = 32 ms），不做缓存、不做算法处理，保证链路只做格式适配。

## 设备识别

先在机器人上确认卡名：

```bash
arecord -l
```

正常会看到类似：

```
card 3: DJI [DJI Mic Mini 2], device 0: USB Audio [USB Audio]
```

`config.yaml` 里默认**留空自动识别**：

```yaml
plugins:
  mic:
    enabled: true
    device: ""          # 留空 = 用 arecord -l 自动找 match 关键字
    match: "dji"
    input_rate: 48000
    input_channels: 2
    channel: 0
```

`match` 会与 ALSA 卡 id 和卡名做不区分大小写的匹配，命中后使用 `plughw:CARD=<id>,DEV=<n>`（`plughw` 允许 ALSA 做必要的格式转换）。

如果自动识别不到，直接写死设备名：

```yaml
    device: "plughw:CARD=DJI,DEV=0"
```

## 容器要求

驱动容器需要能访问宿主声卡：`--device /dev/snd`（本仓库 `deploy/service.yml` 已挂载 `/dev` 且容器为 privileged，无需额外改动）。

**不需要** `alsa-utils`：卡片优先用 `arecord -l` 探测，但镜像里本来没有这个命令，所以探测失败时会自动退到解析 `/proc/asound/cards`——两者都能识别出 DJI 接收器，不会因为缺 `arecord` 而失败。

## 排错

| 现象 | 原因 / 处理 |
|---|---|
| `info` 返回 `no capture device found` | 接收器没插好，或 `/proc/asound/cards` 里没有 DJI；用显式 `device` |
| `frames` 一直是 0 | ffmpeg 启动失败（设备被占用 / 采样率不支持），看容器日志 |
| `error` 出现 `ffmpeg capture exited` | 采集进程退出，通常是接收器被拔掉或发射器关机 |
| 有数据但 ASR 没反应 | 检查画布连线与 ASR 的输入格式是否 `audio/pcm-16k` |

## 相关文档

- PND 软件架构说明：头部 Jetson 为 AI 计算平台，外设从这类 USB 口接入
- 本仓库驱动开发指南（`README_dev.md`）：`sensor` 类型卡片与 `topic_out` 约定
