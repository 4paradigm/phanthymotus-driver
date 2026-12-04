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

`config.yaml` 默认留空：卡片通过 `/sys/class/sound` 查找 USB 录音接口，不匹配设备名、USB 硬件 ID 或序列号。只有一个 USB 录音端点时自动使用；板载声卡和仅支持播放的 USB 设备不会被选中。

```yaml
plugins:
  mic:
    enabled: true
    device: ""          # 留空 = 选择唯一的 USB 录音端点
    input_rate: 48000
    input_channels: 2
    channel: 0
```

有多个 USB 录音端点时，拔掉不用的设备，或从 `start` 返回的 `candidates`（也可在宿主机用 `arecord -l` 核对）选一个，填入 `plugins.mic.device`。例如：

```yaml
    device: "plughw:CARD=0,DEV=0"
```

## 容器要求

驱动容器需要能访问宿主声卡：`--device /dev/snd`（本仓库 `deploy/service.yml` 已挂载 `/dev` 且容器为 privileged，无需额外改动）。

自动识别读取容器可见的 Linux sysfs，不需要 `alsa-utils`。

## 排错

| 现象 | 原因 / 处理 |
|---|---|
| `no USB capture device found` | 检查接收器的 USB 数据连接；可在宿主机使用 `arecord -l` 确认识别结果 |
| `multiple USB capture devices found` | 从 `candidates` 选择录音端点，或拔掉其他 USB 录音设备 |
| `frames` 一直是 0 | ffmpeg 启动失败（设备被占用 / 采样率不支持），看容器日志 |
| `error` 出现 `ffmpeg capture exited` | 采集进程退出，通常是接收器被拔掉或发射器关机 |
| 有数据但 ASR 没反应 | 检查画布连线与 ASR 的输入格式是否 `audio/pcm-16k` |

## 相关文档

- PND 软件架构说明：头部 Jetson 为 AI 计算平台，外设从这类 USB 口接入
- 本仓库驱动开发指南（`README_dev.md`）：`sensor` 类型卡片与 `topic_out` 约定
