# Adam Pro：ReSpeaker 麦克风

将 ReSpeaker Flex XVF3800 通过 USB 接到 Adam Pro 头部 Jetson。在画布连接 `mic → ASR`，按 ASR 卡片配置说出唤醒词，或切换到直接转写模式后说一句话，确认 ASR 输出。音频接口为 `audio/pcm-16k`（16 kHz、S16LE 单声道，`audio_msgs/msg/AudioChunk`）。

当前实机识别到 `2886:0022` / `L16K6Ch`。卡片从 6 通道录音中取通道 0。更换设备时用 `arecord -l` 确认卡名，更新 `config.yaml` 的 `plugins.mic.device`。
