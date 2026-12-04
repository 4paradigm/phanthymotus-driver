# Adam Pro：ReSpeaker 扬声器

在画布手动连接 `TTS → speaker`。输入为 `audio/pcm-16k`（16 kHz、16 位有符号小端、单声道），ROS 2 消息为 `audio_msgs/msg/AudioChunk`。让 TTS 合成一句话并在机器人旁确认出声。

在头部 Jetson 部署 Adam driver。当前实机识别到 `2886:0022` / `L16K6Ch`，USB 播放为双通道，卡片将收到的单声道复制到左右声道。扬声器需接到 ReSpeaker 的音频输出端。

容器使用已有的 `/dev` 挂载直连 ALSA。若 Jetson 上的 PulseAudio 正占用 ReSpeaker 播放端，需要先释放设备。更换设备时，用 `aplay -l` 查找 ALSA 卡名，再更新 `config.yaml` 中的 `plugins.speaker.device`。
