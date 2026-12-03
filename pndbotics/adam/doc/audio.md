# Adam Pro：ReSpeaker 录音与播放

在画布手动连接 `mic → ASR` 和 `TTS → speaker`。两条连线使用 `audio/pcm-16k`（16 kHz、16 位有符号小端、单声道），ROS 2 消息为 `audio_msgs/msg/AudioChunk`。在 ASR 端说一句话检查转写，再让 TTS 合成一句话并在机器人旁确认出声。

在头部 Jetson 部署 Adam driver。当前实机识别到 `2886:0022` / `L16K6Ch`，USB 录音为六通道，卡片输出通道 0；USB 播放为双通道，卡片将收到的单声道复制到左右声道。扬声器需接到 ReSpeaker 的音频输出端。

容器使用已有的 `/dev` 挂载直连 ALSA。Jetson 上的 PulseAudio 曾占用 ReSpeaker 播放端；该实机的 `pnd-humanoid` 用户已屏蔽 PulseAudio service/socket。如需恢复，用该用户运行 `systemctl --user unmask pulseaudio.service pulseaudio.socket && systemctl --user start pulseaudio.socket`。更换设备时，用 `arecord -l` 和 `aplay -l` 查找 ALSA 卡名，再更新 `config.yaml` 中的 `device`。
