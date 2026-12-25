# 优必选 U1 Pro 驱动

本驱动为 Agent Core 提供 U1 Pro 的音频、相机、动作和系统行为开关卡片。机器人 SDK 控制服务使用 ROS domain `20`，设备音频/相机 topic 使用 domain `2`，Agent Core 使用 domain `42`。

## 卡片

- `mic`：调用 U1 SDK 的音频 `open_stream`/`stream_state`，优先从 SDK 音频共享内存读取；启动时给 SDK ring 1 秒首帧优先窗口，未收到 SDK 帧才切换到设备 domain `2` 的 `/sys/device/audio_in/raw` topic 备用源。驱动按消息采样率、声道和格式转换为统一的 `audio/pcm-16k`，启动时等待首个 PCM 帧；失败会关闭流并报告错误。
- `speaker`：订阅连接到卡片的 `audio/pcm-16k` 输入，优先通过设备 PulseAudio TCP sink 实时播放；`PULSE_SERVER` 环境变量可覆盖默认地址 `tcp:127.0.0.1:34567`。运行镜像中的 `pulseaudio-utils` 提供 `paplay`，设备侧必须开放对应 PulseAudio sink。队列短时满载时施加背压以保留 PCM；播放进程退出或 writer 持续无进展时停止接收并报告错误，避免无限阻塞 ROS 回调。未安装或无法启动 `paplay` 时才尝试已验证可用的 `EnableAudioOut`/`/sys/device/audio_out/raw` 兼容路径；两条路径都不可用时拒绝启动。音量和静音服务不属于本驱动能力。

部署服务使用 `restart: always`，用于主机或 Docker daemon 重启后自动恢复驱动；运维人员手动停止容器后，Docker 会在 daemon 重启时再次启动它。若需临时停用，应通过部署编排管理该服务，而不是依赖 `docker stop` 保持停机。
- `tts`：通过 U1 SDK `play_text` 进行文本播报，支持打断和 ACP 异步完成回报。真机音量服务不纳入本驱动能力。
- `expression`、`head`：通过 SDK `play_action` 播放声明的动作名称。动作提交后以 ACP 关联播放结果；`interrupt`/`stop` 会调用 SDK 中断服务。两张卡共享同一个动作执行队列。
- `system_controls`：统一控制 `wakeup`、`wakeup_followup` 和 `visual_behavior` 三个固件行为开关。
- `camera_left`、`camera_right`：打开 SDK video stream，并分别订阅 domain `2` 的 `/sensor/camera/left_eye/color/raw`、`/sensor/camera/right_eye/color/raw`，转换后输出 JPEG。SDK 共享内存视频流没有选择左右眼的参数；只有元数据明确标记了对应眼睛时，才会将环形缓冲帧作为该眼的备用输入，避免把一幅画面伪装成左右两路。
- `vision_capture` 复用已启动的相机流，默认左眼 `camera_left`，可选右眼 `camera_right`。`capture_photo` 等待新帧并保存 JPEG，可用 `image_name` 指定不带扩展名的文件名。`record_video` 后台录制无声 H.264 MP4（5 fps，匹配真机 CPU YUYV→JPEG 实测帧率，`duration_s` 为 1–300 秒，默认 5 秒）。收到 `queued` 后等待 ACP `completed`，按 `action_id` 核对 `info.last_recording`。同一时间只能录一段。`cancel` 取消录像，`stop` 停用拍摄卡，`start` 重新启用，均不改变相机开关。`list` 按时间倒序列出存档，`delete` 使用完整文件名 `name`。默认存档目录为 `/opt/phanthy-motus/data/vision_capture/u1_pro`，`U1_PRO_DATA_DIR` 可覆盖数据根目录，`PHANTHY_CHANNEL_OUTPUT_DIR` 可覆盖回传路径根目录。

## 启动与行为控制

启动时先检查/完成 SDK 授权，然后依次关闭并读取确认 `wakeup`、`wakeup_followup` 和 `visual_behavior`。任一关闭请求失败或读回状态不符，驱动启动失败，不会注册卡片。需要使用时，可通过 `system_controls` 单独或批量重新开启。

这些开关不能停止固件内部 Agent 进程、ROS 服务、安全控制环或已经提交的动作。关闭 `visual_behavior` 用于停止固件自主视觉行为，不会屏蔽驱动显式提交的 expression/head 动作；显式动作可通过对应卡片的 `interrupt` 中断。

授权使用只读挂载的 `U1_PRO_AUTH_FILE` JSON 和同目录 license 文件，或受保护的环境变量。认证文件不得提交到仓库或写入镜像。

## 运行环境

部署需要 host network、domain `20`/`2`/`42` 所需的 ROS 访问，以及对 `/tmp/robo/ipc` 和 `/dev/shm` 的运行时挂载。`/tmp/robo/ipc` 是临时运行态，不应作为持久配置目录；服务端每次打开流都会重新创建共享内存文件。容器需要 ROS Humble 的 CycloneDDS RMW。Docker 构建阶段的 colcon/CMake/C++ 工具仅用于编译本地 ROS 接口；最终镜像还包含运行期 Pillow、NumPy、PyYAML、CycloneDDS 以及 `vision_capture` 所需的 `imageio-ffmpeg` 依赖。

### 媒体编码依赖与镜像体积说明

当前 `ros-base` 基础镜像不包含 `ffmpeg` / `libx264`，而 `vision_capture` 需要将 JPEG 帧实时封装为无声 H.264 MP4，因此运行时镜像通过仓库统一的哈希锁文件 `common/requirements.media.lock`（`--no-deps --only-binary=:all: --require-hashes`）安装自包含的 ARM64 `imageio-ffmpeg` wheel，不新增 apt 图形库依赖，且安装后删除临时锁文件。

该步骤使 `imageio-ffmpeg` 成为本驱动镜像的显式运行期依赖，并带来显著体积增长：与 `agibot/A3`、`lejurobot/kuavo5-w` 使用完全相同的 ARM64 wheel 锁步骤一致，解包后的 `imageio_ffmpeg*` 包目录约 125 MiB（127,944 KiB），压缩层增量约 +61.3 MiB（+64.3 MB）。该体积估算基于当前基础镜像，若更换基础镜像 digest 或其已内置 `ffmpeg`/`libx264`，需重新核实上述前提。

## 本地检查

```bash
PYTHONPATH=ubtrobot/u1_pro python3 -m unittest discover -s ubtrobot/u1_pro -p 'test_*.py' -v
PYTHONPATH=ubtrobot/u1_pro python3 -m unittest discover -s ubtrobot/u1_pro/tests -p 'test_*.py' -v
python3 scripts/check_service_yml.py ubtrobot/u1_pro
```
