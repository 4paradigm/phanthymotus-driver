# 优必选 U1 Pro 驱动

本驱动为 Agent Core 提供 U1 Pro 的音频、相机、动作和系统行为开关卡片。机器人 SDK 控制服务使用 ROS domain `20`，设备音频/相机 topic 使用 domain `2`，Agent Core 使用 domain `42`。

## 卡片

- `mic`：调用 U1 SDK 的音频 `open_stream`/`stream_state`，优先从 SDK 音频共享内存读取；启动时给 SDK ring 1 秒首帧优先窗口，未收到 SDK 帧才切换到设备 domain `2` 的 `/sys/device/audio_in/raw` topic 备用源。驱动按消息采样率、声道和格式转换为统一的 `audio/pcm-16k`，启动时等待首个 PCM 帧；失败会关闭流并报告错误。
- `speaker`：订阅连接到卡片的 `audio/pcm-16k` 输入，优先通过设备 PulseAudio TCP sink 实时播放；`PULSE_SERVER` 环境变量可覆盖默认地址 `tcp:127.0.0.1:34567`。运行镜像中的 `pulseaudio-utils` 提供 `paplay`，设备侧必须开放对应 PulseAudio sink。队列短时满载时施加背压以保留 PCM；播放进程退出或 writer 持续无进展时停止接收并报告错误，避免无限阻塞 ROS 回调。未安装或无法启动 `paplay` 时才尝试已验证可用的 `EnableAudioOut`/`/sys/device/audio_out/raw` 兼容路径；两条路径都不可用时拒绝启动。音量和静音服务不属于本驱动能力。

部署服务使用 `restart: always`，用于主机或 Docker daemon 重启后自动恢复驱动；运维人员手动停止容器后，Docker 会在 daemon 重启时再次启动它。若需临时停用，应通过部署编排管理该服务，而不是依赖 `docker stop` 保持停机。
- `tts`：通过 U1 SDK `play_text` 进行文本播报，支持打断和 ACP 异步完成回报；`stop`/`interrupt` 仅中断本卡提交的 `play_text`，不干扰同队列的 `expression`/`head`/`face_play` 动作。真机音量服务不纳入本驱动能力。
- `expression`、`head`：通过 SDK `play_action` 播放声明的动作名称。动作提交后以 ACP 关联播放结果；`interrupt`/`stop` 会调用 SDK 中断服务。两张卡共享同一个动作执行队列。
- `face_play`：对话神态编排与情绪演出卡片（内部委托复用 `expression` 27 种面部表情与 `head` 5 种头部动作，启用本卡时画布无需再同时拖入 `expression`）。既支持 `list`/`play`/`cancel` 演出 8 种「面部+头部」组合神态（`welcome`、`agree`、`inspired`、`cheerful`、`amazed`、`apologize`、`puzzled`、`farewell`，单次 ACP 关联 ID 顺序完成）及全部单表情/头部动作（内置中英文情绪词解析），也在画布开启智能控制并在卡片设置面板打开 `auto_enabled`（默认关闭，安全 fail-closed）后通过 `x-hooks`（`on_kws_wakeup`、`on_hearing`、`on_thinking`、`on_speaking`、`on_error`、`on_idle`）自动驱动对话神态（默认：聆听→歪头 `tilt`、思考→`thinking`、说话→微笑 `smile` + 长句中段自动续播 `laugh`/`smile`（微笑→大笑一次→持续微笑，单轮最多 20 拍）、异常→摇头 `shake`、长句或无语音回合收尾→开心 `happy`，短句播报时让 `smile` 自然播完不硬切；均可在卡片设置面板修改或关闭）。配合感知 `tts → speaker`（`mouth` 通道）时支持边说边做醒目神态；使用本包原生 `tts`（与 `play_action` 共享 `u1_action` 队列）时，播报期间自动神态让路给固件自带口型，播报结束后不施加 `manual_hold_sec` 锁定，下一轮思考/异常/收尾钩子照常生效。内置状态防抖节流策略（`2.5s`）、基于真机 `interrupt` 实测延迟（`~0.61s`）设定的最小抢占停留（`1.0s`）、带超时的 `x-hooks` 锁获取（`0.25s`，不卡 Agent Core 5s 钩子超时）、多句播报收尾宽限与手动优先仲裁；`cancel`/`stop` 仅打断本卡片触发的动作，不干扰正在执行的 `tts` 或 `head` 动作。
  - **情绪对话 Prompt 强化示例**（工具描述已内置基础引导；若需在接待/讲解类 Skill 中进一步强化，可追加）：
    > 回复带有明显情绪时（欢迎/赞美用 `happy`，幽默大笑用 `laugh`，惊叹用 `surprised`，灵机一动用 `got_it`，抱歉/安慰用 `sad`，被夸害羞用 `shy`，俏皮互动用 `affectionate` 或 `silly_face`，道别用 `good_night`），在说话前或与 `tts.speak` 同轮调用一次 `face_play.play`；平淡事实性问答无需额外调用，由 `x-hooks` 自动兜底。
- `system_controls`：统一控制 `wakeup`、`wakeup_followup` 和 `visual_behavior` 三个固件行为开关。
- `camera_left`、`camera_right`：打开 SDK video stream，并分别订阅 domain `2` 的 `/sensor/camera/left_eye/color/raw`、`/sensor/camera/right_eye/color/raw`，转换后输出 JPEG。SDK 共享内存视频流没有选择左右眼的参数；只有元数据明确标记了对应眼睛时，才会将环形缓冲帧作为该眼的备用输入，避免把一幅画面伪装成左右两路。

## 启动与行为控制

启动时先检查/完成 SDK 授权，然后依次关闭并读取确认 `wakeup`、`wakeup_followup` 和 `visual_behavior`。任一关闭请求失败或读回状态不符，驱动启动失败，不会注册卡片。需要使用时，可通过 `system_controls` 单独或批量重新开启。

这些开关不能停止固件内部 Agent 进程、ROS 服务、安全控制环或已经提交的动作。关闭 `visual_behavior` 用于停止固件自主视觉行为，不会屏蔽驱动显式提交的 expression/head 动作；显式动作可通过对应卡片的 `interrupt` 中断。

授权使用只读挂载的 `U1_PRO_AUTH_FILE` JSON 和同目录 license 文件，或受保护的环境变量。认证文件不得提交到仓库或写入镜像。

## 运行环境

部署需要 host network、domain `20`/`2`/`42` 所需的 ROS 访问，以及对 `/tmp/robo/ipc` 和 `/dev/shm` 的运行时挂载。`/tmp/robo/ipc` 是临时运行态，不应作为持久配置目录；服务端每次打开流都会重新创建共享内存文件。容器需要 ROS Humble 的 CycloneDDS RMW。Docker 构建阶段的 colcon/CMake/C++ 工具仅用于编译本地 ROS 接口；最终镜像还包含运行期 Pillow、NumPy、PyYAML 和 CycloneDDS 依赖。

## 本地检查

```bash
PYTHONPATH=.:ubtrobot/u1_pro python3 -m unittest discover -s ubtrobot/u1_pro -p 'test_*.py' -v
python3 scripts/check_service_yml.py ubtrobot/u1_pro
```
