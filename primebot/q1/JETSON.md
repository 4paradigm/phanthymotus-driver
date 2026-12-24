# Jetson 关节与屏幕卡集成部署

Jetson ROS 2 入口在 #687 与 #688 的基础上增加 `screen_media`。这张卡负责图片、视频、绘图和可选的对话状态联动。只使用这些功能时，画布上无需添加 `expression`。

## 工具与归属

- 默认入口保留 upstream 的 battery、姿态预设、麦克风与 locomotion 卡，并提供 joints、model、expression、screen_media。
- Jetson 专用入口提供 joints、其配套 model 资源、expression 与 screen_media，不注册 battery。
- model 为 joints 骨架渲染所需资源，不作为独立贡献申报。官方 URDF 由操作者安装，不随代码或镜像分发。

## 网络与数据前提

关节卡只使用 ROS 2，不包含 iceoryx reader 或双传输仲裁。Q1 必须通过受支持的遥测出口或只读桥接发布 JointStateArray 与 Imu，且与 Jetson 时钟同步。无源数据时显示 waiting/stale，不冒充实时。

Core DDS 固定挂载 `/opt/phanthy-motus/dds-local.xml`。SDK worker 根据 `Q1_ROBOT_IP` 生成仅绑定直连有线网卡的 profile，不替换 Core 的回环隔离配置。

## 配置

在 deploy 目录的 .env 填写：

```dotenv
Q1_IMAGE=填入本集成分支构建的镜像
AGENT_CORE_URL=https://127.0.0.1:15678
Q1_ROBOT_IP=10.1.1.100
Q1_MODEL_DIR=/Jetson实际路径/official-q1-model
```

模型目录应有 q1_v3.urdf。model 只返回 link/joint/origin/axis/limit 等运动学信息，剥离 visual、mesh、collision、inertial。没有模型时返回 missing_skeleton_model，不把通用回退骨架当作 Q1 模型。

默认端口 15748、命名空间 primebot_q1，机器人域 0、Core 域 42，按现场情况调整 config.jetson.yaml。可覆盖 Q1_JOINT_TOPIC、Q1_IMU_TOPIC、Q1_EXPRESSION_SERVICE，消息类型须保持兼容。

`screen_media` 在 Jetson 上用 Pillow 渲染图片、文字和图元，用 FFmpeg 编成短 MP4，经 SFTP 上传到 Q1 本体后调用 `PlayEmotion(type="file")`。播放本体已有的 MP4 只需提供固件可读的绝对路径，无需上传。详见 [Q1 screen media](README.md#q1-screen-media)。

`show_image` 可读取本体 `/home/user/motus_screen/` 下的普通图片文件，不接受子目录或符号链接。网络图片默认禁用，可在 `.env` 的 `Q1_SCREEN_IMAGE_ORIGINS` 中用逗号分隔允许的 HTTP(S) 来源。电脑上的图片可在工作台选择，或用 `show_drawing` 提交 Base64 数据。

可用 `screen_media.font_path` 指定字体。绘图中的文字越界会导致整次绘图被拒绝，请调整位置、字号或字数。

### 对话状态联动

自动表情默认关闭。要试用整套预设，在部署用的 `.env` 中设置 `Q1_SCREEN_EFFECTS=builtin`，再启动容器和画布上的 `screen_media` 卡。只需说话联动时，留空预设，在 `deploy/config.jetson.yaml` 中仅将 `screen_media.effects.on_speaking.emotion` 设为 `speaking`。只启动容器不会触发表情。

在卡片上执行 `info`，查看 `speech_effect` 中的 `enabled` 和 `active` 是否均为 `true`。`hooks` 列出已绑定的事件。`showing` 记录驱动跟踪的内容，包括请求已受理或结果未知的动画。实际画面需要现场核对。

| 事件 | 来源 | 预设请求 |
| --- | --- | --- |
| `on_kws_wakeup` | Core 收到唤醒词 | `open_eyes`（3020）一次 |
| `on_hearing` | ASR 的语音活动检测发现说话声 | `listening`（3026）一次 |
| `on_thinking` | Core 开始推理 | `thinking`（3025）循环 |
| `on_speaking` | Perception 开始播报 | `speaking`（3027）循环 |
| `on_error` | Core 报错 | `confused`（3005）循环三秒 |
| `on_idle` | 回合或播报结束 | 释放自动表情时请求 `calm`（3001）一次 |

若只需部分效果，留空 `Q1_SCREEN_EFFECTS`，在 `deploy/config.jetson.yaml` 中逐项配置。以下示例使用 Q1 本体上时长为 2.4 秒的唤醒短片和内置说话表情。请按实际文件修改路径和时长。

```yaml
screen_media:
  effects:
    on_kws_wakeup: {emotion: "", e_path: "/home/user/wake.mp4", repeat: 1, duration_s: 2.4}
    on_speaking: {emotion: speaking, e_path: "", repeat: 0}
  idle_e_path: ""
  idle_hold: false
```

- 每项选择内置 `emotion` 或本体可读的 MP4 绝对路径 `e_path`。启用整套预设时，YAML 中选好媒体的条目优先，空条目沿用预设。
- `repeat: 0` 表示循环，说话和报错表情只接受这个整数值。报错表情固定显示三秒。给 `on_error` 设置 `duration_s` 会停用该表情，其他联动仍可用。可在 `info.speech_effect.config_error` 查看原因。
- 有限动画如已知单遍秒数，可填写 `duration_s`，数值须大于 0 且不超过 3600。驱动按总时长提前 0.3 秒请求切回空闲，定时至少等待总时长的一半。未知时长时省略此字段，驱动不推测结束时间。
- 空闲动画单独用 `idle_e_path` 指定。默认播放一次，配合 `idle_hold: true` 可循环播放。启动时不会自动播放空闲动画。

`screen_media` 通过 `x-hooks` 接收 Core 事件。部分配置只注册相关钩子和必要的语音、结束事件。它还可以直接观察同一机器人域的 `/interaction/tts_status`。普通 Q1 Bundle 提供原生 `tts` 卡，Jetson 专用入口不注册该卡。同一句话只选一条播报链路，避免同时触发原生 TTS 和 Perception TTS。

联动沿用 A3 的事件处理规则，使用 Q1 自己的动画。仓库未附带 A3 原片，这条链路也没有 A3 的固件心跳，无法自动发现并重播被固件替换的画面。上述映射和时序尚待真机验收。详见 [Conversation effects](README.md#conversation-effects-opt-in)。

### 启动服务

新部署无需设置模式。升级时请检查 `Q1_SCREEN_MODE` 和 `screen_media.mode`，可省略或设为 `mp4`。非空环境变量优先于 YAML。请移除 `image` 等不支持的旧值，否则驱动会拒绝生成视频。

将获授权的 `id_ed25519` 和已核对的 `known_hosts` 放在 Jetson 专用目录 `/etc/phanthy-motus/q1-screen`。可用 `Q1_SCREEN_AUTH_DIR` 指定其他绝对路径，目录应位于 AgentCore 共享工作目录 `/opt/phanthy-motus` 之外。

在项目 `.env` 中配置 `Q1_SCREEN_SFTP_USER`（默认 `motus_screen`）和 `Q1_SCREEN_SFTP_DIR`（默认 `/home/user/motus_screen`）。SFTP 目录须已存在并对应本体播放器的 `/home/user/motus_screen`。

独立部署和 Dashboard 重新部署都会将 Jetson 凭证目录只读挂载到 `/run/q1-screen`。目录不存在时 Compose 会创建空目录，驱动仍可启动。启动时会检查本体 IP、SFTP 账号与目录格式，以及两个凭证文件是否存在。执行不带编号的 `info` 可查看 `mode_config_error` 和 `sftp_config_error`。两者为空仅表示本地配置检查通过。缺少凭证时，需要 SFTP 传输的操作会返回 `request_sent=false`。详见 [MP4 传输配置](README.md#mp4-delivery)。

```bash
docker compose --env-file .env -f compose.jetson.yaml config
docker compose --env-file .env -f compose.jetson.yaml up -d
```

SDK profile 由 `Q1_ROBOT_IP` 自动生成，并验证路由走直连有线接口；不要挂载任意机器人 profile 覆盖此检查。Core DDS 仍使用固定的本地回环 profile。容器名固定 embodied-primebot-q1，同机部署前须协调该名字的现有使用者。Core 与 Driver 默认同机，注册地址使用 localhost；跨主机 Core 需另行配置注册地址、鉴权和数据域。

## 验收

确认 joints 为 live、22 关节随动，断流后不继续标 live，model 来自实际 Q1 官方模型。expression 确认请求被接受并人工核对屏幕；厂商没有动画完成信号，不宣称播放完成。离线测试不能代替新集成镜像的真机验收。

`screen_media` 和 `expression` 共用一个进程、一个 DDS 节点和一个 PlayEmotion 客户端。驱动启动时预热连接，只有画布启用了配置好钩子的 `screen_media` 才会自动切换表情。请在真机上检查图片、视频、动态文字、绘图和两张卡的切换与恢复。

现场 Q1 探索版 v1.0.0.4 的 `PlayEmotion.srv` 仅列出 `emotion` 和 `file`。验收时请核对凭证挂载、临时 MP4 文件传输、逐笔显示和过期清理。仅更新驱动容器内的 SDK 不会升级本体固件。

先确认未启动 `screen_media` 时事件不会改变屏幕。启动该卡后，分别测试 Core 的唤醒、聆听、思考、说话、空闲事件和原生语音的连续播报、打断与恢复。同一事件在 0.5 秒内应去重，聆听不能打断思考、说话或报错。语音结束后有 0.3 秒等待期，新一句播报可取消上一次恢复。

播报中用 `screen_media` 手动显示内容，确认说话结束时内容保留。已受理或结果未知的手动播放会抑制普通联动，每次循环保护 10 秒，最多 120 秒。无限循环视频持续占屏，直到被替换或 `reset`。

例如手动播放两遍视频，保护期为 20 秒。期满后，下一次符合条件的联动可以接管。保护期满或仅收到 `on_idle` 时，驱动都不会切断手动视频。`showing: manual` 会保留到画面被替换或执行 `reset`，此时固件可能已经自行恢复眼睛。只有释放自动动画时才会使用 `idle_e_path` 和 `idle_hold`。

已配置的 `on_error` 可以覆盖手动内容。带 `error=true` 的 `on_speaking` 也会优先触发报错动画。若三秒后仍在显示报错动画，驱动会在仍有语音时切换到已配置的说话动画，其他情况回到空闲。旧定时器不得覆盖新内容。

用 `expression` 手动播放内置表情也享受相同的保护。两张卡的 `reset` 都会请求平静表情并解除手动占屏。停止 `screen_media` 时应尝试释放自动动画，保留手动内容，之后的事件应不再触发联动。如果服务繁忙或不可用，重新连接后检查画面，必要时执行 `reset`。

离线命令、具体用例和原始媒体替换方法见 [Q1 screen media](README.md#q1-screen-media)。
