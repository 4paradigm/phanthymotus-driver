# Jetson 关节与屏幕卡集成部署

Jetson ROS 2 入口在 #687 与 #688 的基础上增加 `screen_media`。这张卡负责图片、视频、绘图和可选的说话联动。只使用这些功能时，画布上无需添加 `expression`。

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

screen_media 的临时 PNG 服务默认使用 SDK 直连 Q1 的本机 IPv4 和端口 15849。可在 config.jetson.yaml 的 screen_media 段设置 image_host、image_port、font_path。Jetson 与 Q1 必须可以通过直连接口互访该端口，本机 MP4 路径必须对 Q1 固件可见。详见 [Q1 screen media](README.md#q1-screen-media)。

说话联动默认关闭。要使用内置说话动画，可在 Compose 启动时设置 `Q1_SPEAKING_EMOTION=speaking`，或修改 `deploy/config.jetson.yaml` 中的 `screen_media` 配置。然后在画布上启动 `screen_media`，通过 `info.speech_effect` 确认 `enabled` 和 `active` 均为 `true`。仅启动容器不会触发表情。

```yaml
screen_media:
  effects:
    on_speaking:
      emotion: speaking
      e_path: ""
      repeat: 0
  idle_e_path: ""
  idle_hold: false
```

`screen_media` 通过 `x-hooks` 接收 Core 的 `on_speaking` 和 `on_idle` 事件，同时由自己的 ROS 2 客户端订阅 Q1 的 `/interaction/tts_status`。普通 Q1 Bundle 提供原生 `tts` 卡。Jetson 专用入口也能观察同一机器人域发布的原生语音状态，但不注册 `tts` 卡。

示例在说话时循环播放内置 `speaking`（3027），语音结束后请求一次 `calm`（3001）。若有自定义动画，清空 `emotion`，将 `e_path` 设置为 Q1 固件能读取的 MP4 绝对路径，保持 `repeat: 0`。`idle_e_path` 指定语音结束后播放的动画，设置 `idle_hold: true` 可循环播放该文件。仓库未内置 A3 动画素材。其他环境变量和事件处理方式见 [Speaking face effect](README.md#speaking-face-effect-opt-in)。

可通过 `Q1_SCREEN_IMAGE_HOST` 和 `Q1_SCREEN_IMAGE_PORT` 覆盖图片服务地址与端口。

默认图片模式使用下列命令。使用 MP4 兼容模式时，在项目 `.env` 中保存 `Q1_SCREEN_MODE=mp4` 和专用身份目录 `Q1_SCREEN_AUTH_DIR`，并在两条命令的 `-f compose.jetson.yaml` 后追加 `-f compose.screen-mp4.yaml`。覆盖文件只负责只读挂载。Dashboard 重新部署会替换服务条目，需要重新应用该挂载。部署细节见 [MP4 兼容模式](README.md#mp4-compatibility-mode)。

```bash
docker compose --env-file .env -f compose.jetson.yaml config
docker compose --env-file .env -f compose.jetson.yaml up -d
```

SDK profile 由 `Q1_ROBOT_IP` 自动生成，并验证路由走直连有线接口；不要挂载任意机器人 profile 覆盖此检查。Core DDS 仍使用固定的本地回环 profile。容器名固定 embodied-primebot-q1，同机部署前须协调该名字的现有使用者。Core 与 Driver 默认同机，注册地址使用 localhost；跨主机 Core 需另行配置注册地址、鉴权和数据域。

## 验收

确认 joints 为 live、22 关节随动，断流后不继续标 live，model 来自实际 Q1 官方模型。expression 确认请求被接受并人工核对屏幕；厂商没有动画完成信号，不宣称播放完成。离线测试不能代替新集成镜像的真机验收。

`screen_media` 和 `expression` 分别使用自己的 PlayEmotion 客户端，在同一驱动内共用一把锁，防止同时发起屏幕请求。请在真机上检查图片、视频、动态文字、绘图和两张卡的切换与恢复。

| 本体 PlayEmotion 能力 | 工作台模式 | 验收重点 |
| --- | --- | --- |
| 现场 v1.0.0.4 仅列出 emotion 和 file | MP4 兼容模式 | 核对专用身份挂载、临时文件传输、逐笔显示和清理。原生 image 请求在此设备上被拒绝。 |
| 本体已支持 image | 原生图片模式 | 核对本体可以获取生成的 PNG 并正确显示。 |

按本体接口和实际显示结果确认能力。仅更新驱动容器内的 SDK 不会升级本体固件。

分别测试 Core 语音事件和原生语音状态。先确认未启动 `screen_media` 时语音不会触发联动，再启动该卡，观察说话、结束恢复、连续播报和打断。停止该卡时应尝试释放自动说话动画，之后的语音应不再触发联动。如果服务繁忙或不可用，可能残留循环动画，重新连接后可执行 `reset`。

用 `screen_media` 在播报期间手动显示内容，检查语音结束时屏幕是否保留该内容。已受理或结果未知的手动请求会抑制新动画，每次循环保护 10 秒，最多 120 秒。无限循环视频持续占屏，直到该卡发起新的手动播放或 `reset`。`expression` 的独立请求不纳入这项保护。若要保留内置表情，请先停用自动联动。

离线命令、具体用例和原始媒体替换方法见 [Q1 screen media](README.md#q1-screen-media)。
