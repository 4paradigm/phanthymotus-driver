# Noetix Bumi driver

The bundle exposes Bumi sensor, locomotion, audio, camera, motion-state, and independent sound-direction cards. The direction card is implemented in `direction_card.py`; the other cards remain in `device.py`.

## `mic` and `sound_direction`

`mic` publishes mono PCM `AudioChunk` messages on `/<namespace>/mic/audio`.
`sound_direction` is the only direction card. Its canvas output is
`std_msgs/msg/String` on `/<namespace>/sound_direction`, declared as
`sensor/sound-direction`. Like `sensor/pose2d`, it has a specific canvas type
with the standard String transport; it is not a generic `data/json` port.
**The `/<namespace>/sound_direction` topic name is the contract ASR uses to
find its direction input — renaming it disconnects wake direction.** The
monitor shows the observation as plain data. The angle uses the robot frame:
front 0°, **left positive** (counter-clockwise, REP-103 — the same sign as
the locomotion `vyaw` command), right negative, rear ±180°. A source at
front-left reads about +45 and passes straight to a `vyaw` turn with no
negation. The observation reports `state: "fresh"` and the exact `angle_deg`
for ASR and display, with
`angle_convention: "robot_front_0_left_positive_ccw"`, `audio_window_start_us`,
`audio_window_end_us`, and `timestamp_ms`.
After activity stops it publishes `state: "no_event"`; if updates disappear,
the driver publishes `state: "stale"` after two seconds. Latest-mode viewers
retain the previous reading with that explicit state. No-event/stale messages
are not valid ASR observations. Driver repeats terminal states every 500 ms,
including no-event before first activity, so late readers or a lost
best-effort packet do not leave an old reading marked fresh.

The worker's `audio_msgs/msg/SoundDirection` stream is internal, on
`/<namespace>/_internal/sound_direction`. Only the public observation topic
is declared by the card, so monitoring shows one `sound_direction` window.

The two capture workers use the SDK frame timestamp as their common capture
clock only when it has a Unix-microsecond shape. `mic` stamps each chunk with
the first frame's time; the direction window ends after the final frame's last
sample. Invalid timestamps leave the audio stamp unset and direction window
at zero, so ASR cannot mistake publication time for capture time. The SDK
clock's meaning still requires verification on Bumi. Simultaneous readers were
verified on Bumi with commit cc2c1e2; this capture topology is unchanged.

Lifecycle follows the same contract as the other sensor cards: the driver
spawns the direction worker at boot and tears it down on driver shutdown,
a config save, or a failed worker start. The canvas `start`/`stop` actions
are status replies — they never spawn or kill the worker — so stopping
intelligent control leaves both direction streams running. No special canvas
start call is required to view the sensor.

A worker that dies mid-session is **not** revived by `start`/`stop`/`info`;
restart the driver to bring the stream back. A config save restarts the
worker only while it is running; on a dead worker it just writes the
settings.

Set the one shared parameter from the direction card's left-list gear.
Saving it restarts a running direction worker and waits for it to become ready.
If stopping the worker times out, the previous settings file is restored and
no replacement worker is spawned. If settings recovery also fails, the error
reports the file and running parameters separately.

| Parameter | Default | Effect |
| --- | --- | --- |
| `sensitivity` | `normal` | How loud a sound must be to count as someone speaking |

Environment presets:

- **普通环境** (`normal`, default) — 日常室内使用，优先识别正常音量说话。
- **嘈杂环境** (`noisy`) — 风扇或环境噪声较大时使用，需要更靠近或更大声说话。

The publish throttle is fixed at 100 ms (about 10 updates per second) and
is no longer operator-adjustable. Gate thresholds per preset live in the
engineer appendix below.

### 旧 settings.json 迁移

The legacy 5-key file at `/opt/phanthy-motus/data/bumi/sound_direction_settings.json`
(`onset_level` / `onset_ratio` / `burst_level` / `burst_ratio` /
`update_interval_ms`) is still read after upgrade: it maps **in memory** to
an environment preset (`onset_ratio` <2.25→normal, otherwise noisy) and is never rewritten — the file keeps its old shape until
the operator saves the config once. `update_interval_ms` is dropped; the
throttle stays at 100 ms regardless of any hand-tuned 50/300 value.

旧三档值 `high` / `normal` 映射为 `normal`，`low` 映射为 `noisy`，
读取设置文件和接收配置请求时都会兼容转换。读取不回写，保存会写入新值。
升级后请在齿轮面板重新选择并保存一次，将画布保留的旧值更新为新值。

Rolling back to an older image: before the first config save the old image
reads the legacy file as before; after a save the old key-set check falls
back to defaults silently. Legacy key names sent to `config` are rejected
(`invalid_parameters`). Keys saved in a canvas config are dropped by the
platform, not migrated.

### 工程师附录：门限映射表

```
SENSITIVITY_GATE_PARAMS = {
    "normal": {"onset_level": 10.0, "onset_ratio": 2.0, "burst_level": 15.0, "burst_ratio": 4.0},
    "noisy":  {"onset_level": 20.0, "onset_ratio": 3.0, "burst_level": 30.0, "burst_ratio": 6.0},
}
UPDATE_INTERVAL_MS = 100
```

Preset meaning is defined by this table, not by the panel wording. The
noisy preset doubles both absolute level floors and raises both background
ratios by 50% compared with normal. Sensitivity
only adjusts how easily sounds trigger; it does **not** remove fan-noise
false angles (known, unfixed).

The card first loads a complete, valid per-robot calibration from
`/opt/phanthy-motus/data/bumi/sound_direction_calibration.json`, then tries the
packaged `resource/sound_direction_calibration.json`. Each file must contain
`front` and `right`, each with three finite values of magnitude at most 24.
Each vector must also have a norm of at least 0.5 samples, matching the
estimator's minimum meaningful delay signature; a near-zero override falls
back to the packaged calibration. The existing condition-number limit still
rejects nearly collinear vectors.
The two files are never mixed. The packaged file was copied unchanged from
the calibrated Bumi host `ubuntu` on 2026-10-14, at the per-robot path above.
Its SHA-256 is `89813968f99881310d5f49ca748d48303dfadfd27e550893d27f1023e5fc660a`.
The direction card is registered by default; without
a valid file, `start` and `info` report it unavailable instead of starting a
silent worker. On 2026-10-14, the operator confirmed that this calibration
can be shared between Bumi robots. This portability confirmation is supplied
by the operator; the repository's tests validate file geometry and loading,
not physical direction accuracy.

For existing canvas projects, remove the old `sound_direction_control` card,
remove/re-add `sound_direction` and ASR, and reconnect the dedicated direction output
to the ASR direction input (and mic to the audio input). This replaces saved
typed ROS or `/events` topics; update Driver and Perception together for the standard
sensor transport. The canvas type remains `sensor/sound-direction`.
Update Core once for this migration to remove its old custom ROS decoder.
Calibration actions have been removed; update the packaged file through a reviewed change, or use
the per-robot override as an emergency measure. The previous
`/<namespace>/mic/sound_direction` stream is no longer produced.

Run local tests from the repository root with
`python -m pytest noetix/bumi/tests -q`.
The driver image builds its bundled `audio_msgs` definitions, including
`SoundDirection`, over a pinned ROS base image. It does not require a new
`ros-base` release from the main repository. The canvas/ASR path does not require
`SoundDirection` in Agent Core or Perception. Legacy typed consumers still
need the matching message definition.

The published-image [size measurement](review-evidence/image-size-2026-10-14.md)
records a 2,088,960-byte increase in summed history-layer size over the earlier
release without the local interface overlay; the ROS overlay and import-check layers account for
1,146,880 bytes. Both measured images use the same ordered base layers, matching
this robot's cached `ros-base:latest` and the pinned digest. The report separates
Docker size accounting from actual disk consumption and includes raw evidence.

The internal `/<namespace>/_internal/sound_direction` stream uses the bundled
`audio_msgs/msg/SoundDirection`. The Driver itself
builds that definition; the standard sensor observation is a separate topic
so there are never two ROS types on one topic.

For the migration release, record the immutable image digests for Bumi,
Perception, and the compatible Core.
Confirm a direction event reaches the ASR input and the canvas viewer on the
target robot, including no-event/stale states. Keep the release check open
until those published-image and robot checks pass.

## App 图传与 Phanthy Camera Card

Bumi 的官方 App 图传服务 `noetix-video-capture.service` 会占用 RealSense。
因此，官方 App 图传与本 Driver 的 `camera` / `depth` Card 不能同时使用。

要让 Phanthy Dashboard 直接调用相机，设定
`plugins.camera.disable_vendor_capture_service: true`（提供的 Bumi 配置已
开启）。Driver 在初始化相机前，会利用部署配置中的宿主机 PID namespace 和
特权能力，在机器人宿主机执行：

```bash
systemctl disable --now noetix-video-capture.service
```

该设置会跨机器人重启生效：Phanthy 的 `camera` / `depth` Card 优先使用
RealSense，但官方 App 图传不可用。操作失败只会记录日志，不会阻止其他 Bumi
Card 启动。

要恢复官方 App 图传，请在机器人宿主机显式执行：

```bash
sudo systemctl enable noetix-video-capture.service
sudo systemctl start noetix-video-capture.service
```

## `camera` / `depth` 声明自己的镜头参数（`motus.camera/1`）

两张卡片的 `info()` 各带一份 `camera_info`。消费者按**自己绑的那个话题**去查，
不是按位置、也不是按上游卡片名。`depth` 在发布前通过
`rs.align(rs.stream.color)` 重投影到 RGB 像素网格，因此它与 `camera`
声明同一个 `id` 和同一组 RGB 内参。这是 VOP 的 RGB 检测框能直接查
深度像素的前提；仅仅让两路都是 640×480 并不够。

为什么需要它：深度图里没有任何几何信息 —— 640×480 个数字，每个是一段距离，没有
一处说明镜头有多宽。而据此做的决策是米制的（"我 0.4 m 宽的肩膀过不过得去"），所以
某处必须把像素列换算成横向偏移，那一步用的就是水平半视场角。这个数填错**不会报错**：
它让机器人拒绝过门，而深度图同时报告前方通畅 —— r1_sz 上这个症状被当成跟踪问题查过
两次。

**参数优先取运行时内参。** 相机子进程在 `pipeline.start()` 之后从 RealSense 拿到
真实的 `fx/ppx/畸变系数`，打印一行 `[camera_subprocess] INTRINSICS {...}`，父进程
那个本来就有的 stdout 转发线程认这个前缀并存下来（这一行也照常留在 `docker logs`
里）。声明里于是带 `K`，`source` 是 `derived-from-K`。

**手册数只是兜底，而且彩色那路不能直接用手册的数。** D435i 的 RGB 传感器是 16:9，
驱动开的是 640×480（4:3）—— 这一档保垂直裁水平，所以真实水平视场比手册上的 69.4°
窄三成左右。`camera_specs.py` 因此按宽高比换算过一次，并把 `source` 写成 `manual`
而不是 `vendor-spec`：那是一个在 Intel 写下的数之外多走了一步算术的值。对齐后的
深度输出也使用这个 RGB 兜底值，而不是原始深度镜头的 87°。

相机没起来时走兜底 —— 声明必须在不串流时也答得出来，这是消费者能在 `start` 时就
降级（而不是一帧一帧地发现问题）的前提。

镜头换了必须重来一遍：`phanthymotus/actucore/tools/measure_fov.py`。

`camera` / `depth` 的 `camera_info.vendor.body_mount` 同时声明静态机身外参
（`motus.camera_mount/1`，`mode: "static"`，`parent_frame: "base_link"`，
`origin: "ground_projected"`，`accuracy_validated: false`），默认读取
`config.yaml` 中 `plugins.camera.calibration.camera_to_body` 的实测位姿
（离地 0.9 m、下倾 10°）供 Navi 3D 机身投影与地面滤除使用；可通过环境变量
`CAMERA_BODY_FRAME` 覆盖 `parent_frame`（非 `base_link` 时不自动声明 `origin`）。

`camera` / `depth` 的头部时间戳由 RealSense 采集时刻映射到 `host_realtime`
（`camera_specs.CaptureClock`，复用 `visual_odometry_contract.ClockMap`）。映射不
成立的帧**整帧丢掉**，不会退回到达时间冒充采集时间；连续丢 10 帧且故障属于「域变了
／时钟重置／漂移超出传输窗口」这类使映射本身失效的，就重建 `ClockMap` 重新对齐
（和 `visual_inputs.py` 的做法一致），否则一次抖动帧就会把它的传输延迟烙进之后所有
时间戳。深度流沿用彩色流的 offset，这样同一帧组里两条流的真实时差不会被抹成常量偏置。
丢帧在 `docker logs` 里按首次/每 100 次限流打印，300 帧一次的状态行也会带
`clock drops color=<丢帧>/<重对齐> depth=…`。

## `vision_capture` card

Persistent RGB photo/video capture, with the card/action names and file layout
from Q5 PR #220. This replaces `state_record`; existing workflows must select
the new card. State scopes, JSON snapshots, labels and interval logging are no
longer supported. Historical files under `/opt/phanthy-motus/data/bumi/state-records`
are left untouched.

- `start`: immediately return the actuator lifecycle marker `ready`. Camera
  readiness is checked by the photo/video actions, not canvas activation.
- `capture_photo`: save one current RGB JPEG.
- `record_video`: asynchronously save an MP4/H.264 video; `duration_s` is
  an integer from 1 to 30, default 5 seconds. `include_audio: true` (default)
  includes microphone AAC audio. Set `include_audio: false` for video only.
- `info`: return storage directories, camera/frame freshness and active recording.
- `stop`: immediately return lifecycle `idle` and request cancellation. If a
  recording exists, `cancellation_pending=true` means cleanup is still running;
  ACP/`info.last_recording` reports the terminal result. This does not stop the
  camera/mic or “finish early and save”. Bundle shutdown separately waits for cleanup.

Bumi reuses its existing 640x480 JPEG topic `/<namespace>/camera/color`.
A recent cached frame is used for a photo; if none is available or it is older
than 3 seconds, capture waits for a fresh frame (up to 5 seconds per wait).
Recording subscribes to the existing timestamped JPEG producer. It maps source
timestamps onto the output frame clock, repeating missing frames instead of
accelerating playback. A camera gap over one second fails the recording.
Optional audio uses `/<namespace>/mic/audio_recording`, published by the existing
mic process with host chunk-end stamps. No second SDK capture client is opened.
The original mic topic keeps its SDK timestamp contract; SDK audio at a different
sample rate is resampled to the declared 16 kHz instead of changing playback speed.

Default persistent output:

```text
/opt/phanthy-motus/data/vision_capture/
  photos/IMG_20260903_143025_123456.jpg
  videos/video_20260903_143025_123456.mp4
```

Names use local date, time and microseconds, with no label or counter.
`deploy/service.yml` already mounts `/opt/phanthy-motus/data` from the robot
host at the same path. Download files from that host and open them in a normal
image viewer/video player. The MCP card returns paths, not a browser preview
or a download server.

Photos return `ok`, `media_type`, `file_path`, `captured_at`, `frame_age_s`.
Photo failure returns `CAPTURE_FAILED` without creating a JSON sidecar.
Video requests return `state=queued` and an `action_id`; completion/failure/
cancellation is sent to `AGENT_CORE_URL/api/acp/complete` (default Agent Core
URL: `https://localhost:15678`), matching Q5's ACP contract. Only one video
recording may run at a time. `info.last_recording` retains its terminal result.
A callback delivery failure is logged; it does not delete a successfully saved video.

Configuration is under `plugins.vision_capture`: `output_dir`, `fps`
(output fps, default/max 15), and `max_duration_s` (default/max 30). The existing
Dockerfile installs FFmpeg and copies the recording module with the driver source.
The recorder uses host timestamps for software synchronization and exposes the
file path only after encoding.

## `live_stream` card

Pushes a camera and a microphone to any platform that gives out an RTMP push
address (Huya, Xiaohongshu, Bilibili, ...). Implemented in `live_stream.py`.

On the canvas, connect `camera` (`image/jpeg`) and `mic` (`audio/pcm-16k`)
into `live_stream`, and enter the platform's full push address — server plus
stream key, e.g. `rtmp://<server>/live/<key>` — in the card's settings
(`rtmp_url`, a password field excluded from exported solutions).

- `start`: subscribe to the connected inputs. Does **not** go live.
- `go_live`: start one ffmpeg (H.264 + AAC, FLV) to the saved address. Returns
  `live` once ffmpeg has stayed up for 3 seconds, or the redacted ffmpeg error
  if the platform rejected the address or key.
- `end_live` / `stop`: stop the stream (`stop` also drops the subscriptions).
- `info`: `state` (`idle` / `live` / `error`), `duration_s`, and the age of
  the last video frame and audio chunk.

`go_live`, `end_live` and `info` are agent-callable, so the agent can start a
broadcast when asked to. The address itself is only a card setting.

Video runs at `plugins.live_stream.fps` (default 15) with the latest frame
repeated when the camera is late; audio is padded with silence when the mic is
late, so the two stay in sync. A camera silent for 10 seconds ends the stream.
The address is on ffmpeg's command line, so it is visible to anyone who can
list processes on the robot — the same people who can read the card settings.
Confirm picture and sound from the platform's viewer side; `live` only means
ffmpeg is sending.

## New cards

### `motion_state`

Passive, read-only whole-body motion telemetry from `HighController`. The card has no action parameters or execute button. Its single JSON output combines the former summary and joint views:

- current activity, workmode, protection flag, body orientation, angular velocity, linear acceleration and whole-body joint activity statistics;
- active motor faults whose codes are documented by Noetix;
- position, velocity, torque, temperature and raw error value for all 21 joints.
- ROS2 output: `/<namespace>/motion/state`, JSON.

The default polling and topic publication rate is 2 Hz (`poll_interval_s: 0.5`).
Motion activity uses a configurable joint-speed threshold, defaulting to
`0.15 rad/s`. Only motor error codes explicitly documented by Noetix are
classified as faults. Undocumented non-zero raw values are not shown in the
documented fault list and remain available only in each joint's raw `error`
field for device-side verification.

Every published state identifies `Noetix HighController/CycloneDDS` as its source and includes a freshness flag. It deliberately excludes battery data, which belongs to the existing `battery` card. The SDK does not expose world-frame position or translational velocity, so the card reports only documented IMU and joint measurements and does not invent odometry.

The same card also publishes the IMU's angular velocity as **`motus.odom/1`** on
`/<namespace>/state/odom` (format `state/odom`), at **10 Hz** — its own loop, not
the 2 Hz joint poll. 2 Hz would land exactly on navi's 500 ms observation window,
so half the samples would read as stale and a consumer would alternate between
using odometry and not. `info()` carries the `odom_interface` declaration; the
shape lives in `odom_spec.py`, outside `device.py`, so it can be asserted without
rclpy (`tests/test_bumi_odom.py`).

**`vx`, `vy` and `vz` are `null` in every sample, and are not in `provides`.**
There is no body-frame speed anywhere in `HighController`. Reporting `0.0` would
be a different claim — that the robot measured itself standing still — and it is
the claim that makes a consumer's stuck detector ("commanded 0.3 m/s, measured
nothing, therefore we have hit something") fire on every step. So:

- anything that needs a measured translational speed **cannot work on Bumi**,
  and that is the robot's limitation, not a fault to go looking for;
- a navigation policy falls back to predicting its own motion from the commands
  it sent, with the process noise widened accordingly;
- `wz` — the axis such a policy leans on hardest, because self-rotation is the
  main reason a target moves across the image — **is** measured.

`pose` is `null` and `pose_drift` is `none` for the same reason: there is no
position to report, which is a different statement from a position that drifts.

### `loco_servo` — 底盘的流式速度控制

1. 在画布搜索 `loco_servo`，把 Navi 的 `cmd`（端口 0，`control/velocity`）接到本卡。
   只接一路，不能接头部端口。启动返回的 `topic_in` 应与 `info` 一致。卡片会拒绝
   头部速度端口和 `_head` 来源。Core 的常规帧无需补齐可选声明。若直接在 ROS 帧顶层或
   在 `control_interface` 回显里声明 `frame`、`frame_id`，均须为 `base_link`。
   格式、模式、轴序及线速度、角速度、时间单位不得相互冲突或与本卡不符。
   容器有 HighController 时默认注册，旧挂载缺 `plugins.loco_servo.enabled` 时同样注册。
   每次进程启动都使用 `dry_run=true` 和 `require_standing=true`，不会把旧挂载中的
   `false` 或 `confirm` 当作实控授权。显式 `enabled: false` 继续关闭。开关只接受布尔值。
   配置段、开关、频率或标定值无效时会告警并禁用本卡，其他卡片继续加载。
   注册和启动容器不会执行移动。
2. 先保持卡片配置 `dry_run=true`。启动后查看 `info` 的 `topic_in`、`control_interface`
   和 `last`。车身半宽 0.21 m，半长沿用原有前后各 0.12 m 的包络，手臂自然下垂。
   空跑时合法帧增加 `applied`，`published` 应为 0。运行时改开关立即清除旧目标，
   启动、恢复和配置变化同一毫秒内的帧均拒绝，需收到下一毫秒或之后的新帧才重新输出。
   关闭空跑或姿态保护需要操作员单次确认，见下文。实机使用应保留姿态保护，
   事先取得动作授权并核实现场安全。
   模型只可查询和暂停，恢复、启动、停止和设置由操作员在画布执行。
   Core 在启动或暂停前可能自动下发保存的配置。若被拒绝，MCP 会返回配置错误，
   已运行的速度流会先暂停。若制动也失败，错误同时包含配置拒绝原因和制动异常。
   先核对 `info` 和故障信息，再修正卡片设置。
3. 核对 Navi、观测源和驱动的 Unix 毫秒时钟。指令或观测时间超前 1 ms 就会拒绝。
   本机型尚无实测时钟偏差上限，允许未来时间戳会延长速度指令的有效期，因此
   `future_tolerance_ms` 保持为 0。看 `info.clock_rejections` 和 `last_clock_rejection`
   中的 `driver_ms`（驱动时间）、`lead_ms`（超前的字段和毫秒数）定位时钟问题。
   其中一个时间戳缺失或无效时仍拒绝整帧，同时记录另一个有效时间戳的超前量。
   若驱动系统时间回拨，回拨前发出的帧可能显示时间超前，正在输出的速度会归零。
   先核对三方时钟，等时间一致且收到新的有效帧再观察。指令时限取上游 `ttl_ms`
   与本卡 `max_command_ttl_ms`（300 ms）的较小值，观测有效期还可能进一步缩短它。
   300 ms 沿用本卡的断流看门狗周期，不代表真机已验证此时限的停车性能。
4. 验证顺序为单轴、分轴归零、全零、断流、暂停和恢复。按原始速度限值检查，
   非零从零限步，零轴立即归零。50 Hz 是重发线程的调度目标。开启姿态保护时，
   每次非零输出前都读取工作模式。查询慢会降低实际发送频率，甚至使整帧过期。
   读取前后均检查有效期，指令或观测到期时发零。模式查询由单独的线程执行，
   同一时间最多查询一次，另保留最新一条等待检查的输入。串行订阅收到合法零速、
   操作员暂停、上游断流到期时，都无需等待查询返回就会请求制动。
   已失效的查询晚返回不会恢复旧速度。若 SDK 一直不返回，停卡再启动仍会等待
   原来的查询退出才可重新检查非零运动，避免创建更多阻塞线程。
   等待模式检查时已过期的输入会在读取前丢弃。实控输出沿用仲裁结果的单调时钟截止时间，
   取得发布锁并完成限频等待后若已到期，禁止发出非零指令并请求制动。已进入 SDK 的
   同步发送不能被本卡撤销，若返回时已到期，会立即请求发零并报告 `DROPPED`。
   通过 `info.last.source` 及 `info.last.seq` 核对帧来源和序号。
5. 发送异常看 `output_fault`。故障期间可以开启空跑、姿态保护和仅旋转，不能关闭保护。
   运行中的实控流收到 `pause` 仍会尝试制动。即使此次发零成功，故障未解除时
   `pause` 和 `info` 都返回 `error`。
   `stop` 即使发零失败也会断开订阅和重发线程。排查后再次 `stop` 会重试先前失败的
   零速，即使期间已切到空跑。只有成功停止后才能重新启动，`resume` 不能解除故障。
   发送计数仅说明 SDK 调用返回，不能证明底盘已停稳。本次改动只做离线验证。

**区分订阅与当前输出**。原有 `start` 和 `resume` 回执中的 `running` 表示订阅已启用。
查询 `info.state` 时，只有实控存在有效非零目标才显示 `running`。空跑、等待模式检查且
没有有效目标、零速或租约到期时显示 `ready`，结合 `message` 和 `activity` 判断原因。
`last` 是上次帧处理或看门狗事件的记录。即使上次帧曾获准输出，查询时也可能已到期。
查询本身不发送指令，`ready` 不能确认已停稳。故障、暂停和停止分别显示 `error`、
`paused` 和 `idle`。

**检查模式读取和重发延迟**。从 `info.mode_refresh` 读取以下统计。开始新订阅时重置，
若旧查询仍阻塞，`busy_ms` 继续显示该线程的占用时长。没有样本的时间值为 `null`。

| 字段 | 含义 |
|---|---|
| `target_hz`、`skipped_ticks` | 调度目标，以及实控非零目标因模式检查正在进行或已排队而跳过的重发次数 |
| `superseded_inputs` | 等待或进行模式检查时被新输入替代的旧帧数，首次运动前也会统计 |
| `busy_ms`、`last_read_ms`、`max_read_ms` | 当前模式线程忙碌时长，以及最近和最长一次已结束的模式检查耗时，单位为毫秒 |
| `last_nonzero_gap_ms`、`max_nonzero_gap_ms` | 连续两次非零速度调用成功返回的最近和最长间隔，单位为毫秒，中间发过零速的两次调用不计 |

若持续丢帧或重发稀疏，先暂停并核对这些数据、`last` 和控制器状态。
尚无对应真机的可接受重发间隔实测值，不应关闭姿态保护或延长有效期来维持输出。

订阅一路 `motus.control/1` 的 **twist**（6 维 `[vx, vy, vz, wx, wy, wz]`，机体系，
m/s 与 rad/s）驱动底盘。六轴属于同一个 `base` 组，两类单位由 `units` 分别声明。
给 actucore 的 `navi` 这类策略用 —— 它们一秒发十个速度，
并且不等每一个的回答，而 `loco` 是调用形态：一次 `tools/call` 一个动作，对人和 LLM
是对的，对策略是错的。

`vz` / `wx` / `wy` 在 descriptor 里钉成 `lower == upper == 0`。一个以为自己在指挥
垂直运动的策略会被**响亮拒掉**，而不是三分之一的输出凭空消失。

**和 R1 的同名卡片有两处结构性不同**，都在 `loco_servo.py` 的文件注释里：

1. Bumi 的 `publish_cmd` 收的是归一化的 `[-1, 1]`，不是 m/s，所以这张卡片自己做
   换算 —— 见下面的标定；
2. Bumi 的指令**不驻留**（R1 的 `Move(..., True)` 会一直走到 `StopMove`），所以
   卡片按 50 Hz 的目标调度重发线程，保持期间**持续发零**。

**仲裁**：`loco`、`stand_up_lie_prone`、`semantic_action`、`action_recording` 里
任何一个动作都会先把这张卡片暂停 —— 后三个还会把 `workmode` 从正在跑的流底下换掉。
反过来，`loco` 有动作在飞时这张卡片拒绝启动。人和 LLM 的显式指令优先于正在跑的
策略，这个方向不能反。

姿态门槛是 `workmode == 2`（walking），**每条非零指令都检查**。速度标定仅覆盖腿部行走，
因此全身行走 `workmode 3` 同样会被拒绝。接线启动时不要求机器人已经站起。

#### 保存设置与单次确认

画布保存项 `configSchema` 允许切换 `rotate_only`，只允许开启 `dry_run` 和
`require_standing`。设置提交后立即生效。Core 可能在启动、暂停、恢复前重放已保存的行，
因此 `confirm`、`confirmation_id` 和单次设置对象 `config` 只出现在请求定义 `inputSchema` 中。
模型只可查询和暂停，不能申请标识、放宽保护或恢复运动。

旧版若保存了 `dry_run=false` 或 `require_standing=false`，先在旧共享行和实例设置中
将两项恢复为 `true` 并保存。旧扁平请求和只带 `confirm=true` 的嵌套请求均不能解除保护。
先在画布启动空跑，用 `info` 确认输入、方向、速度和姿态。已有实控订阅须先暂停。
取得当次实控授权后，操作员通过受信任的 MCP 入口向 `loco_servo` 分两次发送
`tools/call` 请求。以下是请求中的 `arguments`，请勿将它们保存为卡片设置。

第一步，为当前订阅申请一次性确认标识。核对响应中的话题 `input`、开关 `config` 和
有效期 `expires_in_ms`，此时开关未改变，`info` 也不会返回标识。

```json
{"action":"request_confirmation","config":{"dry_run":false,"require_standing":true}}
```

第二步，核对无误后在 30 秒内用返回的 `confirmation_id` 替换占位符，原样提交相同的
`config`，并在顶层填写布尔值 `confirm:true`。不要混用顶层和嵌套开关。

```json
{"action":"config","config":{"dry_run":false,"require_standing":true},"confirm":true,"confirmation_id":"<本次响应中的标识>"}
```

检查回执 `ok=true` 和 `info.dry_run=false`。暂停中的订阅仍须由操作员恢复，只有后续新帧才有资格执行。
提交一次即作废，失败也须重新申请。再次申请、其他配置请求、启动、暂停、恢复、显式接管、
故障或停止都会撤销待用标识。标识只防止旧请求被重复使用，不能代替入口身份验证和动作授权。
恢复空跑可直接发送 `{"action":"config","dry_run":true}`。停止、启动失败或驱动重启后
恢复空跑和姿态保护。暂停与恢复仍属于同一订阅，若 Core 重放了安全设置，则按重放结果执行。

#### 公共控制器依赖

Bumi 依赖 [#1062](https://github.com/4paradigm/phanthymotus-driver/pull/1062) 中的
`ControlSink.validate()`、`rearm()`、`reject_raw_bounds=True` 和单调时钟截止时间
`Outcome.expires_at_ms`。先合入 #1062，再对照主线核对公共控制器、测试与开发文档并复测。
本卡使用只读预检筛除无效请求，重新接收时保留序号及仲裁历史，按限步前原始速度执行硬限，
并在发送锁内复核同一次仲裁的截止时间。

#### 标定 `loco_servo`

`config.yaml` 里 `loco_servo` 下那七个数描述的是**这台底盘的速度空间**。
2026-10-09 已完成真机标定，当前为 `calibration_source: measured`；首次接入完整
navi 流水线时仍保留 `dry_run: true`，用于核对视觉控制方向。标定方法如下：

| 量什么 | 怎么量 | 填到哪 |
|---|---|---|
| 满舵前进速度 | 关掉 `dry_run`，用 `loco` 的 `move` 发 `vx=1.0, duration=3`，卷尺量走了多远，除以实际走动秒数 | `full_scale_vx_mps` |
| 满舵横移速度 | 同上，`vy=1.0` | `full_scale_vy_mps` |
| 满舵转向角速度 | `vyaw=1.0, duration=4`，数转过几圈，`圈数 × 2π ÷ 秒数` | `full_scale_wz_rads` |
| 前进死区 | 从 `vx=0.05` 起每次加 0.05，第一个真的让机器人挪动的值 | `min_vx_mps`（乘上面量到的满舵值换算成 m/s） |
| 横移死区 / 偏航死区 | 同上，`vy` / `vyaw` | `min_vy_mps` / `min_wz_rads` |
| 行进中的偏航死区 | 一边 `vx` 走一边加小 `vyaw`，第一个看得出转向的值。R1 上这个数比站立时小 **20 倍** | `min_wz_moving_rads` |
| 机身宽度 | 卷尺量手臂自然下垂时的最大宽度，取一半 | `loco_servo.py` 的 `FOOTPRINT_HALF_WIDTH`，并把 `footprint.source` 改成 `measured` |

本机实测值：

| 参数 | 实测值 | 原始结果 |
|---|---:|---|
| `full_scale_vx_mps` | `0.55` | `vx=1.0` 两次均约 165 cm / 3 s |
| `full_scale_vy_mps` | `0.20` | 可靠三次 58、68、52.5 cm / 3 s，均值约 0.20 m/s |
| `full_scale_wz_rads` | `0.83` | 正向 0.876、反向 0.831 rad/s，取较慢方向 |
| `min_vx_mps` | `0.25` | 归一化 0.40 无位移、0.45 有位移；0.45 × 0.55 |
| `min_vy_mps` | `0.12` | 归一化 0.55 静止、0.60 有效；0.60 × 0.20 |
| `min_wz_rads` | `0.33` | 静置后归一化 0.35 无效、±0.40 有效；0.40 × 0.83 |
| `min_wz_moving_rads` | `0.25` | 行进时 0.25 接近基线、±0.30 明确转向；0.30 × 0.83 |

**这些数错了不会报错**：满舵值填得偏小会使换算后的归一化命令偏大，机器人会
走得比策略要求的快；死区填零则策略的小幅修正会被接收、计数、然后什么都不发生。

`footprint` 的出错方向是单边的（以为自己更宽只是多减速，以为更窄就是把肩膀送进
门框），所以默认值刻意偏宽；死区不是，所以它宁可声明成估计值也不写零。

## Direct action cards

The former `switch_mode` tool is split into three user-facing cards. Internal
`enable`, `ready` and `walk` transitions are completed automatically and are no
longer exposed as user choices:

- `stand_up_lie_prone`: `stand_up` from a face-up lying pose, or `lie_prone`
  from a stable standing pose into the prone storage posture;
- `semantic_action`: wave, handshake, cheer, three dances and wipe-tears;
- `action_recording`: start recording, finish and save a recording, or play a
  saved recording by `recording_id`.

Every result reports the automatically executed preparation steps, the observed
workmode, whether the requested action start was confirmed, plain-language
safety requirements and the fact that the SDK cannot verify the robot's real
physical pose. An observed target action mode returns `running`, not
`completed`, because mode feedback does not prove the physical motion has
finished. If any preparation or action enters protection mode, the card stops
the sequence and tells the user to restart, place Bumi face-up on a flat,
non-slip surface with a clear 3 m × 3 m area, and then use `stand_up`.

`semantic_action.reset` exits or interrupts an active semantic action and
returns the robot to workmode 2 (`walking`). It is accepted only from semantic
action workmodes, or treated as a no-op when already walking. It never promotes
disabled, enabled or ready modes into walking because the SDK cannot verify the
physical pose.

`stand_up` is accepted only from disabled or enabled mode and its description
requires the operator to place the robot face-up before calling it. `lie_prone` requires
the operator to confirm stable standing through the card instructions and is
accepted only from walking mode. These
guards prevent a standing robot from receiving the get-up trajectory.

`play_recording` remains `running` after play-teach mode is observed. The SDK
does not document a physical playback-completion event, so the driver does not
send `WALK` on a guessed timeout. After visible completion, or to interrupt
playback, use `action_recording.stop_playback`; it is accepted only from
play-teach mode and confirms the return to walking.

`finish_and_save_recording` maps to the supported `SAVETEACH` command. The
vendor-deprecated `ENDTEACH` command remains unexposed.

### Walking mode: `loco.walking_mode`

`walking_model=lower_body` sends the SDK `WALK` edge (workmode 2) and
`whole_body` sends `RUN` (workmode 3) — the same two commands the vendor App
sends. It switches only between the two walking modes, stops any running move
first, waits for every joint to stay below 0.5 rad/s for 0.3 s (refusing without
sending anything if the legs have not settled within 3 s), and reports the
workmode observed within 3 s. A preset or teaching
action started from whole-body walking returns to workmode 2 first.

`loco.move`, `loco_relative_move` and the rotation accept either walking mode.
Velocity frames carry `RUN` in workmode 3 and `DEFAULT` in workmode 2, and a
move or rotation ends with an error if the mode changes under it. Whole-body
walking needs forward input `vx >= 0.9` to start stepping. Target moves use
the per-gait calibration in `imu_distance_control.TARGET_GAITS`; the
whole-body row was measured on one robot and brakes 0.33 m early, so its
targets must be longer than that. `loco_servo` stays lower-body only.

## `speaker`

Plays the PCM audio of its connected input topic (`audio_msgs/AudioChunk`, mono
16 kHz S16LE) on the robot speaker. Actions: `start` / `stop` / `info` /
`get_volume` / `set_volume`.

`start` **is** the playback action — the canvas starts a card by sending `start`
with the resolved `input_topic`, so there is no separate `play`. A card whose
`start` only answers `{"state": "ready"}` shows as running while the driver
holds no subscription at all, which is silence that looks like success.

The vendor voice agent (`MediaController.wakeup()` / `sleep()` / `restart()`) is
deliberately **not** exposed. Waking it would hand the robot's microphone to the
vendor's own model and let it talk over this stack through the same speaker.
Two behaviours verified on hardware and worth not re-deriving:

- **`work_status=SLEEPED` does not block playback.** A full TTS utterance played
  while the agent sat at `SLEEPED/CMD_SLEEPED`. Only `ERROR_SLEEPED` means the
  audio agent is really down; `start` then calls the documented `restart()`
  recovery by itself and reports it.
- **`get_volume()` is not trustworthy.** A freshly created MediaController reads
  `0` for 12 s and longer while audio plays normally, and each client appears to
  read back its own last `set_volume`. Treat a `0` as "unknown", never as the
  reason for silence — `info` reports it for reference only.

Likewise `frames_submitted` in `info` counts frames handed to the SDK, not
frames heard: `publish_external_audio_playback_stream` is fire-and-forget, so a
rising count proves the subscription works and nothing more.

Useful observations while the driver is running:

```bash
ros2 topic echo /<robot_namespace>/motion/state
ros2 topic hz /<robot_namespace>/motion/state
docker logs -f embodied-noetix-bumi
```

## Read-only RGB-D visual odometry card (`rgbd_visual_odometry`)

Single container: the estimator runs inside this bundle, not in a sidecar.
`main.py` starts a `VisualOdometryPlugin` when `plugins.visual_odometry.enabled`
is true (**enabled by default**); the plugin
supervises one `rtabmap_odom/rgbd_odometry` child and an optional IMU attitude filter, and
publishes a read-only `motus.odom/1` stream on
`/<namespace>/bumi_visual_odometry/state/odom`. No second image, no second container, no USB
or privileged change.

Camera/depth output formats are unchanged. A single pyrealsense2 capture process
owns the device (`device.py::_camera_subprocess`). When the card is enabled,
that process also publishes an optional, read-only raw branch
(`visual_inputs.py`) on `/<namespace>/odometry_input/`, sampled at
`plugins.visual_odometry.max_rate_hz` (default 10 Hz):

| Topic | Type | Meaning |
| --- | --- | --- |
| `rgb` | `sensor_msgs/Image`, bgr8 | source colour frame |
| `depth` | `sensor_msgs/Image`, 32FC1 metres | depth in the colour grid, scaled by the SDK `depth_scale` |
| `info` | `sensor_msgs/CameraInfo` | live K/D/R/P; zero coefficients are published as `plumb_bob` |
| `camera_meta` | `std_msgs/String` | JSON provenance: epoch, per-stream source stamp/frame/clock domain, depth scale, receive time |

The raw branch never opens a second pipeline, never touches the USB device and
never publishes a chassis command. Construction and every publish are wrapped,
so a fault here only prints a log line; JPEG, depth, intrinsics, photo and video
capture continue as before. `main.py` sets `BUMI_VISUAL_ODOMETRY=1` only when the
card is enabled — a disabled card costs no extra DDS traffic and starts no
estimator.

The compact status includes `turn_angle_deg`: body yaw relative to the first IMU
sample of the current segment, wrapped to -180..180 degrees.

`plugins.visual_odometry.imu_assisted` defaults to true with
`imu_source: controller`: the visual card polls the HighController body IMU
directly and republishes changed samples as `sensor_msgs/Imu`. RTAB-Map uses the
orientation as a rotation prior; translation is still estimated from RGB-D, with
no inertial position integration or robot_localization/EKF. `imu_source: state`
falls back to the StatePlugin topic. Set `imu_assisted: false` to run visual-only.
The output is not wired
into `loco_target`/`loco_servo`. The full `motus.odom/1` sample is also declared
as a second `state/odom` canvas output for future consumers, but no loco card is
wired to it. The shipped config applies the standard level-forward mount so `position` uses robot body axes (x forward, y left, z up;
reported as `pose_reference: body_axes`, a convention rather than a measured
extrinsic). The card defaults to `initializing` and
publishes no pose until the estimator is tracking; a fault ends that segment and recovery
starts a fresh one automatically. Stopping the card reaps its estimator and private topics and disables the
shared raw RGB-D branch through `/NS/odometry_input/raw_enabled`; the camera,
media cards and motion cards keep running.

The output contract, quality states, assumed body-axis calibration, validation
status and the ROS probe live in [VISUAL_ODOMETRY.md](VISUAL_ODOMETRY.md).
