# Unitree As2W driver

This bundle targets the Unitree **As2W** wheel-legged robot and its SDK service documented in the Unitree
SDK guide. It vendors Unitree's official `unitree_sdk2_python` master at
`65691c8a8bc53b98d3976dba4dbf9d5d20b2e7f5` and uses its dedicated
`unitree_sdk2py.as2.sport.SportClient`: `Move`, `StopMove`, `StandUp`, `StandDown`,
`BalanceStand`, `RecoveryStand`, `Damp`, `Euler`, `BodyHeight`, `BodyPosition`,
`SwitchGait`, `SpeedLevel`, `SwitchJoystick`, `SetAutoRecovery`, `GetState`,
`FrontFlip`, `BackFlip`, `HandStand`, and `BipedStand`.

The driver accepts an explicit robot interface from a command-line argument or
`NETWORK_INTERFACE`, for example `NETWORK_INTERFACE=eno1`. The shipped service
declares `${NETWORK_INTERFACE:-auto}`, so deployments on another subnet can set
the value before Compose renders the service instead of editing driver code. Command-line values
take priority over the environment, followed by `robot_interface` in
`config.yaml`. An empty value or `auto` enables safe discovery: the driver
selects a unique, UP, wired, non-virtual interface on Unitree's
`192.168.123.0/24` robot network. It never falls back to an arbitrary Wi-Fi or
office-network interface. If no unique robot interface can be identified, or
CycloneDDS cannot bind to the selected interface, MCP starts in degraded mode
without DDS publishers. The bundle exposes MCP on port
`15709`, publishes JSON state streams under the resolved ROS namespace, and
uses a dedicated process for RPC calls so ROS callbacks cannot starve SDK
responses.

Deployment follows agent-core's DDS isolation contract: ROS2 uses FastDDS
Domain 42 and the mounted `/opt/phanthy-motus/dds-local.xml` loopback profile;
the Unitree SDK uses CycloneDDS Domain 0 and binds to the robot interface passed
to `main.py`. These are deliberately separate DDS implementations and domains.
The image installs the small CMake toolchain because the SDK's pinned
`cyclonedds==0.10.5` Python binding must link against a matching CycloneDDS
build; the vendored CRC `.so` files are the official SDK's architecture-specific
runtime dependencies and are required on both amd64 and aarch64.

`duration=-1` starts a 10 Hz velocity command loop; `stop_move`, shutdown, and
any plugin stop path terminate that loop and issue `StopMove`. Velocity and
attitude inputs are clamped before reaching the robot. Special motions should only
be invoked with a clear area and appropriate operator approval.

The call-shaped `loco.move` card follows the AS2 convention used by PR #308:
public `vyaw` is degrees per second in the range +/-120 and is converted once
to radians per second at the Unitree SDK boundary. `body_height` is an absolute
AS2 target in the tested 0.17-0.50 m range, uses a 0.01 m canvas adjustment
step, and is accepted only from a standing, non-walking state. This command
target is separate from `loco_state.body_height`,
whose observed telemetry range is approximately 0-0.4 m. `Damp` and `Euler`
remain available inside the vendor SDK but are intentionally not exposed as
card actions. After `StopMove`, the driver uses `BalanceStand` to normalize
firmware that continues reporting the stale `AI_FREE_WALK` label.

`loco_state` retains its `data/json` output at `/<namespace>/loco/state`
and also publishes `state/odom` at `/<namespace>/state/odom` for visual
navigation. The new JSON stream uses `motus.odom/1`: body-frame twist ordered
as `[vx, vy, vz, wx, wy, wz]`, with unmeasured axes represented by `null`.
It reports vx, vy and yaw speed; no pose is declared. `start` and `info`
return both output ports and the `odom_interface` declaration.

The vendor-shaped `loco/state` JSON names its vectors explicitly as
`velocity_x/y/z` and `position_x/y/z`; numeric suffixes are not published.
Its planar velocity and position retain the firmware's odometry-world axes.
For navigation, `state/odom` rotates each velocity reading by its own IMU yaw
into the standard body convention: positive X is forward, positive Y is left,
and positive Z is up. Its yaw rate comes from `imu_state.gyroscope[2]`, because
the deployed firmware's `yaw_speed` remains zero during measured rotation.
On the deployed AS2-W firmware the dedicated `SportModeState.body_height`
field remains zero, while `position_z` carries the measured body height.
Accordingly, `body_height` mirrors `position_z`; its observed range is
approximately 0 to 0.4 m, where 0 means lying down and 0.4 means standing.

### AS2-W 接入 Navi，先空跑检查

`loco_servo` 只接一路底盘速度流。随包配置默认可见且空跑。容器启动时不会订阅或移动。

1. 同一台 `camera` 的图像并联接到 `vop` 和 `visual_depth`。将目标检测结果、深度图和
   `loco_state` 的第二路 `state/odom` 接到 Navi。把 Navi 的 `cmd`（端口 0，`control/velocity`）
   接到 `loco_servo`。不要接头部端口 `head_cmd`。两条不同速度话题会被拒绝。
2. 启动前检查 `config.yaml` 或 `CONFIG_PATH` 指定文件中的 `plugins.loco_servo`。
   保持 `enabled: true`、`dry_run: true`、`require_standing: true`。文件配置在进程启动时读取。
   旧挂载缺少开关时随 `loco` 注册并强制空跑和姿态检查，明确关闭伺服卡时不注册。
   因此，旧文件即使写了 `dry_run: false`，只要缺 `enabled` 也会忽略该值并空跑。
   原先省略伺服配置的部署会在画布和工具列表中看到这张卡，仍需明确接线启动。
   画布配置中的 `rotate_only` 只保留转向。运行时更改配置后读回 `info` 确认是否生效。
   画布的 `config` 动作不带参数时读取配置，只可传布尔值 `rotate_only` 切换仅转向模式。
   设为 `false` 会恢复平移输入。运行中变更会先暂停当前输出，`stop_requested` 说明本次
   是否请求了停车，需再核对结果与 `info`。工具配置窗口会在重连时重放，不保存一次性确认。
   窗口中 `dry_run` 与 `require_standing` 只声明 `true`，方便重连时恢复已开启的保护。
   这两个界面均不能解除空跑或姿态保护。已获现场授权的操作员只能通过受控的直接 MCP
   `tools/call` 在同一次 `config` 请求中明确传入布尔值 `confirm=true` 才能在运行时解除保护。
   缺少确认会返回 `CONFIRM_REQUIRED`，实际开关不变。不要把确认字段交给模型或存入画布。
   启动配置与运行时确认分开，部署前需核实实际挂载文件，保留上述安全默认值。
3. 先查 `info.control_interface`。Navi 根据六轴速度、车宽和车长限制策略输出。
   启动画布后匹配 `info.topic_in` 与 Navi 的实际话题，核对相机视野、深度来源和里程计时效提示。
   姿态不可读、底盘占用或看门狗注册失败时停止排查，不能靠关闭保护继续。
4. 空跑时核对 `last.seq`、`last.verdict` 和 `last.output`。它们表示最近一条命令的处理结果，
   车体实测速度另看 `state/odom`。缺轴保持未知。目标接近时检查零速，断流时检查 `holds`。
   `pause` 保留订阅，`resume` 复查控制权和姿态，`stop` 成功后 `topic_in` 为空。
   `stop_error` 非空表示停车请求失败，保持暂停并由现场核实。不得用新动作试探。
   `sink_counters` 统计本次订阅中共享控制库的接收、限幅和拒绝等结果，预检查拒绝只计一次。
   格式错误等未进入控制库的请求看 `last`。启动回执仍为 AS2-W 原有的 `running`，只表示已订阅。

默认 10 Hz。速度按 `[vx, vy, vz, wx, wy, wz]` 排列，前后、横向、偏航上限分别为
0.30 m/s、0.10 m/s、0.40 rad/s，每帧最大变化为 0.03、0.02、0.05，另外三轴锁零。
所有速度发布者都必须提供 `stamp_ms` 与 `obs_stamp_ms`（指令和观测的 Unix 毫秒时间戳），
包括全零帧。先检查原始轴值，再按步长限制输出。经来源、优先级、序号和时效校验后，
所有 `Move` 都遵守每帧步长，`zero_immediate` 关闭。上一帧仍在移动时，全零请求调用
`StopMove`，不会把限步残留值发回底盘。已保持零速时，连续全零帧仍接受校验，但不重复发停车请求。
部分轴归零且变化在单帧限值内时保留其他轴。若限步后该轴仍非零，则改为整车停车，
当帧不再发出 `Move`，待下一条有效指令从零限步。转向也可能因此暂停一帧。
上述判断依据是上次指令输出，不代表测得车辆静止。厂商停车的实际减速度和停稳距离未测。
姿态异常时仍逐帧校验。实时模式下，同一控制窗口内已有受理的停车请求且未再尝试移动时，
不因持续拒绝重复请求停车。主动停车不受此限制。停车失败则暂停并记录错误。
断流或指令到期停车后，下一条有效的非零指令可恢复运动。首次由 SDK 受理时记录一次
`[loco_servo]` 日志及 `seq`。空跑、零速与拒绝帧不会触发移动恢复提示。
空跑不会发送 `Move` 或 `StopMove`。实时路径的 `Move(vx, vy, vyaw)` 使用弧度每秒。
运行时按指令期限、观测时效（500 ms）和看门狗（300 ms）中先到者请求停车，
每 20 ms 检查一次。速度流和运行中解除空跑的姿态查询不占用底盘锁。查询期间若暂停、
重启或出现配置切换，该次实时启用请求失效。同一订阅内因控制窗口变化丢弃的帧计入
`info.dropped_window_changes`。看门狗使用独立回调组。

注册伺服卡时，容器内的 `RpcProxy` 另起一个只接收 `GetState` 的进程，退出时一起关闭。
在 `info.timing` 核对 `servo_state_isolated: true`。查询不会占用本地运动通道。
读状态的 SDK 超时取默认 10 Hz 的一个周期（100 ms），通道应答等待取 Navi 的
200 ms 指令期限。超时或读通道不可用时拒绝这次移动，不退回运动通道查询。
迟到的响应只用于释放请求位置，下一次查询必须重新获得状态。
随包 AS2-W SDK 的 `RequestFutureQueue.Remove` 修正了超时后未按请求编号清理的问题。

运动调用仍串行，默认 SDK 超时 5 秒，运动通道单次应答等待 7 秒。上述数值均为软件配置。
底层设备仍可能串行处理请求，调度和实际制动时延未知，`stop_latency_upper_bound_ms`
保持 `null`。本卡尚未完成真机调试。速度限值、每帧步长、时效、姿态确认和制动参数均待实测。

手动移动和速度伺服共用明确的运动状态表，不根据字符串是否包含 WALK 或 RUN 放行。
遇到未识别的固件状态需保留原名和固件版本，不能认作已停稳。
手动移动、姿态切换、特技或原厂导航接管前先暂停速度流。伺服停车请求失败时拒绝新的运动接管。
从行走转趴下时保留原有 200 ms 间隔，之后读取新的原始姿态，不用缓存的平衡站立提示。
若仍在行走、跌倒、状态未知或读取失败，不发 `StandDown`。站立状态也不能替代停稳距离实测。
姿态指令发出后，在原有 20 秒窗口内最多额外重读一次失败的状态查询，不重发姿态动作。
连续两次读到目标姿态才回报完成，仍无法确认时阻止后续运动并保留报错。
姿态切换期间，先按同一 `action_id` 等待完成或错误回执，中间不能恢复速度流或启动其他导航。
`loco.stop` 或 `loco.stop_move` 可取消尚未发出的趴下指令。已发往控制器的动作不能撤回。
动作结束不自动恢复伺服，需核实状态后再手动恢复。手动移动的停车失败另见
`loco.info.stop_error`。错误未解除时保留状态查询和主动停车入口，拒绝新动作接管。
当同一次 `loco.stop` 或 `loco.stop_move` 在暂停伺服时已请求厂商停车，手动卡复用这一次的
回执，不重复调用。空跑暂停不能替代手动卡的停车请求。两张卡分别记录停车错误。
若手动卡已有停车故障，主动重试时只暂停伺服并作废在途帧，停车请求由手动卡自己发出。
手动卡收到自己的成功回执才解除原故障。异步停止还需核对同一动作编号的最终确认。
暂停期间丢弃的帧累计在 `info.dropped_while_paused`，`last` 保留最后的处理结果或停车错误。
现场确认安全并获准主动停车后，按报错来源分别核实
`loco.stop` 和 `loco_servo.stop` 的结果。一张卡停车成功不会清除另一张卡的错误。
两者都应读回确认，不能通过恢复速度流试探。另一控制器持有底盘时，伺服会拒绝停车并暂停，
不会把跳过的停车请求记作执行成功。

停车故障时，现场操作员可明确请求 `loco.switch_joystick(flag=true)` 交给无线手柄。
仍会核对未结束的动作、特技和原厂导航占用。省略参数、关闭手柄或切换自动恢复均不放行。
该请求不清除故障，不恢复速度流。SDK 返回零也不能证明已接管或停稳，需在现场单独核实。

车身按已有站立尺寸 721 × 493 × 521 mm 声明，前后对称，半长 0.3605 m，半宽 0.2465 m，
由 Navi 另加运动余量。默认限值用于调试，未声明未经测量的死区。现场方向、横移支持、
响应延迟、停稳距离和固件状态仍需独立验证。仅凭订阅成功、指令回执或模拟输出不能判定真机停稳。

The checked-in `resource/as2w.urdf` kinematic model is based on Unitree's
official `unitree_ros/robots/as2w_description`; it retains inertial and joint
limits but omits the vendor STL visual/collision meshes. The driver only needs
the kinematic chain for the `joints` skeleton card, avoiding large binary
assets in the repository. Its simple calf boxes use the official-model visual
offsets (-0.16915 m front, -0.18449 m rear), so they extend down from their
joint frames instead of being centered on them. As2W has 16 movable joints (12 leg joints plus 4
continuous wheel-foot joints) and the fixed JT128 sensor mount. The live
`joints`/`joint_state` cards intentionally publish the 12 populated leg-motor
slots from LowState; the remaining vendor array slots are reserved zeros.

`controlled_spatial` is a thin adapter for Unitree's documented `slam_operate`
service: mapping, relocalization, and point-goal navigation. The latest AS2
SDK does not package a model-specific SLAM client, so the driver implements the
documented common RPC contract directly in an isolated CycloneDDS process. It
requires the vendor `unitree_slam` service to be installed and already running
on the robot or extension host; the driver does not start that service.
Navigation shares the chassis with `loco`, `loco_servo`, and `special_motion`;
the driver serializes those owners and pauses the servo stream before starting
vendor navigation rather than allowing two command sources to drive together.

`slam_mapping` is the matching read-only visualization card. It listens to the
vendor mapping and relocation point-cloud topics plus `rt/slam_info`, keeps a
bounded voxel map, and publishes the shared `sensor/mapping` packet on
`/<namespace>/spatial/mapping`. The control and visualization cards are kept
separate, following the G1/Go2 card contract, so stopping the dashboard view
does not interrupt mapping or navigation.

`special_motion` exposes the AS2 SportClient's `FrontFlip`, `BackFlip`,
`HandStand`, and `BipedStand` actions. It is intentionally separate from the
continuous `loco` control card. Dangerous motions validate the current FSM
state and require the literal boolean `confirm=true` before dispatch. Flips
are one-shot; handstand and biped stand are sustained postures for which
`enter=false` exits. The existing asynchronous completion and
cancellation behavior is retained. Timed and continuous locomotion actions
return action IDs and report completion, cancellation, or RPC failure through
ACP; `stop_move` also returns immediately and completes through ACP so a slow
firmware RPC cannot hold the MCP request open. If AS2 reports a standing state
but rejects the first velocity command, the driver performs the required hidden
balance transition and retries. AS2 `AI_*` standing, walking, and down states
are recognized explicitly.

High-rate LowState, BMS, and sport-state callbacks retain only their newest
sample and publish from a 60 Hz worker, preventing stale JSON work from
blocking DDS callbacks. Lidar runs in a separate OS process and uses a one-frame
queue. It probes for an already-installed CuPy CUDA runtime without downloading
one: CPU fallback is capped at 2,000 latest points, while CUDA may use the
configured 12,000-point budget. `led` controls the AS2 RGB LED through a
separate audio-service worker, so its keepalive cannot delay locomotion or
speaker PCM. The keepalive refreshes the selected color every 0.5 seconds and
also refreshes black after `off`, because otherwise
the AS2 firmware may time out the command and restore its default LED state.

The multimedia cards use transports verified on As2W hardware. `speaker`
streams PCM-16k through the A2 `voice` service, while `camera` publishes JPEG
frames returned by the Go2-compatible `videohub` service. `mic` listens for the
official A2 multicast stream at `239.168.123.161:5555`; when the robot's voice
assistant / wake-up conversation mode is disabled, the card remains in a
diagnostic `waiting` state and automatically recovers when packets appear.

The camera `info` response also declares `motus.camera/1` for
`/<namespace>/camera/front`. Its hardware-verified 1920x1080 dimensions let
`vop` preserve and normalise pixel bounding boxes through navigation. The
resolution was confirmed from the relationship between VOP's pixel `bbox` and
normalised `position` on the deployed AS2-W stream. The horizontal half-field
of view was measured on `nvidia_desktop` with a centred 0.34 m target at
0.254 m: `half_fov_rad=1.072`, or about 122.8 degrees full horizontal FOV.
The value lives in `plugins.camera.camera_info`, alongside its `measured`
provenance, so navi adopts the camera geometry instead of its conservative
fallback.

Speaker ROS subscription, jitter buffering, and the A2 audio client now live in
one spawned process. PCM therefore stays in a thread-local queue instead of
being copied through a multiprocessing queue, and a busy main ROS executor
cannot delay playback. Cold playback uses the G1/R1-proven 300 ms prefill and
300 ms `PlayStream` blocks with a 240 ms maximum queued lead. A genuine
underflow uses a separate 500 ms recovery prefill, so lowering startup latency
does not make a delayed TTS segment resume one block at a time. Internal EOF
markers produced by split TTS text preserve the current playback timeline. Its
`info` response reports first-input-to-play latency, recovery wait, input gaps,
queue drops, partial flushes, underflows, `PlayStream` failures, and RPC latency.

Camera capture and ROS publication run in two spawned processes, following the
same isolation principle as Q5's capture/bridge split. A fixed double-buffer in
shared memory connects them, so only the newest JPEG is retained and the
roughly 300 KB frames are not pickled through a multiprocessing queue. The ROS
publisher assigns `CompressedImage.data` through a buffer-compatible byte array,
avoiding slow per-byte conversion. A busy FastDDS publisher therefore cannot
hold the videohub client's Python GIL, while a slow publisher drops stale frame
sequences instead of increasing end-to-end latency. Capture and publication
have separate limits: the configured 15 Hz capture continuously refreshes the
shared slot, while the configured 12 Hz publisher reads only the newest slot. This
keeps the state-card preview responsive without filling Agent Core's deeper
subscriber queue with every redundant 300 KB frame. Frames already older than
the configured 300 ms limit are discarded before DDS publication. Camera
`info` reports separate capture/publish rates, videohub RPC time, message-build
and publish-call time, capture-to-publish frame age, average frame size, dropped
or expired frames, and both child process states/PIDs. Like G1
`camera_rgb`, it is an always-on state source: canvas lifecycle `stop` detaches
intelligent control but does not stop publication. The child processes are
physically closed only when the driver bundle shuts down; repeated canvas starts
reuse the live stream without resetting frame counters. Every `start`, `info`,
and `stop` response makes that split explicit with `always_on=true`,
`lifecycle=logical`, `stop_behavior=detach_only`, the independent
`stream_state`, and `physical_shutdown=driver_bundle_stop`.

For `led.set_color`, omitted or blank RGB fields use the schema default `0`.
An effective `0,0,0` request is normalized to `off`, sent to the robot, and
kept alive as black so firmware timeout cannot restore its default LED state.

`vision_capture` subscribes to that existing
`/<namespace>/camera/front` JPEG stream; it never creates another Unitree
`VideoClient` or calls `videohub` itself. `capture_photo` waits for a frame
that arrived after the request and stores it under
`/opt/phanthy-motus/data/vision_capture/photos`. Optional `photo_name` and
`video_name` values provide safe custom names without the extension.
`record_video` returns an action ID and destination path immediately, then uses
FFmpeg at the configured 8 FPS to create a fixed-duration silent H.264 MP4 under
the sibling `videos` directory. The lifecycle `stop` cancels active work and
removes the incomplete file. `list` enumerates saved JPG/MP4 media and `delete`
removes one complete filename. Only one
recording can run at a time. Timed completion, cancellation, and encoding
errors are reported through ACP. `info` reports camera freshness, encoder
availability, and the latest recording result. The runtime image installs both
`ffmpeg` and its companion `ffprobe`; completed files are checked for one H.264
video track and no audio track. Fixed recordings additionally verify requested
duration and expected frame count. Timed ACP
completion waits until the MCP response containing its action ID has been sent,
preventing completion from overtaking Agent Core's pending-action registration.
The existing `/opt/phanthy-motus/data` deployment mount persists both folders.

`remote_controller` is a read-only LowState view. The existing shared
`rt/lowstate` subscriber decodes the 13 documented buttons and four
little-endian float32 joystick axes, applies a 0.1 activity deadzone, caches the
latest sample, and publishes JSON on
`/<namespace>/state/remote_controller` at no more than 10 Hz. `read` returns
the cached snapshot; `fresh` becomes false after 0.5 seconds without new data.
The AS2W's observed `55 51` wireless-frame header distinguishes a valid neutral
controller frame from a 40-byte zero-filled placeholder; the latter is reported
as unavailable instead of as an online but idle controller.
Stopping this card only disables its logical ROS output and does not close the
shared IMU, joint, or battery subscription. `active` is an observation for
future operator-takeover logic; this driver does not turn it into a motion
command.

For a no-hardware check, run `python3 test_driver.py` in `as2w`. In a built
container, verify the media tools with `ffmpeg -version` and
`ffprobe -version`. On an AS2W host, inspect the shared inputs and outputs with
`ros2 topic hz /<namespace>/camera/front`,
`ros2 topic echo /<namespace>/state/remote_controller --once`, and the MCP
`info`/`capture_photo`/`record_video` actions. These checks do not replace
opening the JPG and MP4 or exercising every physical remote control on robot.

FFmpeg is not installed only for validation: `record_video` pipes the live JPEG
frames into the `ffmpeg` executable to produce H.264 MP4, and rejects the action
when it is absent. `ffprobe` then verifies that the completed file has an H.264
video stream, no audio stream, and plausible duration/frame count. The image
uses the distro package with `--no-install-recommends`, removes APT caches, and
prints `FFmpeg runtime filesystem increase: ... bytes` during each target-
architecture build. This is the uncompressed final-filesystem delta; registry
transfer size can be checked from the resulting compressed layer or
`docker image inspect` and will vary by architecture and base-image cache.

The component vendors the three-field `audio_msgs/AudioChunk` interface used by
the perception audio bus and builds it in a dedicated Docker stage. The runtime
image receives only the generated `/as2w_ws/install` overlay and validates an
`AudioChunk` import during the build; it does not depend on an undocumented
`/ros_ws` artifact in the shared ROS base image. The vendored source is about
12 KiB; colcon, ROS generators, and `python3-dev` exist only in the discarded
audio builder stage, so they do not increase the final image. The runtime's
CMake/build-essential packages are required to build the pinned CycloneDDS C
library and matching Python extension against this base image. The downloaded
0.10.5 archive is restricted to HTTPS/TLS 1.2 or newer and verified with its
pinned SHA-256 before extraction. Both Docker stages print the generated
`audio_msgs` overlay size in their build logs, so image-growth reviews can use
the actual architecture-specific artifact size rather than treating the
builder toolchain as runtime content.

No-hardware checks are available with `python3 test_driver.py`; they cover
action lifecycle, schemas, model resources, RPC correlation, and full-size
low-state arrays.
