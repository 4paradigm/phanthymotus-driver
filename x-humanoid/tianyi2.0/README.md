# Tianyi 2.0 Pro Driver

Phanthy Motus driver bundle for the Tianyi 2.0 Pro humanoid robot. The driver
bridges robot-side ROS2 topics on domain 0 to Agent Core topics on domain 42 and
exposes the capabilities as MCP tools.

## Hardware depth for visual navigation

`camera_depth` forwards the newest Orbbec frame from
`/ob_camera_head/depth/image_raw` on domain 0 to
`/{namespace}/camera/head/depth/visual_depth` on domain 42. The `/visual_depth`
suffix lets older Navi versions identify depth before ROS topic discovery;
it does not mean a monocular model is involved. Following upstream driver
PR #419, its output is `image/depth-zlib` on `sensor_msgs/CompressedImage`,
with `format = "16UC1; compressedDepth zlib"`. The payload is a plain zlib
stream containing exactly 640x480 little-endian uint16 millimetres; zero
remains invalid depth. Compression preserves every original depth value and the
source header. This replaces the previous raw `image/depth-z16` output and
requires a consumer/bridge that supports `image/depth-zlib`.

The default rate is 15Hz (previously 8Hz), configurable with
`plugins.camera_depth.hz` up to 30Hz. The source camera and available CPU/network
still determine the actual rate. Both source and output retain only the newest
frame; a frame waiting locally for 500ms is discarded. A single ROS timer
has been replaced by one latest-only worker: the ROS callback only swaps the
pending frame, while crop, zlib compression, and the synchronous bridge write
run outside both executors. The worker never replays old frames or catches up
in a burst. Compression uses libdeflate level 1 (still a standard zlib stream)
instead of CPython's stock encoder on ARM. The compressed bytes are assigned
to the ROS `uint8[]` using `array('B')`, which uses Humble's bulk buffer setter
instead of validating every byte in Python. This preserves the exact compressed
payload, source header and decoded depth pixels. `info` reports the
active compression backend, target/average Hz,
coalesced/stale/error counts, worker health, payload size, and
transform/compress/message-pack/bridge/total processing and interval timings so
compression and ROS message packing can be measured separately on the robot.
The existing 500ms local stale-frame checks still apply.

On the canvas, connect head RGB to `vop`, `vop` to `navi`, `camera_depth` to
`navi`'s depth input, `loco_state` to its odometry input, and `navi` to
`loco_servo`. Disconnect the `visual_depth` depth input when selecting hardware
depth. After redeploying, refresh the card's port metadata and reconnect the
depth wire to the new `/depth/visual_depth` topic with `image/depth-zlib`.
No `lidar_depth` or `visual_depth` processing card is needed in this path.

Once camera intrinsics arrive, `camera_depth.info.camera_info` declares the
calibrated output intrinsics and a dynamic `vendor.body_mount`
(`motus.camera_mount/1`, `mode: "dynamic"`, `parent_frame: "base_link"`,
`origin: "ground_projected"`, `source: "calibrated_joint_fk"`,
`accuracy_validated: false`) computed from live `/leg/status`, `/waist/status`,
and `/head/status` joint angles interpolated at each depth frame's capture
timestamp and cross-checked against `/ob_camera_head/accel/sample`. Each
capture-time mount packet is published on
`/{namespace}/camera/head/depth/body_mount` before the matching depth frame;
missing/stale joint feedback or an IMU pitch mismatch > 10° emits
`status: "unavailable"` so Navi safely degrades to 2D. Overriding
`CAMERA_BODY_FRAME` to another frame omits `origin` unless configured as
`base_footprint`.

`camera_head.info.camera_info` now declares the actual RGB dimensions after the
first successfully published JPEG, preserving the source header. The camera
start call waits up to 10 seconds for this frame before reporting success, so
downstream VOP/Navi can snapshot the correct dimensions for bounding boxes.
Unknown intrinsics and field of view remain null. After redeploying, restart
the connected camera/VOP/Navi chain to refresh those startup snapshots.
`camera_depth.info.source_geometry` reports the source frame size, frame ID and
crop; `registration_to_color` remains `unknown` until verified on hardware.
Host camera setup now preserves existing vendor launch arguments while changing
only the three point-cloud/IMU enable flags.

When `/ob_camera_head/depth/camera_info` and `/ob_camera_head/color/camera_info`
share the same optical `frame_id`, `camera_depth` resamples depth onto the
640x480 RGB pixel grid and declares `registration_to_color: "registered"`.
Otherwise it falls back to centre-crop and nearest-neighbour resize to 640x480
with `registration_to_color: "unknown"`. The two `CameraInfo` topics arrive
independently, so the first depth frame waits up to one second for the colour
pairing and the choice is then **latched for that stream**: a colour
`CameraInfo` showing up afterwards is reported as
`registration_pending_restart: true` (restart the card to adopt it) instead of
changing the declared geometry, which the mid-stream guard would read as a
calibration change and which would stop the stream while the card still
reported `running`. RGB/depth correspondence,
camera intrinsics, and the vendor's millimetre scale still require hardware
verification. Keep the servo paused while checking reported target distance
against lens-to-target tape measurements at 1, 1.5, and 2 metres, both centrally
and off-centre, before testing approach/stop behaviour. The software tests
verify the wire payload, not distance accuracy or navigation safety on hardware.

## Locomotion state card

`loco_state` starts with the driver and publishes JSON on
`/{namespace}/loco/state` and the same poll as `motus.odom/1` on
`/{namespace}/state/odom` (format `state/odom`). Its input schema is an empty
object. The namespace comes from `ros_namespace` or the hostname.
`nav_state` remains available with its existing map-localized pose output.

The new card uses its own read-only, persistent HTTP transport in
`loco_state.py`, leaving `nav_client.py` and existing cards unchanged. It reads
the chassis address from `SLAMTEC_URL` or `slamtec.base_url`. Each polling lane
owns its keep-alive connection; a failed or server-closed connection is
discarded and recreated on the next request.

| Lane | Default cadence | Reading | Endpoint | Meaning |
| --- | --- | --- | --- | --- |
| Fast | 20Hz target | Pose | `/api/core/slam/v1/localization/odopose` | Odometry-frame position and roll/pitch/yaw, distinct from map localization |
| Fast | 20Hz target | Velocity | `/api/core/motion/v1/speed` | Measured body-frame `vx`, `vy`, `omega`; unmeasured vertical velocity is null |
| Slow | 5Hz | IMU | `/api/core/slam/v1/imu` | Chassis IMU; only fields enabled in `availibilityBitMap` are forwarded |
| Slow | 1Hz | Total mileage | `/api/core/statistics/v1/odometry` | Vendor-reported total travelled distance in metres; not displacement from a task origin |

`position` and `velocity` are XYZ arrays; `rpy` is roll/pitch/yaw and
`yaw_speed` comes from `omega`. `v` is the signed measured forward speed `vx`,
`w` is measured `omega`, and `length` is the chassis total mileage. These
aliases and units are also available under `vendor` on the standard port.
IMU quaternion order is WXYZ. IMU values retain
the vendor units; the supplied API does not specify units for those fields.
IMU `euler_angle` retains vendor XYZ order without assuming a roll/pitch/yaw convention.
Its `timestamp` is chassis uptime and is exposed as `imu.uptime_ms`, separately
from the host Unix `timestamp_ms` and per-source `sample_timestamps_ms`.
The REST requests are separate observations, not a synchronized hardware sample.

Unavailable R1 fields `mode` and `body_height` are `null`. `motion_status` is
derived from measured speed and does not claim to be a controller operating mode.
Failed requests produce current errors and null readings instead of reusing a
previous successful pose or speed. `available` requires valid odometry pose and
speed; IMU validity is reported separately in `imu.available`.
Mileage validity is independent too: a missing mileage endpoint sets `length`
to null and reports `errors.length`, while valid pose and twist remain usable.

`plugins.loco_state.hz` defaults to a 20Hz fast-lane target (maximum 50Hz),
`imu_hz` to 5Hz, `length_hz` to 1Hz, and `request_timeout` to 0.2 seconds per
request. HTTP latency can lower a lane's actual rate, but slow IMU or mileage
requests cannot block pose/speed publication. MCP `stop` returns the canvas
lifecycle marker `{"state": "idle"}` while leaving this always-active observer
running, matching R1; driver shutdown stops both workers and their connections.

The standard output uses `common.odom` from the official driver repository:
`twist = [vx, vy, null, null, null, omega]`, `frame = "body"`, SI units,
and a host receive timestamp for the speed response. Partial speed responses
retain each valid axis, including measured zero. Invalid or absent axes are
null. There is one speed observation per publish, with no faster stream being
discarded. The IMU boot-relative timestamp is never used as `stamp_ms`.

`info()` includes a validated `odom_interface` with `provides = ["vx", "vy", "wz"]`,
the fast target rate, and `pose_drift = "unbounded"`: the source is uncorrected
wheel odometry, not map localization. Its optional timing declaration is
`{"stamp_source": "received"}` because the REST replies do not carry a usable
measurement clock. It deliberately omits `max_measurement_delay_ms`: the HTTP
timeout is a failure bound, not a measured sensor delay. Standard `pose` now
contains measured position and an orientation quaternion derived from the same
endpoint's roll/pitch/yaw:

```json
{
  "stamp_ms": 1792052530000,
  "frame_id": "odom",
  "child_frame_id": "base_link",
  "position": {"x": 1.2, "y": -2.0, "z": 0.1},
  "orientation": {"x": 0.0, "y": 0.0, "z": 0.70710678, "w": 0.70710678}
}
```

This is the `pose` member of the existing JSON `motus.odom/1` message, not a
ROS `nav_msgs/Odometry` message. Its frame is explicit: standard `frame = body`
still describes the twist, whereas `pose.frame_id = odom` describes position.
Quaternion components are named to avoid XYZW/WXYZ ambiguity. `pose.stamp_ms`
is the host receive time of the pose reply; the message's top-level stamp is
the independently received speed reply. Missing or malformed position or RPY
produces `pose = null`, never a fabricated identity pose. No pose covariance,
ground contact, or unmeasured velocity axes are invented.

`displacement` is calculated from the first valid odometry pose during this
driver instance. It contains `origin`, XYZ `translation` in the odom frame,
`distance` (Euclidean translation from that origin, metres), and `yaw` (heading
change wrapped to [-pi, pi], radians). Standard consumers find it under
`vendor.displacement`. Returning to the origin makes `distance` approach zero;
the vendor's total `length` still counts the path travelled. Neither value is
computed by integrating velocity. On a pose failure displacement is null and
the original reference is retained for recovery. Canvas start/stop does not
reset that reference; restarting the driver creates a new one. If the chassis
itself resets its odometry frame, restart the driver to establish a new origin.

Odometry position, RPY, IMU, mileage, displacement, errors, and separate request
timestamps remain under `vendor` too. Short-distance displacement and pose
scale/drift need hardware validation against a measured distance before they
can be used as a precision target. This follows the upstream
[Robot Odometry specification](https://github.com/4paradigm/phanthymotus-driver/blob/main/README_dev.md#robot-odometry-motusodom1).

## Locomotion servo card

### 升级前核对 Navi 及转发端

**先核对速度消息，再切换驱动版本。** 旧版生产端若省略 `obs_stamp_ms` 或使用
超过 1000 毫秒的 `ttl_ms`，升级后底盘会拒绝这些消息。请先升级或修正上游，
保证每帧保留实际观测时间 `obs_stamp_ms`（Unix 毫秒），并使用正数且不超过
1000 毫秒的有效期。转发时不要用接收时间覆盖观测时间。

保持空跑并查看 `info`。若 `counts.received` 增加但 `counts.accepted` 不增长，
查看 `last.reason`。缺观测时间或有效期过长会被拒绝，观测达到 600 毫秒会被丢弃。
核实传入消息的两个时间字段、时钟同步和传输延迟。确认新帧可连续接收，
且首次空跑的 `counts.published` 保持 0。实动验证另需授权。

以上门限沿用底盘驱动的设置。`CANCEL_AFTER_MS` 为 1000 毫秒，同时限制输入有效期和断流后取消动作的等待时间。`MAX_OBS_AGE_MS` 为 600 毫秒，用于观测准入。`WATCHDOG_MS` 为 500 毫秒，用于断流后请求零速。三者都不能用来推算真机停稳时间。

### 在画布连接天轶 2.0 与 Navi

1. 搜索 `loco_servo`，只把 Navi 的 `cmd`（端口 0，`control/velocity`）接到它。必须给出绝对话题名，`input_topics` 只能含一个话题，同时传 `input_topic` 时两者必须一致。多路、话题冲突和头部 `/head_cmd` 接线会在创建控制进程或更改原会话前被拒绝。更换话题前先停止。
2. 部署参数在 `plugins.loco_servo`，有 ROS 接收端才注册。若未关闭卡片却缺少接收端，启动日志会显示 `plugins.loco_servo 缺少 ROS 接收端`。容器启动不订阅速度、不连接底盘 SDK。**随包已经设置 `enabled: true`，默认 `dry_run: true`。** 随包配置及明确启用的挂载允许通过画布 `config` 或显式 `start` 参数关闭空跑，无需重启容器。已保存的参数在 `config` 时生效，`start` 只更新显式传入的参数。启动前核实实际挂载中的 `dry_run` 设置。更改速度档后重启 Navi 以重新读取上限。
3. 查看 `info` 的 `input`、`control_interface`、`dry_run` 和 `dry_run_only`。收到底盘速度后，核对 `counts.accepted`、`last`、`output`。只允许前后速度 `vx`（米/秒）和偏航角速度 `wz`（弧度/秒）。默认前进首步上限为 0.03 米/秒，转向为 0.2 弧度/秒。首次纯空跑时 `counts.published` 保持 0，SDK 不连接。确认分轴归零和全零立即生效，再检查断流、暂停、恢复和停止。切换空跑、恢复或启动后只接受更晚的新帧，同一毫秒的帧也会丢弃。暂停恢复保留来源序号，系统时钟回拨不会降低当前会话的最早可接受时间。
4. 实机控制须另获授权并核实现场安全。有效速度流期间底盘由伺服卡保留，普通导航和回充等按原有互斥处理。收到最后一条有效帧后，500 毫秒未续帧先请求零速，1000 毫秒未续帧再取消已持有的 SDK 动作。空跑状态和写入结果不能证明机器人已经停稳。本版真机效果仍待实测。

**缺少开关的旧挂载只允许空跑。** 为让卡片默认可在画布搜索，有 ROS 接收端且其他参数有效时，缺整个配置段或缺 `enabled` 的旧挂载升级后，`tools/list` 和画布中会新增 `loco_servo`，`dry_run_only: true`。驱动强制 `dry_run: true`。已有 `dry_run: false` 会在启动日志中告警，其他参数保留。画布或 MCP 的 `config`、`start` 不能解锁实动。只有这类挂载需要在获授权后补写 `enabled: true`、核对 `dry_run` 并重启容器，才能切换实动。显式 `enabled: false` 隐藏卡片。

若 `plugins.loco_servo` 明确写成 `null` 或列表，开关值不是布尔值，或速度参数校验失败，启动日志会指出配置问题并只跳过这张卡。其他工具仍可注册。检查日志中的 `plugins.loco_servo`，修正挂载并重启。例如 `speed_preset: slow` 的前向上限为 0.15 米/秒，`min_vx: 0.2` 会与之冲突。系统不会擅自调整限值。

端口 0 的 `cmd` 也可能承载头部纯偏航。命令顶层、`control_interface` 回显及各自的 `groups` 中，显式 `format` 须为 `control/velocity`，`resource` 须为 `base`。分组若声明坐标系，须为 `base_link`。任一声明冲突都会在仲裁前拒绝，原因见 `last.reason`。无这些字段的旧底盘帧仍可接收。

**旧接线兼容**。纯偏航可能同时符合头部和底盘的速度范围。底盘拒绝以 `/head_cmd` 结尾的话题和 `mcp__actucore__navi_head` 来源。头部拒绝以 `/navi/cmd` 结尾的话题，优先接端口 2。自定义话题也受此限制。名称只能排除已知错接，不能认证来源，重命名也可能导致误判。

配套改动由 [Core #562](https://github.com/4paradigm/phanthymotus/pull/562) 逐帧声明 `format` 和 `resource`，[驱动 #1082](https://github.com/4paradigm/phanthymotus-driver/pull/1082) 在公共接收端核对声明。只有在全部受支持的生产端和转发端都提供或保留每帧目标、接收端能拒绝目标冲突、画布能阻止头部与底盘错接，并完成双向错接回归后，才可移除临时来源和话题保护。

普通 `twist` 命令无需携带顶层坐标系或描述回显。若显式声明，顶层和周期回显中的 `frame`、`frame_id` 需符合 `base_link`，仅顶层 `frame` 兼容旧值 `body`。单位应为米/秒、弧度/秒、秒。与底盘协议、模式、轴数、轴序或单位冲突的回显会被拒绝。

共享库沿用 [AS2-W #1062 的 8cd503a2](https://github.com/4paradigm/phanthymotus-driver/pull/1062/commits/8cd503a2122c62a2f77a9bf337e60dc55fbb343e) 中的 `common/control/sink.py` 和 `tests/test_control_sink.py`，两文件内容一致，默认行为未变。天轶显式启用 `reject_raw_bounds=True`，用 `validate` 先核对原始速度，再应用本机型 `wz_limit` 和仅转向设置。暂停、恢复及需要停车的配置变更通过 `rearm` 更新命令时间下限。

启动、恢复或需要停车的配置变更都会更新会话时间下限。底盘用原始时间戳和当前时钟只读复核早于下限的旧帧。可从 `last.reason` 判断丢弃或拒绝原因。

- 协议结构、数值类型或有效期参数错误保留原始原因，记一次 `REJECTED`。观测时间缺失、非法或晚于当前时间 100 毫秒以上（不含 100 毫秒）时，记一次 `REJECTED`，同时报告观测错误和会话时间下限。
- 命令或观测过期时记一次 `DROPPED`，报告实际时长、相应门限和会话时间下限。先检查命令有效期，再检查观测年龄。遇到过期即停止检查，即使速度也超限，仍只报告最先发现的过期原因和会话时间下限。
- 通过时效等前置检查后才检查原始速度。越界时记一次 `REJECTED`，报告首个越界轴、请求值、允许范围和会话时间下限。单纯早于会话下限记一次 `DROPPED`。

旧帧不会触发动作、占用序号或续期。以卡片 `info.counts` 统计收到的消息，内部控制器的计数只覆盖部分检查，两者不能相加。

`loco_servo` is a separate actuator for an incoming `control/velocity` stream.
Its `start` action requires an explicit `input_topic` (or `input_topics`) wired
from a `control/velocity` producer on agent-core's domain 42 (for example
`/actucore/navi/cmd`), and accepts JSON `std_msgs/String` messages using the
shared `motus.control/1` twist contract:

```json
{
  "schema": "motus.control/1", "mode": "twist", "dof": 6,
  "values": [0.1, 0, 0, 0, 0, 0.2],
  "source": "navi", "seq": 1, "priority": 0,
  "stamp_ms": 1792370000000,
  "obs_stamp_ms": 1792370000000,
  "ttl_ms": 200
}
```

The timestamps above are examples: producers must supply current Unix
milliseconds and increasing sequence numbers. The six values are body-frame
`[vx, vy, vz, wx, wy, wz]` in m/s and rad/s. This implementation supports `vx`
and `wz` only; lateral, vertical and roll/pitch commands must be zero. This
restriction does not claim lateral motion has been validated on the chassis.
Configured operating caps default to 0.3 m/s and 1.0 rad/s, not vendor maximum
ratings. Non-finite values fail the contract check. When a command reaches
the raw bounds check, unsupported axes and out-of-range values are rejected.
`ControlSink` checks the schema, TTL, observation age, sequence and
source priority. The chassis rechecks pre-session frames read-only with
the current clock and original timestamps. Invalid contract or TTL parameters
count once as `REJECTED`. The same applies if the observation timestamp is
missing, invalid or more than 100 ms in the future. Command expiry takes
precedence over observation expiry, and both precede raw bounds. Expiry
counts once as `DROPPED`. `last.reason` reports the first expiry, its age
and limit, and the session boundary. No axis is checked after expiry.
If the frame reaches raw bounds, a violation counts once as `REJECTED` and
reports the first offending axis, value, limits and session boundary.
A frame refused solely for predating the transition counts as `DROPPED`.
Old frames never actuate, consume a sequence number or renew the watchdog.
Use the card's `info.counts` alone for message totals.

The control descriptor declares the measured navigation-posture footprint as
`half_width: 0.275` m (`0.55` m overall width, source `measured`). Navi owns the
separate dynamic clearance margin; with its default 0.15 m on each side the
displayed avoidance corridor is therefore 0.85 m wide. The fallback used when
a chassis declares no footprint is 1.00 m wide.

The domain-42 input uses the existing socket subscription bridge. Output now
uses the official Slamware C++ SDK, **not ROS `/cmd_vel`**: the Tianyi hardware
check found zero subscribers on that topic. `nav.move_to` and `chassis_raw`
use REST actions; their existence does not establish a `/cmd_vel` receiver.
Discrete REST direction actions cannot preserve arbitrary simultaneous vx/wz.

A private `tianyi-loco-sdk` worker connects to `sdk_host:sdk_port` (defaults
`192.168.11.1:1445`, distinct from HTTP port 1448). It calls
`SlamwareCorePlatform::velocityControl(NotMonitored)` so visual following can
operate outside a prebuilt chassis map, then
`VelocityControlMoveAction::setVelocity(vx, 0, wz)`. This velocity action does not
stop solely because map-localization quality is low. It does not change global
speed/brake/emergency-stop parameters; command freshness, watchdog, velocity
limits, ownership checks and fatal SDK-error handling remain enforced.
`native/build_sdk.sh` pins the official ROS2 SDK 5.1.1 GCC11 package
and SHA256 for ARM64 and AMD64; it compiles only this private C++ worker, not
the vendor ROS server. Third-party license notices are installed in
`/usr/share/doc/tianyi-loco-sdk/`.

This SDK-backed path intentionally increases only the Tianyi image by the
installed native worker, its linked vendor dependencies and required notices.
The SDK archive, headers, sources and build tree are removed after compilation;
the size tradeoff is required because Tianyi exposes no usable ROS velocity
subscriber, while discrete REST actions cannot provide continuous combined
linear/angular servo control.

Bundle startup is inert. MCP/canvas `start` requires exactly one explicit
velocity topic. If supplied together, `input_topic` and the sole entry in
`input_topics` must agree. There is no fallback topic. Connect only Navi's
chassis `cmd` port. The head port can send a pure yaw with the same six axes.
Check that port 0 actually targets the chassis. When supplied at the top
level, in `control_interface` or in their groups, `format` must be
`control/velocity` and `resource` must be `base`. Group frames must match
`base_link` when declared. Legacy base frames may omit these fields.
[Core #562](https://github.com/4paradigm/phanthymotus/pull/562) declares the
target and [driver #1082](https://github.com/4paradigm/phanthymotus-driver/pull/1082)
checks it in the shared receiver. Retire the temporary source and topic
vetoes only once all supported producers and relays preserve per-frame
targets, receivers reject conflicts, the canvas blocks mismatches and
cross-wiring tests pass in both directions. Until then the chassis rejects
`/head_cmd` suffixes and `mcp__actucore__navi_head`, and the head rejects
`/navi/cmd` suffixes even on custom topics. Without a declared target,
pure yaw on the same port can be indistinguishable. Wire the head to port 2.

**The shipped configuration already sets `enabled: true` and `dry_run: true`.**
Once authorized for hardware testing, an enabled installation can switch to
`dry_run: false` with `config` or explicit `start` settings without restarting
the container. Settings are checked before opening the SDK. Omitted settings
retain deployment or previously configured values. Form defaults reflect those
current settings, and a successful start preserves them for a later stop/start.
An SDK connection failure is returned as an error, without silently succeeding
in dry-run. Starting an already paused/yielded session does not resume it.

**Legacy mounts missing `plugins.loco_servo` or its `enabled` key are dry-run
only.** With a ROS receiver and valid settings, upgrading adds the card
to `tools/list` and the canvas by default, and `info.dry_run_only`
is true. The driver forces `dry_run: true` on this path. A mounted
`dry_run: false` triggers a warning and has no effect.
Both `config` and `start` reject requests to disable dry-run. To change this
deployment setting, first obtain authorization, set `enabled: true`, review
the saved `dry_run` value and restart the container. Explicit `enabled: false`
hides the card. Otherwise, a missing ROS receiver causes a startup warning
and skips registration. A non-boolean enable flag also warns and skips the card.
An explicit null or list differs from an omitted section. If the section is
malformed or a toggle or speed setting fails validation, the bundle logs the
problem and skips this card only. Check the startup log for `plugins.loco_servo`,
correct the mounted settings and restart. No fallback limits are applied.

Starting in dry-run does not launch or connect the SDK worker or
create a chassis action. Turning dry-run off while running first requires a
successful read-only SDK connection. Connection alone creates no motion action.
An incompatible SDK/firmware, a disconnected SDK endpoint, or a failed SDK action
is reported as an error; no direction-action fallback is attempted.
The endpoint and actual firmware velocity/heartbeat behavior still require
hardware validation with the new image.

`info` returns the control descriptor, counts, last verdict/output, settings,
and `backend` (type, host/port, connection status, last acknowledged action ID,
error and heartbeat handover wait). `output_topic` is null: there is no ROS
velocity publisher to inspect. `published` is retained for clients, but now
counts successful backend velocity/stop calls (including a stop that was already
acknowledged idle), not network RPCs or measured physical motion.
The backend state/action ID describe the last acknowledgement, not a substitute
for odometry feedback; verify physical motion with `loco_state`.

`wz_limit` (rad/s, default = `max_wz`) clamps admitted non-zero turn commands
before the shared step clamp; explicit all-zero commands are never shaped.
This runtime setting takes effect
without stopping. `last_command_timing.turn` shows `requested_wz`, `wz_limit`
and `shaped_wz`. Angular velocity follows navi's requested turn subject to these
normal limits. Delay compensation and executed-turn integration have been
removed; legacy `yaw_latency_gain` values in saved configuration are ignored
and cannot reactivate them. The coefficient is absent from public card options.

The control descriptor may also carry per-axis response metadata such as
`response.wz = {gain, delay_s, settling_s, source}`. Those values are robot
properties for a planner to consume, not operator tuning knobs. Tianyi leaves
the block absent until the response has been measured or obtained from a
traceable vendor specification; it does not publish guessed timing values.

The input TTL must be positive and at most 1000ms, the cancellation window.
Every command requires `obs_stamp_ms`. TTL and observation age (600ms) are
admission checks. An already-stale
command is dropped and cannot resume motion or renew the watchdog. Once
admitted, a command no longer stops motion at its producer's per-frame TTL
(commonly 200ms). Its execution deadline ends 500ms after the original
ROS/bridge callback receipt; observation age does not shorten it. (With
`obs_stamp_ms + max_obs_age_ms` as an execution deadline, a stream of old
detections expired every frame and the per-frame clamp restarted from zero,
capping output at one step.) Input age/TTL failures
only drop the stale frame: they do not immediately stop a previously valid
command or renew either deadline. The motion deadline sets velocity to zero
without cancelling the held SDK action or its firmware heartbeat. A fresh
accepted frame can then update the same action directly. If no new valid frame
arrives for 1000ms, the action is cancelled and its heartbeat stops.
IPC, local queue and SDK reply time consume the original receive budgets,
never renew them. A detection older than 600ms is never admitted, however
many new packets reuse it. `control_interface.rate.watchdog_ms` reports 500 and
`max_obs_age_ms` reports 600 (admission). Deploy Python and the native
worker together; staged stopping requires the worker's advertised capability.
Python uses the original monotonic receipt time for its silence watchdog; the
native layer receives the remaining bounded execution deadline and independently
sets zero at the motion deadline and cancels at the one-second silence deadline
(with a 20ms polling interval while SDK calls are responsive), even if ROS stops
spinning. It never holds a queue of old velocity commands or reconnects/replays
a failed request. A blocked SDK reply times out (default 250ms), kills the worker
and pauses the card. While the worker owns a motion action it enables the
firmware's one-second heartbeat, including during a soft zero until the bounded
cancel deadline. This is a **seconds-resolution backup**, not a guarantee of an exact one-second stop
after a process crash or network failure. Firmware heartbeat behavior must be
checked on hardware. On an ambiguous failure, handover waits 1.5 seconds for
that firmware lease before another card is permitted to act. A faulted worker
requires explicit stop/start; it does not automatically regain control.

An already-confirmed idle backend does not send a second STOP RPC: this requires
a live worker, no fault, no armed motion, state `ready` and action ID zero. Motion,
unknown state, a dead worker and fault/firmware handover still follow the normal
stop and error paths. Fresh motion uses the same velocity action across short
soft stops; explicit stop, cancellation timeout or failure ends that action.
Forward and angular speeds are submitted together.

An input already past its TTL is dropped without changing its timestamps or
replaying it. A new staged-follow request that has already expired reports
`STALE` and does not renew or cancel the existing session; its original timers
continue to run. Legacy `SET`/`UPDATE` retain their confirmed-stop `EXPIRED`
semantics. A failed stop, transport/ownership error, or a cancellation lease
over 1000ms still follows the fatal pause/firmware-handover path.
`backend.expired_commands`, `last_expired_error`, and `last_write` distinguish
expiry from faults and expose the lease remaining before IPC and the latest
write round-trip time. These timings diagnose latency; they do not establish
the physical stopping time. Expiry and excessive-lease errors are now separate,
with remaining milliseconds reported for the native ingress check.

`backend.native` contains the latest ACK snapshot, not live chassis feedback:
`sequence`, `status` and `stats`. Native `stats.last_set` separates busy checks,
heartbeat start, action creation, ownership verification and velocity-write
times, plus the lease remaining before/after the write. Action start and
confirmed-stop counters, heartbeat refresh counts/times and a fixed stop reason
help distinguish SDK delay from action restarts. Timings include the full SDK
call and do not assume each SDK method is a network round trip. Missing or
malformed optional diagnostics do not change ACK/ERROR handling and never
extend the lease; older workers remain compatible.

The 20Hz command cap compares the starts of SDK applications, not the time
since the previous SDK acknowledgement. A regular 10Hz stream must not lose
every other command just because a vendor call took 70ms of its 100ms period.
When transport bunches arrivals closer than 50ms, the newest motion stays in
the bounded inbox until the next permitted apply slot instead of being thrown
away. Explicit zero always bypasses that pacing. Input TTL freshness,
observation-age limits and the 500ms receive watchdog remain enforced.

The ROS/MCP facade now runs the existing velocity controller in a separate
Python process (`loco_servo_process.py`), rather than in the camera bundle's
Python interpreter. The facade sends original input and receive timestamps over
a nonblocking Unix datagram channel, retaining a priority zero and the latest
motion under backpressure. Lifecycle RPC uses a separate channel; waiting for an
`info` response does not block command reception or SDK execution in the child.
The child owns the shared ControlSink, declared velocity-step limits, watchdog and SDK
backend. Its dedicated control thread consumes the latest command and performs
synchronous SDK calls. The event wakes on arrivals;
an independent maximum-20ms wait bounds watchdog, standing and deferred-apply
checks, without periodically replaying old commands. A separate priority zero slot clears
older pending motion and cannot be overwritten by a later nonzero command;
at most two messages are retained. Intermediate motion frames are coalesced,
not queued in arrival order. Original timestamps/TTLs remain unchanged, so a
frame that has expired while waiting is rejected rather than retimestamped or
replayed. Pause, stop, configuration changes and restart clear pending input;
old-generation receivers and workers cannot deliver motion to a new session.
The process starts only on card start. A session nonce, lifecycle epoch and
subscription generation reject input queued before pause/resume/config/restart.
Standing feedback must be received again after each lifecycle barrier, so a
queued old Bool cannot authorize new motion. Even an idempotent start/config
confirms STOP before clearing pending input. Stop confirms the chassis hold,
joins the controller thread and reaps both child and native helper. Parent EOF
also closes input and stops the child. Unexpected transport/child failure closes
admission and terminates the owned process group; unconfirmed termination or an
unexpired firmware backup wait blocks handover/restart. No automatic restart or
command replay occurs.

When the previous motion lease has expired, a capable native worker accepts
the next fully validated fresh motion in one `UPDATE` request. It confirms any
expired old action's stop, rechecks the new command's original deadline, then
starts/updates velocity before returning one ACK. The driver synchronizes the
shared sink's baseline to zero without an extra STOP/ACK round trip. This
reduces recovery delay; it does not keep expired motion alive or remove the
physical stop required by an expired lease. A failed stop remains fatal, and a
new deadline consumed by stopping never starts a new action. Ordinary `SET`,
zero, pause, configuration changes and explicit handover keep their normal paths.

The capability is negotiated only by a valid initial idle handshake, exposed as
`backend.capabilities.atomic_expiry_update` and `dispatch.expiry_update=native_atomic`.
Older workers remain on `stop_then_set`: after a synchronous confirmed stop,
the controller checks the inbox once more for a priority zero or newer motion
from the same source and priority. Replacement frames still pass full validation
and arbitration with unchanged timestamps. Other sources, priorities and
duplicate/regressing sequence numbers stay queued for normal processing.

`input_queue` reports bridge-delivered `received`, control-selected `processed`,
`coalesced`, lifecycle-`cleared`, `pending`, the latest receive gap and inbox
wait in milliseconds. Existing `counts.received/accepted/dropped` describe the
selected frames examined by the control sink, not intermediate coalesced
frames. `soft_holds` counts local zero-speed holds that retain the action;
`holds` counts hard-stop paths, not distinct physical stops. Native
`soft_stops` and `confirmed_stops` distinguish zero-speed holds from confirmed
action cancellation. During a short gap, `action_id` should stay the same;
after the one-second cancellation deadline, the next motion creates a new one.
`counts.refreshed_after_stop` is retained as a legacy diagnostic field. Freshness
and arbitration now run before any compatibility stop, rather than stopping to
refresh a not-yet-admitted candidate.
`dispatch.mode=process_worker`, `worker_pid`, `worker_alive` and `worker_failed`
identify the isolated controller and expose its health. `controller_mode` is
`dedicated_worker`; `backend.process_id` identifies the native helper.
`transport` reports facade pending slots and coalescing; `input_queue` reports
the child's inbox. Neither counter acknowledges an SDK write.
`last_command_timing`
reports the selected command sequence/TTL, command and observation ages,
remaining lease before/after apply, and apply round-trip duration. `receive_age_ms`
measures generation-to-driver-callback age; `local_wait_ms` measures callback-to-
submission delay, including any synchronous stop before submission. These
measurements are tied to that selected frame, even if a newer one has arrived.
`dispatch.execution_deadline_basis` and the same field in `last_command_timing`
are `receive_watchdog`; `receive_watchdog_ms` is 500. `ttl_ms`
remains the producer's input freshness limit and is not the execution lease.
Continuous
publication alone cannot guarantee continuous motion: expired observations,
receive-watchdog gaps, stale input, explicit zeros, invalid commands and SDK faults still stop or refuse
motion. These timings distinguish those cases from local queue delay.

Nominal acceleration settings default to 0.3 m/s² and 2.0 rad/s². At the
declared 10Hz cadence they become 0.03 m/s and 0.2 rad/s per accepted command in
`limits.max_delta_per_step`; pinned axes have positive tiny step values.
ControlSink is the only step limiter, and its `CLAMPED` verdict reports the
result. There is no second ramp in the SDK callback. Like R1, this is a fixed
per-command step contract, not a strict elapsed-time acceleration guarantee at
a different cadence. The first command is also step-limited from a zero
baseline. `limits.zero_immediate=true` makes a requested zero on either active
axis take effect immediately, including stopping forward motion while still
turning. Pause, stop, lease expiration and watchdog stop also bypass shaping.
Cancelling an SDK action
addresses only this worker's held action handle. Before beginning or updating
motion, the worker checks for another active action or replacement of its own
handle; it refuses to overwrite that action. Raw velocity streaming does not
add obstacle avoidance.

If a native `STALE` reply explicitly confirms that the SDK has already zeroed
velocity, the driver also rebases the shared sink to zero. A stale packet alone
does not change that baseline or renew any accepted deadline. This prevents the
next valid frame from jumping from a remembered old speed after a real stop.

Like R1's per-frame velocity execution, continuous fresh input updates the held
SDK velocity action. A nonzero requested target that passes through exactly
zero during a step-limited reversal sends a zero-velocity update,
without cancelling and recreating that action. The staged `FOLLOW` operation
carries the intermediate zero while retaining the original bounded deadlines.
Legacy workers with the `ZERO` capability can also retain an existing action
across a ramp crossing; older workers safely fall back to stopping. Neither
zero path creates an action while idle. An explicit all-zero input during a
live lease updates the held SDK action to zero without cancelling it, so a
following fresh command can update the same action. A zero received while idle
is a no-op. Lifecycle stop/pause/handover still cancels immediately; the 500ms
receive watchdog first commands zero and the one-second cancellation deadline
then cancels a silent stream. The 600ms observation admission limit still
rejects stale commands.

Configure loco_servo exposes live settings via `action: config`:

| Setting | Default | Effect |
| --- | --- | --- |
| `dry_run` | true | Validate, shape and count commands without SDK motion; enabling it during real execution first stops/cancels the old SDK action |
| `rotate_only` | false | Suppress translation and preserve yaw rate; unsupported axes remain rejected |
| `require_standing` | false | Require fresh true feedback from a configured domain-0 Bool source; missing/stale/false feedback stops/refuses motion |
| `speed_preset` | normal | Forward-speed limit: `slow` = 0.15, `normal` = 0.30, `fast` = 0.50 m/s; yaw is unchanged |
| `min_vx` | 0 | Measured minimum stable forward speed (m/s), advertised only as `control_interface.limits.min_magnitude[0]`; 0 declares no floor |
| `linear_acceleration` | 0.3 | Nominal m/s² at expected_hz, converted to a shared per-command velocity step |
| `angular_acceleration` | 2.0 | Nominal rad/s² at expected_hz, converted to a shared per-command angular-velocity step |

Changing a speed preset or acceleration setting stops the old motion before
applying the new setting. The next fresh command starts under the new setting.
The preset changes the advertised and enforced `vx` limit; it never silently
multiplies Navi's command and never changes `wz`. Restart Navi after changing
the preset so it snapshots the new downstream limit. `info` reports
`speed_preset`, `vx_limit`, both acceleration settings and the existing
`acceleration_limits` block; a control-process restart preserves settings
within the running Driver. Persist custom settings in the card configuration
or deployment YAML for container recreation.

The 0.50 m/s fast preset is an operational ceiling, not a claim about the
vendor's maximum speed. First verify it with dry-run, then in an open area with
an operator ready to stop the chassis. Use `normal` again if tracking or braking
distance is not acceptable.

`min_vx` must be measured on the chassis before setting it, and cannot exceed
`max_vx`. The servo never raises small input velocities to this value. Existing
Navi can read this planner metadata after it is restarted; Navi code and arrival
logic are unchanged. With the default 0, this change cannot promise to resolve a
goal stalled just outside its distance threshold. Arrival completion/tolerance
requires the planner or a measured minimum-speed declaration, not an invented
floor applied blindly to all motion (including obstacle slowdowns).

Tianyi has no verified native standing FSM in the supplied API. Do not enable
`require_standing` without a verified `standing_topic`. Feedback expires after
`standing_timeout` (default one second). These source parameters and SDK endpoint
parameters live in `plugins.loco_servo` in the deployment YAML.

`pause` stops but retains the subscription; `resume` accepts newly generated
commands. Start/resume/config changes drop pre-transition commands. `stop`
returns idle and releases nodes/worker only once the stop is confirmed (or the
failed worker's firmware lease wait has elapsed); otherwise it reports an error
and remains paused. Starting after stop creates a new worker with no replay.

At the bundle dispatch boundary, a running `loco_servo` session reserves the
chassis for its incoming velocity stream (normally ActuCore `navi`). Waiting
for commands, dry-run and temporary watchdog holds retain this reservation.
`info.chassis_reserved` reports this local reservation; it does not confirm SDK
ownership. Ordinary `nav.move_to/move_by/rotate/rotate_to`, `home.go_home` and
`chassis_raw.move/rotate` requests return an occupancy error without pausing the
stream or writing zero velocity. Pause or stop `loco_servo` explicitly before
switching to those cards. Driver `nav` is a separate REST navigation card from
ActuCore `navi`, which publishes velocity for `loco_servo`.

`nav.cancel`, `home.cancel` and `chassis_raw.brake` bypass the priority rejection
and retain the existing stop handshake. An unconfirmed SDK stop still blocks
handover. Successful handover cancels the owned velocity action and disables its
heartbeat before the other card runs; the yielded stream emits no more motion,
zero or heartbeat writes. Starting/resuming after call-shaped motion still
requires explicit `nav.cancel`, `home.cancel` or `chassis_raw.brake`. Existing
card implementations, `nav_client.py` and `loco_state` are unchanged. Controllers
bypassing the bundle need separate coordination; the SDK firmware heartbeat is
global, with only one active token.

If the first velocity command finds a foreign SDK chassis action, the native
worker reports a recoverable `BUSY` hold. It does not start a heartbeat, create
an action, write velocity, cancel or preempt the foreign owner, and the card
remains running. Each later **fresh** navi frame may retry; once the chassis is
idle, that frame creates the velocity action without requiring a card restart.
No old command is replayed after the owner releases the chassis. A foreign
action held for several seconds may still make navi's independent blocked-motion
detector end its task; explicit `nav.cancel`, `home.cancel` or
`chassis_raw.brake` remains the immediate handover path. Ownership loss after
loco_servo has created its own action remains a fatal fault requiring restart.

SDK ownership failures distinguish an empty held handle, an empty current action,
and different action IDs. Error-path diagnostics include available handle IDs,
statuses and reasons. These diagnostics do not relax ownership checks or add
SDK reads to successful velocity updates. An empty current action alone does
not establish that another controller took over; inspect the recorded details.

### First deployment checks

Before upgrading, check Navi and any relay. The chassis now refuses messages
with missing `obs_stamp_ms` or `ttl_ms` above 1000. Upgrade or correct the
producer first. Preserve the actual observation time in Unix milliseconds
and use a positive TTL no greater than 1000 ms. An observation aged 600 ms
or more is stale. If `counts.received` increases while `counts.accepted`
stays flat, inspect `last.reason`, the timestamps, clock sync and transport
delay in dry-run before any separately authorized hardware test.

1. Keep **空跑 = Yes**, start the canvas and issue a navi goal. `received`,
   `accepted` and `dry_run_commands` should increase; `published` stays zero.
   Navi's blocked detector can fire because dry-run intentionally causes no motion.
2. For an authorized hardware test, verify `dry_run_only: false` first.
   After starting with dry-run off, check for
   `backend.type = slamware_sdk`, `connected = true`, and no backend error.
   Check odometry against small vx-only, wz-only and combined commands.
3. Test zero, pause, stop, input loss, worker loss, and transfer to/from nav/home
   before using unattended navigation. In an unmapped area, verify that low
   localization quality alone does not terminate visual following. Read the
   actual stop result, not just the UI button state.

Official references: [platform and heartbeat API](https://developer.slamtec.com/docs/slamware/cpp-sdk-en/4.6.2_rtm/slamware_core_platform/),
[velocity action](https://developer.slamtec.com/docs/slamware/cpp-sdk-en/2.8.2_rtm/VelocityControlMoveAction/),
[SDK downloads](https://www.slamtec.com/en/support).

## Head servo card

**头部接线与排错**。天轶 `head_servo` 优先接 Navi 端口 2 的
`head_cmd`（`control/head_velocity`）。先保持空跑，启动后用 `info`
核对话题和 `counts.accepted`。
传入 `input_topics` 时只能有一路，同时传 `input_topic` 时必须一致。多路、
冲突或以 `/navi/cmd` 结尾的接线会在启动工作进程前报错。

若在自定义话题使用 Navi 端口 0 控头，来源 `mcp__actucore__navi`
每帧顶层都须同时带 `format: control/head_velocity` 和 `resource: head`。
只有提供逐帧标记的 Core 或兼容生产端才支持这种接法，旧版缺任一项请改接端口 2。其余合法头部流仍可省略这两项。
命令、描述回显及分组中的显式声明须一致，`frame` 和 `frame_id` 须指向
`head_link`。检查失败时查看 `last.reason`。来源和话题检查只用于兼容旧版，
不授予实动权限。若转发端同时更换话题、改写来源并省略目标信息，
单凭纯偏航数值无法判断它要控制哪个部位。

随包 `plugins.head_servo` 默认启用且空跑。旧挂载缺少 `enabled` 或明确关闭时
保留关闭。启用后若缺少 ROS 接收端，启动日志会提示 `plugins.head_servo 缺少 ROS 接收端`。
缺接收端、配置段类型错误、开关非布尔值或限值错误时，工具包会跳过
头部卡。启动、暂停恢复和切换空跑状态后，须等待时间戳严格晚于切换毫秒的新帧。
恢复或切换空跑状态保留各来源已接受的序号，系统时钟回拨也不会降低会话时间下限。
头部沿用原有计数规则。早于会话下限的帧由共享控制器拒绝，`last.reason` 含
`predates`，计入 `counts.rejected`。底盘对仅因早于会话下限被丢弃的帧计入 `counts.dropped`。
两者都不会执行旧帧。

`head_servo` is a continuous angular-velocity actuator for Tianyi 2.0's head
(`head_link`, domain-42 `control/head_velocity` input -> domain-0 `/head/cmd_pos`
position increments). It accepts `motus.control/1` `twist` messages using `wy`
(pitch rad/s, down-positive) and `wz` (yaw rad/s, left-positive); `vx`, `vy`,
`vz`, and `wx` are pinned to `[0, 0]`.

- **Default dry-run**: new cards default to `dry_run: true`, validating and
  counting incoming commands without publishing to `/head/cmd_pos`. No real
  head motion occurs until `dry_run: false` is explicitly set in `start` or
  `config`.
- **Lifecycle & arbitration**: bundle startup is inert; only MCP/canvas `start`
  with one explicit `control/head_velocity` stream subscribes. A single
  `input_topics` entry and `input_topic` must agree if both are supplied.
  Prefer Navi port 2 (`head_cmd`). The card rejects `/navi/cmd` suffixes at
  start. On a custom topic, the port 0 source `mcp__actucore__navi` needs
  both `format: control/head_velocity` and `resource: head` at the top of
  every frame. This requires Core #562 or an equivalent producer. With
  older Core versions, use port 2. Explicit targets in
  messages, echoes and groups must agree and frames must match `head_link`.
  These compatibility checks cannot distinguish unlabeled yaw
  commands if a relay changes both topic and source. `head_servo` and
  `head` / `head_gesture` share atomic bidirectional arbitration: active head
  gestures block `head_servo` start/resume, and a running `head_servo` blocks
  discrete head/gesture motions until paused or stopped.
- **Safety & limits**: hardware caps are `pitch [-25°, +25°]`,
  `yaw [-90°, +90°]`, with conservative default soft limits
  `pitch [-18°, +22°]`, `yaw [-85°, +85°]` (leaving margin before mechanical
  stops), angular-velocity caps (`max_wy` default `0.6 rad/s`, `max_wz` default
  `1.0 rad/s`), and position lead clamping (`max_lead_deg` default `8°`). Commands are blocked on stale
  `/head/status`, motor faults, robot power-off, or `/power/board/key_status`
  emergency stop. Explicit zero-velocity braking after motion, the 500 ms
  watchdog, `pause`, and `stop` each publish a single feedback-anchored hold
  command so the motor controller stops immediately without coasting to the
  `max_lead_deg` lookahead, and live `config` updates call
  `ControlSink.reconfigure()` in place. Limit-only updates keep the slew
  baseline. Start, resume and dry-run changes require a command stamped
  strictly after the transition millisecond. Resume and mode changes keep
  sequence and priority history and restart the velocity ramp from zero.
  Clock rollback cannot lower the session's minimum timestamp. For compatibility
  the head keeps the sink's `REJECTED` verdict and `counts.rejected` for
  pre-session frames (`predates`). The chassis counts a session-only drop in
  `counts.dropped`. Neither card executes the frame.
- The bundled head card is enabled in dry-run. An omitted or false
  `plugins.head_servo.enabled` keeps the head card off. If enabled without a
  ROS receiver, the head card is skipped with a startup warning. A malformed
  section, toggle or limit also generates a warning and skips only this card.

## Head camera snapshot card

The `vision_capture` card subscribes to `/ob_camera_head/color/image_raw` and
provides `capture_image`, `record_video`, `start_recording`, `stop_recording`,
`list`, and `delete` actions. Each capture or recording is saved under
`/opt/phanthy-motus/data/images` and returns a channel-visible path. The
driver derives the corresponding `/work/resource/...` path from the persistent
mount (or uses `PHANTHY_CHANNEL_OUTPUT_DIR` when a deployment uses another
mount). Use that returned path with `channel_reply(files=[{"path": "..."}])`
to send media through Feishu or Telegram. Use `image_name` (without `.jpg`)
for photos and `video_name` (without `.mp4`) for videos. To delete media, pass
Use `delete` with the complete filename in `name`, including `.jpg` or `.mp4`.

## Wrist camera card (`wrist_camera`, multiple instances)

Add `wrist_camera` to the canvas once per desired view. Each instance exposes
**RGB first, Depth second**; each output can be connected independently:

| Port | Output topic | Format |
| --- | --- | --- |
| RGB | `/<namespace>/wrist_camera/<instance_id>/<side>_rgb` | `image/jpeg` |
| Depth | `/<namespace>/wrist_camera/<instance_id>/<side>_depth` | `image/depth-zlib` |

Hyphens in a canvas instance ID become underscores in ROS topic names.
Conflicting normalized instance IDs are rejected. The final topic segment is
`left_rgb`, `left_depth`, `right_rgb` or `right_depth`, so existing Core monitor
panels distinguish wrist sides without frontend changes. Changing the device
keeps the topic; changing the wrist side changes its suffix. After first binding,
changing side, or upgrading from the previous `/rgb` and `/depth` suffixes, refresh
the canvas/monitor to resolve the current instance topics and connections.
The four former `camera_wrist_{left,right}_{rgb,depth}` cards are replaced by
this tool. Existing canvases using those names must replace the old cards,
select their devices, and reconnect RGB/depth to the corresponding ports.

### Select a device and wrist side

Use the card's instance settings (the same mechanism as `ext_mic`). This
change does not relocate settings to the resource sidebar or modify Agent Core.
An unconfigured newly dropped card must be bound before it can supply data:

| Setting | Values | Meaning |
| --- | --- | --- |
| `side` | `left`, `right` | Physical wrist label; required, never inferred |
| `device_id` | selected device | Stable physical device identity; required |
| `fps` | `auto`, `15`, `30` | A supported native frame rate |
| `resolution` | `auto` or a discovered size | Native RGB resolution; depth stays 640x480 |

Confirm physical placement from a label, cable, or preview. If cameras are
installed on the opposite wrists, change the device selection or side labels.
No image rotation, flip, mirror, resizing, or depth-to-colour alignment is
performed. The card does not establish a wrist extrinsic calibration.

Select the intended camera explicitly, even when only one device is connected.
Device selection has no `auto` mode. Saved physical identities are preserved;
unresolved legacy `auto` configurations require selecting a camera again.
Configuration replays and hotplug events never switch to another camera.
RealSense identities use the SDK serial (without assuming a serial length or a
D405 model name). UVC uses `/dev/v4l/by-id` when available, otherwise its USB bus
path: cameras without unique serials should be rechecked if moved to another
USB port. Renumberable `/dev/videoN` indices are not saved as identities.

### Discovery and supported streams

Discovery runs in an isolated process and refreshes periodically (three seconds
between scans, with an eight-second scan deadline). Updated device choices are
advertised through `tools/list`; reopen the settings after Agent Core refreshes
the driver definition. `info` also reports `available_devices` and
`discovery_errors`. Querying `info` does not start or restart capture.

- RealSense: enumerate native RGB8/BGR8 and Z16 profiles using the installed
  `pyrealsense2` SDK, without a camera-model whitelist. This is not a guarantee
  that every RealSense model/firmware works with the pinned SDK.
- Standard USB/UVC: enumerate capture formats with `v4l2-ctl` and capture through
  OpenCV/V4L2. Metadata nodes and duplicate interfaces on one USB bus are
  excluded. UVC provides **RGB only**; the depth port remains in position 1 and
  reports `streams.depth.state: unavailable`. No synthetic depth is generated.
- SDK-owned RealSense/Orbbec nodes are excluded from generic UVC capture to
  avoid duplicate devices, IR/depth mistaken for colour, or stealing the head
  camera. Other vendors' RGB-D SDKs are not implemented by this change.

The container must see the camera's USB devices; the existing privileged
`/dev:/dev` mount supplies this. Cameras attached to another compute board need
capture/transport on that board and are not discovered by local enumeration.

The RGB resolution dropdown is built from the discovered native profiles, with
device names in the labels. It lists the union of usable sizes across devices;
existing Core does not dynamically filter it when the device field changes.
Reopen settings after the tool definition refreshes to see hotplug changes.
The driver validates the chosen device and frame rate when applying settings,
and retains saved offline sizes labelled as currently unavailable. Sizes that
cannot pair with native 640x480 depth at any common frame rate are excluded.

`auto` prefers 15 FPS and native 640x480 where supported, then selects a common
native frame rate and available RGB profile. Explicit RGB size selection does
not resize or change native depth: RGB may be 1280x720 while depth stays 640x480.
Unsupported requests fail with a clear error. **Native depth must be 640x480**, because the current Core
`image/depth-zlib` decoder assumes that size. Other native depth sizes are
reported as unsupported, not resized. Depth is the SDK Z16 data converted using
its actual depth scale to little-endian uint16 **millimetres**, then zlib
compressed; zero means invalid, and out-of-range values do not wrap.

### Preview, sharing, stop and reconnect

Saving a valid instance configuration starts its preview without **Start
Intelligent Control**. Instance bindings and requested preview states are saved
atomically under `/opt/phanthy-motus/data/wrist-camera.json` (the mounted data
directory), so an active preview can be restored after a driver restart.
Saving or replaying the same configuration keeps healthy capture running and
resumes a stopped preview without **Start Intelligent Control**.
Global `info()` advertises enabled instances' topics for Core's periodic
discovery and monitor registration. Allow the next driver heartbeat (up to
30 seconds) after saving a new instance for monitoring to discover its streams.
Removing a card or stopping its project sends `stop(instance_id)` and disables
its preview. Driver shutdown closes all capture resources while retaining the
saved requested state. Do not run two Tianyi driver services against one state
file or the same cameras.

Instances bound to the same physical camera share **one** capture process and
one native stream configuration, with separate topic pairs. Their `side`
labels may differ. Conflicting frame-rate/resolution requests report an error;
stop other users before changing shared capture settings. Stopping one instance
removes only its publication routes; stopping the last releases the device.

Route updates are acknowledged after any in-flight publication completes.
After a successful stop returns, that instance receives no new publications;
DDS messages already queued in transport/subscribers cannot be retracted. An
unresponsive worker is closed after a bounded route-update timeout, and the
remaining requested instances are restarted by the monitor. A native SDK crash
cannot terminate the body-controller process.

A requested instance reports `loading` until fresh frames arrive, `running`
when all supported channels are fresh, and `error` on capture failure or a
12-second first-frame timeout. `streams` reports per-channel freshness/errors;
a healthy RGB stream cannot hide a missing required depth stream. After the
startup grace, a living worker with no fresh supported stream is restarted,
including native startup/read hangs. A fresh sibling stream is preserved. A selected
camera's disappearance stops its session and reports an error; reinserting the
same device retries only instances that remain enabled. Discovery failure alone
does not tear down a healthy capture. Capture requires the loopback-only
`/opt/phanthy-motus/dds-local.xml` profile and publishes on domain 42, without
changing the vendor's domain-0 participant or head-camera services.

RGB/depth remain **unaligned**. ROS timestamps use the host clock, with raw SDK
timestamps reported separately when available; no hardware synchronization is
claimed. Actual per-stream SDK intrinsics are exposed through `camera_info`;
uncalibrated UVC optics remain unknown.

### Runtime dependencies

The image installs `v4l-utils` for UVC capability discovery and pins the prebuilt
Linux ARM64 / CPython 3.10 wheel `pyrealsense2==2.56.5.9235`; no SDK source build
or pip cache is included. All Python dependencies remain in `requirements.txt`.
The wheel is 4,338,854 bytes downloaded / 13,796,155 bytes unpacked (about
4.14 / 13.16 MiB); these are package sizes, not a measured image-size delta.
`libusb-1.0-0` remains an explicit runtime dependency because that wheel declares
`libusb-1.0.so.0` in ELF `DT_NEEDED` and the checked base image did not supply it.

## Raw arm joint card

`arm` directly commands seven joints per selected arm in this canonical order:

```text
[shoulder_pitch, shoulder_roll, shoulder_yaw,
 elbow_pitch, wrist_yaw, wrist_pitch, wrist_roll]
```

The card always exposes separate `left_positions` and `right_positions` arrays
in degrees and publishes both arrays in one 14-joint command, so the arms can
move to different poses simultaneously. There is no `side` selector. Raw arm
input is never mirrored automatically. To create a mirrored right-arm pose manually, negate
shoulder roll, shoulder yaw, wrist yaw, and wrist roll (indices 1, 2, 4, and 6)
from the left pose. Right-arm motor IDs are 21-27 and left-arm IDs are 11-17.
`move_pos` accepts speed [0.2, 1.5] rad/s. `move_ctrl` accepts seven-element
`kp` [10, 200] and `kd` [5, 50] arrays shared by both arms. Raw-control defaults
are `kp=50` and `kd=20` for every joint. The bounded tuning range includes the
tested lower-gain and original-default combinations while excluding zero
position stiffness and the previous unverified extreme upper bounds. These are
still not vendor-certified gains.

`move_pos` uses the rated-current limits from the Tianyi joint specification
table instead of one fixed current for every arm motor. In joint order, each
arm uses `[35, 23, 8, 8, 8, 5, 5]` A for shoulder pitch, shoulder roll,
shoulder yaw, elbow pitch, wrist yaw, wrist pitch, and wrist roll. The same
limits apply to left motor IDs 11-17 and right motor IDs 21-27. Raw and semantic
head position commands use 5 A for motor IDs 1-3. `move_ctrl` has no current
field and is unaffected by this mapping. Do not increase these values beyond
the specification; clear the workspace and keep the emergency stop available
when validating the higher-current shoulder joints.

`move_ctrl` sends a position step with target speed and feed-forward torque set
to zero. The vendor-side controller applies `kp` and `kd`; this driver does not
calculate the PD output or impose a trajectory speed limit. Use small target
changes, begin with low gains, keep the emergency stop available, and use
`move_pos` when bounded motion speed is required.

In practical terms, `move_ctrl` is intended for controller commissioning,
pose holding and already-validated compliant interaction where the operator
needs to tune joint stiffness and damping. Higher `kp` generally increases
position response and holding stiffness but can increase impact and overshoot;
lower `kp` is more compliant but can leave a larger load-dependent position
error. Higher `kd` generally adds damping, while insufficient `kd` can allow
overshoot or oscillation. The exact control law runs in the vendor controller,
so these effects are guidance rather than a driver-side torque calculation.
The same seven-element gain arrays are applied to corresponding joints on both
arms. Do not use `move_ctrl` as a substitute for `move_pos` for routine poses,
large position steps or semantic gestures.

Both modes reject malformed arrays and poses outside the checked-in URDF
limits. They check fresh `/arm/status`, selected motor faults, emergency stop,
and power state before publishing, then wait for newer feedback. Do not command
the raw `arm` and `arm_gesture` cards concurrently because both can publish to
`/arm/cmd_pos`.

For compatibility with dashboard array fields, `left_positions`,
`right_positions`, `kp`, and `kd` accept either native JSON arrays or strings
containing a JSON array. Both forms are decoded into seven numeric values before
the same range and URDF checks run. Direct callers using the former `positions`
field remain supported as a fallback, but its values are sent unchanged to both
arms and are no longer mirrored.

## Head gesture card

`head_gesture` turns safe, bounded head-position commands into cancellable
semantic sequences.

| Item | Value |
|---|---|
| Tool name | `head_gesture` |
| Tool type | `actuator` |
| Robot-side output | `/head/cmd_pos` |
| Message type | `bodyctrl_msgs/msg/CmdSetMotorPosition` |
| Actions | `nod`, `shake`, `scan`, `tilt`, `reset`, `stop` |

Yaw, pitch and roll are clamped to the limits already documented by the raw
`head` card. Starting a new gesture cancels the remaining frames of the previous
gesture; `stop` cancels future frames without issuing an additional pose. A nod
moves from neutral to positive pitch (down) and back to neutral; it never passes
through negative pitch (up).

Before publishing, the card checks fresh `/head/status` data, all three head
motors, motor error codes, emergency-stop state and power state. It then waits
up to two seconds for newer status and verifies that the head moved or was
already at the target. A verified call returns `feedback_verified: true`;
failures return `state: error`, a stable diagnostic `code`, details in the MCP
result, and protocol-level `isError: true`.

| Action | Dashboard defaults | Allowed range |
|---|---|---|
| `nod` | cycles 2, amplitude 12°, speed 30°/s | cycles 1–5, amplitude 5–20°, speed 5–60°/s |
| `shake` | cycles 2, amplitude 25°, speed 30°/s | cycles 1–5, amplitude 5–45°, speed 5–60°/s |
| `scan` | cycles 2, amplitude 25°, speed 30°/s, hold 1.0s/side | cycles 1–5, amplitude 5–45°, speed 5–60°/s, hold 0.2–3.0s/side |
| `tilt` | left, amplitude 12°, speed 30°/s, hold 0.8s | side left/right, amplitude 5–20°, speed 5–60°/s, hold 0.2–3.0s |
| `reset` | speed 30°/s | speed 5–60°/s |
| `stop` | no parameters | no parameters |

## Arm gesture card

`arm_gesture` provides semantic arm motions on top of the existing joint-level
`arm` card. Every gesture, and `reset`, also opens the palm of the selected
side (`hand.open_palm`, on `/inspire_hand/ctrl/{left,right}_hand`) together with
the first arm frame, so the `hand` card does not need to be started. The palm is
best effort: if the Inspire controller is not subscribed, the arm still moves and
the result lists that side under `palm_not_opened`; `palm_opened` lists the
others. Nothing confirms the fingers actually moved. The card holds `hand_l` and
`hand_r` as well as both arms, so Agent Core does not run `hand` gestures
alongside it.

| Item | Value |
|---|---|
| Tool name | `arm_gesture` |
| Tool type | `actuator` |
| Robot-side output | `/arm/cmd_pos`, `/inspire_hand/ctrl/{left,right}_hand` |
| Message type | `bodyctrl_msgs/msg/CmdSetMotorPosition`, `sensor_msgs/msg/JointState` |
| Actions | `salute`, `welcome`, `raise`, `shake_hands`, `high_five`, `clarify`, `reset`, `cancel` (lifecycle `stop` is also accepted) |

The right-arm poses are mirrored from the left-arm definitions and remain
inside the checked-in URDF limits. The preset poses still require low-speed,
clear-area calibration on the target robot before production use. Do not run
the raw `arm` card and `arm_gesture` concurrently because both publish to the
same controller topic.

The semantic poses use a preparation frame before the final gesture. For
`welcome`, `salute`, and `high_five`, shoulder roll and shoulder yaw first
establish the elbow-flexion plane; elbow pitch can then raise the forearm
instead of leaving it horizontal in front of the torso. `salute` uses two
blended stages: the preparation frame bends the elbow and moves wrist yaw to
25 degrees; the second frame raises the upper arm laterally, flexes the elbow
to approximately 110 degrees, and completes wrist yaw at 50 degrees. In this
URDF chain, shoulder yaw rotates the downstream
elbow-pitch axis: positive left-arm yaw (mirrored negative on the right) makes
negative elbow pitch lift and fold the forearm inward, while the opposite yaw
direction drives the forearm downward. The preparation stage has no dwell and
hands off at 90% of its calculated transition time to avoid stop-start motion.
The action is intentionally limited to one arm at a time to avoid interference
near the head. The preparation frame bends the elbow before completing the
shoulder rotation, avoiding a fully extended sweep near the head. `welcome`
raises the hand beside and above the torso rather than in front of the chest.
It keeps shoulder yaw and all wrist axes fixed at their selected values, with
all three wrist angles remaining neutral throughout. It sweeps elbow pitch
between -110 and -90 degrees, which the checked-in URDF places mainly along the
lateral axis; changing shoulder yaw here would instead move the hand mainly
forward and backward.
`raise` lifts the upper arm close to overhead while keeping only a moderate
elbow bend, making its silhouette distinct from `welcome`.
`shake_hands` extends one arm with a smaller shoulder-pitch angle than the old
forward-reach pose and uses a small elbow sweep for the handshake.
`high_five` places the wrist approximately 0.37 m in front of the torso plane
and at approximately the shoulder-joint height in the checked-in URDF.

Wrist pitch stays neutral in every semantic frame. `salute` moves wrist yaw
progressively from 25 degrees in the preparation frame to 50 degrees in the
final frame. `welcome` keeps all wrist joints at zero for the entire sequence.
For the left-arm `high_five`, wrist roll moves from 10 degrees in the
preparation frame to 50 degrees in the final frame; the right arm uses the
mirrored negative angles.

The URDF defines joint axes and limits but contains no hand palm frame and no
arm visual/collision geometry. Palm-facing wrist values are therefore
conservative starting points, not geometrically proven orientations. Calibrate
`welcome`, `salute`, and `high_five` one arm at a time at low speed
with a clear workspace. Bilateral `salute` remains blocked because the hands
move near the head. Bilateral `high_five` is allowed because its mirrored paths
remain separated in front of the shoulders. Actions such as clapping, hugging,
and crossing arms are intentionally not provided until collision geometry or a
separate collision checker is available.

Before publishing an action, the card checks fresh `/arm/status` data, all
selected motor IDs, motor error codes, the physical/remote emergency stop and
power state. After publishing, it waits up to two seconds for a newer
`/arm/status` sample and verifies that a selected joint moved (or was already
at the requested target). The MCP result therefore distinguishes a scheduled
action from controller feedback with `feedback_verified: true`. Failures return
`state: error`, a stable `code`, the human-readable `error`, and relevant
diagnostic details.
MCP tool failures are also marked with the protocol-level `isError: true`, so
the dashboard/agent can distinguish them from successful results without
parsing the text payload first.

The SDK does not expose a dedicated "self-check completed" field in the message
types used here. A no-motion result can therefore identify an incomplete
self-check/Not Ready state as a likely cause, but cannot claim it conclusively.
Complete the documented startup self-check and confirm the whole-body status
light indicates Ready before running arm actions.

| Action | Dashboard defaults | Allowed range |
|---|---|---|
| `salute` | right arm, speed 0.5rad/s | side left/right, speed 0.2–1.5rad/s |
| `welcome` | right arm, cycles 2, speed 0.5rad/s | side left/right/both, cycles 1–5, speed 0.2–1.5rad/s |
| `raise` | right arm, speed 0.5rad/s | side left/right/both, speed 0.2–1.5rad/s |
| `shake_hands` | right arm, cycles 2, speed 0.5rad/s | side left/right/both, cycles 1–5, speed 0.2–1.5rad/s |
| `high_five` | right arm, speed 0.5rad/s | side left/right/both, speed 0.2–1.5rad/s |
| `clarify` | right arm, cycles 2, speed 0.35rad/s | side left/right only, cycles 1–5, speed 0.2–0.35rad/s |
| `reset` | right arm, speed 0.5rad/s | side left/right/both, speed 0.2–1.5rad/s |
| `cancel` / lifecycle `stop` | no parameters | no new arm or finger target |

## External mic on PC1 (`ext_mic` network source)

A USB mic (e.g. a DJI Wireless Mic receiver) plugged into **PC1** is captured
there by `audio_sender.py` and streamed to the driver on PC2 as raw PCM-16k
over TCP (`tcp://192.168.41.1:9800/pcm16k`). PC1 is configured under
`plugins.ext_mic.network_sources` in `config.yaml`.

At startup, and again whenever the card's SSH settings are saved, the driver
prepares PC1 over SSH (`ext_devices.probe_remote_host`):

| Step | What it does | When it cannot |
|---|---|---|
| Devices | `arecord -l` as the SSH user; prefers a USB card | logs which of: SSH failed / no card in the kernel / no capture device |
| Permission | if the kernel has cards but the user is not in `audio`, runs `sudo usermod -aG audio <user>` with the SSH password | logs the exact command to run by hand |
| Sender | copies `audio_sender.py` when **its content** differs (md5), and restarts it | logs `deploy failed` |
| Streaming | ready only once bytes arrive on the port — silence counts, an open port does not | names the option `[not streaming]` and logs the tail of `/tmp/audio_sender.log` |

`audio_sender.py` needs `python3` and `numpy` on PC1 (Ubuntu 22.04 ships both).
It uses pyalsaaudio when a working one is installed and otherwise captures
through `arecord`, so PC1 needs no pip install and no internet. If its capture
fails, the process exits rather than keep an empty port open, and the next
health check restarts it.
