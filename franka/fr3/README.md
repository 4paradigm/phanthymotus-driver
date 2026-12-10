# Franka FR3 Driver

The ARM64 driver connects to FR3 controllers over a wired network and reads
external RealSense cameras over USB. It registers with Agent Core as
`franka-fr3-driver` on MCP port `15723`.

| Card or resource | Type | Function |
| --- | --- | --- |
| `joint_states` | Sensor | Actual seven-axis positions for monitoring and 3D visualization |
| `model` | Resource | FR3 URDF used by the skeleton renderer |
| `joint_control` | Actuator | Absolute joint targets, single-axis jog, and controlled stop |
| `servo` | Actuator | Synchronized seven-joint and Franka Hand control |
| `gripper` | Actuator | Franka Hand opening, grasp, calibration, and stop |
| `ext_camera` | Sensor | RGB, depth, or left near-infrared from a selected RealSense |

## PNP Teach

The FR3 driver exposes `teach` with `start_trajectory`, `stop_trajectory`,
`stop_motion`, `list_trajectories`, `delete_trajectory`, `play`, `pause`,
`resume`, and `status`.
`start_trajectory` aligns the arms and automatically starts Follow.
It starts the installed vendor scripts on the PNP workstation, including
their startup movements. Both USB masters may share one workstation.
Existing canvases that reference `teleop` need to select `teach` after the
driver is updated.

| Action | Result |
| --- | --- |
| `start_trajectory` | Align the connected arms, enable Follow, and begin recording available PNP telemetry |
| `stop_trajectory` | Confirm PNP shutdown and finalize the recording when the PNP host saved frames |
| `stop_motion` | Terminate teaching or playback and verify shutdown; discard resumable playback progress |
| `list_trajectories` | List saved PNP recording folders for each arm |
| `delete_trajectory` | Delete the selected PNP recording folder while the service is stopped |
| `play` | Replay the left and/or right recording and report completion through ACP after every selected arm has finished |
| `pause` | Decelerate active playback and hold its position for resume; use `stop_motion` during startup or approach |
| `resume` | Verify the held position and continue playback |
| `status` | Read initialization, PNP service and execution state |

The driver discovers wired addresses and reads the workstation's arm configuration
during initialization. PNP credentials and the workstation service provide access
to the vendor scripts. Each arm records its measured joint state and the vendor
control target after each successful Follow step. Stop lists left-arm recordings before right-arm recordings. New frames also carry a
monotonic observation timestamp.
New recordings are stored on PNP under
`~/bc_data/teleop/franka-<side>-<local-timestamp><UTC-offset>/`, for example
`franka-left-20261119T201738+0800`. Existing recordings with fractional seconds or a `Z` suffix
remain available. Use `list_trajectories` to find each arm's recording name,
then enter it in `left_trajectory` or `right_trajectory`. Leave an arm blank
to exclude it. Two-arm playback requires both recordings on the same PNP
workstation. Both arms must pass the first-frame check before either starts
alignment. Playback begins after both have settled at their first frames. Pause becomes available once playback starts. Resume requires a
confirmed pause. Use stop_motion to end alignment or playback for all selected
arms. A fault on either arm terminates the run.
Playback uses measured arm positions and the recorded gripper command.
It follows the original frame timing. Existing recordings use their vendor
frame timestamps. Pause and resume ramp the playback rate along the same path.
Playback waits for fresh arm and gripper feedback before issuing movement
commands. It reports which backend is still starting or has failed. Before
playing, each selected arm approaches only the first recorded pose. Every
joint must be within 50 degrees of that pose before alignment can start.
The gripper target is held during approach. The arm uses the same joint
impedance controller for approach and playback. That controller holds the
start target until settling is confirmed. Tracking aborts if any joint differs from its target
by more than 90 degrees.
The card checks tighter position and velocity tolerances before reporting
a confirmed pause or completion.
Teach and playback use the same 80 mm fully open gripper target.
Teach and playback share the PNP service. Stop the current session before
starting either operation. A completed run can be replayed immediately once the
service is inactive, even if closed TCP connections are still in TIME_WAIT.
An active endpoint conflict reports its arm and port. Use only recordings
created on the trusted PNP host.

See [PNP deployment](deploy/pnp-remote/README.md).

## Requirements

- ARM64 Jetson with an ARM64 ROS 2 Humble driver image and a running Agent Core.
- FR3 on a reachable wired network with a unique IP per controller. Activate FCI
  in Desk and unlock joints before commanding arm motion.
- The image pins libfranka 0.18.1 for FCI protocol 10. System image 5.10.0 is the
  validated deployment target. See the [Franka compatibility matrix](https://frankarobotics.github.io/docs/doc/libfranka/docs/compatibility_matrix.html).
- The motion backend requires FIFO scheduling. Standard deployment selects
  `FRANKA_REALTIME_POLICY=standard` for the stock Jetson kernel. Select
  `enforce` to additionally require PREEMPT_RT.
- External USB RealSense for `ext_camera`. D435i is the validated model. Other
  RealSense devices must support the requested stream profiles.

## Build and deploy

Deploy the published driver through Agent Core, or build from the repository
root with `./build.sh franka/fr3`. For a local build without publishing:

```bash
context=$(mktemp -d)
cp -a franka/fr3/. "$context/"
cp -a common "$context/common"
docker build -t franka-fr3:local "$context"
```

For standalone Compose, put [deploy/service.yml](deploy/service.yml) under
`services:` and replace `__IMAGE__` with the selected image. Keep host networking,
DDS domain 42, the read-only DDS profile and Core CA mounts, USB device access,
and the scheduling permissions in the template. Set `FRANKA_AGENT_CORE_URL`
if the default Core URL does not match the deployment. SDK source and checksum
details are in [vendor/SOURCE.md](vendor/SOURCE.md).

## Canvas configuration

Choose a controller by model, serial, and IP in the card settings. Use
**手动输入 IP** under advanced settings if discovery does not list it. Stop the
card before changing its controller. Each card keeps its own selection.
The display frequency controls status publication and defaults to 10 Hz.

Start `joint_states` and open its skeleton stream in the monitoring dashboard.
The renderer loads `model` automatically. The instance topic is
`/franka/<card_id>/state/joints` with format `sensor/skeleton` and angles in
radians. A retained pose can be stale. Use `info` to check connection and
sample freshness.

## Shared controller configuration

With a PNP controller, **Controller Configuration** reads the left and right
arm addresses from the controller over SSH. Joint state, joint control, Franka
Hand, Teach and visual pick-and-place then take `arm: left|right` instead of an
IP, and motion is refused until the controller has confirmed the mapping.

The driver logs in only to a host whose key it already trusts. Nothing creates
that file, so put the controller's host key on the Orin before starting the
driver, under the fixed alias the driver checks:

```bash
sudo mkdir -p /opt/phanthy-motus/franka-controller-access
ssh-keyscan -t ed25519 <controller-ip> \
  | sed 's/^[^ ]*/franka-pnp-controller/' \
  | sudo tee /opt/phanthy-motus/franka-controller-access/known_hosts
```

Check the fingerprint against the controller's own
`ssh-keygen -lf /etc/ssh/ssh_host_ed25519_key.pub` before trusting it. Then
restart the driver and enter the SSH login on the card. The password is stored
as `0600` under `/opt/phanthy-motus/franka-ip-sync/` and is never shown again.
Leave the field empty to keep it.

Without that file the driver starts without the controller: `vision_pick_and_drop`
and `controller_configuration` are not offered, and the joint cards take a
robot IP as described above. The left/right IPs in `config.yaml` are not used
as a fallback, because they describe one installation.

## Joint control

| Action | Parameters |
| --- | --- |
| `set` | Absolute target angles in degrees. Omitted joints hold their starting position. |
| `jog` | Joint 1–7 and a signed, nonzero increment in degrees. |
| `stopmotion` | Stops the current motion and keeps the card available. |

Speed is 0.1–10 degrees/s. The driver checks target limits with a 0.01 rad
margin and rejects trajectories exceeding the 120 s motion budget. Joint
limits do not model obstacles in the workcell.

`joint_states` publishes joint feedback for monitoring.

## Franka Hand

`joint_control` and `gripper` are single-instance cards with no configuration panel.
Select `arm` and enter speed, force and other parameters directly in each action.
Without a workstation arm mapping, enter `robot_ip` in the action instead.
The first execution connects and waits up to five seconds for fresh, control-ready
feedback before submitting motion. Offline or unsafe states still reject motion.

| Action | Parameters |
| --- | --- |
| `set_position` | Total finger spacing in mm and speed in mm/s. |
| `grasp` | Expected object width, speed, force in N, and optional opening bounds. |
| `homing` | Calibrates the opening range by moving the fingers. |
| `stopmotion` | Requests a confirmed stop and may release a held object. |

The width limit is the smaller of 80 mm and the measured maximum opening.
Speed must be supplied for each opening/grasp action (range 0.1–100 mm/s). Grasp requires force (30–70 N). The `info` action reports the current and maximum opening.

## Servo：同步控制 FR3 与 Franka Hand

### 启动门禁与控制权

**Servo 是危险执行器，不是只读卡。** Driver 启动或保存配置不会自动使机械臂运动。仅由操作员在确认工作区无人、物理急停可用、设备与输入源正确后授权启动。

- **画布启动**：在目标 Servo 实例的配置中显式勾选 `confirm_motion`（默认 `false`）。这是按卡片持久保存的授权：Agent Core 在 HTTP `start` 前会把同一 `instance_id` 的配置发给 Driver，后续自动启动也可能复用已保存的 `true`。取消勾选并保存 `false` 可撤销后续启动的授权，但不会停止正在运行的 Servo，也不能代替物理急停。 更换目标 IP 或 PNP 映射前，先停止 Servo 并保存 `false`；核对新设备后重新确认。Core 重发已保存的 `true` 时会重新绑定当时解析的设备，不能用旧确认替代这一步。
- **手工启动**：调用 `start` 时显式传入布尔值 `confirm_motion: true`。字符串 `"true"` 无效，显式传 `false` 会拒绝启动，即使实例曾确认。Servo 只订阅一个绝对命令话题：使用 `input_topic` 或 `input_topics` 的首项，同时提供时须一致。
- **反馈回环**：Core 先启动无环部分，再按保存的画布卡片顺序尝试回环。将 **Servo 排在 VLA（ActuCore）之前**：Servo 先从 VLA 的注册声明解析命令话题；若覆盖默认话题，须让连线上保存的 `fromTopic` 与实际 DDS 命令话题一致。Servo 启动时建立实测状态、同步 ready 和回执发布端，随后支持同步块的 VLA 才能按实际话题及 Servo `info` 返回的 `control_interface` 绑定反馈。若 VLA 在前，反馈连线可能无法解析；即使已有话题名，也可能等待尚未启动的发布端而超时。收到新鲜、可控、静止的反馈前不能发块。本次只核对源码顺序，未运行画布联调。

- 无 PNP 工作站映射时，复用 FR3 设备发现和 IP 选择：可选 `robot_ip`，也可选 `__manual__` 并填写 `manual_robot_ip`。有受信 PNP 工作站时，按已确认的 `arm: left|right` 映射选择；不能用安装示例中的 IP 绕过未确认的映射。
- Servo 与旧卡使用相同的 FR3 arm/hand 会话管理器，并独占目标 IP 的机械臂和 Hand。先停用占用同一 IP 的其他卡（包括持有 arm 会话的 `joint_states`）；不要并行运行 Teach、视觉抓放或 Driver 之外的控制器。未确认停稳前，不应把控制权交给另一生产者或卡片。其他 IP 的卡不受此限制。
- 软件中断或 `pause` 先停止接受运动指令，并请求机械臂和 Hand 停止；它们不是安全级物理急停。释放 Hand 的夹持力可能导致落物。发生异常时先保护现场，不能仅凭界面状态解除急停或恢复。需重新确认清场、反馈新鲜和停稳，用新的同步块恢复，不重放旧块。

### 8D 输入、14 Hz 节拍与监测

输入为 `control/joint`：`motus.control/1` 报文携带 `joint_position` 模式和 8 个有限数值。按描述符中的顺序排列：前 7 维是 `fr3_joint1` 到 `fr3_joint7` 的绝对角度（rad），第 8 维是 Franka Hand 的归一化闭合度（closure）：**0 全开，1 全闭**。不要另传 `gripper` 字段。夹爪指令是抓取/释放二态，不按每步的闭合度跟踪中间开度：未抓持时 `closure >= 0.35` 请求抓取，已抓持时 `closure <= 0.15` 请求释放，其余保持原状态。释放目标为 `min(80 mm, Hand 实测最大开口)`，标定正常的标准 Hand 通常为 80 mm；例如实测最大开口为 76 mm 时，释放目标就是 76 mm。状态反馈始终按实测开度（米）计算：`closure = clamp(1 - width_m / 0.08, 0, 1)`。例如实测开度为 38 mm，即使 `is_grasped=true`，反馈闭合度仍为 `0.525`；SDK 的抓持标志可用于确认抓取完成，但不改变闭合度反馈。

未启动时也可用卡片 `info` 查阅 `control_interface` 描述符及 `sync_chunk` 中的 `motus.sync_chunk/1` 声明。输入和反馈以 **14 Hz** 为目标节拍，这不是 libfranka 内部控制环的频率。

1. 生产者从 `ready: true`、`stationary: true` 的新鲜同步状态取得 `obs_state` 和 `obs_stamp_ms`。
2. 以 `execution_mode: sync_chunk` 发完整块：`chunk.index` 从 0 起连续，`seq` 连续递增；块内观测、`chunk.size` 和绝对 `chunk_deadline_ms` 保持不变。Driver 收齐、验过整块及实测状态后才向后端提交。实际限速、最大步数和时间预算以 `info` 描述符为准。
3. 等对应终态回执后才考虑发送下一块；若收到 `aborted`，先排查原因并核对新的 ready 状态。缺步、过期、观测漂移和反馈丢失都不能算成功；活跃块受 500 ms 看门狗和块期限约束。

| 输出（默认命名空间 `franka`） | 用途 |
| --- | --- |
| `/franka/<instance_id>/state/joint` | 监测机械臂和 Hand 的实测状态，不是命令目标 |
| `/franka/<instance_id>/sync/ready` | 同步状态：实测向量、采样时间、是否 ready/静止、当前 holder |
| `/franka/<instance_id>/sync/receipt` | 同步块终态，按 source/session_id/generation/chunk_id 关联；不是旧动作卡的 ACP 回调 |

不要把接收到一条监测消息当作新采样：应检查实测时间戳和反馈新鲜度。发命令、接受停止请求或 DDS 成功发布都不能证明运动完成。只有机械臂与 Hand 的块终点均由动作后的新鲜实测确认，且已停稳，才发 `completed`。中断、看门狗或故障要看到停止请求之后两端的新鲜实测停稳，才发 `aborted`（`stationary: true`）。停稳证据缺失、过期或仍检测到运动，就没有可用的终态停稳回执，不得继续发块。`pause` 保留订阅和控制权；`resume` 不能绕过未确认的停止；`stop` 请求停止并退出实例。

### 验收边界

本次仅做本地校验和离线 mock，不运行 ROS、不接机器人、不构建或部署镜像。
[部署模板](deploy/service.yml) 保持不变。以后做现场验收时，需在隔离工作区由操作员持物理急停实测并记录：两端实际反馈频率和采样时间、夹爪开/闭极性与有物抓持、正常块的末端误差与停稳回执、软件中断/断流/反馈失鲜/物理急停后的实际停稳时间与夹持状态，以及恢复前旧块未重放。没有真实停稳或无法安全复位时，不得将 mock 结果升级为真机验收。

## Action feedback

Motion calls return `state=running` and a unique `action_id`. On termination,
the driver posts `completed`, `cancelled`, or `error` to `/api/acp/complete`
using the same ID. Loopback callbacks (`localhost` and numeric loopback IPs)
follow the Core example without TLS certificate verification. Remote HTTPS
callbacks require `AGENT_CORE_CA_CERT` and retain certificate/hostname verification.

The legacy action cards have no monitor output and do not send extra `/api/event`
notifications. Core handles the initial MCP response and the standard ACP
completion event. With intelligent control running, completion can appear in
Activity as a collector trigger or a current-turn notification; Core may
summarize successful results. The `info` action retains the full last result
and ACP delivery status. No Activity token is required by this driver.

## External RealSense camera

Select a USB serial and one channel per card. Cards on the same serial share
a capture session. A disconnected camera is retried by its original serial.
After saving a channel change, reopen the preview to subscribe to the new topic.

| Channel | Format | Data |
| --- | --- | --- |
| `rgb` | `image/jpeg` | Color image |
| `depth` | `image/depth-zlib` | Compressed uint16 distances in mm, with 0 for invalid pixels |
| `infrared` | `image/jpeg` | Left near-infrared grayscale |

Resolve the current topic and format through instance `info`. Depth is in the
native depth frame without RGB alignment. The optical frame ID identifies the
camera and channel. Timestamps use the publication clock. Check `fresh` and
`frames_published` to verify that the preview is receiving new images.

`camera_info.id` identifies the USB serial and channel. If an existing ActuCore
`camera_map` still uses an old ID such as `intel/realsense/rgb`, replace that
entry’s `camera_id` with the exact ID from the camera instance’s `info`. Keep
`role` and `cam_key` unchanged.

## Verification

```bash
python3 -m pytest tests/test_franka_*.py
python3 -m unittest discover -s franka/fr3/native -p 'test_*.py'
python3 scripts/check_service_yml.py franka/fr3
```

For hardware acceptance, record the image version and controller tested.
Confirm fresh joint state, the three camera channels and USB reconnect,
then verify arm and gripper motion, stop behavior, and ACP acknowledgement
with the operator monitoring the workcell.

With `motion_arm_ips` configured, each action selects the left or right arm.
Each arm accepts one in-flight action per control type. The workstation mapping
is stored under `motion_arm_ips.left` and `motion_arm_ips.right` in the driver
configuration; it is not a canvas card configuration.

## Grasp limits

Grasp requires `width_mm`, `speed_mm_s` and `force_n`; missing fields are listed
in the error before connecting to hardware. Optional `min_width_mm` and
`max_width_mm` are absolute opening bounds. A 20 mm target with bounds 18 and
22 mm is converted to SDK inner/outer tolerances of 2 mm each (total span 4 mm).
An omitted lower/upper bound uses target minus/plus 5 mm, bounded to 0–80 mm.
The limits describe acceptable grasp width, not extra move commands.
