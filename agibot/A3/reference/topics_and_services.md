# AgiBot A3 (AimDK v3.2) — interfaces catalog

Transcribed from the AimDK A3-Ultra developer guide
(https://open.agibot.com/docs/aimdk/a3-ultra/v3_2/dev_guide). Unlike X2's
`aimdk_msgs` ROS service package, the A3 exposes its whole control surface as
**HTTP JSON RPC** (POST `http://{host}:{port}/rpc/aimdk.protocol.{Service}/{Method}`)
plus **ROS 2 Jazzy topics** (Fast DDS, `ros2_plugin_proto` for protobuf carriers) —
so this catalog is organized by compute unit / port, not by ROS package.

Card naming is aligned with x-humanoid/tianyi2.0, robotera/q5_bundle, unitree/g1
and noetix/bumi: `lidar_cloud` (g1), `battery`/`estop` (tianyi2.0/q5_bundle),
`loco` (noetix/bumi 腿式同款 — 轮式底盘卡才叫 base_drive/chassis_raw，A3 是
双足人形), `arm_control`/`hand_control`/`head_control`/
`waist_control` (tianyi2.0/q5_bundle style). The `resource_list` card is
dissolved into `list` actions on the cards for each resource type; `arm_compliance`
is absorbed by `arm_control`; `wakeup` is dropped (AimDK v3.2 exposes only wake-word
events, no raw mic stream — useless without audio access).

Compute units (fixed IPs, subnet 10.42.10.x; third-party host joins the same
subnet with `ROS_DOMAIN_ID=232` and the robot's `ros_dds_configuration.xml`
copied from HDU `/agibot/software/v0/entry/cfg/`):

| Unit | IP | Role |
|---|---|---|
| HDU | 10.42.10.10 | interaction (TTS/agent/audio/mic), resources |
| ADU | 10.42.10.11 | SLAM (mapping/localization/PnC/skills) |
| MDU | 10.42.10.12 | motion control |

## Wired into this driver

In existing A3 canvases and skills, replace the `audio` card with `speaker`
for `get_volume`, `set_volume`, `mute`, and `unmute`, and with `tts` for
`list` and playback (`tts.play_media`) -- the audio resource list sits on the
card that plays those files, as it does for `motion_play` and `face_play`.
Connecting an `audio/pcm-16k` stream to `speaker` starts playback through
`/audiohal/audio/playback`. Configure the volume limit under
`plugins.speaker.max_volume`; a persisted config may still carry the legacy
`plugins.audio.max_volume`, which is read as a fallback.

In existing A3 canvases and skills, change the `loco` action from `walk`
to `move`. The canvas uses body-frame velocities `vx` (positive forward,
−0.5 to +1 m/s) and `vy` (positive left, −0.3 to +0.3 m/s). Each move applies
the current firmware limits. `vyaw` is a signed turn in degrees relative to
heading at admission, positive to the left. With both `vx` and `vy` zero or
omitted, the allowed angle is −180° to +180°. If either velocity is nonzero,
the allowed angle is −45° to +45°, regardless of duration. Both ranges include
their endpoints. On a canvas saved using the rate-based PR image
`release.261204.2d6c57c`, multiply the old rate by duration to get the
requested angle. For example, 10°/s for 3 s becomes `vyaw=30`. The old `walk`
keys `forward`, `lateral`, `angular` and the interim `axis_x`/`axis_y`/`yaw_z`/`axis_z`
return `INVALID_ARG`.

With translation, `duration` is required. The requested mean rate
`vyaw/duration` must be within ±45°/s and the directional firmware limit.
During the move, odometry corrects the yaw rate against the scheduled heading.
At the end of `duration` the driver brakes translation. Heading correction
and settling may continue for up to 6 s, then a missed target reports an error.
Straight moves and pure strafes complete after their timed command brakes to zero.

For a yaw-only move, `duration` is optional. The driver commands zero forward
and lateral velocity throughout and allows up to 60 s for the turn. Its rate
ceiling for yaw-only moves and final heading corrections is the lower of
0.30 rad/s (17.2°/s) and 30% of the full directional firmware limit.
The completion check uses heading only and permits physical X/Y drift.

Every nonzero turn requires fresh leg odometry. After the commanded velocities
reach zero, measured heading must remain within 1° of the target (10% of the
request for angles below 10°) for 0.30 s. Both the reported and sample-derived
yaw rates must stay within ±3°/s. Lost or discontinuous feedback, stalled
turns and timeouts brake the move and report an error. The completion result
includes `angle_deg`, `measured_angle_deg` and signed `error_deg` (target minus
measured). In `info`, `target.vyaw` is the requested angle in degrees and
`velocity.vyaw` is the instantaneous commanded rate in °/s. Wait for each
completion before issuing the next yaw-only move. Four successive `vyaw=45`
moves request a total of 180°.

For each move the driver reads the firmware's positive and negative speed limits.
It divides each ramped X, Y and yaw rate by the magnitude of the full firmware
limit for that axis and direction. This gives the signed fraction required by the
[A3 Ultra locomotion channel, §7.1.4](https://open.agibot.com/docs/aimdk/a3-ultra/v3_2/dev_guide/07-01-motion_control).
With firmware X limits of −0.5 and +1.2 m/s, `vx=1` yields a forward fraction
of about +0.833 at the target speed, and `vx=-0.5` yields −1. With a leftward
limit of +0.30 m/s, `vy=0.20` yields `target_lateral_ratio` +0.667.
With a positive yaw limit of 1.57 rad/s, a moving turn of +30° over 3 s
targets +10°/s. At that rate the yaw field is `(10 × π/180) / 1.57 ≈ +0.1112`.
Right turns use the magnitude of the negative firmware limit.

A move requires a matched ROS velocity subscriber. Losing the last
match during a stream triggers a zero-frame attempt and a publish error.
A subscriber count alone cannot confirm movement. Use `stop_move` to end a
move early. It returns `stopping` with the active action ID during cancellation
and `idle` when there is no active action. Framework lifecycle `stop` starts
the same braking path and immediately acknowledges `{"state":"idle"}`.
The original move reports `cancelled` via ACP after a successful zero frame.
The `mc_mode` card exposes `stand`, `lie_down` and
`get_state`. A firmware reading of `DAMPING` can still appear in state feedback.

### HTTP JSON RPC (all POST)

| Service@unit:port | Method | Driver tool | Notes |
|---|---|---|---|
| SkillPilotService@MDU:52893 | PosturalTransition | `mc_mode` (`stand` / `lie_down`) | `type=PosturalTransitionType_GetUp/LieDown`, request header in `req_header`; same entry as the remote/App, keeping SkillPilot posture state synchronized; ACP completes after GetAction confirms MOTION / PASSIVE (stand also waits for settling) |
| SkillPilotService@MDU:52893 | PlayEmoticon / StopEmoticon | `face_play` (`play` / `cancel`, state hooks) | dev guide v3.3 §7.10.5–6; `priority` 440; robot `repeat` −1 = loop (card exposes 0 = loop); played by `e_path` with `e_id` −1. Finite plays complete over ACP after the catalog duration × repeat (no playback receipt). Shipped firmware: StopEmoticon answers code 0 but does not end a loop (the forwarded HFAEmoction carries no priority); re-sending the same file with `repeat` 1 ends it after the current pass, so `cancel` does that first (A3 Ultra, 2026-12-07) |
| MotionControlActionService@MDU:56322 | GetAction | `mc_mode` (`get_state`) / motion gates | reads `info.current_action`, `info.status`, `info.stage.description`; motion commands require MOTION and reject PREPARE |
| MotionControlActionService@MDU:56322 | GetNextActions | `mc_mode` | `get_state.next_actions` lists firmware action names; `can` reports availability of the card actions `stand` and `lie_down` |
| MotionControlMotionService@MDU:56322 | GetVelocityLimitValue | `loco.move` | firmware limits intersect the card limits; firmware angular rad/s converted to card deg/s |
| MotionControlMotionService@MDU:56322 | Enable/Disable/CheckArmCompliance | `arm_control` (`compliance_enable`/`compliance_disable`/`compliance_check`) | all take `{}` |
| MotionCommandService@MDU:56444 | SendMotionCommand | `motion_play` (`execute`/`reset`) | `motion_id` is the motion file's **absolute path**, taken from the motion catalog; `cmd_end` auto-returns to initial pose |
| TTSService@HDU:59301 | PlayTTS | `tts` | `text` ≤1024 bytes, `priority_level` `INTERACTION_L6` |
| TTSService@HDU:59301 | PlayMediaFile | `tts` (`play_media`) | |
| TTSService@HDU:59301 | GetAudioStatus | `tts` (`status`) | by `trace_id` |
| TTSService@HDU:59301 | StopTTSTraceId | `tts` (`stop_trace_id`) | |
| AgentControlService@HDU:59301 | SetVoiceEnable | driver startup | disable_builtin_voice |
| HalAudioService@HDU:56666 | SetMicSourceRequest / GetMicSourceRequest | `mic` / `ext_mic` start | 0=internal, 1=external |
| HalAudioService@HDU:56666 | GetAudioVolume / SetAudioVolume | `speaker` (`get_volume`/`set_volume`/`mute`/`unmute`) | AimDK 3.2 enum `SPEAKRE_BUILT_IN`. Mute sends volume 0. Unmute restores the level it saved, or the configured limit when it has none (hard maximum 70). |
| ResourceService@HDU:51049 | GetResourceList | `list` actions on `motion_play` (motion) / `face_play` (emoticon) / `tts` (audio) + `controlled_spatial` (`list_maps`, map class) | Each card lists the resources it plays. |
| MappingService@ADU:50807 | StartMapping / StopMapping | `controlled_spatial` (`start_mapping`/`stop_mapping`) | StopMapping with `map_name` = SAVING_MAP |
| MappingService@ADU:50807 | Get2DWholeMap | `spatial_map` | resolution/origin/occupancy grid; `spatial_map` republishes it as a `sensor/mapping` point cloud |
| MappingService@ADU:50807 | GetRealtimeMapData | `spatial_map`, `controlled_spatial` (`tag_place` during mapping) | current mapping grid, robot pose and lidar hits |
| MappingService@ADU:50807 | GetStoredMapNames / GetCurrentWorkingMap / RenameMap | `controlled_spatial` (`list_maps`/`current_map`/`rename_map`) | |
| LocalizationService@ADU:50807 | GetTopoMsgs | `controlled_spatial` (`list_tags`, `navigate_to_tag`, `tag_place`) | List native waypoints and resolve their names to IDs. `tag_place` checks native names before saving a driver waypoint. |
| PncService@ADU:53176 | ActionNaviToPose / ActionNaviToPoint / … | `controlled_spatial` (`navigate_to_pose`/`navigate_to_tag`) | `task_id=0` auto-assigns; driver remembers the assigned id |
| PncService@ADU:53176 | ActionGetState | `controlled_spatial` navigation completion polling | |
| PncService@ADU:53176 | ActionCancelTask / ActionEmergencyStop / … | `controlled_spatial` (`stop_nav`) | |
| SkillPilotService@MDU:52893 | AutoCharging | `auto_charging` | START/STOP/RESET; trigger AGENT=1. START requires MOTION posture and a fresh Idle/Finished SkillPilot state; `charge_stop` requires boolean `confirm=true` (otherwise rejected with `user_confirmation_required`) unless fresh `SkillPilotState` confirms not charging (`auto_charging != AutoChargingState_Charging` and `battery` contains `NotCharging`), including while a `charge_start` is in progress (card `stop` and `interrupt_charge` do not require confirm); RESET clears Failed back to Idle. ACP holds `base` during docking and stopping. |

### ROS 2 topics (robot domain 232, BEST_EFFORT QoS)

`/skill/pilot/face/play` (RosMsgWrapper `HFAEmoction`, dev guide v3.2) is no longer used: on shipped robots MDU `skillpilot.yaml` enables only the `mqtt` backend for it, so ROS 2 samples have no consumer. `face_play` uses the SkillPilot RPC above.

| Topic | Message | Driver tool | Notes |
|---|---|---|---|
| `/motion/control/locomotion_velocity/pb_3Aaimdk_2Eprotocol_2EMotionControlLocomotionVelocityChannel` | RosMsgWrapper (pb `MotionControlLocomotionVelocityChannel`) | `loco.move` | SAFE, NAVIGATION, 20 Hz. All three velocity fields carry signed fractions of the firmware limit for that direction. |
| `/legged_odometry_node/legged_odometry` | nav_msgs/Odometry | `loco.move` with nonzero `vyaw` | Tracks signed yaw across ±180° during both translating and yaw-only moves. |
| `/motion/control/move_waist/pb_3Aaimdk_2Eprotocol_2EMotionControlMoveWaistChannel` | RosMsgWrapper (pb `MotionControlMoveWaistChannel`) | `waist_control` (`set_position`, `reset`, legacy `send`) | SAFE header, absolute pitch/yaw in rad and height offset in m |
| `/motion/control/waist_joint_state` | sensor_msgs/JointState | `joints` (`waist`) | Yaw, roll and pitch feedback. Height is unavailable. |
| `/motion/control/arm_joint_command` | sensor_msgs/JointState | `arm_control` (`send`) | 100 Hz ≤30 ms gap, velocity/effort = 0, ≤4 rad/s |
| `/motion/control/hand_joint_command` | sensor_msgs/JointState | `hand_control` | 0..2000 per finger; frame_id = AgiHand/O10Hand |
| `/motion/control/neck_joint_command` | sensor_msgs/JointState | `head_control` | head_yaw/head_pitch |
| `/motion/control/arm_joint_state` | sensor_msgs/JointState | `joints` (`arm`) | mirrored to core as JSON |
| `/motion/control/hand_joint_state` | sensor_msgs/JointState | `joints` (`hand`) | frame_id carries hand type |
| `/motion/control/neck_joint_state` | sensor_msgs/JointState | `joints` (`neck`) | |
| `/slam/localization/odometry` | `nav_msgs/Odometry` | `controlled_spatial` (`tag_place`) | Records a fresh robot pose in the map frame |
| `/hal/neck_middle_livox_lidar/pointcloud` | sensor_msgs/PointCloud2 | `lidar_cloud` | neck Livox |
| `/ros2/body_drive/pelvis_imu/data` | sensor_msgs/Imu | `imu` | pelvis IMU |
| `/ros2/body_drive/torso_imu/data` | sensor_msgs/Imu | `imu` | torso IMU (merged into one card) |
| 10× camera streams (see `cameras.py` `STREAMS`) | sensor_msgs/Image | `ext_camera` | head left/right/rear fisheye, head stereo left/right, right armpit fisheye, chest D457 rgb+depth, waist D415 rgb+depth. Wrist D405×2 advertised but emit no frames, not wired. `plugins.camera.streams` picks the mirrored streams; each `ext_camera` instance selects one and declares its `camera_info`. RGB re-encoded to `image/jpeg` (relay default: long side ≤ 384 px, q30, ~6 FPS, configurable), depth stretched to 640×480 and compressed to `image/depth-zlib` |

### Waist targets

Use MOTION mode with a matched DDS subscriber. [AimDK v3.2 §7.1.6](https://open.agibot.com/docs/aimdk/a3-ultra/v3_2/dev_guide/07-01-motion_control) requires stopping the vendor `motion_player` separately.

- `set_position` and `send` require at least one target. **Omitted targets default to zero.** `reset` zeros all three.
- Pitch uses the [URDF](../resource/a3_ultra.urdf) bounds of −28° to +24° pending hardware verification. Supply pitch and yaw (±1.6) in radians and height offset (−0.3 to 0) in metres.
- `published` confirms local publication only. Read angles through `joints` with `group=waist`.

### Protobuf-carrier streams (need `a3_aimdk` wheel to decode)

| Topic | pb type | Driver tool | Notes |
|---|---|---|---|
| `/aima/bms/data/pb_3Aaimdk_2Eprotocol_2EBmsStateChannel` | BmsStateChannel | `battery` | ~100 Hz on robot; dedicated `MutuallyExclusiveCallbackGroup` on `robot` node; decoded and published inside the subscription callback at 1 Hz (silent when no messages arrive) into optional `sample_time_s` (omitted when timestamp is absent or 0), `charger_connected`, `charging`, per-pack `pack{i}_soc_percent`/`pack{i}_voltage_v`/`pack{i}_current_a`/`pack{i}_temperature_c` (raw mV, mA, and 0.1 °C units inferred from live readings; not documented by vendor), and optional `pack{i}_fault`. |
| `/hal_state/emergency/pb_3Aaimdk_2Eprotocol_2EEmergencyStateChannel` | EmergencyStateChannel | `estop` | ~100 Hz on robot; dedicated `MutuallyExclusiveCallbackGroup` on `robot` node; decoded via `_protobuf_flat_json` inside the subscription callback and published at 1 Hz during steady state or immediately when non-`header_*` state changes (silent when no messages arrive). |

### MQTT skill state

The MDU publishes `SkillPilotState` on AimRT channel `/skill/pilot/state` through its broker on port `1883`. The driver subscribes to `/channel/%2Fskill%2Fpilot%2Fstate/pb%3Aaimdk.protocol.SkillPilotState`. `auto_charging.state` returns the current `auto_charging` enum, or `{"state":"unknown"}` when feedback is missing or more than five seconds old. A fresh `Charging` sample completes docking, and a fresh `Idle` or `Finished` sample confirms stopping. The `charge_stop` confirmation gate checks both `auto_charging` and `battery`: on 2026-12-23 on an A3 robot with a manually plugged charging cable, live samples carried `auto_charging=AutoChargingState_Idle` alongside `battery=BatteryState_DualBattery_Charging`.

## Documented but not wired

- Body posture / head-pose "attention" HTTP APIs beyond `stand` and `lie_down`.
- H265 CompressedVideo foxglove streams for every camera — the raw
  `sensor_msgs/Image` mirrors are preferred, re-encoded to JPEG (RGB) and
  zlib uint16 (depth) on the fly (H265 decode support is inconsistent on the
  consumer side, and `image/raw` has no dashboard renderer at all).
- MappingService progress callbacks. StartMapping requests realtime data and the
  driver polls GetRealtimeMapData for frames.
- `/agent/wakeup/pb_3Aaimdk_2Eprotocol_2EWakeUpResult` (WakeUpResult pb): only
  carries wake-word events, no raw mic stream — a wakeup card would be useless
  without audio access, so it is intentionally dropped.
- The A3's 12 leg joints: no dev-interface topic exposes them individually
  (naming is internal to the MC firmware), so they appear in the URDF only.

## Runtime packaging and relay prerequisites

- The A3 AimDK 3.2 wheel is fetched from the project COS URL during the Docker
  build (`A3_AIMDK_URL`) and SHA-256 verified (`A3_AIMDK_SHA256`); it is
  installed into the image, not downloaded from `/agibot-devkit` at startup.
- `audio_msgs` and `ros2_plugin_proto` are built from this source tree into
  `/tmp/a3_ws/install`. The container starts with the Humble setup and this
  generated overlay. The `/agibot-devkit` mount remains a host development-kit
  mount; it is not the source of the wheel or these generated interfaces.
- The host-side Jazzy media relay is launched through `nsenter` with the host's
  `/usr/bin/python3` and `/opt/ros/jazzy`. Its Python environment is separate
  from the container: camera/depth conversion additionally requires host
  `numpy` and `opencv-python` in the host Jazzy interpreter. Relay startup checks and logs these imports and
  versions before reporting readiness; container pip packages do not satisfy
  host Python imports.
- Without the wheel or generated ROS interfaces in the container, the driver
  degrades gracefully: protobuf-backed battery/estop streams and wrapped
  command cards are unavailable. Without the host relay image dependencies,
  camera/depth conversion cannot run and the relay reports the missing modules
  in its host relay log.

## URDF

`../resource/a3_ultra.urdf` is hand-written from dev guide §1.3 (关节运动空间)
and §7.1.4/§7.1.6/§7.1.7 topic tables — AgiBot publishes no A3 URDF download
(unlike X2's `X2_URDF` zip). Joint tree + limits only; no visual/collision
meshes. Note the `/motion/control/arm_joint_command` limits enforced in
`device.py` `ARM_JOINT_LIMITS` are stricter than §1.3 for some joints.

### Recording a waypoint

Map-selection actions accept either `map_id` or `map_name`. Names are matched
exactly, with surrounding whitespace ignored. The driver rejects ambiguous
names and checks the saved map list before saving or renaming a map.

Use `stop_mapping` with a new `map_name` to save the map. Use `load_map`
with a saved map ID or unique name to select it and wait for global
relocalization. With neither parameter, it relocalizes the current map.
Use `get_pose` to read the current pose and localization state.
Use `delete_map` with an ID or unique name to delete a saved map after
switching away from it. It calls the vendor's `MappingService/DeleteMap`.
It requires SLAM to finish relocalizing, restart tracking, and produce three
distinct fresh map-frame odometry samples after that transition. It then
returns `state: ready` and the confirmed pose. The SLAM RPC exposes running flags, so the driver uses these checks as
readiness criteria. If it cannot confirm readiness within 45 seconds, it
attempts to cancel the task and keeps waypoint recording and navigation gated.
The same call returns `state: failed` and `reason` when readiness cannot be
confirmed. Global relocalization requires no manual stop in the canvas.
Action names and parameters match `controlled_spatial` on Unitree G1 and Tianyi 2.0.

Call `controlled_spatial` with
`{"action":"tag_place","name":"Entrance"}` to save the next fresh map-frame
sample from `/slam/localization/odometry`. The driver reads the current map before
capturing and again before saving. A duplicate name on the same map is rejected.
On deployed A3 systems the host Jazzy relay subscribes to the localization topic
using the vendor DDS profile and discovery servers set in the driver service
fragment. This host Jazzy process joins the vendor Discovery Servers on domain
232. The two service variables configure it at runtime and add no image layers
or packages. Its messages retain the original frame and timestamp.

`list_maps` starts with `map_names`, followed by map names and IDs.
The spatial_map stream follows the robot's working map.
With no map loaded it sends an empty snapshot (zero points, flag 0x08 hides the robot).
During mapping it displays the accumulating grid from GetRealtimeMapData. After
saving it reads the selected working grid from Get2DWholeMap. Each refresh adds
current waypoints, localization and matching realtime lidar hits when available.
The cloud includes a trail at 0.16 m above the map, keeping the latest 400
positions spaced more than 0.025 m apart. It resets on map changes or a new
mapping session. Use `spatial_map.clear_trajectory` to clear the displayed trail.
Use `set_3d_recording(enabled=true)` on a loaded, localized working map to
accumulate real chest D457 depth and neck Livox measurements. Setting it to
false stops accumulation. The live sensor layer remains visible. Each map ID
has a separate durable cloud under `/opt/phanthy-motus/data/a3/clouds` (5 cm
voxels, up to 60,000 per map). Switching maps ends the recording. Use
`clear_3d_cloud` with recording off to remove only the current map's cloud.
Neither action accepts a map selector. Unsaved mapping sessions display live
measurements without writing them to an old map.

The Jazzy relay uses the sensor timestamp and TF to project XYZ into `map`.
If map TF is unavailable, it can compose sensor-to-body TF with a map-frame
SLAM odometry sample within 200 ms of acquisition. Depth requires matching
CameraInfo (frame and resolution) from the chest camera; set
`A3_DEPTH_INFO_TOPIC` if the firmware supplies it under another name.
Missing calibration or transforms skip that sensor; the relay logs the reason.
In the `refresh` result or `info`, inspect `occupied_grid_points` (static cells), `lidar_hit_points`
(2D scan returns), `live_cloud_points`, `cloud_sources`, and
`head_cloud_points` (stored voxels). The fixed heights used for 2D hits
and wall cells are visual indicators. The 3D measurements use sensor height.
`spatial_map.refresh` takes no parameters and publishes one current frame, even while polling is stopped.
`spatial_map.info` reports the source and point counts of the last published
frame, including `robot` (x, y, yaw, pose_available) and `pose_source`. On the current
working map it prefers fresh map-frame localization, including over a saved grid.
Live mapping can also supply the pixel pose (`cur_pos`). Use `controlled_spatial.load_map` to change the robot's working map.
`list_tags` starts with `tag_names` for all native and recorded points on the
selected map, followed by the map and the IDs of native points. Use
`update_tag` or `untag_place` to maintain recorded points by name. They
persist in `/opt/phanthy-motus/data/a3/waypoints.sqlite3` on the mounted host data
directory. Use `navigate_to_tag` with `tag_name` for a native or recorded point.
`navigate_to_tag` uses pose navigation for recorded points and the vendor
point ID for native points. Navigation requires current map localization
and reports device task completion or failure through ACP.
