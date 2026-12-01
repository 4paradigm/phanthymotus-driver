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
dissolved into `list` actions on the play cards; `arm_compliance` is absorbed
by `arm_control`; `wakeup` is dropped (AimDK v3.2 exposes only wake-word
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

### HTTP JSON RPC (all POST)

| Service@unit:port | Method | Driver tool | Notes |
|---|---|---|---|
| MotionControlActionService@MDU:56322 | SetAction | `mc_mode` | `command.action` = `MotionControlAction_{DAMPING,GET_UP,LIE_DOWN,PASSIVE}`; fixed FSM enforced first (non-standing states only accept get_up, MOTION accepts damping/lie_down/passive), illegal transitions rejected with a suggestion, then cross-checked against runtime GetAvailableActions |
| MotionControlActionService@MDU:56322 | GetAction | `mc_mode` (`get_state`) | |
| MotionControlActionService@MDU:56322 | GetAvailableActions | `mc_mode` (`available`) | |
| MotionControlMotionService@MDU:56322 | Enable/Disable/CheckArmCompliance | `arm_control` (`compliance_enable`/`compliance_disable`/`compliance_check`) | all take `{}` |
| MotionCommandService@MDU:56444 | SendMotionCommand | `motion_play` | `motion_id` is the motion file's **absolute path**; `cmd_end` auto-returns to initial pose |
| TTSService@HDU:59301 | PlayTTS | `tts` | `text` ≤1024 bytes, `priority_level` `INTERACTION_L6` |
| TTSService@HDU:59301 | PlayMediaFile | `tts` (`play_media`) | |
| TTSService@HDU:59301 | GetAudioStatus | `tts` (`status`) | by `trace_id` |
| TTSService@HDU:59301 | StopTTSTraceId | `tts` (`stop_trace_id`) | |
| AgentControlService@HDU:59301 | SetVoiceEnable / GetVoiceEnable | `interaction` | |
| AgentControlService@HDU:59301 | SetAgentPropertiesRequest | `interaction` (`mode_*`) | properties `{"2": "normal"\|"only_voice"}` — needs reboot |
| HalAudioService@HDU:59301 | SetMicSourceRequest / GetMicSourceRequest | `interaction` (`mic_*`) | 0=internal (v3.2 hardware BUG — avoid), 1=external |
| HalAudioService@HDU:56666 | GetAudioVolume / SetAudioVolume | `audio` (`get_volume`/`set_volume`/`mute`/`unmute`) | `type` `SPEAKER_BUILT_IN`; driver hard-caps at 70 (>70 risks damage) |
| HalAudioService@HDU:56666 | PlayFile / StopPlay | `audio` (`play`/`stop_play`) | raw file playback (TTS alternative) |
| ResourceService@HDU:51049 | GetResourceList | `list` actions on `motion_play` (motion) / `face_play` (emoticon) / `audio` (audio) / `skill_play` (skill, `list_offring_work` for offring_work) + `controlled_spatial` (`list_maps`, map class) | resource_list card dissolved into the play cards |
| MappingService@ADU:50807 | StartMapping / StopMapping | `controlled_spatial` (`start_mapping`/`stop_mapping`) | StopMapping with `map_name` = SAVING_MAP |
| MappingService@ADU:50807 | Get2DWholeMap | `spatial_map` | resolution/origin/occupancy grid; `spatial_map` republishes it as a `sensor/mapping` point cloud |
| MappingService@ADU:50807 | GetRealtimeMapData | `spatial_map`, `controlled_spatial.get_realtime_map` | current mapping grid, robot pose and lidar hits |
| MappingService@ADU:50807 | GetStoredMapNames / GetCurrentWorkingMap / RenameMap | `controlled_spatial` (`list_maps`/`current_map`/`rename_map`) | |
| LocalizationService@ADU:50807 | GetTopoMsgs | `controlled_spatial` (`list_tags`, `navigate_to_tag`, `tag_place`) | List native waypoints and resolve their names to IDs. `tag_place` checks native names before saving a driver waypoint. |
| PncService@ADU:53176 | ActionNaviToPose / ActionNaviToPoint / … | `controlled_spatial` (`navigate_to_pose`/`navigate_to_tag`) | `task_id=0` auto-assigns; driver remembers the assigned id |
| PncService@ADU:53176 | ActionGetState | `controlled_spatial` navigation completion polling | |
| PncService@ADU:53176 | ActionCancelTask / ActionEmergencyStop / … | `controlled_spatial` (`stop_nav`) | |
| SLAMRelocalizationService@ADU:50583 | SLAMStartNormalRelocalization | `controlled_spatial` (`start_relocalization`) | required before navigation |
| SLAMRelocalizationService@ADU:50583 | SLAMStopNormalRelocalization | `controlled_spatial` (`stop_relocalization`) | optional `reloc_pose` |
| SkillPilotService@ADU:50583 | AutoCharging | `auto_charging` | command START/STOP/RESET; trigger AGENT=1 |
| SkillPilotService@ADU:50583 | SkillPackage | `skill_play` | Start/Pause/Continue/Stop by `session_id`; `state` reads the mirrored skill_status stream |

### ROS 2 topics (robot domain 232, BEST_EFFORT QoS)

| Topic | Message | Driver tool | Notes |
|---|---|---|---|
| `/motion/control/locomotion_velocity` | RosMsgWrapper (pb `LocomotionVelocity`) | `loco` | forward/lateral normalized −1..1, angular deg/s (±57.3 = 1 rad/s); MOTION mode only; duration-bounded with ACP |
| `/motion/control/move_waist` | RosMsgWrapper (pb `MoveWaist`) | `waist_control` | waist_pitch/waist_yaw rad, waist_height m |
| `/skill/pilot/face/play/pb_3Aaimdk_2Eprotocol_2EHFAEmoction` | RosMsgWrapper (pb `HFAEmoction`) | `face_play` | e_path/e_id/repeat/priority(440)/is_stop |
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
| 9× camera topics (see `device.py` `CAMERA_TOPICS`) | sensor_msgs/Image | `camera` | head×3 fisheye, chest D457 rgb+depth, waist D415 rgb+depth, wrist×2 D405; config picks the streams (default includes chest depth) — RGB re-encoded to `image/jpeg`, depth to `image/depth-zlib` (README_dev renderer formats; raw mirror would be 614KB/frame) |

### Protobuf-carrier streams (need `a3_aimdk` wheel to decode)

| Topic | pb type | Driver tool |
|---|---|---|
| `/aima/bms/data/pb_3Aaimdk_2Eprotocol_2EBmsStateChannel` | BmsStateChannel | `battery` |
| `/hal_state/emergency/pb_3Aaimdk_2Eprotocol_2EEmergencyStateChannel` | EmergencyStateChannel | `estop` |
| `/skill/pilot/skill_status` | SkillStatus | `skill_play` (`state`) |

## Documented but not wired

- Body posture / head-pose "attention" HTTP APIs beyond the four SetAction modes
  (GetAvailableActions returns the authoritative live list at runtime).
- H265 CompressedVideo foxglove streams for every camera — the raw
  `sensor_msgs/Image` mirrors are preferred, re-encoded to JPEG (RGB) and
  zlib uint16 (depth) on the fly (H265 decode support is inconsistent on the
  consumer side, and `image/raw` has no dashboard renderer at all).
- MappingService real-time progress callbacks (`no_realtime_data: true` is sent
  when starting mapping; status is polled via the same RPCs).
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
Previous action names and diagnostic actions remain available to direct callers for compatibility.

Call `controlled_spatial` with
`{"action":"tag_place","waypoint_name":"Entrance"}` to save the next fresh map-frame
sample from `/slam/localization/odometry`. The driver reads the current map before
capturing and again before saving. A duplicate name on the same map is rejected.
On deployed A3 systems the host Jazzy relay subscribes to the localization topic
using the vendor DDS profile and discovery servers set in the driver service
fragment. This host Jazzy process joins the vendor Discovery Servers on domain
232. The two service variables configure it at runtime and add no image layers
or packages. Its messages retain the original frame and timestamp.

`list_maps` starts with `map_names`, followed by map names and IDs.
`spatial_map.list_maps` uses the same result. Use `spatial_map.select_map`
with a saved map ID or unique name to preview its grid and waypoints on the
canvas. A map ID of `0` polls `GetRealtimeMapData` for the accumulating map
and current robot pose. Lidar hits in free cells appear above the grid as
possible moving obstacles and are replaced with each scan. The card overlays
native and recorded waypoints when there is an associated working map. If
there is no live frame, it previews the working map when available.
`spatial_map.refresh` accepts the same selectors for a single frame.
`spatial_map.info` reports the source and point counts of the last published
frame, including `robot` (x, y, yaw, pose_available) and `pose_source`. On the current
working map it prefers fresh map-frame localization, including over a saved grid.
Live mapping can also supply the pixel pose (`cur_pos`). A preview of another
map has no robot pose. Use `controlled_spatial.load_map` to change the robot's working map.
`list_tags` starts with `tag_names` for all native and recorded points on the
selected map, followed by the map and the IDs of native points. Use
`update_tag` or `untag_place` to maintain recorded points by name. They
persist in `/opt/phanthy-motus/data/a3/waypoints.sqlite3` on the mounted host data
directory. Use `navigate_to_tag` with `waypoint_name` for a native or recorded point.
`navigate_to_tag` uses pose navigation for recorded points and the vendor
point ID for native points. Navigation requires current map localization
and reports device task completion or failure through ACP.
