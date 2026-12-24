# PrimeBot Q1 Explorer Bundle

See [JETSON.md](JETSON.md) for the standalone Jetson entry with `joints`,
`expression` and `screen_media`.

The bundle uses TCP 15748 for MCP. Reserve TCP 15848 for the camera relay
and TCP 15849 for the temporary PNG server in native image mode.

`battery` is a read-only sensor card. Add **PrimeBot Q1 Explorer Bundle → battery** on the
canvas and open its data stream to see live battery readings. From driver startup the card
publishes JSON on `/primebot_q1/battery` (`data/json`) every 0.5 s.

Readings come from `/aima/hal/bms/state` (`aimdk_msgs/msg/Bms`). The `battery` object holds:

| Reading | Field | Unit |
| --- | --- | --- |
| State of charge | `percentage` | %, the BMS remaining-capacity percentage |
| Voltage, current, output power | `voltage_v`, `current_a`, `power_w` | V, A, W; negative current is discharge |
| Battery temperature | `temperature_c` | °C |
| Remaining capacity | `remaining_capacity_mah` | mAh |
| Full cycles | `cycle_count` | count |
| Cumulative cycled capacity | `cycle_total_capacity_mah` | mAh |
| Vendor status bits | `status_bits` | raw BMS bitmask |

`info` returns the card state, output topic and latest reading. `stop` and `start` pause and
resume publishing. `battery.state` is `waiting` before the first sample, `live` while the
sample is at most 5 s old and `stale` after that; `age_s` gives the sample age.

## Chest light

In Core, add **Actuator → light** to control the Q1's chest strip. The card
uses the same wired SDK link as the other Q1 controls to call
`/aimdk_5Fmsgs/srv/LedStripCommand`.

| Action | Parameters | Effect |
| --- | --- | --- |
| `steady` | `r`, `g`, `b` (integers 0–255) | Hold a single colour. |
| `breathe` | RGB and `period_ms` (1–65535) | Fade from brightest to off over the chosen interval. |
| `blink` | RGB and `period_ms` (1–65535) | Hold each of the on and off phases for the chosen interval. |
| `effect` | `effect` | Choose one of nine built-in effects, including `rainbow` and `twinkle`. |
| `off` | None | Turn off the strip. Refused while a warning is active, like any other write. |

`start` and `stop` manage the card without writing to the strip. `info` shows
service availability, the warning interlock below and the last request. A
successful SDK reply gives `accepted=true`. The physical colour and effect remain
unknown because the service provides no readback. A write whose reply is lost has
an unknown outcome and the Driver does not repeat it.

### The warning interlock, and what it does not cover

The firmware uses this same strip to show its own state: a fault, the two
low-battery levels and the power-off fade are all strip modes
([Q1 SDK interface reference, §2.3.4.1](https://github.com/PrimebotTech/primebot-q1-sdk/blob/618d995d4362f981ab5945624f8be9343c2cb68b/docs/zh/接口说明.md)).
An application write paints over whatever one of those is being displayed, which
is how a warning stops reaching the person standing next to the robot.

So every write, **including `off`**, is refused with `code: WARNING_ACTIVE` while
the BMS reports a fault bit, a power-off trigger, or a charge at or below
`light.low_battery_percent` in `config.yaml` (default 25, the level at which the
firmware starts its own indication; set 15 to respect only the second stage).
The bits come from the same `/aima/hal/bms/state` feed the `battery` card reads,
off the shared vendor link. Charging, discharging, "full", the battery key and
the firmware-version bits are state rather than warnings and do not block a
write. `info.interlock` lists the active reasons and the threshold in force.

Two limits to know. A sample older than 5 s, or none yet, reports
`interlock.battery_sample_known: false` and does **not** block — the card says it
cannot tell rather than silently treating silence as safe. And **an emergency
stop is not interlocked**: the vendor's `McCommonState` carries `is_fallen` and
`is_lifted` but no e-stop field, and it is not surfaced on the driver side, so
nothing here can see one. Avoid light commands during an emergency stop.

A light write is also refused with a `busy` state while a motion RPC is in
flight, because the link process answers one request at a time; the reverse does
not hold, so a light awaiting its receipt never delays a stop.

## Body IMU

Add **PrimeBot Q1 Explorer Bundle → imu** to the canvas and open its data stream.
The card publishes `data/json` on `/primebot_q1/state/imu` at 10 Hz. Its fields are
`quaternion` in WXYZ order, `rpy` as roll, pitch, and yaw in radians, `gyroscope` in rad/s, and
`accelerometer` in m/s² including gravity. `source_topic`, `frame_id` and
`source_stamp_ns` identify the original ROS message. The nanosecond timestamp
is a string to preserve precision.

The card prefers `/aima/hal/imu/state` (`sensor_msgs/msg/Imu`), which the Q1 SDK
documents for low-level control mode. If its orientation is unavailable, a fresh
`/torso_imu_orientation` supplies the quaternion and RPY. Valid IMU vectors are
preserved. For mixed readings, `orientation_source` identifies the torso message
and age is measured from the older sample. With only torso data, both vectors are `null`.

The stream reports `waiting` before the first valid sample, `live` while the latest
sample is at most 0.5 s old, and `stale` afterward. Unavailable and stale measurements
are `null`. `info` returns the latest reading, and `start` and `stop` resume and pause
publication independently of the other cards.

The local DDS test in `test_dds_link.py` forwards simulated IMU samples
from domain 93 to Core on domain 94.

## Walking state and odometry

Add **PrimeBot Q1 Explorer Bundle → loco_state** to see base pose, body-frame twist,
and the latest walking mode, switch readiness, movement, fall and lift flags.
The display stream is `/primebot_q1/loco/state` (`data/json`). The standard
`motus.odom/1` stream is `/primebot_q1/state/odom` (`state/odom`) and carries native
`odom → base_link` measurements. The two sources are checked independently for
freshness and the card publishes at up to 10 Hz. Replace any saved `odom` card
with `loco_state` and reconnect its display stream.

## Factory motions with `preset_postures`

In Core, add **Actuator → preset_postures** and select an action from the dropdown.
The card offers 16 upper-body gestures (including `wave` and `make_heart`), 16 full-body
routines, and four basic postures:

| Action | Q1 SDK mode |
| --- | --- |
| `lie_face_up` | `LIE_FACE_UP` (1010) |
| `lie_face_down` | `LIE_FACE_DOWN` (1009) |
| `stand_up` | `STAND_UP` (1007) |
| `store_default` | `STORE_DEFAULT` (1001) |

`status` reads the current controller mode, service availability, posture, and readiness
for each basic posture, within a 2.5-second budget. Opening the canvas sends no motion.
Each motion requires an explicit boolean `confirm=true`. Before sending it, the link
process checks the selected action's posture conditions and reconciles the controller reply
with native motion telemetry received within the past 0.5 s.

### When a motion counts as finished

An accepted motion returns `state=accepted` and an `action_id`; Core holds its ACP barrier
on that id. The motion is reported finished only when `/aima/mc/common/state` shows it:

| Action | `completed` when | `error` when |
| --- | --- | --- |
| Gestures and whole-body routines | the motion player went from PRE_PLAYING/PLAYING back to IDLE | player ERROR, a fall, no playback within 5 s, or no end within 90 s (gestures) / 240 s (routines) |
| Basic postures | the controller reports the target mode, RUNNING and `switch_ready` | the controller enters a different mode, or 60 s pass |

A motion ended by `stop_motion`, or replaced by another request on the controller, reports
`cancelled`. The SDK acknowledgement alone never completes anything. A rejected request
carries no `action_id`, so Core does not wait on it.

The card declares `x-resource` for the whole body, so Core does not dispatch another motion
card on this robot while a routine runs, and binds `on_interrupt_motion` and
`on_interrupt_all` to `stop_motion`. `stop_motion` needs no `confirm`: it ends an upper-body
animation (`DEFAULT_POS` with interrupt) or leaves the mimic mode a routine runs in. It is
not an emergency stop and the firmware may refuse it. With no motion of this card running it
sends nothing.

## Upper-body recording and playback with `action_recording`

Add **Actuator → action_recording** to the canvas. Choose an operation in the
**ACTION** menu and type the recording name. Run **list_recordings** to check the
names stored on this Q1. Use the exact `resource_key` (for example, `Wave`).
The `name` field in the response is the robot's timestamped file name.

| Operation | What to enter |
| --- | --- |
| `start_recording` | Optionally set `recording_name` to `Wave`. |
| `play_recording` | Set `resource_key` to `Wave` or leave it empty to use the saved default. |
| `rename_recording` | Set `target_recording` to `Wave` and `recording_name` to the new name. |
| `delete_recording` | Enter the current name in `target_recording` and confirm permanent deletion. |

The Q1 saves new recordings under the temporary name `unnamed`. If a recording
still has this name, rename it before starting another recording.

The driver allows 2.5 seconds for a standalone library query, including DDS
discovery. During playback, a list request can spend up to 0.7 seconds of
that budget waiting for an in-progress `GetTaskInfo` poll to finish. If the
catalog reply times out, the driver retries the read once within the same budget.
Recording, playback and library changes are never automatically resent.

Each **start_recording** and **play_recording** call requires explicit boolean
`confirm=true`. Check the robot's stance, arm clearance and emergency stop access
before confirming. Saving a playback selection does not store confirmation.
**finish_and_save_recording** and **stop_playback** remain available without it.

With the robot standing steadily, choose **start_recording**. Optionally set
`recording_name` to a unique name such as `Wave` (1–32 letters, Chinese characters,
digits or hyphens). Once teaching is active, guide its upper body by hand and choose
**finish_and_save_recording** directly on the same canvas card. A follow-up agent
command for the body can wait behind the recording itself. Keep the manufacturer's
app and other controllers idle throughout recording and library changes.

Both **start_recording** and **play_recording** reserve body control in the Q1
bundle before sending a start request. An accepted start also returns an
`action_id` for ACP. While the reservation is active, the bundle rejects
competing posture and walking commands, including direct canvas calls.
`preset_postures.stop_motion` can reposition the arms, so it also returns
`busy` during recording or playback, even on a platform interrupt. The
`action_recording` interrupt hook handles playback stops separately.
Other drivers and the manufacturer's app do not share this reservation.

If **info** reports `result_unknown=true` and `body_control_reserved=true`,
check `state` and `message`. While `stopping`, wait for the Q1's end result.
If the state is `unknown`, verify on site that the operation has stopped
before using **confirm_session_ended** on the original card. A timeout can
end the ACP wait while body control remains reserved.
Keep the original card instance until the session is closed. If it
was deleted and the outcome is unknown, verify on site that the Q1 is no longer
recording or playing back before restarting the driver to clear its local state.
A restart cannot confirm or stop motion on the Q1.

After the save request, the driver checks the device library for exactly one new
`unnamed` recording with the previous entries intact. Only then does it report
`save_confirmed=true` and complete the original ACP action. If a name was supplied,
check `naming.catalog_confirmed` separately. If naming failed, refresh the library
and rename the saved entry manually. Do not repeat the save.

If the save was rejected, the recording remains open. An unknown result or a
315-second recording timeout keeps body control reserved. Check on site that
teaching has ended, then run **confirm_session_ended** on the same card instance
that started recording. Manual recovery never reports a successful recording.

### Rename or delete one saved recording

Enter the exact, case-sensitive name in `target_recording`. If an older canvas
or API client stored a file name such as `Wave_1234_12.csv`, replace it with
`Wave`. The playback setting is never used as the edit target.

- **rename_recording** takes a new `recording_name`.
- **delete_recording** permanently deletes one recording from the Q1 and requires
  an explicit boolean `confirm_delete=true`. This also removes it from the app's library.

Both edits require an idle card and a unique live library entry. If the Q1 reports
a different version of a previously listed recording, the driver refuses the edit.
Run **list_recordings** and check the new entry before trying again. Only a verified
catalog change produces `renamed` or `deleted`. If the result is `unknown`, refresh
the library before taking any further action.

After a verified rename, the driver updates matching playback defaults in memory.
Save the new name in the card settings to keep it across restarts. Deleting a
recording or losing the result of an edit clears its in-memory default.

### Playback

Choose **play_recording** and type the exact name in `resource_key`. To set a
default, type it in **Default recording name** in the card settings and save.
Shared solutions include this name. The recording itself must exist on the
target Q1. An explicit name takes precedence. The driver checks the Q1 library
before playback.

On the original card, **stop_playback** and **stop** both request a playback
stop. Core also routes `on_interrupt_motion` and `on_interrupt_all` to
**stop_playback**. An interrupt without an instance ID targets only this
driver's current playback. It cannot select another recording or clear the
reservation.

**During recording**, project **stop** returns `rejected` and Core reports a
failed stop for this card. This is intentional. Neither project stop nor either
interrupt automatically saves or discards a recording. Use
**finish_and_save_recording** on the card that started recording, then stop
the project.

**During playback**, project **stop** and **info** report `stopping` after a
stop acknowledgement. If the reply is lost while the driver is still polling
the same playback, both continue to report `stopping`. The acknowledgement
remains unknown (`accepted=null`) and another project stop sends no new command.
If tracking ends without a confirmed result, **info** returns `unknown` and
body control stays reserved.

[Agent Core #334](https://github.com/4paradigm/phanthymotus/pull/334)
added this stop protocol. In `agent-core/src/api/config.py`,
[`stop_rules`](https://github.com/4paradigm/phanthymotus/blob/70933d54668e137e361e3b91f8d2b348ef11db45/agent-core/src/api/config.py#L318-L352)
reads `x-stop.failed_states` and `pending_flags`.
[`_stop_cards`](https://github.com/4paradigm/phanthymotus/blob/70933d54668e137e361e3b91f8d2b348ef11db45/agent-core/src/api/config.py#L1151-L1179)
treats `rejected` and `unknown` as stop failures for this card. Otherwise
`body_control_reserved=true` keeps the stop pending. If Core times out, check
**info** before attempting another operation.

The initial reply acknowledges the request. The driver polls the Q1's `GetTaskInfo`
service for teaching playback (task type 4). It checks the resource key and the
robot's start and finish timestamps, then releases the session automatically and
reports the outcome to Core through ACP. A normal end has `finish_reason=4`.
A matching `finish_reason=2` releases body control even when the manufacturer's
app or the robot initiated the stop. Core receives `cancelled` with
`state=stopped` and `execution_confirmed=false`. You can start another playback
with a fresh confirmation. **info** shows the last outcome in `last_playback`.

Q1 returns a saved end result only once. Avoid querying the same playback task
from another client while this card is tracking it. An idle reply, an elapsed
file duration or a stop acknowledgement alone cannot release a playback. A
lost start reply, an unknown end reason or a 330-second tracking timeout keeps
body control reserved. Check on site that motion has stopped, then run
**confirm_session_ended** on the same card instance that started playback.

### Recording interface source and compatibility

The recording definitions follow the Q1 firmware's app-facing `interface` package.
During review on 2026-12-16, we compared the definitions against the files under
`/robot/software/interface/aimdk_msgs/share/aimdk_msgs/` on Q1 firmware
`v1.0.0.4` (`/robot/software/firmware_version`). The interface release was
`release-v1.2.1.17` (`/robot/software/interface/.version`) and `package.xml`
reported `aimdk_msgs` version `1.0.0`. These versions identify the comparison
target. The public SDK v1.1.8.0 supplies the build dependencies.

| Firmware files relative to that directory | Corresponding driver files |
| --- | --- |
| `msg/CustomMotionInfo.msg`, `msg/TaskState.msg` | [Recording messages](recording_interfaces/msg/) |
| `srv/RecordMotion.srv`, `srv/PlayCustomMotion.srv`, `srv/GetTaskInfo.srv` | [Recording and playback services](recording_interfaces/srv/) |
| `srv/GetCustomMotionList.srv`, `srv/RenameResource.srv`, `srv/DeleteResource.srv` | [Library services](recording_interfaces/srv/) |

All eight definitions matched the firmware's field names, types, order and
service request/response boundaries. In particular, `PlayCustomMotion.operation_type`
is `uint8` and `RecordMotion.record_area` is `int32`. The local `TaskState.msg`
keeps `TASK_PLAY_CUS_MOTION=4` and omits 21 unused constants. All serialized
fields are present. The SDK's `CommonRequest`, `CommonResponse`, `RequestHeader`,
`ResponseHeader`, `CommonState` and `TokenCommon` also matched the firmware layouts.

Repeat the field comparison when changing firmware or SDK versions. Hardware
acceptance should cover all six services using a disposable recording. Check
listing, recording and saving, renaming, playback and its `GetTaskInfo` outcome,
then explicitly confirm deletion of only the test recording.

## Locomotion

The canvas exposes two locomotion actuators. Both use the Q1 base and return an `action_id` on acceptance. Agent Core receives the terminal result through ACP. Agent-dispatched actions that need the same base wait for completion.

| Card | Action | Input and result |
|---|---|---|
| `loco` | `move` | Body-frame `vx`, `vy` (m/s), `vyaw` (°/s) and nominal `duration` (0.1–5 s). The [timing calibration](移动控制验证事项.md#定时移动标定) adjusts the publish time for straight travel at ±0.20 m/s and in-place turns at ±45°/s. After translation with zero yaw rate, the result includes commanded displacement and, when odometry is available, measured displacement and per-axis error. |
| `loco_relative_move` | `move_distance` | `x_m` forward, `y_m` left, relative to the starting pose. Negative values move backward or right. Both axes can be set for diagonal travel while holding the starting heading. Straight forward travel (`x_m > 0`, `y_m = 0`) supports 0.30–1.00 m. Other translation targets support 0.10–1.00 m. |
| `loco_relative_move` | `rotate` | Signed in-place `angle_deg` (positive left, absolute range 5–180°). |

Closed-loop translation reports per-axis error and Euclidean endpoint error (`position_error_m`). Both translation cards also report the first braking zero and the distance traveled before standstill when fresh odometry is available. For pure forward and backward targets, the closed-loop card uses recent stopping distances from the same direction to decide when to brake. Rotation reports signed angular error and the optional torso IMU comparison. See the [motion limits and field procedure](移动控制验证事项.md).

### Check or stop a move from the canvas

While a motion is running, select `status` or `stop_move` on either Q1 locomotion card and click **Execute**. Both cards control the same base. The canvas calls the local driver directly through `POST /api/mcp/{mcp_id}/call`, so these controls are available while Agent Core is waiting for the original motion. Use the ID of the registered **PrimeBot Q1 Explorer Bundle** for `{mcp_id}`.

| Control | JSON request body | Expected result during motion |
|---|---|---|
| Read status | `{"tool":"loco","arguments":{"action":"status"}}` | `busy: true` and the current motion phase |
| Request a stop | `{"tool":"loco_relative_move","arguments":{"action":"stop_move"}}` | `state: "stopping"`, followed by a terminal result |

After a successful stop, the originating card reports `cancelled` to Core using the original `action_id`. The card status becomes `stopped`. An ordinary agent-issued actuator call on the occupied base goes through the ACP barrier; use the canvas control above for an immediate operator stop.

## Waist turns with `waist`

Unlike `loco` and `preset_postures`, which are enabled by default, **`waist` starts
disabled**. Turning the waist requires the undocumented upper-body mode
`BIPED_CUSTOM_UPPER` (1014), which also drives both arms. Every frame on
`/aima/mc/custom/joint/command` must carry commands for all ten upper-body joints.

Add **PrimeBot Q1 Explorer Bundle → waist** to the panel. After each driver startup,
the operator must select **启用腰部卡** (`start`) before running `turn`. Use `stop`
to disable the card again. While disabled, `turn` returns “腰部卡已停用” and sends
no commands to the robot, even with `confirm=true`.

As with `preset_postures` and `action_recording`, check that the waist and both arms
have room to move and explicitly pass `confirm=true` for every `turn`. The controls
`center`, `stop_move`, `status`, `info`, `start` and `stop` require no confirmation.

| Parameter | Range | Meaning |
|---|---|---|
| `yaw_deg` | −60 to 60 | Waist yaw target from upright; positive turns to the robot's left |
| `roll_deg` | −5 to 5 | Waist roll target from upright; positive leans to the robot's left, as for yaw |
| `hold_s` | 0 to 10 (default 1) | Hold at the target before returning; with 0 a fresh reading may show the joint still in motion because it lags 0.3–0.5 s |
| `duration_s` | 0.5 to 10 (default 1.5) | One-way transition time; lengthened automatically so the cosine profile never exceeds 0.6 rad/s (a conservative estimate, not a measured limit) |

While still in `BIPED_WALK_RUN`, the card waits up to 1 s for all ten joints on
`/aima/hal/joint/state` to establish the start pose, then up to 1 s for the MC to subscribe
to the command topic. As soon as it requests `BIPED_CUSTOM_UPPER`, the card streams frames
holding that pose. The MC ignores them until it enters the mode. If entry confirmation
times out, the card reports `error` and attempts to restore `BIPED_WALK_RUN`.
On successful entry, it eases the waist to the target
at 100 Hz (stiffness 20, damping 3, as in the SDK example), holds, eases back to the start
pose and switches back to `BIPED_WALK_RUN`. Only then is the action `completed`. The result
reports `target_yaw_deg`, `target_roll_deg`, `transition_s` and `transition_completed`.
The last field tells you whether the command profile finished, not whether the joint
reached the target. The card reads `measured_yaw_deg` and `measured_roll_deg` at the end
of the hold, in degrees rounded to two decimal places. If stopped during the outward
turn or hold, it samples both angles when it handles the stop, before returning.
`measurement_note` then reads “停止时的实测角度，随后已回正到起始姿态”. In either case,
if the joint state is incomplete or more than 0.3 s old, both fields are `null` and
`measurement_note` explains why.

The SDK limits are
±90° yaw and ±15° roll; the card keeps a margin because exceeding them can trip the
firmware's joint protection.

### Holding a pose with `keep`

| Parameter / action | Meaning |
|---|---|
| `keep` (boolean, default `false`) | On `turn`: stay at the target instead of returning; `hold_s` is ignored |
| `turn` while held | Relative: `yaw_deg` and `roll_deg` are added to the held target. Needs `confirm=true` |
| `center` | Ease back to the start pose and switch to `BIPED_WALK_RUN`. No confirmation |

With `keep=true` the card eases to the target, settles 0.3 s and reports the `turn`
`completed` to Agent Core with the measured angles, but stays in `BIPED_CUSTOM_UPPER`
and keeps streaming the held pose at 100 Hz. `status` then shows `state` `held`,
`held: true`, `target_yaw_deg`, `target_roll_deg` and the measured angles.
The measured fields are refreshed from joint state while it is fresh and become
unavailable when that state is older than 0.3 s.
There is no time limit.

While held, each `turn` is relative to the held target, for example +30° followed by
`yaw_deg=10` holds 40°. A sum outside −60…60° yaw or −5…5° roll is refused with
“累计…超出…” and nothing moves. A relative turn completes on arrival; another `turn`
during its transition is refused with “上一条指令仍在执行”.

`center` eases back to the start pose at the 0.6 rad/s cap and then switches to
`BIPED_WALK_RUN`; it completes after the switch, with `centered: true` and the angles
measured before the return. Without a held pose `center` sends nothing and says so.
`stop_move`, `stop` (disabling the card), the interrupt hooks and a driver shutdown end
a hold the same way. A relative turn still moving is then reported `cancelled`.

The body stays reserved while the waist is held.

| Command | Refusal |
|---|---|
| `loco` and `loco_relative_move` motion commands | `error` is “腰部保持中，请先用 waist 的 center 回正” alongside the current motion state |
| `preset_postures` | `state: busy`, `accepted: false`, `execution_confirmed: false`, `message` is “腰部保持中，请先用 waist 的 center 回正” |
| `action_recording` requests that need body control | `state: rejected`, `accepted: false`, `message` is “Body control is busy or its status is unknown. No command was sent.” |

Falls, lifts, a stale MC state and mode takeovers end a hold exactly as they end a turn
(below).

The card shares the locomotion worker, so a turn is refused while `loco`,
`loco_relative_move`, a preset or an `action_recording` session is running, and the reverse.
Because both cards use the same worker, calling `stop_move` on `waist` also stops
an active `loco` action, and vice versa. This shared emergency stop is intentional and
matches the `on_interrupt_motion` and `on_interrupt_all` bindings. Calling `stop` disables
that card and cancels the active task only if it belongs to that card.

The card sets `x-is-dangerous` to `true`, declares `x-resource`
`base`, `waist`, `arm_l` and `arm_r`, and binds `on_interrupt_motion` / `on_interrupt_all`
to `stop_move`, which ends the turn or hold early and eases back to the starting pose
at the 0.6 rad/s peak speed limit before leaving the mode. A stop during the return
also uses this limit for the remaining distance, ignoring `duration_s`. A stopped
turn reports `stopped` in `status` and `cancelled` to Agent Core.

Before the card sends the `BIPED_CUSTOM_UPPER` request, `stop_move` cancels preparation
without requesting that mode or sending any joint frames. Once the request is sent,
`stop_move` cannot interrupt the wait for entry. The card holds the start pose while
it waits. The confirmation loop has a 2 s timeout after the request succeeds. Service
calls have separate timeouts (up to 1 s for discovery and 2 s for a response).
If stopped before the waist leaves the start pose, the card skips the return motion
and the 0.3 s settling hold and goes straight back to `BIPED_WALK_RUN` after entry.

- If the robot falls, is lifted or another controller changes the mode, the card stops
  turning the waist within 0.1 s (MC state arrives at 50 Hz). It sends at most one more
  frame, then stops publishing and reports `error`. The upper body no longer receives
  a command stream. The card sends no further `SetMcAction` requests. A mode switch
  already requested may still take effect.
- If the MC state goes stale (older than 0.1 s), the card stops publishing all waist
  commands, including hold frames, and reports `error`. If the last sample still shows
  `BIPED_CUSTOM_UPPER` and is at most 0.5 s old, the card requests `BIPED_WALK_RUN`
  once on exit. It sends no hold frames while the state is stale and cannot confirm
  the switch.

To recover, use the remote control to switch to `BIPED_WALK_RUN` or the MC's damping or
standing mode. Check that the robot is standing steadily before sending another command.
The card does not try to take the mode back on its own.

With no complete joint state, or no subscriber on the
command topic, it sends no joint command and never leaves `BIPED_WALK_RUN`. If the driver
shuts down mid-turn, a hard 6 s deadline covers the return at the speed cap, settling
and the switch to `BIPED_WALK_RUN`, including all service calls. This leaves 1 s before
the parent terminates the child at 7 s. If the MC service does not respond in time,
the card gives up and logs a warning. The robot may still be in `BIPED_CUSTOM_UPPER`.
Use the remote control to restore `BIPED_WALK_RUN`. On the robot, `docker stop` took
1.67 s during a turn.

Measured with the same command sequence on the Shanghai Q1 Explorer (2026-12-17, stiffness 20): commands of +5°, +20°
and ±60° reached 3.9°, 17.7° and about ±55° from the start pose.
Mode changes in both directions were accepted every time.
With the card image (2026-12-18), a 5° roll to the right measured 7.5°: roll overshoots
under gravity where yaw falls short, so the card limits roll to ±5° until a larger roll has
been measured. The joint leans right for positive `waist_roll_joint`, so the card negates roll
both ways.
`/aima/hal/joint/state` arrives at about 19 Hz.

## Deployment

Deploy from the web console, which merges [the service fragment](deploy/service.yml) into the
host's Compose file. One process, `vendor_link.py`, joins the Q1's domain 0 with the SDK
profile for battery, body IMU, walking state, and commands from the light, preset and locomotion
cards. The driver process itself only talks to Core on domain 42 with Core's loopback DDS profile. Fast
DDS profiles are process-wide, which is why the two never share a process. If the link
process dies it is restarted after 5 s, and no request is ever replayed.

`action_recording` starts a separate worker on demand using the same vendor DDS
network settings. On an external Orin, the Q1 firmware must expose `RecordMotion`,
`GetCustomMotionList`, `PlayCustomMotion` and `GetTaskInfo` over the wired link. Naming uses
`RenameResource` and single-record deletion uses `DeleteResource`. The driver reads
and updates the Q1 library through these services and needs no host recordings directory.

### External Jetson Orin

Core runs on the Orin; one Orin Ethernet port is cabled directly to the Q1's motion-control
board (factory address `10.1.1.100`). Configure that port **once on the host**, as a
NetworkManager profile, so it survives reboots and stays under the host's network management:

```bash
sudo nmcli connection add type ethernet ifname <eth> con-name q1-link \
  ipv4.method manual ipv4.addresses 10.1.1.99/24 ipv4.never-default yes ipv6.method disabled
sudo nmcli connection up q1-link
```

The driver does not touch the host network and needs no extra capabilities. At startup it
asks the kernel which local address reaches `Q1_ROBOT_IP` (default `10.1.1.100`), requires
that address to sit on a directly attached wired port in the Q1's subnet, and pins the
vendor profile's `aimdk_udp_transport` to it. Without such a link (cable out, Q1 off, port
not configured) the driver still starts: both cards report that they are waiting for the Q1,
and the link is retried every 5 s. On the Q1 itself the controller address is local and the
vendor profile is used unchanged. Set `Q1_ROBOT_IP` in the Compose environment for a
controller with a different address.

The image builds the `aimdk_msgs` package of the official PrimeBot SDK v1.1.8.0 (commit
`618d995d4362f981ab5945624f8be9343c2cb68b`), downloaded from the
[PrimeBot developer site](https://dev.primebot.com/download) and checked against its SHA-256.
Build argument `Q1_SDK_URL` points to a mirror of the same ZIP. The image also compiles
the [firmware motion-state message definitions](motion_msgs/README.md) used by the action
worker and the app message and service definitions in [recording_interfaces/](recording_interfaces/).
These definitions ship in the repository and require no host directory mount.

The pinned v1.1.8.0 ZIP has 36 messages and 20 services under `aimdk_msgs`.
None shares a filename with the two messages and six services in
`recording_interfaces/`, so copying them into the package only adds definitions.
The SDK ZIP is pinned by SHA-256, so this holds until the pin changes; recheck the names
when upgrading the SDK.

To check the raw BMS message on a host connected to the Q1 with the vendor workspace sourced:

```bash
timeout 5 ros2 topic echo /aima/hal/bms/state --once
```

See the [SDK quick start](https://github.com/PrimebotTech/primebot-q1-sdk/blob/main/docs/zh/SDK快速入门与集成指南.md)
and [interface reference](https://github.com/PrimebotTech/primebot-q1-sdk/blob/main/docs/zh/接口说明.md).

## Head RGB camera

`camera_rgb` publishes JPEG frames on `/primebot_q1/camera_rgb` as `image/jpeg`
(`sensor_msgs/msg/CompressedImage`). Open the card's data stream to preview, or connect the output
to another card. The optical frame is `primebot_q1_head_camera_optical`, and timestamps record
when the driver receives each frame. This is a single-instance card. `start` schedules capture,
`stop` releases the capture device, and `info.available` indicates when frames are flowing.
`info` also reports the dimensions, target frame rate and total published frames.
Set `camera_rgb.autostart: false` to start manually.

For a single-board deployment, set `Q1_CAMERA_ISP_DEVICE` in the Compose project `.env` to the robot's V4L2 node
for `rkisp_selfpath`. Check `/sys/class/video4linux/videoN/name` and `dev` for the selected
node's name and device number before deployment. The [Compose service](deploy/service.yml)
grants read/write access to exactly that character device as `/dev/q1-camera`. Privileged mode
is disabled. The driver verifies the mapped device's kernel name before opening it. Set
`Q1_CAMERA_ISP_TCP=` and leave `Q1_CAMERA_ISP_DEVICE` empty to disable the camera without affecting the other cards.

For a separate Orin running Core, run [the camera relay](deploy/camera-relay.yml) on the Q1.
Set `Q1_CAMERA_RELAY_IMAGE`, `Q1_CAMERA_ISP_DEVICE`, `Q1_CAMERA_ISP_TCP` (Q1 wired IPv4
address and port), and `Q1_CAMERA_RELAY_PEER` (Orin wired IPv4 address) in the relay Compose
environment. The standard Orin image automatically connects to the Q1 on the direct wired link
used by the SDK, on TCP port 15848. It uses `Q1_ROBOT_IP` as the robot address. Leave
`Q1_CAMERA_ISP_DEVICE` empty on Orin. Set `Q1_CAMERA_ISP_TCP` to override the relay address or port.
An explicit local device takes precedence over automatic relay selection. The relay captures
while the driver is connected.
The Orin driver publishes JPEG to its local DDS bus. To override the frame rate, set the same
`Q1_CAMERA_ISP_FPS` on both boards. Set `Q1_CAMERA_ISP_JPEG_QUALITY` on the Q1 relay.

Onboard capture defaults to 15 fps and JPEG quality 80. The GStreamer pipeline drops old raw
frames before multithreaded scaling and conversion, then encodes the 960×696 source as 640×464 JPEG.
The capture worker reads complete JPEGs and publishes them directly to DDS. Capture retries
after one second if the stream fails. Set `camera_rgb.max_width` to limit output width.
Onboard deployments can override `camera_rgb.isp_fps` and `camera_rgb.isp_jpeg_quality` via
`Q1_CAMERA_ISP_FPS` and `Q1_CAMERA_ISP_JPEG_QUALITY`. DDS uses `BEST_EFFORT` with publisher depth one.

## Onboard microphone

Set `Q1_MIC_PULSE_SERVER=tcp:<Q1 address>:4713` in the driver deployment environment,
using a PulseAudio recording endpoint configured on the Q1 and reachable from the driver
container. Use the robot's actual port if different. For a driver running on the Q1, a
mounted PulseAudio socket can be configured as `unix:/path/to/pulse/native`. The card
selects the onboard `aw89403` array by default. Set `Q1_MIC_SOURCE` only if the name of
that source differs on your robot.

Add **PrimeBot Q1 Explorer Bundle → mic** on the canvas and connect the audio output to
`asr`. The card publishes `audio_msgs/msg/AudioChunk` on `/primebot_q1/mic/audio` by
default. Like `remote_mic`, it sends mono 16 kHz S16LE (`audio/pcm-16k`). It mixes
channels 5 and 6 of the Q1 array as shown in the SDK's `record_audio.py` example.

Start the card and check that `info` reports `running` and `chunks_published` increases.
Speak into the onboard microphone and confirm that `asr` transcribes the utterance.
Stop the card and check that `info` reports `idle`. Card registration alone does not
start the microphone.

## Native speech with `tts`

Add **PrimeBot Q1 Explorer Bundle → tts**. The card uses the Q1 vendor DDS link.

| Action | Arguments | Result |
| --- | --- | --- |
| `speak` | `text` (1–360 characters), `interrupt` (default `false`) | firmware acceptance and an ACP action ID |
| `interrupt` | `trace_id` from `speak` | requests a stop for that sentence |
| `interrupt_all` | — | requests a stop for every pending sentence from this card |
| `get_volume` / `set_volume` | `volume` 0–100 for set | firmware volume |

`interrupt: true` requests pre-emption of the current same-priority sentence.
ACP waits for a trace-matched terminal event on `/interaction/tts_status`.
END reports completion. STOP reports cancellation when the card requested a
stop or pre-emption, and completion otherwise. A stop by the vendor assistant
can therefore be labelled completed on firmware that reports only STOP.
ERROR, NOT_INQUE and a missing terminal event after 120 seconds report an error.

For automatic screen effects, see [Conversation effects](#conversation-effects-opt-in).
The optional `screen_media` card observes these DDS statuses independently.

## Photos and video with `vision_capture`

Add **PrimeBot Q1 Explorer Bundle → vision_capture**. `capture_photo` grabs one frame
from the head camera's RTSP stream and returns the saved JPEG. `record_video` records
1–60 s (default 5 s) of MP4 and reports the file through ACP when it is finished;
`stop` cancels it and keeps no partial file. Files go to
`/opt/phanthy-motus/data/vision_capture/{photos,videos}` on the host, and each result
carries the `channel_reply_path` Agent Core uses to send it.

The stream defaults to the Q1 board's local
`rtsp://127.0.0.1:2554/live_head_monocular_centra`; when the driver runs on an Orin, set
`Q1_VISION_RTSP_URL` to the Q1's wired RTSP address. Recordings include a mono AAC
track from the onboard microphone when `Q1_MIC_PULSE_SERVER` is set (`include_audio`,
default true) and are video-only otherwise.

## Tests

The unit tests, including the microphone capture and lifecycle tests, need no ROS and run
anywhere, from the repository root:

```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest primebot/q1/tests --ignore=primebot/q1/tests/test_battery.py
```

Three tests run inside the driver image, against local publishers on isolated domains and
never the robot: `test_battery.py` (a BMS publisher on domains 87/88, through the link
process), `test_dds_link.py` (a fake Q1 controller on domain 93 with the SDK services and
`McCommonState` playback states: a gesture completing, a routine interrupted by
`stop_motion`, a basic posture settling) and `test_waist_robot.py` (a simulated MC on domains
91/92 for `waist`: a full turn, a stop during the transition and during the hold, a lift, the mode being taken away,
missing joint state, no command subscriber and exclusion against `loco`):

```bash
docker run --rm --network none \
  -v "$PWD/primebot/q1/tests:/work/primebot/q1/tests:ro" \
  <driver image> bash -ec '/usr/bin/python3 /work/primebot/q1/tests/test_battery.py &&
    Q1_RUN_DDS_TESTS=1 /usr/bin/python3 /work/primebot/q1/tests/test_dds_link.py &&
    Q1_RUN_DDS_TESTS=1 /usr/bin/python3 /work/primebot/q1/tests/test_waist_robot.py'
```

The image registers its ROS and overlay paths both through environment variables and a
`.pth` file, so plain `python3` finds `rclpy`, `aimdk_msgs` and `audio_msgs` without
sourcing `setup.bash` — including when a runner replaces `PYTHONPATH`, as the review
runner does.

## joints card

Read-only 22-joint skeleton stream. The `model` resource serves only kinematics from an operator-installed local URDF; visual meshes are stripped. No vendor model is distributed in Git or the image.

- `joints` publishes `sensor/skeleton` at 20 Hz on `/primebot_q1/state/joints`. Joints are matched by name; `idx` is the position in the full kinematic joint list (fixed joints included, e.g. `right_shoulder_pitch_joint` = 19).
- Each frame carries `q` (rad), `dq`, `tau`, coil/motor temperature, source stamp, `source_age_s`, transport and `waiting/live/stale/error`. A frame is `live` only when the received sample and the vendor header stamp are both fresh (stamp ≤ 1.5 s old); zero/invalid stamps and republished old frames are rejected with joints withheld.
- Body attitude: the card reads the raw IMU itself and attaches a normalized wxyz quaternion, so no extra IMU card or canvas wiring is needed.

### ROS 2 source

The joints card uses ROS 2 only. It subscribes to `JointStateArray` and `Imu` on the configured vendor topics. On an external Jetson Orin, Q1 must expose these topics through its supported network interface or a read-only bridge; this driver does not read Q1 shared memory. `Q1_JOINT_TOPIC` and `Q1_IMU_TOPIC` override the topics. The SDK profile is selected by `Q1_ROBOT_IP` and restricted to the direct wired interface; a wireless or gateway route is rejected.

### Runtime and build

The container needs host networking, the canonical read-only Core DDS profile, and the operator-provided read-only model directory `/opt/phanthy-motus/models/q1`. The Dockerfile uses the repository's standard ROS base, builds the official `aimdk_msgs` workspace plus the motion messages, and keeps the operator's URDF and meshes outside the image.

### Verification

Offline tests cover joints, ROS 2 reader startup/profile selection, deployment, Jetson/skeleton and expression contracts. The pre-existing battery suite requires ROS/vendor messages. An earlier integrated image on the Orin reported `state=live`, 22 joints, `transport=ros2`, and live IMU; that predates the current locomotion merge and ROS 2-only refactor, so it is not acceptance evidence for this revision.

Not verified yet: elbow-angle accuracy against the physical arm; full-mesh/overlay rendering (Core front-end change, not part of this driver).

## Integrated expression card

This branch integrates the joints work from #687 and expression work from #688 for joint acceptance. The default entry keeps the upstream battery, preset-posture, microphone and locomotion plugins, then adds joints (with its model resource) and expression. Upstream implementations are retained. The model resource is a supporting dependency for rendering joints, not a separate acceptance claim; no URDF or mesh is bundled.

`expression` uses a spawned, long-lived `aimdk_msgs/srv/PlayEmotion` client. Emotion names in the tool schema are English (`calm`, `happy`, `cute`, ...); only these names are accepted. `reset` requests calm. A synchronous `accepted` response only confirms service admission. No animation-finished event or `x-completion` is advertised. Override `Q1_EXPRESSION_SERVICE` only when a compatible vendor gateway is available.

The Dockerfile reuses the same generated vendor message workspace for all cards and keeps the upstream motion message additions. SDK workers select a direct-wired DDS profile from `Q1_ROBOT_IP`; the Core process keeps the fixed loopback DDS profile. The model bind mount is read-only.

Building this branch does not update any running robot container.

The Dockerfile keeps upstream's `ros-base:latest` reference and adds no new base image or ROS 2 package dependency for joints.

## Q1 screen media

Add `screen_media` to the canvas in either the full Q1 bundle or the standalone
Jetson entry. It handles media, drawing and optional conversation effects without an
`expression` card on the canvas. Use `expression` separately for built-in faces.

The two cards share one [screen worker](screen_player.py), DDS node and
PlayEmotion client. The bundle warms the client at startup. Only an active,
configured `screen_media` canvas can trigger automatic effects. A shared lock
covers media preparation and playback requests. A concurrent manual request
returns `state=busy`. All requests use priority 0.

[expression.py](expression.py) defines the built-in catalog and validates
emotion names. Both cards send only validated playback fields to the worker,
report `response_reason` and distinguish an uncertain send from a local
failure. The optional native speech subscriber uses the same DDS node.

| Action | Parameters | Effect |
| --- | --- | --- |
| `show_image` | `path` | Q1-local absolute image path or [approved HTTP(S) image URL](#image-sources) |
| `play_video` | `path`, `loop_count` (default 1) | Q1-local absolute MP4 path; 0 requests infinite looping |
| `show_text` | `text`, `font_size` (48), `color`, `background` | Wrapped, centered text, including Chinese |
| `draw` | `drawing`, `background` | Render a JSON array string of graphical primitives |
| `show_drawing` | `image_base64`, `background` | Decode a PNG/JPEG/WEBP/BMP image and fit it onto the display |
| `reset` | — | Request calm, replacing the previous media |
| `info` | optional `action_id` or `submission_id` | Query a specific submission using the ID field returned, or omit both for service readiness, effects and the last request |
| `ui` | — | Open the built-in Motus drawing workbench |

The [official Q1 SDK service definition](https://github.com/PrimebotTech/primebot-q1-sdk/blob/618d995d4362f981ab5945624f8be9343c2cb68b/aimdk_msgs/interaction/srv/PlayEmotion.srv)
documents the three playback modes, device-local file paths, HTTP(S) image
URLs and nonpositive repeat counts for continuous playback. Its
[Python example](https://github.com/PrimebotTech/primebot-q1-sdk/blob/618d995d4362f981ab5945624f8be9343c2cb68b/examples/python/play_emotion.py)
also uses the `image` and `file` modes. Check the installed firmware's
`PlayEmotion.srv`. The v1.0.0.4 definition inspected on a Q1 Explorer lists
only `emotion` and `file`. Use the [MP4 option](#mp4-compatibility-mode)
on these devices. The driver never probes the screen or retries a rejected
image as a video automatically.

For every play request, `accepted=true` means the vendor service admitted the
request. The SDK has no screen readback or playback-completion notification.
`playback_completed` remains null; a lost response gives unknown status without
automatic retry. The local `request_id`, when available, links a reply to
`info.last_request`. When PlayEmotion replies, `response_code` is the framework
code, `response_status` is the vendor's `status.value`, and `response_reason`
is its separate `status.reason`. Only use the SDK reason table for that last
field. A zero reason does not override a failure code or status.
The `info` action leaves the screen unchanged. `screen_media` tracks its own
manual requests and automatic transitions. The original `expression` card
retains its own status and input validation.

For `show_text`, `draw`, `show_drawing` and `show_image`, the driver returns
the service reply directly if it arrives within one second. Slower submissions
return `state: pending` with one of two identifiers.

- A normal MCP tool call returns `action_id`. Agent Core waits up to 30 seconds
  for an ACP event. `completed` means PlayEmotion accepted the request.
  Preparation failure, rejection or an unknown outcome reports `error` with
  the original result. Use `info(action_id=...)` to query the same submission.
- The drawing workbench sets `_screen_poll: true` and polls
  `info(submission_id=...)`. These replies omit `action_id` so Core cannot
  register an ACP wait for a request that only supports polling. The raw MCP
  schema declares this boolean with default `false`. It is hidden from the
  canvas and model action parameters.

Direct Python callers of `dispatch()` must explicitly pass `_screen_poll=True`
to poll. Otherwise a slow call uses ACP. The caller must pass the original
`action_id` object to `card.response_sent()` after sending the initial reply.
The MCP handler does this automatically.

The driver keeps all pending submissions and the last 16 completed asynchronous
submissions in memory. Restarting the driver clears these records.
Their IDs are separate from the numeric `request_id` assigned by the screen
worker. No timeout replays the request.

### Conversation effects (opt-in)

Both deployments leave automatic expressions off by default. To try all six
events, set `Q1_SCREEN_EFFECTS=builtin` in the deployment environment and start
`screen_media` on the canvas. For speech alone, leave the preset unset and set
only `screen_media.effects.on_speaking.emotion` to `speaking` in the YAML
configuration. Starting the container alone triggers no effect.
With effects configured, Core sends the internal `effect` action with a
`hook_id` from `x-hooks`. Only the raw MCP schema accepts this action.
The workbench, canvas action menu and model tools omit it.
Use `info.speech_effect` to check `enabled`, `active` (canvas started), `hooks`
(bound events), `speaking` and `native_speech`. The `showing` field tracks the
current request, including accepted and unknown results. Verify the physical
screen separately. Invalid settings produce a startup warning and appear in
`config_error`. A bad `repeat` disables just that visual. Other configuration
errors can disable all automatic effects. Manual media controls remain available.

| Core event | Typical source | Q1 builtin preset |
| --- | --- | --- |
| `on_kws_wakeup` | Agent Core detects the wake word | `open_eyes` (3020) once |
| `on_hearing` | Perception ASR detects speech onset through VAD | `listening` (3026) once |
| `on_thinking` | Agent Core starts inference | `thinking` (3025) on a loop |
| `on_speaking` | Perception TTS starts speaking | `speaking` (3027) on a loop |
| `on_error` | Agent Core signals an error | `confused` (3005) on a three-second loop timer |
| `on_idle` | Turn or speech ends | Request `calm` (3001) once when releasing the effect |

The [Q1 arbiter](speech_face.py) ports the six [A3 conversation hooks](../../agibot/A3/face_play.py).
It shares the screen lock with `expression`, defers events while it is busy
and matches native speech traces to the current canvas session. A3 can account
for a transition clip (`lead_s`) and schedule a handback for a manual clip
of known duration. Q1 has no transition or completion feedback from
PlayEmotion and no heartbeat-based replay. The [effect tests](tests/test_screen_states.py)
and [manual playback tests](tests/test_speech_face.py) exercise these rules
with a simulated clock.

#### Selecting media

Edit `screen_media.effects` in `config.yaml` or `deploy/config.jetson.yaml`
to select individual events. Without the preset, the following example enables
just the wake-up and speaking effects. Replace the example MP4 with a file
readable by the Q1 firmware and set its measured length.

```yaml
screen_media:
  effects:
    on_kws_wakeup: {emotion: "", e_path: "/home/user/wake.mp4", repeat: 1, duration_s: 2.4}
    on_speaking: {emotion: speaking, e_path: "", repeat: 0}
  idle_e_path: ""
  idle_hold: false
```

- Choose one of `emotion` and `e_path` per enabled effect. A nonempty YAML
  selection overrides the preset for that event. The preset fills in empty
  entries, so leave `Q1_SCREEN_EFFECTS` unset to enable only selected events.
- `repeat: 0` loops the animation. Both `on_speaking` and `on_error` default
  to 0 and accept only that integer. The error animation has its own three-second timer. For a
  finite effect, set `duration_s` to the measured seconds per play, greater
  than 0 and at most 3600. The card schedules a return to idle at the later of half the total
  duration and 0.3 s before its estimated end. For the example this is 2.1 s.
  Omit the duration when unknown. The driver then waits for a subsequent event
  instead of guessing the end time.
- Configure idle separately with `idle_e_path` to play a Q1-local MP4 once on
  release, or loop that MP4 with `idle_hold: true`. Startup plays no idle media.

#### Event handling and priority

Agent Core routes events to `screen_media` via `x-hooks`. A partial configuration
registers the selected events and any necessary speech and release events.
The screen worker can also observe Q1 `TtsStatus` on `/interaction/tts_status`.
BEGIN or PLAYING for a recognized Motus trace marks native speech as active.
END, STOP, failure or timeout retires the trace. Earlier terminal events and
unmarked Core idle events cannot end a newer native sentence. The full bundle
supplies the `tts` card. The standalone Jetson entry can observe native speech
on the same robot domain. If the optional subscriber fails to initialize,
`info` reports the exception type in `native_speech_error`. Manual playback
and configured Core hooks remain available.

Use one speech source per utterance. Avoid triggering both native and
Perception TTS or sending duplicate hooks for the same audio. Only `screen_media` advertises the hooks.
The original `tts` card can be used without any changes.

- The same event is throttled for 0.5 s. Hearing events cannot interrupt
  thinking, speaking or error animations. A 0.3 s grace period lets a new
  sentence cancel a pending speech release. Speech end releases only the
  speaking animation. If it was unbound, throttled or rejected, hearing and
  thinking animations stay up until their own release. A busy screen defers
  hook processing. Automatic requests have a one-second reply budget.
- Accepted or unknown manual playback from either card suppresses ordinary
  effects for 10 s per repetition, up to 120 s. An infinite manual video
  (`loop_count: 0`) keeps this protection until replaced or reset.
- When protection expires, the next eligible effect can take over.
  Neither expiry nor a bare `on_idle` cuts off a manual clip.
  The driver keeps `info.speech_effect.showing` set to `manual` until
  a replacement or `reset`. Firmware may already have restored its eyes.
  `idle_e_path` and `idle_hold` apply when an automatic effect is released.
  An explicit `reset` always requests calm.
- A configured `on_error` can override even a manual hold. An `on_speaking`
  event marked `error=true` also selects this effect when configured. It loops
  for three seconds. If the error still owns the screen at expiry, the driver
  requests the speaking effect if configured and speech continues. Otherwise
  it requests idle. An older timer cannot clear newer content. The driver
  does not replay displaced manual media.
- The shared lock only covers this driver. External clients or firmware can
  still change the screen. Avoid mixing independent display controllers while
  automatic effects are active.

Stopping `screen_media` on the canvas leaves manual content in place and tries
to release an automatic effect. A busy screen returns `state=stopping` while
Core polls `info` for the result. Once stopping finishes, `info` keeps the stop
outcome for Core and checks current service readiness when the screen is free.
The `x-stop` contract treats `unknown` and
`rejected` as unsuccessful releases.

Driver shutdown also tries to release the effect. It closes media submissions
and stops scheduling further SFTP batches. After the player and image server
stop, outstanding submissions and ACP notifications share up to three more
seconds to finish. Slow I/O or forced container termination can still interrupt
delivery. A missing receipt leaves the outcome unknown. Check the screen
before resubmitting and use `reset` after reconnecting if a loop remains.

### Drawing and text

The canvas coordinates are pixels within 800×480, with (0,0) at the top left.
Colors are opaque CSS color names or #RRGGBB. The default background is black.
`draw` accepts a JSON array encoded as a string, containing up to 200 shapes and
36 KB of UTF-8 JSON. An empty array displays the background. Supported shapes:

```json
[
  {"type":"line", "points":[[40,50],[250,50]], "color":"#ffffff", "width":4},
  {"type":"polyline", "points":[[40,90],[90,120],[150,90]], "color":"#00ffff"},
  {"type":"rectangle", "start":[40,150], "end":[240,260], "fill":"#114477"},
  {"type":"circle", "center":[340,200], "radius":55, "color":"yellow"},
  {"type":"arrow", "points":[[410,200],[650,200]], "color":"#ffcc00", "width":8},
  {"type":"text", "position":[40,300], "text":"欢迎参观 Q1", "font_size":48}
]
```

`show_text` and draw text use the image's compact WenQuanYi Micro Hei font for
Chinese and Latin text. An alternate font with broader glyph coverage can be
selected with `screen_media.font_path`. `show_drawing` accepts raw Base64
without the data-URL prefix, limited to 2 MiB of decoded image bytes
and 4 million source pixels. The image is fitted with preserved aspect ratio.

In a Core version supporting `motus.workbench/1`, select `ui` on the card and
execute to open the 800×480 drawing board. Use a mouse or touch to draw freehand
or add shapes, then click **显示到 Q1**. You can also choose a local picture
and inspect its preview before sending. The browser fits the image to the
display and may reduce resolution or use JPEG to fit Core's 40,000-character
message limit. The preview shows the version sent. Switching back preserves
the drawing. The board also provides undo, clearing, reset and request status.
Editing a drawing or choosing a picture never starts playback.
The workbench declares `info` and `stop` alongside the drawing actions. The
`ui` response contains the `motus.workbench/1` protocol and HTML, and `info`
reports a Boolean `busy` field for Core's close check.

Use a direct MCP call with a string for multiline text or the literal strings
`true` and `false` if the generic canvas field trims or coerces those values.

### Image sources

Both modes disable external image downloads by default. To allow `show_image`
to fetch a URL, set `Q1_SCREEN_IMAGE_ORIGINS` to a comma-separated list such as
`https://media.example.org,https://static.example.org:8443`. The scheme, host
and explicit port must match. The driver downloads the picture without following
redirects and checks its format (JPEG, PNG, WEBP or BMP), size (up to 2 MiB)
and pixel count (up to 4 million). Downloads have a four-second limit.
The driver sends only a temporary PNG URL or a local MP4 path to PlayEmotion.

Use absolute paths on the Q1 itself. A laptop or Jetson path does not identify
a file on the robot.

| Action | Native `image` | Compatibility `mp4` |
| --- | --- | --- |
| `show_image` with a local path | The firmware can read any accessible directory. The driver checks the extension (`.jpg`, `.png`, `.webp`, `.bmp`) and passes the path through. | SFTP reads a regular file directly under `/home/user/motus_screen/`. No subdirectories. The same size and pixel limits as downloads apply. |
| `play_video` | Any firmware-readable MP4 absolute path | Same as native mode |

For a local picture in MP4 mode, use a filename such as `welcome.png`. The
stem must start with an ASCII letter, digit or underscore and may also contain
periods and hyphens. The supported extensions include `.jpeg` in this mode.

### Native image delivery

The default `image` mode needs firmware with native image support. Successful
native image playback remains unverified on hardware. The Q1 Explorer running
v1.0.0.4 rejected it with code 5 and reason 38. On rejection, the driver
preserves the vendor response and suggests MP4 mode for incompatible
firmware. It never switches modes or resends the request automatically.

A container path is valid only if the Q1 firmware process can see that same
path. For text, drawings, uploads and downloaded images, the driver renders
PNG in memory and lazily starts a small HTTP server bound to the local IPv4
selected by the SDK's direct wired link to `Q1_ROBOT_IP`. The default port is 15849. Set
`screen_media.image_host` to an explicit local IPv4 reachable by the Q1 if needed,
and `screen_media.image_port` to a free port. Host networking is already used by
the Q1 deployment. The Compose service also exposes `Q1_SCREEN_IMAGE_HOST` and
`Q1_SCREEN_IMAGE_PORT` (the nonempty environment values override YAML).
Only generated PNGs are served. Anyone who can reach this port and obtains
a live image URL can fetch it without authentication. Keep the listener on a
trusted network and keep the URLs private. The latest 16 images are retained
in memory and cleared when the driver stops. The listener lasts
for the driver process's lifetime. Canvas stop leaves the displayed media and
its temporary URL available to the firmware until the driver shuts down.
The robot must be able to fetch this address. The loopback address is usable
for a verified host-local Q1 or a local fixture, while a remote Q1 needs an
address reachable over its network.
When an explicit `Q1_FASTDDS_PROFILE` bypasses the SDK's wired-link discovery,
configure `screen_media.image_host` if automatic image-address detection fails.
In either mode, `play_video` passes a prepared Q1-local path and the specified
loop count directly to the player. It never uploads or removes that file.

### MP4 compatibility mode

Persist `Q1_SCREEN_MODE=mp4` in the Compose project's `.env` or set
`screen_media.mode` to `mp4` in the driver configuration. A nonempty environment
value takes precedence. Use exactly `image` or `mp4` in lower case, without spaces.
The startup log shows the selected mode. In `image` mode it also explains how
to enable MP4 on Explorer firmware v1.0.0.4, which rejected native images on 028.
An invalid value logs a startup warning and disables the workbench and image
preparation. Expressions, reset and existing MP4 playback remain available.
Use `info` without an action ID to check `mode` and `mode_config_error`.
The image installs the OpenSSH client with the other media dependencies.
For `show_text`, `draw`, `show_drawing` and `show_image`, the driver renders
the content, encodes a silent H.264 clip at 800×480 and 25 fps, transfers it
over SFTP and requests `PlayEmotion(type="file", loop_count=1)`. The driver
does not open the PNG listener in this mode.

These actions accept an integer `duration_sec` of 1–10 seconds (default 5).
Set `animate=true` on `draw` or select **逐笔绘制** on the board to reveal
the strokes in order and hold the final picture. This plays a rendered
recording after submission. It does not stream live pen coordinates.

```json
{"action":"draw","duration_sec":4,"animate":true,"drawing":"[{\"type\":\"arrow\",\"points\":[[140,240],[660,240]],\"width\":18,\"color\":\"#50fad8\"}]"}
```

Use an authorized device identity. A dedicated SFTP-only identity limits access.
The player must be able to read the media directory on the Q1. A successful
manual SSH transfer alone does not establish SFTP availability.

In MP4 mode, startup checks the `Q1_ROBOT_IP` setting, SFTP account and directory
syntax, and the presence of both mounted files. The driver logs a warning
on failure and keeps local video playback and expressions available.
Use `info` without an action ID to repeat the check. A null `sftp_config_error`
means the local checks passed. Only a transfer can verify authentication,
network reachability and directory access.

| Deployment setting | Meaning |
| --- | --- |
| `Q1_ROBOT_IP` | Q1 board IPv4 on the driver's network. The same address identifies the SFTP host on port 22. |
| `Q1_SCREEN_SFTP_USER` | Authorized account, default `motus_screen`. Prefer restricting it to the media directory with shell access and forwarding disabled. |
| `Q1_SCREEN_SFTP_DIR` | Existing directory as seen by SFTP, default `/home/user/motus_screen`. A chroot may expose it as `/media`. Both must map to the player's `/home/user/motus_screen`. |
| `Q1_SCREEN_AUTH_DIR` | Absolute directory on the Jetson, default `/etc/phanthy-motus/q1-screen`. Store only `id_ed25519` and `known_hosts` here. |

Use a private key readable only by the driver account (mode 0600) and a
verified host key for the numeric board address. Keep personal keys out of
the container. Keep credentials out of source, images, canvas data and logs.
Restrict writers to trusted provisioning and the driver. The account needs
directory listing, read, write, chmod, rename and removal within this area.
See the OpenSSH [SFTP commands](https://man.openbsd.org/sftp.1) and
[server restrictions](https://man.openbsd.org/sshd_config.5#ForceCommand).

Keep the identity directory outside AgentCore's shared working directory
(`/opt/phanthy-motus`). Both [Dashboard](deploy/service.yml) and
[standalone Jetson](deploy/compose.jetson.yaml) mount it read-only at
`/run/q1-screen`. Dashboard recreates the mount when it replaces the service
on redeploy. Persist the mode, SFTP settings, allowed image origins and any
host directory override in the Compose project's `.env`.

Compose creates an empty directory if the host path is missing. The driver
can start with that directory empty. In MP4 mode, missing credentials stop
the transfer locally with `request_sent=false` and no fallback to native
images. Playback of a video already on the Q1 requires no transfer.

For standalone Jetson, set `Q1_IMAGE`, `Q1_MODEL_DIR` and `Q1_SCREEN_MODE=mp4`
in `deploy/.env`. Validate the settings offline.

```bash
docker compose --env-file deploy/.env -f deploy/compose.jetson.yaml config --quiet
```

Preparation has a 10-second budget. Each generated clip is limited to 4 MiB.
The driver uploads a unique `.part`, compares its contents byte-for-byte,
then renames it to `.mp4`. Failed preparation leaves `request_sent=false`.
A lost reply after submission remains `unknown` and never triggers a retry.
Query `info.last_request` and check the display before sending another request.
Reserve filenames matching `motus-<10-digit timestamp>-<32 lowercase hex digits>.part`
or `.mp4` for the driver. It keeps at most 16 such files, removing regular
files at least 120 seconds old before uploads and after 135 seconds of idle
time. Shutdown cancels the idle timer. The next upload cleans up old files
after a restart. User media should use other filenames.

### Offline and hardware verification

From the driver repository root, run:

```bash
python -m unittest discover -s primebot/q1/tests -p 'test_screen*.py' -v
python -m unittest discover -s primebot/q1/tests -p 'test_expression.py' -v
python -m unittest discover -s primebot/q1/tests -p 'test_speech_face.py' -v
python -m unittest discover -s primebot/q1/tests -p 'test_integration.py' -v
python -m unittest discover -s primebot/q1/tests -p 'test_deploy_contract.py' -v
```

Run the existing native TTS regression tests in a supported Linux environment
with pytest installed.

```bash
python -m pytest primebot/q1/tests/test_tts.py -q
```

The screen tests render actual PNGs, fetch them over local HTTP, verify shared
request serialization, exercise error paths, and inspect the vendor request
using a simulated ROS service. They do not confirm the firmware's physical output.
For Linux tests install `fonts-wqy-microhei` so the configured font is available.
Optional local tests use FFmpeg with libx264, ffprobe, prlimit and OpenSSH.
Set `Q1_TEST_SFTP_SERVER` to the absolute path to the local `sftp-server`
executable to test transfer over local pipes without credentials or a device.
Set `CHROME_BINARY` to a local Chromium executable for the workbench test.
The conversation arbiter and native status observer tests simulate events to check
stale traces, duplicate events, terminal cleanup and manual screen ownership
without starting the robot or Agent Core.

With the compiled Q1 SDK ROS message package sourced, the following optional
test runs the production screen worker against a fake PlayEmotion service on
domain 93 and fetches the generated PNG over loopback:

```bash
Q1_RUN_DDS_TESTS=1 python -m unittest discover -s primebot/q1/tests -p 'test_dds_link.py' -k screen_media -v
```

After the normal driver build and robot access are approved, use Q1 Explorer
with the current image and Core, record the service response and actual screen
for each case:

1. Existing expression happy and reset, followed by a Q1-local PNG and an
   approved HTTP(S) image reachable from the driver. Verify rejection of an
   unlisted origin before playback in both modes.
2. A prepared 800×480 short MP4 on the Q1: play once, three times, then infinite
   looping followed by reset. Record actual repetitions and interruption.
3. Chinese/English text and a second text update, then every vector type in a
   single drawing. Confirm position, color, text, dimensions and replacing content.
4. A supplied Base64 drawing and mouse/touch workbench drawing, including clear
   and redraw. In native mode, check that the vendor fetches the unique PNG URLs.
   In MP4 mode, verify a local picture preview, a static greeting, a progressive
   drawing and automatic cleanup on the board. Confirm both the visible clip
   and the screen behavior after it ends.
5. Switch between both cards during playback and submit concurrent requests.
   Confirm busy handling, no duplicate vendor requests, and visible calm reset.
6. Invalid input, unreachable image URL, unreadable Q1-local MP4, and service
   interruption. Capture errors and ensure status does not claim physical success.
7. Leave effects disabled and check existing Q1 functions. Set
   `Q1_SCREEN_EFFECTS=builtin` and confirm the preset has no effect before
   canvas start. Start `screen_media` without `expression` and check
   `info.speech_effect.active`. Follow a Core conversation from wake word
   through hearing, thinking, speaking and idle. Record which events fired,
   the requests and the actual expressions. Check that repeated hearing events
   cannot interrupt thinking or speaking.
8. In a separate trial with native `tts` on the full bundle, speak two short
   sentences. Correlate their DDS statuses by trace, then record the visible
   animation, loop behavior and transition timing.
9. Interrupt a longer sentence by trace. Test overlapping or preempted speech.
   Confirm that an older terminal cannot clear the current animation. Simulate
   missing terminal events and failures offline.
10. During the speaking animation, show text or a picture via `screen_media`.
    Verify that speech end leaves it visible and the hold suppresses new starts.
    Reset, then check a fresh utterance outside the throttle interval. Stop
    `screen_media` while speaking and check release. Repeat with manual content
    visible. Confirm subsequent speech has no effect while the card is stopped.
11. Use simulated events to check error priority over manual media, the
    three-second interval, speech resumption and stale timers. On Q1, use a
    controlled test event for the error effect and record the visible result.
    With a known-duration Q1-local clip, verify the scheduled return to idle
    and the `idle_e_path` and `idle_hold` settings. Restore the agreed setup.

On Q1 Explorer v1.0.0.4, MP4 trials in [PR #962](https://github.com/4paradigm/phanthymotus-driver/pull/962)
showed text, drawings and workbench uploads. The [six-hook trial](https://github.com/4paradigm/phanthymotus-driver/pull/962#issuecomment-7977361850)
confirmed the six simulated events on screen, speech interruption, manual
priority and video loops. Those trials did not verify every live conversation
transition, remote image downloads, Q1-local image reads or timed cleanup.
