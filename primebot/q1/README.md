# PrimeBot Q1 Explorer Bundle

Running the joints and expression cards from a separate Jetson, beside a stock Core, is
documented in [JETSON.md](JETSON.md).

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

### Variable-speed replay on `action_recording` and `motion_speed_control` (experimental)

The standard Q1 bundle extends the existing `action_recording` teaching card
with local variable-speed capture/replay actions and pairs it with
`motion_speed_control` (no standalone `upper_replay` card).
The Q1 driver uses the replay clock in `primebot/q1/replay_tempo.py` with the
same eight presets as G1. The speed card declares its own `q1_replay_tempo` resource:
it changes only the clock of the active newly captured local replay
(`action_recording.play_replay`), does not acquire either arm or the waist, and
cannot retime the firmware's PlayCustomMotion (`play_recording`), gestures,
walking, or a live teleoperation stream. The `action_recording` card holds the
`BODY` resource while a library session or local replay is active. No mode
transition, file import or robot-side save is performed.

1. `action_recording.capture_replay` requires `confirm=true` (and
   `output_enabled=true`) because it locks `BODY`, starts Q1 factory upper-body
   teaching via `RecordMotion(RECORD_AREA_UPPER, RECORD_OP_START=1)` from steady
   standing (`BIPED_WALK_RUN` etc. — **not** `BIPED_CUSTOM_UPPER`; keeping the
   legs steady while the arms can be guided freely), and
   samples measured feedback locally for up to 30 s. Replay requires
   `/upper_body_joint_states` (ROS 2 `sensor_msgs/msg/JointState`) with both
   waist and all eight arm joints identified by name, equal name/position
   lengths and advancing timestamps. On Shanghai Q1 028 this stream delivered
   about 49 Hz. The dashboard joints card keeps its existing `Q1_JOINT_TOPIC`
   source. Verify the upper stream on each robot before commissioning. There is
   no HAL fallback.
   **Required mode order:** `BIPED_WALK_RUN` (`walk_run`) →
   `capture_replay(confirm=true)` → `finish_replay_capture` →
   `switch_replay_mode(replay_mode="custom_upper", confirm=true)` →
   `play_replay(confirm=true)`. `BIPED_CUSTOM_UPPER` is required only during
   `play_replay`; switch back to `walk_run` before capturing again.
   `action_recording.finish_replay_capture` validates and saves named clips
   under `replay_storage_dir` (default `/opt/phanthy-motus/data/q1_replays`,
   mounted in `deploy/service.yml`) so they survive restarts, and keeps an
   unnamed clip in memory. Finishing, auto-finishing at 30 s, calling
   `stop_replay` / `stop` / `stop_playback`, or shutting down the card exits
   factory teaching via `RecordMotion(RECORD_AREA_UPPER, RECORD_OP_ABORT=3)`
   without creating an `unnamed` entry in the firmware library. If teaching exit
   cannot be confirmed (`code != 0` or `status != 1`), the card stays in
   `unknown` state with `BODY` reserved until an operator verifies the robot on
   site and calls `confirm_session_ended`. Use `list_replays` to view saved clip
   names and `delete_replay` to remove one. This is measured feedback, not the
   original command trajectory. Check `info.replay.output_enabled` before
   recording. With output disabled, `capture_replay` refuses to send factory
   teaching commands to the robot.
2. Hardware output defaults off (`upper_replay_enabled: false`). Commission
   the [Q1 custom upper interface](https://github.com/PrimebotTech/primebot-q1-sdk/blob/bd4899a5851ec0614db4daca36850bc8d792313e/docs/zh/接口说明.md)
   and verify clock behaviour (local feedback age 0–200 ms, capture gaps at most 200 ms),
   exclusive command ownership, mode, stop behavior and
   the robot-specific motion envelope before enabling. An operator must keep
   the robot in stable `BIPED_CUSTOM_UPPER` during `play_replay` (and switch
   back to `BIPED_WALK_RUN` for `capture_replay`) with no other controller publishing.
   The experimental bounds below are software limits, not safety ratings.
   **Persistent output setting on the Orin.** The standard service mounts
   `/opt/phanthy-motus/data/q1_settings` read-only at `/etc/phanthy-motus/q1`.
   On driver startup, a regular file named `upper_replay_enabled` there
   overrides the YAML flag. If absent, the YAML flag applies (default off).
   Invalid or unreadable files disable output. Existing edits made only
   inside an old container are not migrated. A host setting survives image
   replacement on this Orin, so recheck commissioning before each upgrade.

   After commissioning, with no motion active, set the flag on the host.
   Use `false` instead of `true` to disable. Restart the driver to apply.

   ```sh
   sudo mkdir -p /opt/phanthy-motus/data/q1_settings
   printf '%s\n' true | sudo tee /opt/phanthy-motus/data/q1_settings/upper_replay_enabled
   sudo docker restart embodied-primebot-q1
   ```

   Verify `output_enabled` with `action_recording.status`. This flag does
   not change the MC mode, start a replay or bypass per-play confirmation.
   To switch between `BIPED_WALK_RUN` and `BIPED_CUSTOM_UPPER` directly from
   the canvas without a terminal, use `action_recording.switch_replay_mode`
   with `replay_mode="custom_upper"` or `"walk_run"` and `confirm=true`.
   `confirm` and `confirm_delete` expose `enum: [false, true]` without a
   default value so callers must explicitly confirm hazardous actions.
3. `action_recording.play_replay` requires `confirm=true`, defaults to 1x and accepts
   `speed_scale` from 0.5 to 2 and an optional `clip_name` to select a saved
   clip (or omit `clip_name` to replay the latest clip). Captures persist all
   ten upper-body joints (`version=2`). For 10-joint clips, playback defaults to
   locking both waist joints (`waist_roll_joint`, `waist_yaw_joint`) at the
   clip's frame-0 neutral standing pose (`frames[0][:2]`, recorded at `t=0` in
   steady `BIPED_WALK_RUN`): the approach phase smoothly aligns the waist back
   to `frames[0][:2]` at `0.40 rad/s`, and the trajectory phase drives only the
   eight arm joints (waist velocity feedforward stays `0.0`), preventing gravity
   sag from ratcheting across consecutive replays. Legacy v1 eight-joint JSON
   clips have no waist columns and remain readable holding the live standing
   waist pose measured at play start (`initial[:2]`, clamped to SDK limits).
   Clips must last 1–30 s, stay within the SDK joint limits across all stored
   joints, and pass feedback validation. At 30 s of sample time, capture
   automatically validates the last in-range frame and the preceding trajectory,
   and the card watcher exits factory teaching via `RECORD_OP_ABORT`. Named clips
   are saved (check persisted), unnamed clips stay in memory. A late finish
   returns the result and can supply a missing name. During capture, info reports
   captured_s, remaining_s and captured_frames for this take only.
   Clip `max_speed_scale` and per-segment playback caps are computed over the
   eight driven arm joints at 1.5 rad/s (both waist joints are held at frame-0
   neutral during trajectory playback and only align at up to 0.40 rad/s during
   approach).
   A fast interval can play below 0.5x without slowing the whole clip.
   The driver emits recorded direction reversals before advancing further.
   It checks the sum of the limited intervals at the slowest preset plus
   alignment against 300 s before starting. Actual elapsed time is also
   limited to 300 s, including feedback slowdown. An overrun returns
   replay_duration_exceeded. The clip stays available.
   Alignment to the first frame is limited to 0.40 rad/s. Speed requests
   during alignment take effect on the trajectory. Recorded, loaded and
   commanded positions must satisfy the nominal SDK joint limits; live sensor
   feedback during playback allows a 0.05 rad dynamic overshoot/calibration
   margin before aborting with `joint_limit:<joint>`.
   Tracking error above 0.14 rad progressively slows the path clock to
   25% at 0.175 rad. Before advancing, the driver compares feedback with
   the last published target. Each `waist_yaw` and arm segment is clipped in
   time at the first joint reaching its tracking window (`0.18 rad`). It preserves
   the path and discards unused time. At 0.18 rad the driver freezes path time
   and repeats the validated target. It resumes gradually after two distinct
   feedback samples at or below 0.12 rad on every paced joint. Speed requests
   during the hold affect subsequent playback only. A hold reaching 1000 ms
   aborts with tracking_hold_timeout. Above 0.25 rad on `waist_yaw`/arm joints
   or above 0.30 rad on gravity-loaded `waist_roll_joint`, the driver aborts
   immediately (`waist_roll_joint` static standing sag does not trigger global
   slowdown or hold).
   Command timer ticks must stay within 100 ms.
   Stop, feedback, mode, timing and total duration checks remain active.
   These settings are experimental and require hardware validation.
4. While playing, use `motion_speed_control` with
   `{"action":"preset","preset":"0.5x"}` or
   `{"action":"set_speed","speed_scale":1.5}`. Use `info` or the UI-visible
   `status` alias to report requested, target and instantaneous clock rates,
   bounds and position, not measured motor speeds. During playback
   segment_max_speed_scale is the local limit, tracking_scale is the additional
   feedback factor, and max_speed_scale is the user request ceiling. Stored
   clips report the fastest uniform rate that fits every interval.
   Speed queries return `state=ready`, `active`, `replay_state` and, while
   active, the replay's `action_id`. A transport failure returns `state=error`
   and a machine-readable `code`. Never infer a new speed from a timeout.
5. Select `status` on `action_recording` in the canvas or read the
   `replay` field of `action_recording.info`. On tracking_error check
   tracking_joint, target_rad, measured_rad, feedback_age_ms, phase and
   position_s. tracking_hold, hold_ms and hold_count describe catch-up.
   For tracking_error and tracking_hold_timeout, tracking_history contains
   up to 100 control ticks for the final worst joint, including the rejected
   tick. Targets are computed values, not confirmation of publication. The speed card also returns
   these details after a fault. No Decision Core connection is needed for
   a direct card query.
   Use `action_recording.stop_replay` (UI-visible), `stop`, or `stop_playback`
   to stop an active local capture or replay. `commands_sent` only means the
   last command was published. Stop, interruption, loss of valid feedback or
   mode, excessive tracking error and timer stalls stop further publication.
   This does not confirm physical standstill or switch modes. Use the hardware
   stop procedure if necessary. Never rely on software stop for emergency braking.

   Library recording/playback sessions (`start_recording`, `play_recording`,
   including unconfirmed sessions) and local variable-speed replay
   (`capture_replay`, `finish_replay_capture`, `play_replay`, including
   unconfirmed stops/plays) are strictly mutually exclusive on the same card.

   A successful lifecycle `stop` returns `idle` with the child state in
   `replay_state`. An unconfirmed stop returns `unknown`. The completion
   watcher retries only read-only polls. If no terminal result arrives within
   302 s (`REPLAY_TIMEOUT_S - 13`, leaving margin past the 300 s preflight
   budget) it requests stop before Core's 345 s card timeout. An unanswered play
   request also prompts a stop, never a second play. If that stop cannot be
   confirmed, capture and replay remain blocked until an explicit stop succeeds.
   During playback, the preset posture `status` query returns `busy` instead
   of waiting for vendor feedback. Cached info and interrupts remain available.

   The command publisher uses the Q1 SDK interface's Best Effort, Volatile,
   depth-10 QoS for the 100 Hz custom-joint topic. Feedback is ordered and
   timed by its source stamps, while freshness and the feedback watchdog use
   local receipt time so a clock offset between the Orin and robot cannot make
   every sample look stale. Obviously future, corrupt and out-of-order source
   samples cannot advance the source watermark. Read-only capture can skip
   one isolated invalid or unordered sample. A second consecutive reject,
   a stale local sample or a source gap over 200 ms still aborts capture.
   Invalid poses and non-increasing source stamps abort active playback.

The replay guards are provisional commissioning constraints. Captured, loaded
and commanded positions across all ten upper-body joints must stay within the
Q1 SDK joint table (`LIMITS`), while live sensor feedback during playback
allows a `0.05 rad` overshoot/calibration margin. Joint-limit checks are not
collision clearance. The trial arm velocity cap is 1.5 rad/s on the eight driven arm joints (below
the SDK arm maximum of 22 rad/s). Both waist joints are held at frame-0 neutral
during trajectory playback rather than driven as trajectory axes, moving only
during initial approach at up to 0.40 rad/s.
With the Q1 SDK default pure-position PD gains (`stiffness=20.0`,
`damping=3.0`, `velocity=0`), steady damping lag at joint speed `v` is at
least `(kd/kp) * v = 0.15 * v` rad before feedback delay or gravity sag.
To reduce this lag without raising `kp`, the publisher now sends smoothed,
clamped velocity feedforward (`VELOCITY_FEEDFORWARD_GAIN = 0.8`,
first-order low-pass `alpha = 0.35`, clamped to `JOINT_VELOCITIES`, and
immediately zeroed on hold, stop, abort and the final frame), which
theoretically lowers steady damping lag from `0.15 * v` to roughly
`0.03 * v` (hardware verification of MC `joint.velocity` response and
corner smoothness is required).
At the `1.5 rad/s` arm cap, pure-position lag would be `0.225 rad` — only
`0.025 rad` below the `0.25 rad` hard abort — so fast segments without
feedforward effect are naturally converged down to roughly `~1.0–1.2 rad/s`
by the `0.14–0.175 rad` slow-down band; watch `tracking_rad` on fast
shoulder/elbow swings during commissioning.
Accordingly, slow-down spans `0.14–0.175 rad`, path-time hold engages at
`0.18 rad` (clipped directly at `HOLD_ENTER` so a true stall still trips
`tracking_hold_timeout` after `1000 ms`) and releases after two samples at
or below `0.12 rad`. The `0.25 rad` hard tracking limit corresponds to at
most `5.0 N·m` of static PD torque (`kp * err`), well below the `22.0 N·m`
rated arm limit. On Shanghai Q1 028 (`kp=20`), unlocked-waist replay measured
static gravity sag on `waist_roll_joint` up to `0.1587–0.1602 rad` (the basis
for exempting `waist_roll_joint` from global slowdown/hold); with waist-locked
replay (`f2a8dfd`), measured `waist_roll_error_rad` dropped to `0.0027 rad`.
Because `waist_roll_joint` has SDK limits of `±0.2618 rad` (`±0.3118 rad` with
the `0.05 rad` live feedback margin), `WAIST_ROLL_TRACKING_LIMIT = 0.30 rad`
serves as an independent cross-zero tracking abort for non-zero locked or
offset targets, while `check_limits` continues to enforce the nominal joint
limit boundary. The `100 ms` tick watchdog and `200 ms` feedback freshness
gate absorb occasional single-thread container jitter and dropped packets
while still halting promptly on loss of control or feedback. Validate
tracking, stop and mode loss under supervision before considering merge.

For commissioning, record `action_recording.info.replay.diagnostics` separately after
capture and after play. Each operation resets these counters. The five
`feedback_gap_bins_ms` counts are local receipt intervals ≤10, (10,20],
(20,40], (40,100] and >100 ms. Record `max_feedback_gap_ms`, `max_tick_ms`,
`max_tracking_rad` and `rejected_capture_samples` alongside the device, image,
action and observed physical outcome. These software observations alone do
not verify the robot's stopping behaviour.

Offline from primebot/q1/tests with tests/requirements.txt installed:
`python -B -m unittest test_action_recording test_upper_replay test_replay_bridge test_integration test_vendor_link test_preset_postures`.
