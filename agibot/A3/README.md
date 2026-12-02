# A3 Ultra sensor notes

The two wrist D405 camera topics are advertised by the robot's
`hal_depth_camera_node`, but on the inspected A3 Ultra they have no image
samples (four-second best-effort probes returned none). The driver therefore
does not expose wrist camera cards or subscribe to those topics. This is a
robot HAL/firmware issue, not a frontend topic-name issue; restore the entries
in `config.yaml` and `driver.yaml` only after the vendor node produces samples.

The joints card combines arm, hand, neck, waist, and leg feedback. Pelvis IMU
orientation is published as `imu_quat` for root tilt; a lying pose cannot be
represented by joint angles alone.

The remaining camera preview streams are rate-limited before JPEG encoding.
This bounds queue growth and keeps the latest frame available to the dashboard.

## `sound_direction`

The only card in this bundle that reads a device node directly instead of going
through AimDK. That is forced, not convenient:

- AimDK v3.2 publishes **no raw multi-channel microphone stream**. Its only wake
  topic carries wake-word *events* — the reason `wakeup` was never built here
  (`reference/topics_and_services.md` records this twice).
- The one candidate ROS topic, `/audiohal/audio/capture`, had **zero
  publishers** on the inspected A3 Ultra. It appears in `ros2 topic list` with a
  single RELIABLE subscriber and produced no samples in 30 s, so the `mic`
  card's mirror of it is empty too.

The array is a plain ALSA capture device, and it is strictly four-channel:

```
card 2: es7210soundmica [es7210,sound-micarray]
        fe470000.i2s-ES7210 4CH ADC 0
arecord -D hw:2,0 -c 4 -r 16000 -f S16_LE   -> works
arecord -D hw:2,0 -c 1 -r 16000 -f S16_LE   -> "Channels count non available"
```

`/etc/asound.conf` points `default` at `hw:ad82128,0` — a different codec — so
`default` is **not** the array and `config.yaml` names `hw:2,0` explicitly.

The estimator is Bumi's, unchanged. `noetix/bumi/sound_direction.py` already
uses only ch0..ch3 of its eight channels, so the port is the channel count
(8 → 4) and nothing else. Directions are calibrated, not derived from geometry:
AgiBot publishes no A3 URDF with microphone links, so `resource/` carries no
placeholder calibration and the card stays `unavailable` until a real one is
measured.

### Calibration

Two measured delay signatures, in **samples**, not degrees — ch1/ch2/ch3 against
ch0, each within ±24 samples (1.5 ms, the estimator's search window):

```json
{"front": [d1, d2, d3], "right": [d1, d2, d3]}
```

Drive the robot to a quiet spot, have someone speak continuously 1 m directly in
front of it, record the signature as `front`; repeat 1 m to its right for
`right`. Ship it to `/opt/phanthy-motus/data/agibot_a3/sound_direction_calibration.json`
(no image rebuild) or commit it as `resource/sound_direction_calibration.json`
and redeploy. `load_calibration()` rejects a file whose two columns are shorter
than 0.5 samples, collinear (condition number > 20), or outside the search
window, so a bad measurement leaves the card `unavailable` rather than
publishing angles.

### Known limits

- **`audio_window_start_us` / `audio_window_end_us` are published as zero.**
  `arecord` exposes no per-frame capture timestamp, and zero is the documented
  "untrusted timing" value — ASR must not treat publication time as capture
  time. Filling it honestly needs an ALSA reader that can call
  `snd_pcm_status_get_htstamp`; that is a separate change, not a bug fix.
- **The device may be busy.** The robot's own wake-word stack captures from the
  same array. It was free during inspection (`fuser` showed no holder and
  `arecord` streamed), but if something else owns `hw:2,0` the worker exits
  without ever reading a frame and the card reports `unavailable` — it does not
  claim `running` for a stream that produces nothing.
- **AimDK documents the *internal* microphone path as buggy** (`mic_source=0`,
  "v3.2 hardware BUG — avoid", see `interaction`). The ALSA path bypasses that
  control plane entirely, so it is unaffected — but if the array is muted or
  routed elsewhere by the HAL, four channels of silence still pass the buffer
  checks and the gate will simply never open. `info` therefore reports activity
  state, not just "running".
