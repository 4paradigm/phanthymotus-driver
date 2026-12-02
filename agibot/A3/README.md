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

### The array is on the HDU; the driver runs on the ADU

This is the one thing to understand before touching this card:

| | HDU `10.42.10.10` | ADU `10.42.10.11` |
|---|---|---|
| SoC | Rockchip RK3588 | NVIDIA Jetson |
| Microphone | **`card 2: es7210soundmica`** (ES7210 4CH ADC) | none — Tegra virtual PCM, playback only |
| Docker / Agent Core | no | yes (`embodied-agibot-a3`, `phanthy-motus-agent-core-1`) |

So a local `arecord -D hw:2,0` in the driver container cannot work: the device
is not on that machine. Capture is **pulled over SSH** instead — `sshpass` +
`ssh` runs `arecord` on the HDU and the worker reads raw PCM from its stdout.
Nothing is installed on the HDU; `sshd` and `arecord` are already there, and
`x-humanoid/tianyi2.0` captures a remote microphone the same way.

Measured from the ADU against the real HDU (one second, `-c 4 -r 16000 -f
S16_LE`): **128000 bytes**, i.e. four channels at 16 kHz of genuine array data —
the channels are distinct (RMS 4.1 / 1.7 / 3.6 / 2.1, ch0 inverted against
ch1..ch3), not one downmix copied four times.

The vendor ROS topic `/audiohal/audio/capture` exists and the `mic` card
consumes it, so it was the obvious alternative. It is a downmix contract for
ASR: nothing documents that `info.channels` carries the raw array channels, and
a direction estimator needs those. ALSA on the HDU is measured to return them.

### Estimator

Bumi's, unchanged. `noetix/bumi/sound_direction.py` already uses only ch0..ch3
of its eight channels, so the port is the channel count (8 → 4) and nothing
else. Directions are calibrated, not derived from geometry: AgiBot publishes no
A3 URDF with microphone links, so `resource/` carries no placeholder
calibration and the card stays `unavailable` until a real one is measured.

### Credentials

The HDU password is a real secret and the card declares it `format: password` +
`x-sensitive` so packaging blanks it out of a shared Solution. `config.yaml`
ships it **empty**: set `plugins.sound_direction.ssh_password` per deployment,
or set it from the canvas. Empty means the card reports `unavailable` with a
message — it never reads a stream that is not there.

### Calibration

Two measured delay signatures, in **samples**, not degrees — ch1/ch2/ch3 against
ch0, each within ±24 samples (1.5 ms, the estimator's search window):

```json
{"front": [d1, d2, d3], "right": [d1, d2, d3]}
```

Drive the robot to a quiet spot, have someone speak continuously 1 m directly in
front of it, record the signature as `front`; repeat 1 m to its right for
`right`. Ship it to
`/opt/phanthy-motus/data/agibot_a3/sound_direction_calibration.json` (no image
rebuild) or commit it as `resource/sound_direction_calibration.json` and
redeploy. `load_calibration()` rejects a file whose two columns are shorter than
0.5 samples, collinear (condition number > 20), or outside the search window, so
a bad measurement leaves the card `unavailable` rather than publishing angles.

### Known limits

- **`audio_window_start_us` / `audio_window_end_us` are published as zero.**
  `arecord` over SSH exposes no per-frame capture clock, and zero is the
  documented "untrusted timing" value — ASR must not treat publication time as
  capture time. Filling it honestly needs a reader that can report
  `snd_pcm_status_get_htstamp` on the HDU; that is a separate change.
- **The array level is low.** In a quiet room the four channels measured RMS
  1.7–4.1 on a 32768 scale (about −78 dBFS). The activity gate needs ≥ 10, so
  silence correctly produces nothing — but if the card never reports an angle
  while someone is speaking, suspect the capture gain on the HDU before the
  estimator.
- **The device can be busy.** If something else on the HDU owns `hw:2,0`, the
  worker exits without ever reading a frame and the card reports `unavailable`.
  It does not claim `running` for a stream that produces nothing.
