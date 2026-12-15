# Helios microphone and speaker

## Hardware (checked on the robot, 2026-11-22)

- Microphone: iFlytek `XF AIUI-USB-MC` USB array, ALSA card `AIUIUSBMC`, capture S16_LE, 8 channels, 16 kHz only. In a 2 s ambient capture, channels 1 and 4 carried live audio, channels 2 and 5 were identical to each other with a higher level (likely the array's processed output), channels 0 and 3 were constant and 6 and 7 silent. `mic_channel` (default 2) selects the published channel; the best channel for ASR is still to be confirmed with Perception.
- Speaker: Orin onboard codec (ALSA card `APE`, CVB-RT), device 0, routed ADMAIF1 → I2S1 → codec line-out → external amplifier. `audio-amp.service` on the host drives the amplifier enable GPIO whenever an ALSA playback PCM is running. The codec line-out switch `CVB-RT OUT` is off in the factory ALSA state; with it on and a sufficiently loud signal, an 880 Hz test tone was heard on site.

## Cards

| Card | Type | Stream | Notes |
|---|---|---|---|
| `mic` | sensor | out `/<ns>/audio/mic`, `audio/pcm-16k` | `arecord -D plughw:CARD=AIUIUSBMC,DEV=0 -c 8 -r 16000`, one channel published per 512-sample frame |
| `speaker` | actuator | in `audio/pcm-16k` (`input_topic` from Core) | `aplay -D plughw:CARD=APE,DEV=0 -c 2 -r 16000` (mono input duplicated to L/R, see below); bounded queue (`speaker_queue_ms`, default 3000 ms for TTS and other paced inputs; live inputs `speaker_live_queue_ms`, 288 ms) drops oldest audio instead of blocking ROS; `aplay --buffer-time` = `speaker_buffer_ms` (default 64 ms) |

- Devices open only when a card starts; stopping releases them. Capture and playback failures (busy device, missing card) are reported in `info.last_error`.
- The speaker switches `CVB-RT OUT` on only if it was off and restores it on stop, and also when `aplay` dies or its pipe breaks during playback (the card then drops its subscription, goes `idle` and reports `last_error`).
- `set_volume` / `get_volume` (0-100) drive the codec's DAC1 digital volume (`speaker_volume_control`, default `CVB-RT DAC1`) on the perceptual scale (`amixer -M`): 100 = 0 dB (full level, the factory setting), 50 ≈ -16 dB, 20 ≈ -35 dB. It cannot go louder than the factory level. The mixer on the robot routes DAC L1/R1 straight into the line-out (`LOUT MIX DAC L1/R1` on); the `CVB-RT OUT` volume sits behind an OUT mixer whose inputs are all off, so changing it (the first implementation) made no audible difference. Checked on site: DAC1 at 100 %, 50 %, 20 % is clearly louder to quieter. The value stays set after the card stops; an optional `speaker_volume` is applied on every start.
- Compose binds `/dev` read-only and the container cgroup allows only ALSA devices (char major 116); no `devices:` entry, privileged mode or capability. A `devices:` mapping of `/dev/snd` is copied when the container is created, so a USB mic array that enumerates later would stay missing until a restart; with the directory bind new ALSA nodes appear immediately. Devices are addressed by card name because card indices change across reboots (seen on the robot: `AIUIUSBMC` moved from card 2 to card 1).
- `audio_msgs` (`AudioChunk`: header, format, data) is built in a separate Dockerfile stage like deep_robotics/s10_pro.

## Not yet verified

- Which mic channel gives the best ASR result; whether the array performs AEC so the robot does not hear itself (Perception's echo-cancellation card can be used otherwise).
- Comfortable speaker volume with real TTS output; volume is left at the factory 0 dB unless `speaker_volume` or `set_volume` sets it.
- Coexistence with the host PulseAudio/PipeWire session: the devices were idle (suspended) when checked; if a host application holds them, the card reports "device busy".

## Speaker output channels

The speaker sits on one side of the CVB-RT line-out and the APE `I2S1 Playback Mono To Stereo`
control is `Zero`, so a mono stream into `ADMAIF1` is inaudible. On-site A/B test (2026-11-24, 660 Hz,
~50% amplitude, `CVB-RT OUT` on): mono 16 kHz silent; stereo 16 kHz, stereo 48 kHz and a PulseAudio
reference all audible. The speaker card therefore keeps the `audio/pcm-16k` mono input contract and
duplicates each sample to L/R before `aplay -c 2` (`speaker_channels: 2`, default).

## Speaker latency

ALSA's default `aplay` buffer is several hundred ms and the original queue held ~2 s, which made
browser-mic → speaker tests feel slow. Defaults are now `speaker_buffer_ms: 64` (period = buffer/4)
and `speaker_queue_ms: 3000`. The queue must stay above the largest upstream burst: Core's browser
mic (`remote_mic`) captures 4096 samples (256 ms) and publishes them as eight 32 ms frames at once
(live mode below), and Perception TTS sends a 500 ms prebuffer (5 x 100 ms) at once, paces in real
time, and catches up in bursts of up to 2 s when synthesis falls behind (`MIX_VITS_MAX_BURST_FRAMES`
20). TTS is a complete utterance paced by its sender, so none of it may be dropped: with a 400 ms queue
the oldest frames, the start of the utterance, were (on the robot `dropped` 23 for one sentence, and
"我爱第四范式" lost its "我"). Chunks are queued as whole 32 ms frames; a remainder (a 100 ms TTS chunk
is 3 frames and 4 ms) joins the next chunk instead of taking a queue slot of its own, and the writer
plays the last remainder out when nothing follows. Raise `speaker_buffer_ms` if playback crackles
(underruns).

Bursty input makes the queue swing between empty and one burst; that swing is not added delay. But
when a burst arrives late the card bridges the gap with silence, and the audio after it stays that
much later for good, since input and output run at the same rate. Over a browser-mic session these
late bursts add up. The card therefore measures the standing backlog as the lowest queue depth over
each second and, for live inputs only (TTS is paced by its sender and its prebuffer is a deliberate
cushion), drops whatever exceeds `speaker_jitter_ms` (default 64 ms), quietest frames first so
pauses go before words; the remaining frames keep their order. `trimmed` in `info` counts them. Raise
`speaker_jitter_ms` if trimming cuts audible audio on a jittery network; 0 drops every standing frame.

Live mode: when the input topic is a live talk-through source (`speaker_live_topics`, default Core's
browser mic `/remote_control/mic`), delay matters more than completeness. The queue then holds at most
`speaker_live_queue_ms` (default 288 ms: one 256 ms browser burst plus one frame) and the oldest audio
is dropped as soon as more arrives, instead of waiting for the one-second backlog window or the 3 s
queue. A burst that arrives early or bunched with the previous one therefore costs at most one burst of
delay; `dropped` in `info` counts the frames, `live` and `queue_limit_ms` show the mode. Other inputs
(TTS, music) keep the full queue. Lowering `speaker_live_queue_ms` below one upstream burst cuts every
burst (96 ms keeps only the newest 3 of the 8 frames Core sends at once), so do that only once Core
sends smaller frames.

aplay's stdin pipe is a buffer the queue does not show: Linux gives it 64 KiB, about 1 s of 16 kHz
stereo. The keep-alive used to write a silence frame on every empty 32 ms wait whether or not aplay had
read the previous one; aplay only reads as fast as it plays, so the silence filled the pipe and every
word then waited behind ~1 s of it (browser mic → speaker measured ~2 s on the robot, while `queue_ms`
showed almost nothing). Now the writer hands aplay the next frame, audio or silence, only once the pipe
holds less than one frame, so whatever waits stays in the queue where the live cap and the trimming act;
the pipe is also shrunk to four frames (128 ms) as a backstop. `info` reports `pipe_ms` (audio waiting
in the pipe), `underruns` (aplay's underrun reports, read from its stderr so that pipe never fills and
blocks aplay) and `max_wake_late_ms` (worst lateness of the writer thread waking from a 16 ms wait: a
GIL or scheduler stall shows up here; it should stay well below `speaker_buffer_ms`).

The delay is set in `config.yaml` with `speaker_live_queue_ms` (live cap) and `speaker_buffer_ms`
(ALSA buffer); the card has no run-time action for it. Simulated with an aplay stand-in that reads in real time and Core's 256 ms
browser bursts, delay counted from browser capture:

| Setting | Audio played | Delay |
|---|---|---|
| 8976a85 (before the pipe fix) | all | ~1.4 s |
| `speaker_live_queue_ms` 288, `speaker_buffer_ms` 96 | all | ~390 ms |
| `speaker_live_queue_ms` 288, `speaker_buffer_ms` 64 (default) | all | ~320 ms |
| `speaker_live_queue_ms` 96, `speaker_buffer_ms` 64 | newest ~37% of each burst | ~160 ms |
| PrimeBot Q1 speaker (PR #637), same input | newest ~37% of each burst | ~100 ms |

In live mode a quiet frame (peak below `speaker_live_quiet_peak`, default 800 of 32767) is skipped
whenever newer audio is already waiting behind it (`skipped_quiet` in `info`). Speech that starts in
the middle of a browser burst then plays at once instead of after the silence sent before it; speech
frames are never dropped by this, and a pause with nothing behind it still plays. `speaker_buffer_ms`
now defaults to 64 ms. Simulated with utterances starting anywhere in a burst, the delay from browser
capture to the first word dropped from ~390 ms (96 ms buffer, no skipping) to ~250 ms, with every
speech frame played.

Playing every frame costs up to 224 ms because the browser sends 256 ms at once (Core's
`mic-stream.js`, `bufferSize = 4096`); keeping only the newest audio, as the Q1 speaker does, is the
only way around that on the driver side. The Q1 speaker is still lower because it has no keep-alive: its
Pulse buffer is empty when speech starts, while the keep-alive keeps the ALSA buffer full of silence
(needed here for the amplifier, see below). These numbers leave out the browser's own capture time
and the network.

## Amplifier start-up

The speaker amplifier is switched by the robot's `audio-amp.service`, which polls every 0.1 s for a running playback PCM and switches the amp off about 0.2 s after playback stops. On the robot the first word after a pause was lost (TTS "我是第四范式" played as "是第四范式"). With `speaker_keep_alive: true` (default) the card feeds silence whenever its queue is empty, so the playback PCM and the amplifier stay on while the card is started; only a freshly started `aplay` first plays `speaker_preroll_ms` of silence (audio arriving meanwhile waits in the queue, nothing is dropped), because once the pipe fix removed the hidden ~1 s backlog, TTS started right after `start` lost its first syllable again ("我爱第四范式" played as "爱第四范式"). While warming up, the queue cap is raised by the warm-up length (audio that arrives meanwhile is kept) and goes back once the queue is under the normal cap; for live inputs the standing-backlog trimming then sheds the extra delay, quietest frames first. Only with `speaker_keep_alive: false` is playback that starts after a pause of more than 0.25 s preceded by `speaker_preroll_ms` (default 300 ms) of silence, so the amplifier is on before speech arrives; continuous audio gets no extra silence, and 0 disables it.

A single audio message larger than 256 KiB (8 s of 16 kHz mono) is rejected before it is split into
frames, as the S10 card does, so a malformed publisher cannot hold the ROS executor; `rejected` in
`info` counts such messages and `last_error` names the size.
