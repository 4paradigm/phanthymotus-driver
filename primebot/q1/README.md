# PrimeBot Q1 Explorer Bundle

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

## Deployment

Deploy from the web console, which merges [the service fragment](deploy/service.yml) into the
host's Compose file. The driver uses host networking: the BMS reader runs in its own process on
DDS domain 0 with the vendor Fast DDS profile and reaches the robot network directly, while the
card publishes on domain 42 through the host's loopback profile. Core reaches the driver at
`http://localhost:15748/mcp`.

The image builds the `aimdk_msgs` package of the official PrimeBot SDK v1.1.8.0 (commit
`618d995d4362f981ab5945624f8be9343c2cb68b`), downloaded from the
[PrimeBot developer site](https://dev.primebot.com/download) and checked against its SHA-256.
Build argument `Q1_SDK_URL` points to a mirror of the same ZIP.

To check the raw BMS message on a host connected to the Q1 with the vendor workspace sourced:

```bash
timeout 5 ros2 topic echo /aima/hal/bms/state --once
```

See the [SDK quick start](https://github.com/PrimebotTech/primebot-q1-sdk/blob/main/docs/zh/SDK快速入门与集成指南.md)
and [interface reference](https://github.com/PrimebotTech/primebot-q1-sdk/blob/main/docs/zh/接口说明.md).

## Speaker

Connect the `audio/pcm-16k` output of `remote_mic`, `remote_audio` or `tts` to the
`speaker` actuator. It receives ROS 2 `audio_msgs/msg/AudioChunk` messages and
converts 16 kHz mono S16LE PCM to the 48 kHz mono S16LE format used for playback.

- `start` subscribes to the canvas-provided `input_topic`. `stop` unsubscribes,
  discards queued audio and closes the playback connection.
- `get_volume` reads the current output volume. `set_volume` takes an integer
  from 0 to 100.
- `info` reports the input topic, sample counts, dropped samples and playback
  errors. With Pulse it also reports the negotiated buffer duration.

For live input on `/remote_control/mic`, the driver uses DDS depth 2, queues up
to three 32 ms blocks and drops blocks waiting more than 80 ms. With Pulse it
opens the stream before subscribing and writes as space becomes available. File
and TTS streams retain paced playback.

The default backend sends PCM to the vendor TCP endpoint at `127.0.0.1:6001`
and uses the SDK volume services. When the driver runs off-board, set
`speaker.host` or `Q1_SPEAKER_HOST` to the robot address.
[PrimeBot SDK audio interfaces](https://github.com/PrimebotTech/primebot-q1-sdk/blob/618d995d4362f981ab5945624f8be9343c2cb68b/docs/zh/接口说明.md)

For board-local Pulse/PipeWire playback, run `pactl list short sinks` as the
board's audio user to identify the speaker. Apply the optional
[Pulse override](deploy/compose.pulse.yaml) to the host's existing Compose
project. Set `Q1_PULSE_DIR` to the directory containing the audio user's
`native` socket and `Q1_PULSE_PLAYBACK_SINK` to the selected sink name.
The override mounts the socket directory and sets `PULSE_SERVER` for the Q1
service. The container needs permission to connect to that socket.

The image builds the Motus `audio_msgs` interfaces alongside `aimdk_msgs`.
Board-local playback uses `libpulse0` and volume control uses `pactl` from
`pulseaudio-utils`.

## Tests

The integration tests exercise battery publication and reader recovery, speaker
MCP actions, PCM conversion and volume calls on isolated DDS domains 87 and 88.
From the repository root, set `Q1_IMAGE` to the built driver image and run:

```bash
docker run --rm --network none --platform linux/arm64 \
  -v "$PWD/primebot/q1/tests:/work/primebot/q1/tests:ro" \
  "$Q1_IMAGE" bash -ec 'source /opt/ros/humble/setup.bash && source /q1_ws/install/local_setup.bash &&
    source /audio_ws/install/local_setup.bash &&
    /usr/bin/python3 -B -m unittest discover -v -s /work/primebot/q1/tests'
```
