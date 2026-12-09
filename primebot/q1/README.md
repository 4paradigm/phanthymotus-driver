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

## Native TTS

`tts` is an actuator that sends text directly to the Q1 manufacturer's
`/aimdk_5Fmsgs/srv/PlayTts` service. It does not load a speech model, consume PCM,
or start a microphone. Perception TTS and the PCM `speaker` card are separate
alternatives. The public actions follow G1 native TTS:

| Action | Parameters | Result |
| --- | --- | --- |
| `speak` | non-empty `text`, optional `voice=0` | vendor acceptance, trace ID, estimated duration and raw response |
| `get_volume` | none | current `volume` (0-100) and raw response |
| `set_volume` | integer `volume` (0-100) | vendor-reported volume and raw response |

Only the current Q1 native voice is supported. Other voice IDs are rejected
before sending a request. Blank text, booleans masquerading as integers and
invalid volume values are also rejected locally. No volume is changed during
card construction or start. Speech uses interaction priority 6 and does not
interrupt equal-priority speech. A timeout is never automatically retried.

The `mouth` resource and `on_notify -> speak` hook match G1. `start` returns
`ready`; `stop` closes the current client and rejects new requests until start.
It **does not cancel speech already accepted by the manufacturer**; its result
explicitly says `playback_cancelled=false`. The pinned SDK has no verified
per-request playback completion signal, and field responses report estimated
duration 0, so this card does not advertise `x-completion` or manufacture a
playback-complete event. The G1 native card does not declare `x-completion`
either. A successful `speak` is acceptance, not physical playback completion.

Every request uses its own Python/ROS process. Vendor discovery is limited to
5 seconds, response waiting to 8 seconds, and the whole worker to 20 seconds.
Concurrent requests are rejected as busy; no unbounded application queue is
created. Factory-side queuing can still occur after acceptance. On timeout or
client stop, execution may be uncertain: inspect the returned trace and do not
blindly resend. `info` reads local client state without contacting the robot.

The shared `sdk_network.vendor_node` keeps vendor DDS configuration inside
the battery reader and speech worker processes. It preserves
`Q1_FASTDDS_PROFILE`; with `Q1_ROBOT_IP` set, it checks a direct, active wired
route and creates a temporary profile restricted to that local address.
The wired-route check runs `ip -j -4 route get`; the image explicitly installs
`iproute2` to provide that command instead of assuming the base image includes
it. Image checks must exercise a route lookup as well as SDK imports; in an
isolated container, `sdk_network.wired_address("127.0.0.1")` must return `None`
without contacting the robot. Run this check against the newly rebuilt image
after changing dependencies; a successful build or SDK import is insufficient.
For an existing external-Orin deployment, **retain its current network
environment**, especially `Q1_ROBOT_IP`; deploying a new image must not erase
the site's environment or unrelated cards. No hostname or management-network
address is hardcoded. If no robot IP/override is supplied, the SDK's default
profile is used, as in the original onboard battery reader.

The base branch does not include every independently developed Q1 card.
Integrate any site-specific posture/joints cards before replacing a shared
deployment; this feature does not justify dropping them. No Core or Perception
restart is required by the implementation itself.

Local contract, IPC, timeout, stop and network-profile tests (no ROS/hardware):

```bash
python3 -m unittest discover -s tests -p test_q1_native_tts.py -v
```

These checks do not replace image-level SDK/battery regression or hardware
acceptance. The first observed manufacturer-service utterance and volume read
have been tested separately; the new card has not yet been accepted on hardware.

## Battery integration tests

`tests/test_battery.py` runs inside the driver image with a local BMS publisher on isolated
domains 87 and 88; it needs no robot. From the repository root:

```bash
docker run --rm --network none \
  -v "$PWD/primebot/q1/tests:/work/primebot/q1/tests:ro" \
  <driver image> bash -ec 'source /opt/ros/humble/setup.bash && source /q1_ws/install/setup.bash &&
    /usr/bin/python3 /work/primebot/q1/tests/test_battery.py'
```
