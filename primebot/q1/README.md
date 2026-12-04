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
host's Compose file. The BMS reader uses domain 0 on the robot network. The card publishes on
domain 42 using Core's loopback DDS profile. Core and Driver run on the same host, with the
standard MCP endpoint at `http://localhost:15748/mcp`.

### External Jetson Orin

Connect the Orin's Ethernet port directly to one Q1 in basic developer mode. The Q1's
factory motion-controller address is `10.1.1.100/24`. Give the Orin an unused address on that
subnet. For example, on an Orin using NetworkManager, run this once when preparing the host
(replace `eno1` with its wired interface):

```bash
sudo nmcli connection add type ethernet ifname eno1 con-name primebot-q1-ethernet \
  ipv4.method manual ipv4.addresses 10.1.1.99/24 ipv4.never-default yes \
  ipv4.dad-timeout 1800 ipv6.method disabled connection.autoconnect-priority 10
sudo nmcli connection up primebot-q1-ethernet
```

Keep Core running on the Orin. With the factory address, the standard service fragment works
as supplied. For a different controller address, set `Q1_ROBOT_IP` in the Compose environment.
The reader uses the local IPv4 of the direct Ethernet route for DDS discovery and data. It
waits for the link if only Wi-Fi or a gateway route is available. The single-Q1 wired segment
determines which robot publishes to the driver. When running on the Q1 itself, the controller
address is local and the reader uses the SDK's original profile.

Use the same ARM64 image on another compatible Orin. ROS 2, the compiled SDK messages and the
vendor profile are in the image. The host needs Docker, the standard Motus Core installation
and the wired link above. For a locally built image distributed as a Docker archive, use its
saved tag with the Core host's Try it launcher:

```bash
docker load -i "$ARCHIVE" && /opt/phanthy-motus/run-pr-image.sh "$IMAGE"
```

The Driver registers with the Orin's Core. Open that Core's web console from your workstation
and add **PrimeBot Q1 Explorer Bundle → battery**.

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

## Tests

`tests/test_battery.py` runs inside the driver image with a local BMS publisher on isolated
domains 87 and 88; it needs no robot. From the repository root:

```bash
docker run --rm --network none \
  -v "$PWD/primebot/q1/tests:/work/primebot/q1/tests:ro" \
  <driver image> bash -ec 'source /opt/ros/humble/setup.bash && source /q1_ws/install/setup.bash &&
    /usr/bin/python3 /work/primebot/q1/tests/test_battery.py'
```
