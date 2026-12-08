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
for each basic posture. It returns synchronously within a 2.5-second wait budget.
Discovery, RPC waits and read retries share that budget. An initializing connection
returns `initializing`; a timed-out read returns `unavailable`. The next command can
return `busy` while the Driver discards a late reply or closes the old connection.
Opening the canvas sends no motion. Each motion, including
`reset`, requires an explicit boolean `confirm=true`. Before sending it, the worker
checks the selected action's posture conditions and reconciles the controller reply with
native motion telemetry received within the past 0.5 s.

If the first call returns `initializing`, submit a new request after the connection is
ready. An SDK result available during the initial call is returned directly. Otherwise
the card returns `request_processing` with matching `request_id` and `action_id`.
Core waits for that request's ACP callback at `/api/acp/complete`. For a wave, for
example, ACP `completed` with `state=accepted` means Q1 accepted the request.
A reset that requires no command also completes, with `state=idle`. Rejections and
unknown outcomes (including an SDK timeout) report `error`. A cancelled request
reports `cancelled`.

Each result carries `execution_confirmed=false`. Core may dispatch a dependent action
after the SDK result arrives, while the robot can still be moving. The existing posture
and readiness checks run again for the next request. The latest SDK result remains
available in `info.last_request` even if the callback fails. Retries send only the
notification to Core.

## Deployment

Deploy from the web console, which merges [the service fragment](deploy/service.yml) into the
host's Compose file. The battery reader and the motion worker each use a separate process
on domain 0 with the Q1 SDK profile. The battery card publishes to Core on domain 42 using
Core's loopback DDS profile. Core and Driver run on the same host, with the
standard MCP endpoint at `http://localhost:15748/mcp`.

### External Jetson Orin

With Core running on the Orin, connect an enabled physical Ethernet port directly to one Q1 in basic
developer mode and run the review bot's **Try it** command on the Orin. The factory
controller address is `10.1.1.100/24`. For a different controller address, set
`Q1_ROBOT_IP` in the Compose environment.

Startup reuses an existing direct wired connection. On an unconfigured port it looks for
an ARP response from the controller address and checks that the proposed Orin address is
unused. It tries host addresses .99 through .92 on the controller's /24. The direct cable
to a single robot matters: ARP identifies the IPv4 address on
that link. On success, startup adds a temporary address to the Ethernet port and a route
for the controller alone. Wi-Fi addresses, default gateways, DNS and NetworkManager
profiles stay as configured. The running Driver drops the network configuration
capabilities and binds the SDK to the selected wired IPv4.

If the cable is missing, the target link is ambiguous or a network conflict prevents safe
configuration, startup waits. The host kernel owns the temporary address and route. After
a host reboot, container startup configures the link again. If host network management
removes the address while the Driver is running, restart the container to repeat setup.
Deployments on the Q1 itself continue to use the vendor's original Fast DDS profile.

Use the same ARM64 image on another compatible Orin. ROS 2, the compiled SDK messages and the
vendor profile are in the image. The host needs Docker, the standard Motus Core installation
and the wired link above. For a locally built image distributed as a Docker archive, use its
saved tag with the Core host's Try it launcher:

```bash
docker load -i "$ARCHIVE" && /opt/phanthy-motus/run-pr-image.sh "$IMAGE"
```

The Driver registers both the `battery` sensor and the `preset_postures` actuator with the
Orin's Core. Both use the same image, Ethernet configuration, and MCP endpoint.

The image builds the `aimdk_msgs` package of the official PrimeBot SDK v1.1.8.0 (commit
`618d995d4362f981ab5945624f8be9343c2cb68b`), downloaded from the
[PrimeBot developer site](https://dev.primebot.com/download) and checked against its SHA-256.
Build argument `Q1_SDK_URL` points to a mirror of the same ZIP. The image also compiles
the [firmware motion-state message definitions](motion_msgs/README.md) used by the action
worker. These definitions ship in the repository and require no host directory mount.

To check the raw BMS message on a host connected to the Q1 with the vendor workspace sourced:

```bash
timeout 5 ros2 topic echo /aima/hal/bms/state --once
```

See the [SDK quick start](https://github.com/PrimebotTech/primebot-q1-sdk/blob/main/docs/zh/SDK快速入门与集成指南.md)
and [interface reference](https://github.com/PrimebotTech/primebot-q1-sdk/blob/main/docs/zh/接口说明.md).

## Ethernet setup tools in the image

The ROS base image uses Tencent Cloud's internal Ubuntu Ports mirror,
`mirrors.tencentyun.com`. During an ARM64 build on an Orin outside that network,
DNS resolution for the mirror failed and APT exited with code 100. When the Ethernet
tools need installing, the Dockerfile replaces that Ubuntu source with Tencent Cloud's
public HTTPS mirror (`https://mirrors.cloud.tencent.com/ubuntu-ports`). Builders can
override it with `UBUNTU_MIRROR`. APT still checks Ubuntu's signed repository metadata.
Try it pulls the built image with these tools already installed.

| Package | Use during startup |
| --- | --- |
| `iproute2` | `ip` reads interface addresses and routes, then adds a wired address and a route to the Q1 if needed. `ss` identifies established TCP peers, including SSH clients, so their addresses are protected during setup. |
| `iputils-arping` | `arping` probes for the controller on the wired link and checks a proposed local IPv4 address for conflicts before assignment. |
| `util-linux` | `setpriv` drops the setup capabilities before starting the long-running Driver. |

The ARM64 `ros-base:latest` image inspected at digest
`sha256:82d45949e7c3fd85e6baf4a2b24b384a3ec020a5e237c5f801bc2f2269ca649f`
includes `util-linux` 2.37.2-4ubuntu3.5. Its dpkg database lists neither `iproute2`
nor `iputils-arping`. Both the tag and the `ROS_BASE_IMAGE` build argument can change.
The build checks `ip` and `ss` together, the iputils version of `arping`, and the
entrypoint's `/usr/bin/setpriv` separately. It adds only the packages needed for the
selected base, skips APT when all three checks pass, and otherwise uses
`--no-install-recommends` and removes APT indexes in the same layer.

In the published ARM64 images, the compressed
tools layer grew from 2,096,117 bytes in `release.261204.5af3ca9` (already using `iproute2`)
to 2,957,177 bytes in `release.261204.4c6e95c` with automatic setup, an increase of 0.82 MiB.

## Tests

`tests/test_battery.py` runs inside the driver image with a local BMS publisher on isolated
domains 87 and 88; it needs no robot. From the repository root:

```bash
docker run --rm --network none \
  -v "$PWD/primebot/q1/tests:/work/primebot/q1/tests:ro" \
  <driver image> bash -ec 'source /opt/ros/humble/setup.bash && source /q1_ws/install/setup.bash &&
    /usr/bin/python3 /work/primebot/q1/tests/test_battery.py'
```
