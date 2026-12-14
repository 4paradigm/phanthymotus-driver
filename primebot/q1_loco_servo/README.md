# PrimeBot Q1 Loco Servo

`loco_servo` is an independent Q1 actuator card for validating a continuous
`control/velocity` input. It runs in its own Driver and container on port `15752`.

Connect a producer that publishes `motus.control/1` twist frames on the configured
`control/velocity` topic. The card checks the six-axis envelope, source priority,
sequence, timestamps, observation freshness, rate, command TTL and per-frame slew.
By default it reports a simulated output through `info`; it publishes a bounded
three-axis velocity stream to the integrated Q1 Driver only in explicitly enabled
live mode.

The output limits planar translation to `0.30 m/s` and yaw to `0.30 rad/s`.
Nonzero pinned axes are rejected and speeds below the `0.20` deadband are cleared.
A 50 ms timer drives the shared `ControlSink` watchdog. When a command or
observation expires, the sink clears the output and enters a recoverable hold; a
new valid command can resume the dry-run stream without restarting the card.

Live mode requires `Q1_ENABLE_LIVE_SERVO=1` and the same private
`Q1_SERVO_BRIDGE_TOKEN` (at least 32 characters) in both the `loco_servo` and Q1
Driver deployments, plus `dry_run=false` and `confirm_hardware=true` on `start`.
The bridge authenticates each short-lived frame, and the Q1 vendor controller
checks it again before applying its own slew and speed limits.
The Q1 vendor-domain controller checks fresh telemetry, upright biped WALK mode,
velocity bounds, a 500 ms input lease and mutual exclusion with call-shaped `loco`
actions. A fresh zero frame is required before navigation can reacquire the base
after a `loco` action. These controls are software safeguards; the initial velocity
limits still require low-speed, attended validation on the actual Q1.

The card accepts the standard `motus.control/1` stream produced by Q1 `navi`.

## Image dependencies

The image starts from the shared `ros-base` image. Its Dockerfile checks the
selected base at build time and installs only missing runtime packages, so a
package already present in `ros-base` does not add another layer payload:

- `python3-yaml` is used by the shared `run_driver` configuration loader.
- `ros-humble-rclpy` provides the ROS 2 Python node, subscription, and timer.
- `ros-humble-std-msgs` provides `std_msgs/String`, which carries the JSON
  `motus.control/1` frames.
- `ros-humble-rmw-fastrtps-cpp` provides the Fast DDS RMW selected by the
  service's DDS profile and environment.

These packages are runtime requirements of this standalone ROS subscriber; the
conditional package check avoids reinstalling dependencies supplied by the
chosen `ros-base` image. `--no-install-recommends` and apt-list cleanup keep any
required additions limited to the runtime packages.
