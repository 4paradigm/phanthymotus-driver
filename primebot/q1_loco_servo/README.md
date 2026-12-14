# PrimeBot Q1 Loco Servo

`loco_servo` is an independent Q1 actuator card for validating a continuous
`control/velocity` input. It runs in its own Driver and container on port `15752`.

Connect a producer that publishes `motus.control/1` twist frames on the configured
`control/velocity` topic. The card checks the six-axis envelope, source priority,
sequence, timestamps, observation freshness, rate, command TTL and per-frame slew.
It reports the simulated output through `info` and never sends a chassis command.

The dry-run output limits planar translation to `0.30 m/s` and yaw to `0.30 rad/s`.
Nonzero pinned axes are rejected and speeds below the `0.20` deadband are cleared.
A 50 ms timer drives the shared `ControlSink` watchdog. When a command or
observation expires, the sink clears the output and enters a recoverable hold; a
new valid command can resume the dry-run stream without restarting the card.

This card is independent of Q1's `loco` and `loco_relative_move` cards. The dry-run
simulator does not claim base control and does not provide cross-container motion
arbitration. Any future live-motion implementation must add an explicit controller
lease, timeout stop, cross-container arbitration, and measured Q1 hardware validation.

The card accepts `motus.control/1`; the navigation preview diagnostic format
`motus.navi_preview/1` cannot be connected directly.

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
