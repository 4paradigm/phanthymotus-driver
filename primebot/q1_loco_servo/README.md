# PrimeBot Q1 Loco Servo

`loco_servo` is an independent Q1 actuator card for validating a continuous
`control/velocity` input. It runs in its own Driver and container on port `15752`.

Connect a producer that publishes `motus.control/1` twist frames on the configured
`control/velocity` topic. The card checks the six-axis envelope, source priority,
sequence, timestamps, observation freshness, rate, command TTL and per-frame slew.
It reports the simulated output through `info` and never sends a chassis command.

The dry-run output limits planar translation to `0.30 m/s` and yaw to `0.30 rad/s`.
Nonzero pinned axes are rejected, speeds below the `0.20` deadband are cleared, and
the 50 ms watchdog timer clears the output after a 500 ms command or observation
deadline. A fresh card start is required after a timeout fault.

This card is independent of Q1's `loco` and `loco_relative_move` cards. The dry-run
simulator does not claim base control and does not provide cross-container motion
arbitration. Any future live-motion implementation must add an explicit controller
lease, timeout stop, cross-container arbitration, and measured Q1 hardware validation.

The card accepts `motus.control/1`; the navigation preview diagnostic format
`motus.navi_preview/1` cannot be connected directly.
