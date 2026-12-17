# AgiBot A3 X30 preview

Source snapshot for [Navi #472](https://github.com/4paradigm/phanthymotus/pull/472) and [Driver #717](https://github.com/4paradigm/phanthymotus-driver/pull/717).
This directory is outside the default runtime. The preview uses dry-run servo feedback only.
No production configuration, deployment credentials or field logs are included.

The overlay targets agibot/A3 in the pinned preview image. The device patch is relative to
`7051dbe32037260c53e951eecb9dda892c363962` in this repository, not the older PR head.
To reconstruct the original source offline, apply device.patch to that revision with git -c core.autocrlf=false apply,
and concatenate loco_servo.py and leg30.py in that order, byte for byte, as loco_servo.py.
Keep ledger22.py and telemetry20.py alongside it. The publisher reuses the native leg callback.

## Offline verification

Run `python check_wire.py` in this directory. The test uses synthetic timestamps and a mock publisher.
The two snapshots use the same leg30.py. The wire carries body vx, vy and wz on
`/a3_016_verify/leg30/state/odom`. The frame pair odom to base_link and the source clock
still need hardware verification. No claim of continuous delivery on hardware or physical stopping.

Local X30 regression run included 51 tests and six simulated scenarios covering arrival,
odometry loss, stall, cancellation, foreground obstruction and stationary recheck.
The full operator harness is external to this source snapshot.

Base image ID `sha256:ebb1220f8f688b74dd89e613c9839bc85bedd26e276f3890c277a74fee13b5f5`
Local session bundle SHA-256 `2ae0afc75446045c2ef0c18c5f45ccae4b99a2cd3cce5dda1165bd74c2c6fa62`
