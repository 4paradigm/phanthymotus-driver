# M20 Pro Satellite positioning readout

This draft defines acceptance for one basic card. Implementation, deployment, and device validation are pending.

## Current driver behavior

[main device.py](https://github.com/4paradigm/phanthymotus-driver/blob/e020ad992e84555aa9fa77913ba07fb434c0c265/deep_robotics/lynx_m20/device.py#L66-L108) relays `/GPS` data without interpreting whether a usable satellite fix exists. Related implementations are in [#798](https://github.com/4paradigm/phanthymotus-driver/pull/798), [#740](https://github.com/4paradigm/phanthymotus-driver/pull/740).

## Scope

Validate the existing `gps` card with the vendor fix quality, satellite count and coordinate fields. Expose fresh, verified coordinates when available. Show fix status independently of coordinates and keep an unavailable source separate from a reported no-fix state.

## Acceptance checks

- Compare a real GNSS fix with a simultaneous vendor reading and verify coordinate units.
- Use recorded no-fix and missing-sample cases to check that absent data does not yield a map point.
- Replay a valid zero coordinate together with a valid fix and confirm the value is preserved.
