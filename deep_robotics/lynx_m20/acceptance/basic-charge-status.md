# M20 Pro charging status

This draft defines acceptance for one basic sensor card. Runtime changes, deployment, and device validation are pending.

## Current driver behavior

[main device.py](https://github.com/4paradigm/phanthymotus-driver/blob/e020ad992e84555aa9fa77913ba07fb434c0c265/deep_robotics/lynx_m20/device.py#L66-L108) currently serializes `/CHARGE_STATUS` messages generically. Related open work includes [#798](https://github.com/4paradigm/phanthymotus-driver/pull/798), [#739](https://github.com/4paradigm/phanthymotus-driver/pull/739).

## Scope

Use real read-only telemetry to distinguish confirmed idle, charging, reported fault, and unavailable or stale feedback. Keep raw vendor codes while their meaning is unresolved. Verify any separate dock indicator independently before exposing it.

## Acceptance checks

- Compare an idle sample and an available charging sample with the vendor UI.
- Check unknown status codes, a valid zero value, and a gap in incoming data.
- Confirm an unconfigured or disconnected source is shown as unavailable and does not implicitly report an idle dock.

## Implementation gate

Keep the scope limited to the sensor. Capture active charging evidence only from a known approved test or an existing recording.
