# M20 Pro Front and rear lights

This draft defines acceptance for one basic card. Implementation, deployment, and device validation are pending.

## Current driver behavior

[main device.py](https://github.com/4paradigm/phanthymotus-driver/blob/e020ad992e84555aa9fa77913ba07fb434c0c265/deep_robotics/lynx_m20/device.py#L501-L529) already sends separate front and rear light values through `device.lights`. The native device status query is available in [main device.py](https://github.com/4paradigm/phanthymotus-driver/blob/e020ad992e84555aa9fa77913ba07fb434c0c265/deep_robotics/lynx_m20/device.py#L330-L367). Related implementations are in [#724](https://github.com/4paradigm/phanthymotus-driver/pull/724), [#785](https://github.com/4paradigm/phanthymotus-driver/pull/785).

## Scope

Verify independent front and rear lighting using the existing command and any confirmed native feedback. Preserve the current control entry point and avoid a second writer for the same resource. Record whether each light is confirmed, pending, or unknown.

## Acceptance checks

- Check call validation and command routing without operating real hardware.
- When hardware work is authorized, verify front-only, rear-only and both off against a visual observation and native feedback.
- Check that a failure or acknowledgement alone cannot appear as confirmed physical state.
