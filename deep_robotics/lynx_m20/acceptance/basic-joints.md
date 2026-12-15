# M20 Pro Joint position readout

This draft defines acceptance for one basic card. Implementation, deployment, and device validation are pending.

## Current driver behavior

[main device.py](https://github.com/4paradigm/phanthymotus-driver/blob/e020ad992e84555aa9fa77913ba07fb434c0c265/deep_robotics/lynx_m20/device.py#L66-L108) subscribes to `/JOINTS_DATA` and forwards the generic JSON payload. Related implementations are in [#797](https://github.com/4paradigm/phanthymotus-driver/pull/797), [#731](https://github.com/4paradigm/phanthymotus-driver/pull/731), [#838](https://github.com/4paradigm/phanthymotus-driver/pull/838).

## Scope

Validate a read-only display of the 16 joint positions using the existing joint sensor. Confirm the joint order and angle units against the device model or a corresponding vendor sample. Preserve any missing joint and the sample age. Keep the existing topic compatible.

## Acceptance checks

- Compare one stationary raw sample and the 16 displayed positions in the canvas.
- Check that an undersized array, a valid zero angle, and stale feedback remain distinguishable.
- Verify that a device-specific joint name or order is used only when supported by the vendor mapping.
