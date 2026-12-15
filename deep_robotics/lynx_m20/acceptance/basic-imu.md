# M20 Pro IMU readout

This draft defines acceptance for one basic sensor card. Runtime changes, deployment, and device validation are pending.

## Current driver behavior

[main device.py](https://github.com/4paradigm/phanthymotus-driver/blob/e020ad992e84555aa9fa77913ba07fb434c0c265/deep_robotics/lynx_m20/device.py#L66-L108) forwards `/IMU` through the generic JSON callback. Related open work includes [#797](https://github.com/4paradigm/phanthymotus-driver/pull/797), [#730](https://github.com/4paradigm/phanthymotus-driver/pull/730), [#835](https://github.com/4paradigm/phanthymotus-driver/pull/835), [#838](https://github.com/4paradigm/phanthymotus-driver/pull/838).

## Scope

Verify the base IMU orientation, angular velocity, and acceleration contract using the existing ROS subscription. Confirm published units, axes and frame metadata. Surface age and missing data without rewriting valid zero values or altering the existing topic contract for current consumers.

## Acceptance checks

- Compare real stationary acceleration, near-zero angular velocity, timestamps and frames with the matching ROS sample.
- Replay a controlled change in pose and verify orientation and axis direction against the vendor convention.
- Check malformed orientation, non-finite input, valid zero values, and the absence of a fresh sample.

## Implementation gate

Field units and axes must be verified using the actual message definition and a corresponding sample before exporting derived orientation.
