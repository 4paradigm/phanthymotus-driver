# M20 Pro Rear camera preview

This draft defines acceptance for one basic card. Implementation, deployment, and device validation are pending.

## Current driver behavior

[main device.py](https://github.com/4paradigm/phanthymotus-driver/blob/e020ad992e84555aa9fa77913ba07fb434c0c265/deep_robotics/lynx_m20/device.py#L330-L365) advertises `camera_rear` as a stream URL. Related camera work is in [#785](https://github.com/4paradigm/phanthymotus-driver/pull/785), [#732](https://github.com/4paradigm/phanthymotus-driver/pull/732). The cooperating front-camera scope is [#866](https://github.com/4paradigm/phanthymotus-driver/pull/866).

## Scope

Render frames from the independently verified physical rear camera in the existing canvas preview. Reuse the front-camera decoder and output format where compatible. Keep the rear stream lifecycle and error state independent so either camera can stay running while the other stops.

## Acceptance checks

- Verify output changes from the intended physical rear view and reaches the canvas.
- Start both cameras, stop and restart the rear card, and confirm the front video stays active.
- Check that an unavailable rear stream appears unavailable, without displaying a front-camera frame as a fallback.
