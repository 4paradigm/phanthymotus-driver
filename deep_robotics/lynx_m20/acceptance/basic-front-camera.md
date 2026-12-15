# M20 Pro front-camera preview

This draft defines acceptance for one basic sensor card. Runtime changes, deployment, and device validation are pending.

## Current driver behavior

[main device.py](https://github.com/4paradigm/phanthymotus-driver/blob/e020ad992e84555aa9fa77913ba07fb434c0c265/deep_robotics/lynx_m20/device.py#L330-L365) advertises the `camera_front` RTSP stream. The driver has no front-camera decoder at this entry point. Related open work includes [#785](https://github.com/4paradigm/phanthymotus-driver/pull/785), [#732](https://github.com/4paradigm/phanthymotus-driver/pull/732).

## Scope

Verify the existing front-camera route and deliver browser-consumable frames through the established canvas image contract. Preserve the card identity and keep front-camera start and stop scoped to that stream. Avoid exposing connection credentials when reporting errors.

## Acceptance checks

- Verify the preview shows the physical front camera with successive decoded frames.
- Check that an unavailable stream produces a clear status and that start, stop, and restart update the canvas as expected.
- Confirm stopping front-camera preview leaves the separate rear camera unaffected.

## Implementation gate

Compare the existing overlapping implementations before adding any runtime change. Verify codec, driver image support and canvas connectivity.
