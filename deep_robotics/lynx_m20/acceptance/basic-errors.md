# M20 Pro Native fault list readout

This draft defines acceptance for one basic card. Implementation, deployment, and device validation are pending.

## Current driver behavior

[main device.py](https://github.com/4paradigm/phanthymotus-driver/blob/e020ad992e84555aa9fa77913ba07fb434c0c265/deep_robotics/lynx_m20/device.py#L330-L367) exposes the native fault query and returns the vendor response directly. Related implementations are in [#797](https://github.com/4paradigm/phanthymotus-driver/pull/797), [#744](https://github.com/4paradigm/phanthymotus-driver/pull/744).

## Scope

Return the read-only fault list from a verified native response with raw fault codes and sample age. Preserve an empty list for a successful empty reply and provide separate statuses for malformed responses, transport failures, and stale data. Keep the existing `errors` entry point.

## Acceptance checks

- Compare a real successful empty response with the corresponding canvas output.
- Replay a known nonempty recording and verify the raw codes and active fault count.
- Check timeout and invalid-response cases without creating a fault on the robot.
