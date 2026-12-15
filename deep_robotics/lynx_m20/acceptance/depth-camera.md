# M20 Pro depth camera input

This is a scope and acceptance draft. Implementation, device validation, and deployment are pending.

## Current behavior

Closed [#759](https://github.com/4paradigm/phanthymotus-driver/pull/759) documented a detected topic and type with zero observed data frames. This leaves device support and delivery of usable depth data unverified.

## Proposed scope

Confirm the configured M20 Pro has a real metric depth source. Identify its source, encoding, dimensions, stride, invalid values and units from actual supported hardware. Add a canvas-compatible depth output only when a genuine frame is available.

## Acceptance checks

- Compare a known target distance with a raw depth sample and the corresponding canvas value.
- Verify invalid pixels and padded strides are handled according to the verified encoding.
- Check that the card reports missing or stale data and stops the stream cleanly.

## Implementation gates

If no real depth producer is available, leave the card disabled and document the hardware prerequisite. Keep ordinary video and synthetic depth outside this scope.
