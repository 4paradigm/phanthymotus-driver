# motion_info hardware acceptance

Status: planned; implementation and hardware acceptance pending.

- Reproduce the reported display/refresh issue against actual `/MOTION_INFO` samples. Preserve source timestamps separately from reception time; determine whether the source, driver or renderer is responsible.
- Verify the payload, update rate, units and freshness at the driver and Canvas boundaries. Add regression coverage for missing or stale samples.
- Keep existing motion commands unchanged. Do not treat an unknown or stale state as a safety clearance.

This document scopes a draft contribution; it does not claim a fix or successful acceptance.
