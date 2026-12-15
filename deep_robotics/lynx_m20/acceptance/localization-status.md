# M20 Pro native localization status

This is a scope and acceptance draft. Implementation, device validation, and deployment are pending.

## Current behavior

[#773](https://github.com/4paradigm/phanthymotus-driver/pull/773) exposes raw matching error and status codes. The pinned DDS message package lacks `LocationStatus`, and the card has no verified interpretation for localization reliability.

## Proposed scope

Validate whether native passive report 7, surfaced in [#785](https://github.com/4paradigm/phanthymotus-driver/pull/785), provides a usable `LocationStatus` on M20 Pro. Check the meanings of its status and confidence fields against the vendor contract and device evidence before mapping them. Preserve raw values and sample age for diagnosis. Return an unknown or unavailable result for unverified, missing, or stale feedback.

## Acceptance checks

- Compare known localized and unlocalized samples with the corresponding vendor status.
- Replay a fresh sample followed by a gap and confirm the card distinguishes valid zero values, stale feedback, and an unknown status code.
- Verify a real value reaches the canvas after deployment. Keep this card read-only.

## Implementation gates

If the report is absent or its fields cannot be interpreted, leave localization validity unknown and retain the evidence gap. Coordinate interface changes with #773.
