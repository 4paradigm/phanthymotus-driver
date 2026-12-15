# M20 Pro native map waypoint recording

This is a scope and acceptance draft. Implementation, device validation, and deployment are pending.

## Current behavior

[#757](https://github.com/4paradigm/phanthymotus-driver/pull/757) consumes native `/ODOM` for map visualization. [#767](https://github.com/4paradigm/phanthymotus-driver/pull/767) handles vendor map status and listing. [Core #461](https://github.com/4paradigm/phanthymotus/pull/461) includes marking points for the Core SLAM path.

## Proposed scope

Read a fresh and verified robot pose on the already active vendor map. Capture the current position under a user-provided name, and list, read, and delete named points for that map. Persist them across driver restarts. Reuse the S10 `tag_place` storage model if it fits the M20 map identity contract.

## Acceptance checks

- Record a point and confirm position, heading, and map identity match the vendor display.
- Restart the driver and read the same point back. Switch maps and confirm points remain isolated.
- Reject save requests with unavailable or stale pose or ambiguous map identity. Keep map creation and robot movement outside this card.

## Implementation gates

Verify the stable map identifier or revision and the coordinates used by native navigation. If that binding cannot be verified, leave this proposal in draft.
