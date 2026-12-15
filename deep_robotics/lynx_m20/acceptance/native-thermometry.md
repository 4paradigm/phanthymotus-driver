# M20 Pro native infrared thermometry

This is a scope and acceptance draft. Implementation, device validation, and deployment are pending.

## Current behavior

[#765](https://github.com/4paradigm/phanthymotus-driver/pull/765) already includes rules, matrix, point, and region readers behind verification flags. The documented evidence still leaves the radiometric payload and temperature units open.

## Proposed scope

Use an authorized radiometric capture or vendor contract to verify the installed camera's thermal channel, measurement encoding, and units. Limit implementation to a discrepancy that can be reproduced against the existing read-only parser. If the available source supports verified rule readings alone, expose that limitation explicitly.

## Acceptance checks

- Compare a reading from a configured rule or a radiometric pixel with the vendor display under the same acquisition settings.
- Reject an invalid channel, malformed or frozen payload, and out-of-bounds coordinates.
- Verify the canvas displays a reading with units and a clear unavailable status when no valid measurement can be obtained.

## Implementation gates

Keep the matrix path disabled while encoding or units remain unverified. Track parser and contract overlap with #765.
