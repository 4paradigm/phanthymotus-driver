# M20 Pro Satellite positioning readout

The existing GPS stream now provides `gps_readout` alongside the raw message. Set `gps_verified_fix_qualities` to the positive codes confirmed for the deployed firmware before consuming `coordinates_deg`. The default publishes no derived coordinates for unverified codes. Raw coordinates remain available for diagnosis.

## Remaining device validation

Verify fix-quality meanings and compare one known fix with the vendor display.

## Acceptance checks

- Compare a real GNSS fix with a simultaneous vendor reading and verify coordinate units.
- Use recorded no-fix and missing-sample cases to check that absent data does not yield a map point.
- Replay a valid zero coordinate together with a valid fix and confirm the value is preserved.
