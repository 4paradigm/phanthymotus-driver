# M20 Pro native navigation task feedback

This is a scope and acceptance draft. Implementation, device validation, and deployment are pending.

## Current behavior

The existing `M20ProNavigationPlugin.dispatch` passes raw goal, cancel, status, and localization requests and hardcodes `MapID` to `0`. [#752](https://github.com/4paradigm/phanthymotus-driver/pull/752) describes the navigation acceptance scope.

## Proposed scope

Use the verified active vendor map identifier in the native navigation contract. Verify that task identity and terminal results can be matched to a request. Expose accepted, in-progress, arrived, cancelled, failed, or unknown outcomes only where the vendor feedback supports them. Validate action routing and maintain the existing control arbitration contract.

## Acceptance checks

- Replay accepted, failed, cancelled, timed-out and unrecognized feedback. An acknowledgement must never be reported as arrival.
- Reject invalid actions and requests with an unavailable or mismatched map before sending a command.
- On authorized hardware, verify task arrival and cancellation separately in a controlled setting.

## Implementation gates

Keep the existing control safeguards. Coordinate with #752 and the M20 chassis arbitration work before enabling a runtime change.
