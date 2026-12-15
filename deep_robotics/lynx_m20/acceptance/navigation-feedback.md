# M20 Pro Native navigation command and feedback

Explicitly rejects unsupported actions instead of falling through to a goal. Validates finite coordinates, movement options and a non-negative map identifier before dispatch, and annotates the goal response as a command acknowledgement rather than arrival. The existing map ID zero remains the default.

## Remaining device validation

Confirm native task identity, active-map identity and terminal status codes on an authorized installation. This change does not claim verified completion or cancellation.
