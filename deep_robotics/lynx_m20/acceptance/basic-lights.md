# M20 Pro Front and rear lights

The existing device action checks that both inputs are JSON booleans before sending the existing native command. Its reply preserves the raw acknowledgement and explicitly leaves physical confirmation false. Physical lamp readback remains pending a verified source.

## Remaining device validation

Verify the physical states of both lamps. This draft has no verified readback source yet.

## Acceptance checks

- Check call validation and command routing without operating real hardware.
- When hardware work is authorized, verify front-only, rear-only and both off against a visual observation and native feedback.
- Check that a failure or acknowledgement alone cannot appear as confirmed physical state.
