# M20 Pro Native fault list readout

The existing errors query preserves the vendor reply and adds `fault_readout`. Only a successful list response reports a count. An empty list is distinct from a malformed reply, device error, timeout or disabled transport.

## Remaining device validation

Compare a recorded native fault reply with the canvas readout.

## Acceptance checks

- Compare a real successful empty response with the corresponding canvas output.
- Replay a known nonempty recording and verify the raw codes and active fault count.
- Check timeout and invalid-response cases without creating a fault on the robot.
