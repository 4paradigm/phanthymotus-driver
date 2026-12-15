# M20 Pro Native infrared thermometry

Adds an opt-in, read-only query for configured infrared rules. Filters malformed values, marks frozen measurements unavailable, and requires HTTPS and confirmed Celsius units. Optional Digest credentials come from environment variables.

## Remaining device validation

Verify the installed camera’s HTTPS endpoint, channel, units and readings. Pixel and radiometric matrix measurements are outside this patch.
