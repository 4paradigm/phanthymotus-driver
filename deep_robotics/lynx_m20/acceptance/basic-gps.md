# M20 Pro Satellite positioning readout

The `gps` card reads the existing `/GPS` topic and publishes `gps_readout` alongside its vendor fields. The pinned DDS message defines coordinates in degrees. Set `gps_verified_fix_qualities` to positive codes verified for the installed firmware before using `coordinates_deg`. The default list is empty. A usable fix requires an admitted code, in-range coordinates and a positive satellite count. Query returns the same derived readout and its age. After three seconds without a frame, query reports `last_known` with a null readout.

## Acceptance checks

1. Start `gps` on the canvas, open its JSON output and run `query`. Confirm the source topic, sample age and reported satellite count.
2. Test an installation with GNSS reception. Match the vendor display and a simultaneous `/GPS` sample to establish the deployed firmware's fix code before adding that code to the configuration. Check longitude and latitude against the same sample.
3. Replay missing, unknown-code, invalid-coordinate, zero-satellite and stale cases. Confirm that each withholds coordinates. Replay valid zero coordinates with an admitted fix and a positive satellite count.

## Checking a fix

Run `{"action":"info"}` on `gps` to check the stream. Run `{"action":"query"}` and use `gps_readout.coordinates_deg` only when `data_status.state` is `fresh` and `gps_readout.state` is `fixed`. The vendor `data` in the stream and aggregate state can contain placeholder or old coordinates. A publication failure or expired frame suppresses the derived readout in both query and aggregate state.

`satellite_count` counts satellites used for the solution. `visible_satellite_count` is diagnostic and may be null. Visibility alone cannot establish a fix. The configuration accepts a YAML list of positive int32 codes. Any invalid element disables the entire list. Codes apply only to the configured DDS NavSat source.
