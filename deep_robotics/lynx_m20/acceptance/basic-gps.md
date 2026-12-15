# M20 Pro Satellite positioning readout

The `gps` card reads the existing `/GPS` topic and publishes `gps_readout` alongside its vendor fields. The pinned DDS message defines coordinates in degrees. Set `gps_verified_fix_qualities` to positive codes verified for the installed firmware before using `coordinates_deg`. The default list is empty. A usable fix requires an admitted code, in-range coordinates and a positive satellite count. Query returns the same derived readout and its age. After three seconds without a frame, query reports `last_known` with a null readout.

## Acceptance checks

1. Start `gps` on the canvas, open its JSON output and run `query`. Confirm the source topic, sample age and reported satellite count.
2. Test an installation with GNSS reception. Match the vendor display and a simultaneous `/GPS` sample to establish the deployed firmware's fix code before adding that code to the configuration. Check longitude and latitude against the same sample.
3. Replay missing, unknown-code, invalid-coordinate, zero-satellite and stale cases. Confirm that each withholds coordinates. Replay valid zero coordinates with an admitted fix and a positive satellite count.
