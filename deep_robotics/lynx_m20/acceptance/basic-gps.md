# M20 Satellite positioning readout (`gps`)

The `gps` card preserves the original raw DDS topic on Port 0 (`/{namespace}/lynx_m20/gps`) and adds a 1 Hz monitored snapshot on Port 1 (`/{namespace}/lynx_m20/monitor/gps`).

- **Port 0 (`/{namespace}/lynx_m20/gps`)**: Publishes the raw `drdds/msg/NavSat` JSON payload on each `/GPS` DDS callback (`BEST_EFFORT + VOLATILE` QoS), sanitizing non-finite floats to `null` without changing the legacy schema.
- **Port 1 (`/{namespace}/lynx_m20/monitor/gps`)**: Publishes a 1 Hz observation frame carrying `data_status`, `source`, `publisher_count`, `sample_age_sec`, `sample_header`, `gps_readout`, and `sample`.
- **Source priority and liveness**: Prefers `/GPS` DDS samples received within 5 seconds from the currently connected writer endpoint GIDs (invalidated immediately on writer change or liveliness loss). When DDS is unavailable, disconnected, or stale, falls back to `basic_server:1002:5` `Items.GPS` reports received within 5 seconds that are newer than the last DDS sample; empty `GPS: {}` or non-zero `ErrorCode` reports do not refresh the cache, and TCP disconnects clear cached native reports.
- **Verified fix contract (`gps_verified_fix_qualities`)**: Set `gps_verified_fix_qualities` in `config.yaml` to the positive `int32` fix-quality codes verified on the deployed firmware. An empty or malformed list disables derived coordinates (`unverified_fix`) while leaving raw fields available for diagnosis. A `fixed` readout requires an admitted code, finite in-range coordinates (`latitude` in `[-90, 90]`, `longitude` in `[-180, 180]`), and a positive participating satellite count (`numsatellites > 0`).
- **Coordinate suppression**: Whenever `data_status != "received"` (`no_publisher`, `waiting_for_sample`, `stale`, or `publish_error`), `gps_readout` and `sample` are `null`. Whenever `gps_readout.state != "fixed"`, `gps_readout.coordinates_deg` is `null` and the Port 1 monitor frame also clears `sample.data.latitude` and `sample.data.longitude` to `null`.

## Acceptance checks

1. Start `gps` on the canvas, inspect `info` (`topic_out` lists raw Port 0 and `monitor/gps` Port 1) and run `query`. Confirm `data_status`, `source`, `publisher_count`, `sample_age_sec`, and satellite counts.
2. On a robot without a `/GPS` DDS publisher, confirm `monitor/gps` reports `no_publisher` (or `basic_server:1002:5` when native reports arrive) rather than remaining silent.
3. On an installation with GNSS reception, compare a simultaneous vendor fix display with `/GPS` (or `1002:5`) to confirm the deployed firmware's fix-quality code and coordinate units before adding that code to `gps_verified_fix_qualities`.
4. Verify no-fix (`fixquality=0`), unverified code, out-of-range/non-finite coordinate, zero participating satellites (`numsatellites=0` even with `visiblesatellites>0`), publisher disconnect/replacement, and >5 s stale cases all withhold `coordinates_deg`, while valid `(0.0, 0.0)` with an admitted code and positive satellites is preserved.
