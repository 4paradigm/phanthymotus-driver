# M20 Pro LiDAR preview

This draft defines acceptance for one basic sensor card. Runtime changes, deployment, and device validation are pending.

## Current driver behavior

[main device.py](https://github.com/4paradigm/phanthymotus-driver/blob/e020ad992e84555aa9fa77913ba07fb434c0c265/deep_robotics/lynx_m20/device.py#L66-L108) forwards the native `PointCloud2` streams as `pointcloud/ros2`. Related open work includes [#786](https://github.com/4paradigm/phanthymotus-driver/pull/786), [#814](https://github.com/4paradigm/phanthymotus-driver/pull/814), [#186](https://github.com/4paradigm/phanthymotus-driver/pull/186).

## Scope

Validate the main LiDAR card against the current canvas format with an actual point cloud. Confirm whether the firmware emits a fused or single-sensor feed, preserve its frame information, and use data age to distinguish a live cloud from a stalled feed.

## Acceptance checks

- Confirm real nonempty frames render in the canvas and their frame identifier and approximate coverage agree with the source.
- Replay an empty or malformed cloud and a stalled source, and confirm the card reports each state clearly.
- Verify compatibility with the existing published topic and account for optional rear LiDAR without counting a fused feed twice.

## Implementation gate

Select the input and its encoding from actual firmware output. Keep obstacle decisions and motion control outside the sensor scope.
