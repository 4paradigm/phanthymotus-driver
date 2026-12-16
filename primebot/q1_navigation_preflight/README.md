# Q1 Navigation Preflight

`navi_preflight` checks the inputs required by monocular visual navigation. Connect the three outputs from the same Q1, then use `info` to inspect each stream's status, time since its latest sample arrived, valid depth-pixel ratio, and whether the RGB and depth ROS headers match.

| Upstream card | Port |
| --- | --- |
| `camera_rgb` | `image/jpeg`; also connect it to `visual_depth` |
| `visual_depth` | `image/depth-zlib` on `<RGB topic>/visual_depth` |
| `loco_state` | `state/odom` |

`streams.*.state` has four values: `waiting` means no data has arrived, `ok` means recent data passed payload checks, `invalid` means the format or content is invalid, and `stale` means the data has expired. `arrival_age_ms` is measured with the receiver's monotonic clock. `rgb_depth_header_match` indicates whether the RGB and depth images have the same source timestamp in their ROS headers. A different `frame_id` is reported separately in `rgb_depth_frame_id_match` and does not by itself cause a failure. `rgb_depth_stamp_delta_ms` reports the timestamp delta between the depth image and the most recent RGB frame. If no valid timestamp is available, `rgb_depth_frame_unverified` is reported. `input_checks_passed` means only that the three inputs are healthy and the RGB/depth frames match; `navigation_ready` also requires trusted camera intrinsics. If intrinsics are missing, `camera_intrinsics_missing` remains in `blockers`.

## Monitoring panel

Start a canvas that includes `navi_preflight`, open its panel in DATA STREAMS, and select “Latest.” The card publishes one `data/json` status message per second on `/primebot_q1/navi_preflight`. The panel shows `input_checks_passed`, `navigation_ready`, `input_blockers` and `blockers`, RGB/depth frame diagnostics, the status and sample age of each stream, and the valid-depth-pixel ratio. After the card stops, its status changes to `idle` and all three streams return to `waiting`.

If the canvas contains the older `q1_navigation_preflight` node, replace it with `navi_preflight` after upgrading the image and reconnect all three inputs.

## Canvas preview

Use the deployed ActuCore `navi` preview instance. Connect `camera_rgb` to `visual_depth`, `vop`, and `navi`. Connect the `visual_depth` map, `vop` detections, and `loco_state` odometry to the corresponding `navi` inputs. After starting the card, use `list_visible_objects` to select an object and pass its `key` to `navigate_to`.

`/primebot_q1/navigation_preview/plan` publishes planned velocity as `data/json`; `/primebot_q1/navigation_preview/view` publishes the debug image. The preview configuration rejects a base-control interface. The preview and preflight cards can run in parallel on a separate test canvas.

## Integrating real-robot local navigation

Connect `camera_rgb` to `vop` and `visual_depth`. Connect the `vop` detections, `visual_depth` map, and `loco_state` odometry to ActuCore `navi`, which produces `control/velocity` in live mode. The AgileX S10-Pro `loco_servo` is a reference for a continuous-velocity interface, timeout stopping, and base arbitration. Complete the following checks before testing on the robot:

- Calibrate intrinsics using the Q1 RGB stream, and verify the camera-to-base extrinsics and the transform when the head moves.
- Measure metric depth error and invalid regions. Measure image-to-depth latency on site, then determine a safe in-view operating envelope based on Q1 braking tests.
- Implement a Q1 receiver for `motus.control/1`, integrated with the existing locomotion card's base arbitration and a verifiable timeout stop.

Navigation to goals in a persistent map also requires mapping, continuous localization, and global planning. Q1 odometry currently provides short-range motion feedback.

## Image and perception dependencies

The Driver reuses this repository's `ros-base` and subscribes to the three streams through ROS 2 Humble. The preflight process uses domain `42` and Motus's local DDS profile. The ARM64 `ros-base` verified on Orin (digest `sha256:82d45949e7c3fd85e6baf4a2b24b384a3ec020a5e237c5f801bc2f2269ca649f`) already provides `ros-humble-sensor-msgs` and `ros-humble-rmw-fastrtps-cpp`, so the default build does not add an installation layer for these packages. If `ROS_BASE_IMAGE` points to a base image without them, the Dockerfile installs only the missing packages.

`visual_depth` must preserve the RGB frame's ROS header so preflight can verify the source image. With a perception version that omits the frame header, depth data can still be received, but `blockers` will report `rgb_depth_frame_unverified`.

## Validation

```sh
python -m unittest discover -s primebot/q1_navigation_preflight/tests -v
python scripts/check_service_yml.py primebot/q1_navigation_preflight
```
