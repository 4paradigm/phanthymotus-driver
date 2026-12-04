# IMU input for RGB-D assistance

Connect the optional `sensor/imu` output (`std_msgs/msg/String`, `motus.imu/1`)
to Perception RGB-D odometry and enable the intended assistance mode. The
existing IMU display output keeps its own topic and format. RGB-D does not
require motion hardware.

Consumers apply numeric-format admission: source names, capture/read/receipt
labels, calibration descriptions, clock/frame names and verification flags
describe the data rather than gating admission. Providers own actual time
alignment, units, axes and installation geometry.

## Numeric packet and physical conventions

| Fields | Meaning |
| --- | --- |
| `schema` | `motus.imu/1` wire layout |
| `stamp_ns`, `accel_stamp_ns` | Integer nanosecond times used in numeric association |
| `angular_velocity`, `linear_acceleration` | Finite raw xyz arrays; rad/s and m/s² conventions |
| `camera_from_gyro`, `camera_from_accel` | Finite numeric 3×3 rotations expressing the raw axes in camera optical axes |
| `camera_from_gyro_translation`, `camera_from_accel_translation` | Finite xyz metres required by full fusion; each sensor origin expressed in camera coordinates |
| `source_id`, `epoch`, frame/clock IDs | Source and coordinate diagnostics |
| `stamp_source`, `rotation_source`, `translation_source`, `calibration_id`, `clock_mapping` | Provenance, including whether times represent capture or reading |

Use column vectors: `p_camera = camera_from_sensor @ p_sensor + translation`.
Provide proper physical rotations and actual sensor origins. Raw vectors are
not pre-rotated; the consumer applies the stated rotations once. Missing
translation vectors permit attitude assistance but do not supply the numeric
packet needed by full fusion. Do not fabricate zero lever arms.

## Tianyi camera IMU

Tianyi uses the existing Orbbec gyro/acceleration topics
(`/ob_camera_head/{gyro,accel}/sample`). Its named `camera_imu` port is
`/<ns>/camera/rgbd/imu`; source-time TF supplies sensor rotations and, when
available, translations relative to the camera optical frame. Missing
translation preserves attitude packets while reporting full fusion unavailable.
The camera service's global-clock patch and producer-side timing checks are
documented with the Tianyi driver.

Format acceptance and TF availability do not establish physical motion accuracy;
walking/turning performance and map accuracy require hardware validation.
