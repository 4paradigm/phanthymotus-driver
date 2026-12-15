# M20 Pro IMU readout

Preserves the IMU stream and adds a structured readout for orientation, angular velocity and acceleration. Marks unavailable channels from ROS covariance metadata and rejects nonfinite values or invalid quaternions.

## Remaining device validation

Compare axes, frame, gravity direction and units with actual M20 Pro samples.
