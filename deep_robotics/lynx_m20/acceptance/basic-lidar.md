# M20 Pro LiDAR point-cloud delivery

Validates PointCloud2 dimensions, stride, XYZ layout and payload size before forwarding through the existing ROS topic. Exposes waiting, empty, invalid and stale metadata only in the card’s `info` response, preserving the original cloud message for compatible consumers.

## Remaining device validation

Verify the actual firmware source topology and canvas renderer with a real point cloud. This change does not infer fusion or convert the legacy topic format.
