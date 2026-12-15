# M20 Pro Depth camera input

Adds an opt-in depth stream for an explicitly configured ROS image source. Validates 640×480 `16UC1` millimetre samples, handles row padding and endianness, and publishes `image/depth-zlib`. Reports waiting, malformed and stale frames separately.

## Remaining device validation

Confirm the installed camera actually emits a compatible metric depth stream and verify the canvas image on hardware.
