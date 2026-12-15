# M20 Pro Rear-camera JPEG preview

Set `rear_camera_jpeg: true` to opt into the `camera_rear` JPEG publisher. Start and stop it from the canvas. This setting keeps the front entry unchanged and defaults to false to preserve existing RTSP consumers. Fixture tests exercise the byte stream and publisher; an ARM64 image and camera round trip still need verification.

## Remaining device validation

Build the ARM64 image and verify a real rear stream, canvas preview, and independent start and stop.

## Acceptance checks

- Verify output changes from the intended physical rear view and reaches the canvas.
- Start both cameras, stop and restart the rear card, and confirm the front video stays active.
- Check that an unavailable rear stream appears unavailable, without displaying a front-camera frame as a fallback.
