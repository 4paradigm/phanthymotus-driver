# PrimeBot Q1 Native TTS

An independent Orin Driver exposing one `tts` actuator. It preserves the existing Q1 telemetry and preset-posture service and does not start a microphone or other Q1 plugins.

## Interface

- `speak(text)`: call the Q1 manufacturer's native `PlayTts` service. The Q1 request has no voice selector, so the manufacturer's default voice is used.
- `get_volume()`: read speaker volume.
- `set_volume(volume)`: set integer volume from 0 to 100.
- Resource: `mouth`; the G1-compatible `on_notify -> speak` hook is enabled.

Core connects over loopback HTTP on port 15795; there is no Core DDS participant. The Q1 participant uses the SDK profile with its UDP transport pinned to the direct Ethernet route to `Q1_ROBOT_IP` (default `10.1.1.100`). Startup fails without that route; the fleet loopback DDS profile would cut the robot link, so this driver uses its own profile. Discovery and reply timeouts are 5 and 8 seconds. Uncertain writes are not retried. `accepted` means vendor acceptance, not playback completion.

## Build and image

Build from the repository root with `./build.sh primebot/q1_native_tts`; the driver declares `build_context_extras: [../../common]` and copies the checkout's common runtime helpers.

The ARM64 base is the full Q1 Driver image `release.261207.6b50fa2`, pinned to `sha256:aeb33fbf00dbe343f9b662c3dbd47b977f602a958532b0710ea26f2778dc623e`. The Q1 Dockerfile builds `aimdk_msgs` from the manufacturer's SDK v1.1.8.0 archive; this driver reuses its ROS 2 Humble and SDK overlay without recompiling or adding APT/pip packages.

Because the base is the complete Q1 image, it carries non-TTS Q1 layers and is larger than a minimal ROS/SDK-only image. This PR adds driver code and the shared `common/` layer; no image-size saving is claimed. A separately published and validated SDK-only base could reduce the footprint later.

The image build checks the vendor SDK service types. Hardware and audible behavior require testing the PR Bot Version on the target robot.
