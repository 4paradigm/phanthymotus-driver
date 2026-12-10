# PrimeBot Q1 Native TTS

Independent Orin Driver exposing one `tts` actuator; it keeps the existing Q1 telemetry and posture services and starts no microphone or other Q1 plugin.

- `speak(text)`, `get_volume()`, `set_volume(volume)` (0–100); resource `mouth` with G1's `on_notify -> speak`.
- The schema exposes only `text`: Q1 `PlayTts` has no selector, so its default voice is used; a stale `voice` sent by older callers is ignored.
- `accepted` means the vendor queued the request, not that playback finished. Like G1's `NativeTtsPlugin`, there is no completion barrier; uncertain writes are not retried.

Core uses loopback HTTP on 15795 with no Core DDS participant. The robot participant takes the SDK profile with its UDP transport pinned to the direct Ethernet route to `Q1_ROBOT_IP` (default `10.1.1.100`); startup fails without it, and the fleet loopback profile would cut the robot link. Discovery and reply timeouts are 5 and 8 seconds.

Build with `./build.sh primebot/q1_native_tts`. The ARM64 base is the full Q1 image `release.261207.6b50fa2` (`sha256:aeb33fbf…`), reused for its ROS 2 Humble and SDK v1.1.8.0 `aimdk_msgs` overlay without adding APT/pip packages; it is therefore larger than an SDK-only image, which the Q1 Dockerfile does not provide. Source tests stay outside the image; audibility needs the PR Bot Version on the robot.
