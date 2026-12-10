# PrimeBot Q1 Native TTS

Standalone `tts` actuator: `speak(text)`, `get_volume()`, `set_volume(volume)` (integer 0–100), `mouth` and `on_notify → speak`. Q1 uses its default voice and ignores any extra `voice` argument. Like G1's `NativeTtsPlugin`, this card has no playback-completion barrier: AIMDK `PlayTts` confirms queue admission and has no playback-end notification. Uncertain requests are not retried.

Core uses loopback HTTP (15795). Robot DDS binds to the direct Ethernet route to `Q1_ROBOT_IP` (default `10.1.1.100`); startup fails without it. The fleet loopback DDS profile would cut that link. Discovery and reply timeouts are 5 and 8 seconds.

Build with `./build.sh primebot/q1_native_tts`. The Dockerfile pins the full ARM64 Q1 image (`release.261207.6b50fa2`) to reuse its ROS Humble and AIMDK SDK v1.1.8.0 overlay. This carries more layers than an SDK-only image; the driver adds no APT/pip dependencies. The build checks type support and `common/` supplies the shared runtime. Source tests stay outside the image.
