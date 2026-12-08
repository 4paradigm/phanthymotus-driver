# PrimeBot Q1 Native TTS

An independent, single-tool native speech service for an external Orin host.
It exposes the existing Q1 native `tts` actuator with `speak`, `get_volume`
and `set_volume`. It leaves the Q1 battery, joints, model and preset-posture
services untouched. It does not import or start those plugins, a microphone,
or a ROS context in the HTTP parent. Only an explicit tool action launches
the isolated manufacturer's SDK worker.

The SDK worker, transport and network modules reuse the earlier field-tested
candidate. The card additionally accepts the canvas enum value `"0"` and
normalizes it to integer 0 before calling the SDK. Other voice IDs, booleans
and malformed values are rejected.

The MCP endpoint is `http://127.0.0.1:15795/mcp`, with a separate Driver ID,
service name and container `embodied-primebot-q1-native-tts`. Confirm this
port and registration name are unused on the target host before deployment.
Do not replace `embodied-primebot-q1` or reuse its Compose project/service.
The parent binds only loopback and uses the shared registration helper;
normal Core registration/authentication policy still applies. No Core Token
is embedded or copied into the container.

The default manufacturer Ethernet address is `10.1.1.100`, not the Orin
management address. The worker selects a direct active wired route and
uses the vendor profile, while Core's loopback profile stays unchanged.
The DDS bind mount follows the repository's service-fragment convention;
the HTTP parent creates no DDS participant. Host networking is required
for the physical link and Core's loopback access. Host IPC, privileged mode,
devices and model mounts are not required by this TTS-only service.

A successful `speak` means manufacturer acceptance, not playback completion.
Only voice 0 is supported. There is no verified completion event. Discovery,
response and whole-worker limits remain 5, 8 and 20 seconds respectively.
Uncertain speech/volume requests are not retried. Stopping the client cannot
guarantee cancellation of speech the manufacturer has already accepted.
The `mouth` resource is preserved. `enable_notifications: true` in
`config.yaml` is the default, advertising G1's exact
`x-hooks: {on_notify: {action: speak}}` contract. Registration can therefore
produce speech from Core's global notifications even without a canvas
connection. Set the YAML boolean to `false` before building an explicitly
manual-only deployment: all three manual actions remain available, but the
speaker does not subscribe to the global notification hook.
It is not a volume/microphone setting and does not change other services.
The resource tag does not provide cross-process arbitration with a separate
preset-posture service. Historical intermittent timeouts remain unexplained.

## Build and SDK provenance

Build from the repository root with `./build.sh primebot/q1_native_tts` so
`build_context_extras` stages the checkout's `common/`. The Dockerfile copies
it into `/work/common/` for the registration and logging helpers.

The ARM64 base is the full `drivers/primebot/q1` image from PR #706,
`release.261207.6b50fa2`, pinned to
`sha256:aeb33fbf00dbe343f9b662c3dbd47b977f602a958532b0710ea26f2778dc623e`.
The [Q1 build](../q1/Dockerfile) uses the
[Q1 SDK v1.1.8.0 archive](https://agi-phanthy-dev-1252788780.cos.ap-beijing.myqcloud.com/public/agibot/q1-sdk-v1.1.8.0.zip)
to build `aimdk_msgs`. TTS reuses the prebuilt `/q1_ws/install` overlay and
its ROS 2 Humble runtime for `PlayTts`, `GetVolume` and `SetVolume`. Reusing
that tested combination avoids recompiling the SDK or assembling and validating
a new ROS/SDK base in this PR. The TTS image adds no APT or pip install steps.

This inherits all full-Q1 layers, including non-TTS driver code and dependencies,
so its image footprint exceeds that of a minimal ROS/SDK-only base even though
the independent entry point does not run the other Q1 plugins. The TTS image
also adds its own sources and a `common/` layer. Cached identical layers can
reduce incremental pulls; no size saving is assumed. A separately published,
validated SDK-only base could remove the unused payload in a follow-up.

The image build and `main.py --offline-check` verify source hashes,
initialize/tools-list and lifecycle against a transport that forbids all
physical requests. They do not register with Core or test audible speech.
Real service installation, Core registration and any new audible acceptance
test require their own explicit deployment/test window. When notifications are disabled, loading the card itself does not request
speech or change volume.

## Validation status (2026-12-08)

The earlier independent image `local/q1-native-tts-independent:261208-v1`
was built on ARM64. A separately mounted, one-phrase manual test adapter
verified Core/canvas routing and audible manufacturer speech. Previous Q1
integration tests also verified a new sentence and volume 33→34→33 restoration.
Those results apply to their recorded images and adapters. This source
revision incorporates the enum fix and explicit notification policy and has
local MCP/parameter tests. The historical results do not establish field
acceptance for this revision. The one-phrase adapter and its budget are test
tools, not runtime dependencies of this driver. No playback-completion or
long-term reliability claim follows from the audible single-phrase check.
