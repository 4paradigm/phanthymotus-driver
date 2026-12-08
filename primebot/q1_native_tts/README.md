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
and malformed values are rejected. The image inherits the published SDK
image by immutable digest; there is no APT step or SDK recompilation.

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
revision incorporates the enum fix and explicit notification policy; it has
local MCP/parameter tests, but has not yet been built or deployed as a final
release. The one-phrase adapter and its budget are test tools, not runtime
dependencies of this driver. No playback-completion or long-term reliability
claim follows from the audible single-phrase check.
