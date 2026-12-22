# Installed-firmware gRPC schemas

`firmware-0.10.json` contains base64 FileDescriptorProto records read from the
installed hardware-navigation and SLAM executables on the user's Cruzr Y1 (firmware
`0.10.0+build.78`). These are protobuf interface metadata, not executable code,
SDK binaries, credentials or recorded robot data. Only the descriptor files needed by these adapters are retained; unused
services/messages and their dependencies have been removed without changing
field numbers, wire types or retained enum/oneof definitions.

Firmware RPC calls use the exact oneof/optional/enum field definitions. The
Python SDK package is not required. Remote reflection was checked and is not
implemented by these servers. Services in `behavior.grpc` and `hardware.grpc`
are resolved at runtime through the registry's explicit empty-key list query;
dynamic gRPC endpoints must remain on the robot's three known LAN addresses.
Commands are never retried after timeout. Only adapters' named methods are
exposed, not an arbitrary gRPC endpoint supplied by callers.

The native Motion workflow is distinct from the previous SDK arm position API.
The arm_gesture card maps a fixed dropdown of installed avatar gestures to
internal action IDs through the registered Motion skill, preserving factory
planner/controllers. Users do not supply raw IDs or arbitrary action JSON. It does not claim
that arbitrary seven-angle targets can be sent through that interface.

Chest-panel Servo (MoveTo/Stop/GetStatus) and BinarySensor (GetTriggered)
descriptors come from the installed motion-board hardware executable. The
factory settings APK calls MoveTo(0.01) to open and MoveTo(-0.01) to close.
These are factory command values, not independently measured angles. The
driver does not expose the other generic servo methods.

The Expresser (Express/GetStatus/SubscribeStatus) descriptor also comes from
the installed motion-board hardware executable, where it is embedded as
`rosanext/expression/grpc/expression.proto`. It drives the head expression
screen; the device ID `expresser_face` was confirmed on the robot. The vendor
service accepts any expression name and forwards it to the screen, so the face
card checks names against its own allow-list before calling Express.

The tablet's Android battery service is not the robot power source. The robot
PowerManager battery level and charging fields have been read successfully;
voltage/current/temperature are preserved as raw vendor fields until their
units are independently verified.

Navigation protocol metadata comes from the installed SLAM executable. The
read-only GetStatus/FindAllMaps/GetActiveMapUuid calls were verified on ports
3005 (Mapper, Localizer, MapRepository) and 3004 (Navigator), matching the board
configuration. Mutating mapping/map-selection calls have offline coverage but
have not been exercised against the user's live maps. A populated typed
`mapping_error`, `localization_error`, `navigation_error` or
`map_manipulation_error` is a failure even when the RPC transport succeeded.
