# Sony DualSense (PS5) Controller Driver

Universal Motus input driver (`sony/dualsense`) for **Sony DualSense** (`054c:0ce6`) and **DualSense Edge** (`054c:0df2`) controllers over **USB-C** or **Bluetooth**.

Publishes the unified `motus.teleop.command/1` (`kind: "gamepad"`, `format: "data/teleop-gamepad"`) wire contract on `/teleop/gamepad` at **50 Hz** (`BEST_EFFORT + KEEP_LAST(1) + VOLATILE`) via card `teleop_device` for Franka FR3 (`teleop_control`) and future robots.

Zero external C/pip input dependencies — reads native Linux `struct input_event` directly in pure Python (`evdev_reader.py`) and serves MCP over stdlib `http.server` via `common/vendor_runtime.py`.

---

## Hardware Setup (Jetson Orin / Linux)

### Option A: USB-C (Recommended for lowest latency)
1. Connect the PS5 DualSense controller to the Orin USB port with a USB-C data cable.
2. Verify Linux `hid-playstation` created the evdev node:
   ```bash
   grep -H . /sys/class/input/event*/device/name | grep -i -E "dualsense|wireless controller"
   ls -l /dev/input/event*
   ```
   The driver automatically ignores the `Touchpad` and `Motion Sensors` sub-devices and binds to the lowest-numbered matching gamepad `eventN` node. If multiple DualSense controllers are attached, set `device_path` in `config.yaml` to bind a specific `/dev/input/eventN`.

### Option B: Bluetooth Pairing on Orin
1. Put DualSense into pairing mode: hold **Create (Share) + PS** together for ~3 seconds until the lightbar double-blinks blue.
2. Pair and trust via `bluetoothctl`:
   ```bash
   bluetoothctl
   power on
   agent on
   default-agent
   scan on
   # Wait for "DualSense Wireless Controller" (MAC XX:XX:XX:XX:XX:XX)
   pair XX:XX:XX:XX:XX:XX
   trust XX:XX:XX:XX:XX:XX
   connect XX:XX:XX:XX:XX:XX
   scan off
   quit
   ```
3. Subsequent power-ons: press the **PS** button to auto-reconnect. The driver supports hotplug reconnect automatically.

### Container Device Access
`deploy/service.yml` mounts `/dev/input:/dev/input:ro` with minimal cgroup permission `device_cgroup_rules: ["c 13:* r"]` (read-only Linux input character devices, no `--privileged` required).

---

## Wire Contract (`motus.teleop.command/1`, `kind: "gamepad"`)

- **Card Name**: `teleop_device` (`type: sensor`, aligned with `pico/4ultra`)
- **ROS2 Topic**: `/teleop/gamepad` (`std_msgs/msg/String`, UTF-8 JSON)
- **Format**: `data/teleop-gamepad` (`schema: "motus.teleop.command/1"`, `kind: "gamepad"`)
- **QoS**: `BEST_EFFORT`, `KEEP_LAST(1)`, `VOLATILE`
- **Rate**: 50 Hz (configurable via `config.yaml` `publish_hz`)

Defined in `common/teleop_contract.py` (`build_gamepad_input` / `validate_gamepad_input`), sharing the same `motus.teleop.command/1` schema, host `clock_id`, monotonic `sequence`/`connection_epoch`, and `controls.{axes,buttons}` structure as VR `teleop_device`.

```json
{
  "schema": "motus.teleop.command/1",
  "kind": "gamepad",
  "instance_id": "teleop_device",
  "device_id": "sony_dualsense",
  "clock_id": "<host-boot-id>",
  "sequence": 123,
  "connection_epoch": 1,
  "space_epoch": 0,
  "received_monotonic_ns": 123456789000,
  "last_event_monotonic_ns": 123456780000,
  "connected": true,
  "active": true,
  "deadman_left": true,
  "deadman_right": false,
  "boost": false,
  "controls": {
    "axes": {
      "lx": {"available": true, "value": [0.0]},
      "ly": {"available": true, "value": [0.0]},
      "rx": {"available": true, "value": [0.0]},
      "ry": {"available": true, "value": [0.0]},
      "l2": {"available": true, "value": [0.0]},
      "r2": {"available": true, "value": [0.0]},
      "dpad_x": {"available": true, "value": [0.0]},
      "dpad_y": {"available": true, "value": [0.0]}
    },
    "buttons": {
      "cross": {"available": true, "pressed": false},
      "circle": {"available": true, "pressed": false},
      "triangle": {"available": true, "pressed": false},
      "square": {"available": true, "pressed": false},
      "l1": {"available": true, "pressed": true},
      "r1": {"available": true, "pressed": false},
      "l3": {"available": true, "pressed": false},
      "r3": {"available": true, "pressed": false},
      "options": {"available": true, "pressed": false},
      "create": {"available": true, "pressed": false},
      "ps": {"available": true, "pressed": false}
    }
  }
}
```

### Axis & Button Mapping

| Field | DualSense Input | Range / Convention |
|---|---|---|
| `axes.lx` | Left Stick X (`ABS_X`) | `[-1.0, 1.0]`, right `+1` (deadzone + cubic shaping) |
| `axes.ly` | Left Stick Y (`ABS_Y`) | `[-1.0, 1.0]`, forward/up `+1` (inverted from Linux Y-down) |
| `axes.rx` | Right Stick X (`ABS_RX`) | `[-1.0, 1.0]`, right `+1` |
| `axes.ry` | Right Stick Y (`ABS_RY`) | `[-1.0, 1.0]`, up `+1` (inverted from Linux Y-down) |
| `axes.l2` / `axes.r2` | L2 / R2 Triggers (`ABS_Z` / `ABS_RZ`) | `[0.0, 1.0]` |
| `axes.dpad_x` | D-Pad Left / Right (`ABS_HAT0X`) | `{-1, 0, 1}`, right `+1` |
| `axes.dpad_y` | D-Pad Up / Down (`ABS_HAT0Y`) | `{-1, 0, 1}`, up `+1` (inverted from Linux Y-down) |
| `deadman_left` / `deadman_right` | `L1` / `R1` | Hold to enable motion (`active: true`) |
| `boost` | `L3` or `R3` | Speed boost flag |
| `buttons` | `cross`, `circle`, `triangle`, `square`, `l1`, `r1`, `l3`, `r3`, `options`, `create`, `ps` | Boolean |

### Safety Invariants
- **Level-based evdev watchdog**: Linux `evdev` emits zero `EV_ABS` events while a stick is held steady. The driver retains the last kernel-reported state while the evdev fd is open and the reader loop's 50 ms `select()` heartbeat stays within `reader_watchdog_ms` (default `500 ms`), avoiding stop/resume stuttering during sustained motion while failing safe if the reader thread stalls.
- **Disconnect & deadman gating**: Whenever `connected == false`, reader heartbeat exceeds `reader_watchdog_ms`, or neither `L1` nor `R1` is held, the driver emits `active: false` and zeroes all axes (`lx=ly=rx=ry=l2=r2=0.0`, `dpad_x=dpad_y=0`).
- **`SYN_DROPPED` recovery**: On `EV_SYN` / `SYN_DROPPED`, the driver immediately zeroes axes/buttons/deadman, discards partial events until `SYN_REPORT`, and resyncs exact kernel state via `EVIOCGABS` + `EVIOCGKEY`.
- **PS emergency-stop latch**: Pressing `PS` immediately latches `active: false` and zeroes all axes. The latch clears only once `PS`, `L1`, and `R1` are all released, preventing unexpected resumption while a deadman is still held.
- **Stop frame**: On `stop`, the driver emits a final fail-safe zeroed frame before closing the publisher.

---

## Canvas Wiring (FR3 Teleop)

1. Add the **Sony DualSense PS5 Controller (`gamepad`)** sensor card and the **Franka FR3 (`gamepad_teleop`)** actuator card to the Motus canvas.
2. Connect `gamepad` (`data/gamepad-cmd`, `/sony_dualsense/gamepad`) → `gamepad_teleop` (`topic_in: data/gamepad-cmd`).
3. Start the canvas project, then hold **L1** (left/single arm) or **R1** (right arm) to teleoperate; release to stop immediately. Press **PS** for immediate safe stop.

---

## Configuration (`config.yaml`)

| Key | Default | Description |
|---|---|---|
| `mcp_port` | `15752` | Localhost MCP HTTP port (`/mcp`, `/health`) |
| `device_path` | `""` | Optional explicit `/dev/input/eventN`; empty auto-discovers lowest `eventN` |
| `publish_hz` | `50` | ROS2 publish frequency (Hz) |
| `deadzone` | `0.08` | Stick/trigger deadzone before cubic shaping |
| `reader_watchdog_ms` | `500` | Max reader-thread `select()` heartbeat age (ms) before fail-safe zeroing |

## Offline Tests

```bash
pytest sony/dualsense/tests/ -q
```
