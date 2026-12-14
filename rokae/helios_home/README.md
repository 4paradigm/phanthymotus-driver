# ROKAE Helios-2.1 Home Driver

Standalone MCP actuator card for charging-point management and VMR auto-charging.

## Actions

- `status`: current map, localization pose, selected charging point
- `list_docks` / `get_dock`: read charging points for the current map
- `register_dock`: save the current localized pose as a charging point and select it
- `set_dock` / `delete_dock`: select or remove a charging point
- `go_home`: send a VMR charge task and wait for completion
- `cancel`: cancel the active charge task
- `set_dock_type`: select VMR `ChargeDockType` 0/1/2
- `start` / `stop`: create or clean up the VMR worker and event subscription
- `relay`: switch the VMR charging relay on/off
- `undock`: stop charging and move backward 0.1–1.5 m with an angle in -180..180 degrees
- `charger` sensor: SOC, current, voltage, `charge_arrive`, on-dock and confirmed-charge state

Docks are stored per map in a SQLite database. `go_home` first free-navigates
(`nav.async_NavigateTo`) to the dock pose, then performs the final approach with
the V-block dock (`dock_method: vslot`, default): a low-speed straight reverse,
decided frame-by-frame, that stops immediately on the VMR-native `charge_arrive`
signal. Two speed tiers (default 0.15 -> 0.05 m/s), a hard distance cap, and a
confirmed zero-speed command before releasing SDK control keep the reverse safe.
No point-cloud subscription is used, so the worker's RPC thread stays responsive.
`async_charge_task` is issued after the approach; VMR owns motor enablement.

`go_home` requires `confirm_move=true` and localized pose health
(`localization_ok_statuses`, confidence and age limits). It does **not** gate on
`motor_enable`: the chassis reports 0 even in auto mode under the idle-guard, so
that field is not an auto-mode flag. Charger telemetry is used for charge
confirmation after motion, not as a navigation precondition.

## Deployment

The image mounts `/opt/phanthy-motus/vendor/vmr-runtime` at `/opt/vmr-runtime`
and uses its CPython 3.12 runtime for the worker. The map must be loaded,
localization valid, and a charging point registered before `go_home`.

The deployment also mounts a writable data directory for the dock database and
the Core CA certificate for ACP completion. It grants `NET_RAW` and host IPC
because the VMR runtime needs them; this was verified against the installed
full runtime. `charger` publishes on `/rokae_helios/state/charger`.

`go_home` only reports success after both a positive charging current and, by
default, `charge_arrive`/on-dock confirmation. Set `require_on_dock: false` only
if the installed pile does not report that signal.

Registration uses a driver-local CA-pinned helper (`registration.py`) and verifies
the Core certificate hostname. The service maps `phanthy-motus` to loopback and
uses `https://phanthy-motus:15678`, matching the supplied certificate CN. The
shared `common/vendor_runtime.py` remains unchanged.

This revision does not move the robot during build or tests; motion must be
validated on a cleared floor with a physical e-stop.
