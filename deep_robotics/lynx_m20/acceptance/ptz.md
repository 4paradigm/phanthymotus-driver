# M20 Pro Hikvision PTZ Control (`ptz`)

Opt-in, safety-gated actuator card for the Lynx M20 Pro Hikvision/HIKMICRO ISAPI gimbal (`hikvision_client.py`, `ptz.py`). Standard M20 deployments never register `ptz`, and `config.yaml` defaults `ptz.enabled: false` with all safety gates disabled.

## ISAPI endpoints and bounds

- **Relative pulses (`move`, `zoom`)**: `PUT /ISAPI/PTZCtrl/channels/{channel_id}/momentary` with `<PTZData>` (`pan`, `tilt`, `zoom` integers bounded by verified `speed_limit` in `[1, 20]`) and `<Momentary><duration>` (`100`–`1000` ms, default `200` ms), followed by a mandatory zero-velocity `PUT /ISAPI/PTZCtrl/channels/{channel_id}/continuous` in `finally`.
- **Absolute targeting (`move_to`)**: Checks configured installation `absolute_limits` (`azimuth`, `elevation`, `absoluteZoom`) and live `GET /ISAPI/PTZCtrl/channels/{channel_id}/absoluteEx/capabilities`, sends `PUT /ISAPI/PTZCtrl/channels/{channel_id}/absoluteEx`, polls `GET /absoluteEx` within a synchronous 2.0 s deadline (under the 3 s ACP threshold) for target arrival within `0.1` native units, and always issues a trailing zero-velocity `/continuous` stop in `finally`.
- **Explicit stop (`stopmotion`, `stop`)**: Signals `stop_event` immediately to wake any active pulse or poll, serializes behind the command lock (3 s timeout), and issues zero-velocity `/continuous`. Failed stops latch `stop_unconfirmed=true` and block all further motion until an explicit `stopmotion` / `stop` is acknowledged.

## Security and deployment

- Mount operator-approved credentials (`/run/secrets/m20_hikvision.json`), device CA certificate (`/run/secrets/m20_hikvision_device_cert.pem`), and Pro driver config (`/run/secrets/m20_hikvision_driver.yaml`) read-only via `deploy/hikvision.override.yml` (`bind.create_host_path: false`).
- Transport enforces Digest auth only, IPv4 device host, TLS verification against the configured `tls_server_name` + CA file (`DeviceHTTPSConnection`), no redirects, no environment proxies, bounded response sizes, DTD-free strict XML parsing, and `request_timeout_s` in `[0.1, 1.0]` s. Plain HTTP fails closed unless `allow_plain_http: true` is explicitly configured.
- Motion requires all four deployment flags (`enabled`, `allow_control`, `exclusive_control_verified`, `installation_clearance_verified`), plus `momentary_verified` for `move`/`zoom` or `absolute_stop_verified` + `absolute_limits` for `move_to`, and per-call `confirm: true`.

## Acceptance checks (on M20 Pro hardware)

1. Confirm `model_variant: standard` never registers `ptz`, and `model_variant: pro` with default `ptz.enabled: false` does not register `ptz`.
2. Deploy on M20 Pro with `deploy/hikvision.override.yml` and verified secrets/limits. Confirm `info`, `start`, and idle `stop` emit zero HTTP writes.
3. With verified mechanical clearance, run `move` (`pan=2, duration_ms=200, confirm=true`) and `zoom` (`zoom=1, duration_ms=200, confirm=true`). Confirm the gimbal stops automatically and returns `stop_acknowledged: true, physical_confirmed: false`.
4. Issue `stopmotion` during a 1000 ms `move` or `move_to` and confirm immediate interruption and stop acknowledgement.
5. Verify `move_to` rejects out-of-range targets without sending `PUT`, and confirms reported target within the 2 s window for small verified moves.
