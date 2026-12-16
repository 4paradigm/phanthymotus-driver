# M20 Pro Hikvision PTZ Control (`ptz`)

Actuator card for bounded rotation, zoom, absolute positioning and explicit stop on the Lynx M20 Pro Hikvision gimbal over ISAPI (`PUT /ISAPI/PTZCtrl/channels/{channel}/continuous` and `/absolute`).

## Safety contract

- Lifecycle actions (`start`, `info`, `stop`) never initiate gimbal motion; `stop` cancels any active timed rotation and issues a zero-velocity stop if moving.
- `rotate` always executes for a bounded duration (`0.1`–`5.0` s) and sends an explicit zero-velocity stop frame in `finally`.
- If a trailing stop frame fails or times out, the card latches `stop_unconfirmed_lock` and blocks further `rotate`/`move_to` calls until `stop_ptz` is acknowledged.
- Failed writes are never automatically retried. HTTP acknowledgement does not claim physical stop or arrival (`physical_stop_confirmed: false` / `physical_arrival_confirmed: false`).

## Configuration

Configure gimbal host, protocol/port, channel and credentials via the card's Canvas config gear (`config` action — all credential and private endpoint fields are marked sensitive) or `/opt/phanthy-motus/.env` (`M20_PTZ_HOST`, `M20_PTZ_SCHEME`, `M20_PTZ_PORT`, `M20_PTZ_CHANNEL`, `M20_PTZ_USERNAME`, `M20_PTZ_PASSWORD`, `M20_PTZ_TLS_CA_FILE`, `M20_PTZ_TLS_SERVER_NAME`, `M20_PTZ_ALLOW_INSECURE_TLS`, `M20_PTZ_CREDENTIAL_FILE`).

## Acceptance checks

1. Deploy on M20 Pro with gimbal credentials configured. Confirm `info` returns `state: "ready"` without moving the gimbal.
2. With clear clearance around the gimbal, select `rotate` with dropdowns (`direction="left"`, `speed="slow"`, `duration_s="0.5"`), then `"right"`, `"up"`, `"down"`. Confirm each move starts and stops automatically within the requested window.
3. Execute `stop_ptz` and verify `stop_confirmed: true`.
4. Test `move_to` with safe angles within the gimbal's mechanical range and verify against visual observation or `ptz_state`.
