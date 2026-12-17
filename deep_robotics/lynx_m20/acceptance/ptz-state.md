# Lynx M20 Pro Hikvision PTZ Status (`ptz_state`) Acceptance

## Scope & Safety Boundaries
- **Card**: `ptz_state` (`sensor`, strictly read-only, opt-in on `model_variant: pro` when `ptz_state.enabled: true`).
- **Standard / Default isolation**: Standard M20 (`model_variant: standard`) and default `config.yaml` (`ptz_state.enabled: false`) do not register `ptz_state` and never contact the PTZ IP.
- **Output stream**: `/{namespace}/lynx_m20/ptz_state` (`data/json`), registered via `prepare_publisher()` before `nodes.core.start()`.
- **ISAPI endpoint**: Read-only `GET /ISAPI/PTZCtrl/channels/{channel_id}/status` only (no `PUT`, no movement, no focus/preset/patrol writes).
- **Credentials & TLS**: Loaded strictly from mounted read-only files under `/run/secrets/` via `deploy/hikvision.override.yml` (`create_host_path: false`). No passwords or private keys appear in `configSchema` or MCP responses. Plain HTTP fails closed unless `allow_plain_http: true`.
- **Unverified units**: Retains device-native `raw_status` (`azimuth`, `elevation`, `absoluteZoom`) and flat Canvas scalars (`raw_azimuth`, `raw_elevation`, `raw_absolute_zoom`). `pan_deg`, `tilt_deg`, `zoom_ratio`, `moving`, and `preset_id` remain `null` (`units_verified: false`) until verified against live PTZ firmware.

## Verification Checklist
- [x] Offline unit tests (`tests/test_lynx_m20_ptz_state.py`, `tests/test_lynx_m20_hikvision_client.py`): XML validation (missing/duplicate/non-finite/DTD rejection), raw-only fields, passive `info` while idle, explicit `start`/`stop`/restart lifecycle, failed read clearing previous raw values, worker join timeout & publisher fence `stop_unconfirmed` latching, Pro-only opt-in registration, Digest-only & mounted-CA TLS enforcement.
- [x] Offline deployment & manifest tests (`tests/test_lynx_m20_deployment.py`, `scripts/check_service_yml.py`): default Standard/Pro manifests unaffected, `deploy/service.yml` untouched, `Dockerfile` packages `hikvision_client.py` and `ptz_state.py` without extra packages.
- [ ] On-robot M20 Pro deployment with `deploy/hikvision.override.yml`: confirm `/run/secrets/m20_hikvision.json` and `/run/secrets/m20_hikvision_device_cert.pem` authenticate cleanly via HTTPS Digest against `10.21.31.64`.
- [ ] Live MCP + Canvas verification: confirm `info` is passive before `start`, `query` returns `data_status: "fresh"` with live `raw_status`, `start` publishes flat `raw_azimuth`/`raw_elevation`/`raw_absolute_zoom` at 1 Hz, camera disconnect transitions to `unavailable` with `null` positions, and `stop` returns `idle` cleanly.
- [ ] Physical scale check (optional follow-up): compare `raw_status` changes across known pan/tilt/zoom angles before ever enabling converted physical units.
