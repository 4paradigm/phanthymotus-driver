# M20 Pro Hikvision PTZ State (`ptz_state`)

Read-only sensor card for querying the Lynx M20 Pro Hikvision gimbal position and move status over ISAPI (`GET /ISAPI/PTZCtrl/channels/{channel}/status`). It never sends PTZ movement commands.

## Configuration

Configure the gimbal host, protocol/port, channel and credentials via either:
- The card's Canvas config gear (`config` action — all credential and private endpoint fields are marked sensitive so solution packaging blanks them), or
- Environment variables in `/opt/phanthy-motus/.env`: `M20_PTZ_HOST`, `M20_PTZ_SCHEME`, `M20_PTZ_PORT`, `M20_PTZ_CHANNEL`, `M20_PTZ_USERNAME`, `M20_PTZ_PASSWORD`, and optional `M20_PTZ_TLS_CA_FILE`, `M20_PTZ_TLS_SERVER_NAME`, `M20_PTZ_ALLOW_INSECURE_TLS`, or `M20_PTZ_CREDENTIAL_FILE`.

## Acceptance checks

1. Deploy this build on M20 Pro and confirm `ptz_state` registers alongside existing cards. Before setting credentials, confirm `info` returns `state: "ready"` and `query` returns `state: "unconfigured"` without moving the gimbal.
2. Configure valid gimbal credentials and call `query`. Confirm `azimuth_raw`, `elevation_raw`, `zoom_raw` and derived `pan_deg`, `tilt_deg`, `zoom_x` (`scale_verified: false` until verified against physical angle) match the gimbal's actual pose.
3. Click `start` on the Canvas card and verify `/{namespace}/lynx_m20/ptz_state` publishes `data/json` updates. Move the gimbal externally and verify the reported raw values update.
4. Click `stop` and verify polling stops immediately (`state: "idle"`). Disconnect/block the gimbal or use invalid credentials and confirm `unavailable` / `auth_failed` / `stale` never report fake zero angles or leak credentials.
