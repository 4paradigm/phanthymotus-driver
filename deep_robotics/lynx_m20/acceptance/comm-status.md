# Lynx M20 Driver Communication Status (`comm_status`) Acceptance

## Scope & Boundaries
- **Card**: `comm_status` (`sensor`, read-only, available on both Standard and M20 Pro; disable via `comm_status.enabled: false`).
- **Output stream**: `/{namespace}/lynx_m20/comm_status` (`data/json`), registered via `prepare_publisher()` before `nodes.core.start()`, published on a `STEADY_TIME` timer owned by `nodes.robot`.
- **Links monitored (100% passive, zero extra packets)**:
  1. Native `basic_server` TCP heartbeat & framing (`10.21.31.103:30001`): `waiting`/`healthy`/`failed`/`stale`/`disabled`/`stopped`, response latency, age, connect/disconnect counts, timeout/failure counters, and clean EOF detection.
  2. Native `basic_server` UDP velocity link (`10.21.31.103:30000`): `idle`/`active`/`error`/`disabled`/`stopped`, send/error counters (`idle` never falsely degrades health).
  3. Robot-side Fast DDS (Domain 0): fresh/stale/discovered/total robot stream counts and min receipt age (`stale_after_s`, default `3.0` s); ROS graph queries run outside locks.
  4. Agent Core DDS Bridge (Domain 42): `CoreBridge.errors()` and worker liveness (`healthy`/`degraded`/`worker_exited`/`unavailable`).
- **Non-overlap**: Does not duplicate OS NIC throughput/routing (`network_status`, PR #762) or full ROS node/topic listings (`ros_graph`, PR #797).

## Verification Checklist
- [x] Offline unit & integration tests (`tests/test_lynx_m20_comm_status.py`, `tests/test_lynx_m20_deployment.py`): TCP heartbeat counters/EOF/timeout/recovery/stale, UDP idle/active/error tracking, robot DDS healthy/stale/waiting/no_publisher, CoreBridge degraded/worker_exited, flat Canvas payload without `topic_out`, `prepare_publisher` before `core.start()`, robot-node `STEADY_TIME` timer, unlocked ROS graph queries, `stop()` isolating native heartbeat & shared `CoreBridge`.
- [x] Deployment & manifest checks (`scripts/check_service_yml.py`, `test_build_selector_metadata_is_english`, `test_factory_retains_manifest_and_pro_capabilities`).
- [ ] On-robot verification: start `comm_status` in Canvas on M20/M20 Pro, confirm `status: "healthy"`, growing `heartbeat_success_count`, non-null `heartbeat_response_ms`, `dds_robot_status: "healthy"`, `core_bridge_status: "healthy"`.
- [ ] Fault/stop verification: disconnect/block `basic_server` TCP or stop robot streams and confirm transition to `degraded`/`failed`/`stale`, then verify `stop` halts Canvas frames while MCP `query` continues seeing live heartbeat counters.
