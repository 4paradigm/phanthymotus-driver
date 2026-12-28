# MGI PrepALL P8

基于《MGI PrepALL P8 IController接口协议-V16-中文.pdf》（适用 IController V1.7.0）实现的纯 HTTP（无 ROS/DDS）MCP 硬件驱动，默认采用 fail-closed 的 `live_readonly` 模式（未配置 `PREPALL_ISW_URL` / `isw_url` 时保持服务存活注册并上报 `state: unconfigured`，同时拒绝所有查询与控制调用，避免在 `restart: always` 下陷入重启循环或误报动作完成）。

在仓库根目录安装本地开发依赖（镜像构建阶段直接复用 `ros-base` 自带的 `python3-yaml`）：

```sh
python3 -m pip install -r mgiteach/prepall/requirements.txt
```

本地启动驱动（默认 `live_readonly`；未配置 `PREPALL_ISW_URL` 时上报 `unconfigured` 并在画布注册全部 11 张卡片，拒绝实际调用）：

```sh
PYTHONPATH=. python3 mgiteach/prepall/main.py
```

Agent Core 默认注册地址为 `https://phanthy-motus:15678`（在 `deploy/service.yml` 中经 `extra_hosts` 映射到 `127.0.0.1`），并需同步挂载 Agent Core 自签名证书 `AGENT_CORE_CA_CERT`（默认 `/opt/phanthy-motus/data/certs/cert.pem`，由 `${PREPALL_CA_DIR}` 只读挂载）。MCP 地址为 `http://localhost:15754/mcp`。

## 卡片架构（6 张 Sensor 卡 + 5 张 Actuator 卡）

`live_readonly` 与 `live` 两种模式均注册与 `driver.yaml` 完全一致的 **11 张卡片**；卡片命名遵循仓库惯例不带驱动前缀（Agent Core 自动挂载 `mcp__mgiteach-prepall-driver__<card>__<action>` 命名空间）：

### Sensor 卡（纯感知、无可执行动作按钮、免 ACP 屏障、直接返回分域实时快照）

6 张 `sensor` 卡的 `inputSchema` 不声明 `action`（画布不显示“执行”按钮），调用时无参直接返回该域的聚合实时快照：

| 卡片名 | 职责类别 | 返回快照字段 |
|---|---|---|
| `safety_interlock` | 安全联锁传感 | `emergency_stop`（急停开关）、`sliding_door`（推拉门）、`flip_door`（翻盖门） |
| `device_status` | 整机运行状态 | `device_status`（100~700）、`initialization_status`、`module_modes`、`module_positions`、`sample_flux` |
| `worktable_state` | 台面实时状态 | `workstations`、`current_workstation`、`labware` |
| `labware_catalog` | 耗材与液体库 | `labware_definitions`、`tip_infos`、`liquid_classes` |
| `pipette_sensors` | 移液器硬件传感 | `tips_status`（全通道吸头在位）、`channel_temp`（全 8 通道温度） |
| `module_telemetry` | 选配模块遥测 | `temp`（`TempControl1`）、`heater_shaker`（`HeatShaker1` 温度与运行态）、`pcr`（`PCR1` 状态） |

### Actuator 卡（英文参数接口、共享 `x-resource: "prepall_deck"`、长耗时动作走 ACP 异步完成）

所有执行卡的动作名、参数名、下拉枚举与描述均为英文；带参数的定向只读查询（标注 `readOnly: true`）同时支持 `live_readonly` 模式且不加写锁：

| 卡片名 | 职责 | 包含动作 |
|---|---|---|
| `device` | 整机控制 | `initialize`、`home_all`、`move_robot_to_safe`、`move_claw_to_safe`、`initialize_data`（全 ACP 异步）；`stop_all_device`（急停，通过 `on_interrupt_motion` 免 ACP 屏障直达且不触发对话打断）、`resolve_dialog`（解除状态 700 阻塞对话框，默认 `5 - Ok`，通过 `on_interrupt_dialog` 免 ACP 屏障与内部锁直达） |
| `worktable` | 工作台与台面 | `compatible_locations`（只读查询）；`switch_workstation`（默认 `sync_calibrator=false`）、`load_deck`（`POST /v1/DeckApi/LoadDeck`）、`load_deck_by_path`、`reset_deck`（全 ACP 异步） |
| `pipette` | 8 通道移液 | `tip_status`、`channel_temp`（只读查询）；无状态单步移液（全 ACP 异步）：`load_tip`、`unload_tip`、`aspirate`、`dispense`、`mix`、`goto` |
| `labware` | 夹爪耗材搬运 | 单步搬运（全 ACP 异步）：`transfer`、`pickup`、`putdown` |
| `modules` | 选配模块控制 | `temp_query`、`heater_shaker_query`、`heater_shaker_running`、`pcr_methods`、`pcr_status`（只读查询）；`scan`（机械臂扫码返回 `Bacode`）、`stop_scan`、`temp_set`/`temp_stop`、`heater_shaker_set`/`heater_shaker_stop`、`pcr_door`/`pcr_run`/`pcr_stop` |

## ISW 状态联调（默认 `live_readonly`）

镜像内已打包默认 `config.yaml`（`mode: live_readonly`、`timeout_s: 5`、`control_timeout_s: 120`）。由于 `deploy/service.yml` 由 Agent Core 通过 `docker compose` 拉起，部署时需在 **Agent Core 的运行环境或 compose `.env`** 中配置 `PREPALL_ISW_URL=http://<ISW_IP>:10090`（协议默认端口为 `10090`）。

- `live_readonly` 模式下，全部 11 张卡均按 `driver.yaml` 注册（保持画布布局与资源中心清单一致）：6 张 `sensor` 卡的聚合快照均直连 ISW 生效；此外，挂在 `worktable` / `pipette` / `modules` 执行卡上且在 `x-action-params` 中标记 `readOnly: true` 的 8 项带参数定向查询（`compatible_locations`、`tip_status`、`channel_temp`、`temp_query`、`heater_shaker_query`、`heater_shaker_running`、`pcr_methods`、`pcr_status`）同样在 `live_readonly` 模式下开放且不加写锁；所有写控制动作均 fail-closed 拒绝并返回当前模式提示，需显式设置 `PREPALL_MODE=live` 后启用。

## 外挂板实机部署（`live` 模式）

在 Agent Core 的部署环境（或 compose `.env`）中配置：

```sh
PREPALL_MODE=live
PREPALL_ISW_URL=http://<ISW_IP>:10090
```

安全与异步机制：

- **ACP 异步完成协议与 CA 校验**：除局部急停/阻塞解除外的全部状态变更写动作在完成参数校验与仪器状态预检后立即返回 `{"state": "running", "action_id": ...}`，由后台线程执行 ISW 请求并在 HTTP 响应写出后（通过 `common/vendor_runtime.py` 的 `response_sent` 钩子消除竞态）复用 `common.snapshot_archive.acp_notify(retries=2, verify_ack=True, require_ca_cert=True)` 向 `$AGENT_CORE_URL/api/acp/complete` 上报 `completed` / `error`。与 `qarmbot/armcafe`、`realman/rm75_6f_v` 一致，`require_ca_cert=True` 强制要求 `https://` 与有效的 `AGENT_CORE_CA_CERT` 文件（`CERT_REQUIRED`，同时关闭 `check_hostname` 以兼容 Agent Core 无 SAN 的自签名证书）；若部署时覆盖 `${PREPALL_CA_DIR}` 或 `AGENT_CORE_CA_CERT`，请确保证书文件存在且可读，否则完成回调会失败并等到 `x-completion` 超时。
- **超时与不重试**：`timeout_s`（默认 5 秒）与 `control_timeout_s`（默认 120 秒，上限 300 秒）以及急停短超时 `stop_timeout = min(timeout_s, 5)` 均为待 P8 实机实测校准的未实测默认估算值（必须在开启 `live` 模式供 LLM 调度前完成实机测量）。代码中 `ISWClient` 强制校验 `5 * timeout_s < 30`（确保 `device_status` 最多 5 路串行读取始终低于 Agent Core 30 秒传感器超时），全部非急停写动作走后台线程与 ACP `x-completion`（上限 `control_timeout_s + timeout_s + 30` 秒），绝不阻塞 MCP 调用。状态变更请求若发生超时、连接复位、未明确返回 `isSuccess=true` 或回读状态不一致，**绝不自动重试**，转为返回 `state: accepted` 并向 ACP 上报 `status="error"`（仅 `state == "confirmed"` 上报 `completed`）。
- **急停与阻塞解除优先通道（含 `on_interrupt_dialog` 副作用说明）**：在 `live` 模式下，仅 `device` 通过 `x-hooks` 为全局中断声明 `on_interrupt_motion`（`stop_all_device`）与 `on_interrupt_dialog`（`resolve_dialog`，附默认参数 `user_selection="5"`）；`modules` 的局部停止动作（`stop_scan`、`temp_stop`、`heater_shaker_stop`、`pcr_stop`）刻意不绑定 `on_interrupt_*`，避免局部停止单个模块时被 Agent Core 误判为全局打断而取消在途移液。全部停止与解阻动作均免内部锁、使用短超时（`min(timeout_s, 5)` 秒）并在超时时直接返回 `accepted` 而不阻塞二次回读。
  - **刻意不绑定自动语音打断**：Agent Core 仅在用户对话 barge-in 时自动触发 `on_interrupt_all` / `on_interrupt_speak`；本驱动刻意不绑定 `on_interrupt_all`，避免用户在移液或 PCR 运行期间正常提问时误停整机（急停须由用户/LLM 显式调用 `device.stop_all_device` 或手动触发 `POST /api/hooks/fire {"hook": "on_interrupt_motion"}`）。
  - **`on_interrupt_dialog` 屏障豁免副作用**：由于 Agent Core 当前仅对 `on_interrupt_*` 放行 ACP 屏障，调用 `resolve_dialog` 解除状态 700 阻塞时，Agent Core 会顺带将该挂起动作标记为 `cancelled`；若操作者传入 `user_selection="5"`（Ok）使仪器继续执行原步骤，LLM 在发起下一步动作前应先读取 `device_status` 确认仪器已恢复空闲。
  - 由于 `_sync_control_no_lock` 不会等待在途异步写请求结束，显式触发急停/局部停止时可能与前一条运动 HTTP 请求并发抵达 IController（ISW 的 `StopAllDevice` / `SetDialogDealInfo` 设计即为阻塞态并发中断接口，仍需在 P8 实机联调时确认其并发行为）。在默认 `live_readonly` 模式下有意拒绝包含 `stop_all_device` 在内的所有写接口且不声明 `x-hooks`，防止纯监控容器误中断他人在 IController 上运行的实验流程。
- **共享资源屏障说明**：5 张 `actuator` 卡共享同一个 `x-resource: "prepall_deck"`（单台移液工作站台面与机械臂互斥），因此挂在 `worktable` / `pipette` / `modules` 上的 8 项带参只读查询在运动动作执行期间会按 ACP 屏障排队，而 6 张纯 `sensor` 卡完全不受屏障阻塞，可随时并发读取整机状态。
- **网络与浏览器隔离**：MCP 回环服务启用 `block_browser=True` 拒绝跨源浏览器简单请求（防 CSRF）；`ISWClient` 显式使用 `ProxyHandler({})` 绕过容器代理环境变量，禁止 HTTP 重定向、限制响应体不超过 4 MiB、对远端错误信息做 `unicode_escape` 转义和 200 字符截断；ACP 回调复用 `common.snapshot_archive.acp_notify(retries=2, verify_ack=True, require_ca_cert=True)`。

## ISW V16 协议映射与注意事项

所有路径、参数名和状态码均对照《MGI PrepALL P8 IController接口协议-V16-中文.pdf》（避开文档标注 `【已弃用】` 与 96 通道 `LHS96SingleStep_*` 接口）：

- **安全联锁与整机**：`GetInstrumentDeviceStatus`（p.217–218，`100`未复位/`200`或`Idle`空闲/`300`运行/`400`暂停/`500`错误/`600`复位/`700`阻塞，文档提示该接口可能阻塞）、`GetInitializeStatus`（p.93–94）、`Initialize`（p.93，query 键名按协议原文拼为 `Instrumentname`）、`HomeAll`（p.97–98）、`MoveRobotToSafe`（p.103）、`MoveClawToSafe`（p.103–104）、`InitializeData`（p.95）、`StopAllDevice`（p.108）、`SetDialogDealInfo`（p.218–219）、`GetSlidingDoorStatus`（p.198）、`GetFlipDoorStatus`（p.199）、`InstrumentGetEmergencyStopRealStatus`（p.207）、`GetModuleModeSetting`（p.10）、`GetModulePosInfo`（p.319–320）、`GetSampleflux`（p.319）。
- **工作台与耗材目录**：`GetAllWorkstationNames`（p.57–58）、`GetCurrentUsedWorkstationName`（p.58–59）、`SwitchWorkstation`（p.56–57，`isSyncCalibrator` 协议未明确覆盖方向，默认传 `false`，实机联调需现场确认）、`POST /v1/DeckApi/LoadDeck`（p.19–22）、`LoadDeckByPath`（p.23–26）、`ResetDeck`（p.27）、`GetAllExperimentLabware`（p.41–45）、`LabwareApi/GetAllLabware`（p.78–79）、`GetTipsInfos`（p.281–282）、`GetAllLiquidClass`（p.290）、`GetAllCompatibleLocation`（p.66–68）。
- **8 通道移液与移液传感**：`InstrumentGetTipsStatus`（p.211，`No` 0~8）、`POST /v1/LhsInstrument/GetChanelTemp`（p.175，请求体键名按协议原文拼为 `Chanels`）、`LHSSingleStep_LoadTips`（p.221–222，原始 `Labware` UUID）、`LHSSingleStep_UnloadTips`（p.226–227，原始 `Labware` UUID）、`LHSSingleStep_Aspirate`（p.235–238，按协议示例封装为 `{"LabwareId": "..."}` JSON 字符串）、`LHSSingleStep_Dispense`（p.245–248，按协议示例传原始字符串，待实机确认）、`LhsSingleStep_Mix`（p.257–259，按协议示例传原始字符串，待实机确认）、`LhsSingleStep_GoTo`（p.264–265）。
- **夹爪搬运**：`LhsSingleStep_Transfer`（p.267–269，源板位键名按协议原文拼为 `SourcePOSoSourceLevel`，`Labware`/`TargetLabware` 封装为 `{"LabwareId": "..."}`）、`LhsSingleStep_PickUp`（p.270–271）、`LhsSingleStep_PutDown`（p.273–274）。
- **选配模块与遥测**：`RobotScan`（p.134–136，返回字段 `Bacode`）、`StopScan`（p.134，`ScanerName`）、`QueryTemp`（p.140–141）、`TempSet`（p.186–187，4~105℃）、`TempStop`（p.187）、`TempAndShaker/Query`（p.436–437，`tempname`）、`TempAndShaker/IsRunningStatus`（p.453–454，`shakername`）、`HeaterShakerSet`（p.163–164，100~2000 rpm、方向 1~6）、`HeaterShakerStop`（p.164–165）、`Pcr/GetAllMethods`（p.412–413）、`Pcr/GetPcrOperation`（p.407–408）、`Pcr/OpenDoor` & `CloseDoor`（p.404–405）、`Pcr/RunMethod`（p.406–407）、`Pcr/StopMethod`（p.408–409）、`Pcr/Stop`（p.409）。
