# MGI PrepALL P8

基于《MGI PrepALL P8 IController接口协议-V16-中文.pdf》（适用 IController V1.7.0）实现的纯 HTTP（无 ROS/DDS）MCP 硬件驱动，默认采用 fail-closed 的 `live_readonly` 模式（未配置 `PREPALL_ISW_URL` / `isw_url` 时保持服务存活注册并上报 `state: error` + `configured: false`，同时拒绝所有仪器查询与控制调用，避免在 `restart: always` 下陷入重启循环，也不向画布误报已就绪）。

在仓库根目录安装本地开发依赖（镜像构建阶段直接复用 `ros-base` 自带的 `python3-yaml`）：

```sh
python3 -m pip install -r mgiteach/prepall/requirements.txt
```

本地启动驱动（默认 `live_readonly`；未配置 `PREPALL_ISW_URL` 时上报 `state: error` / `configured: false` 并在画布注册全部 12 张卡片，历史卡可管理本地数据，仪器请求不可用）：

```sh
PYTHONPATH=. python3 mgiteach/prepall/main.py
```

Agent Core 默认注册地址为 `https://phanthy-motus:15678`（在 `deploy/service.yml` 中经 `extra_hosts` 映射到 `127.0.0.1`），并需同步挂载 Agent Core 自签名证书 `AGENT_CORE_CA_CERT`（默认 `/opt/phanthy-motus/data/certs/cert.pem`，由 `${PREPALL_CA_DIR}` 只读挂载）。MCP 地址为 `http://localhost:15754/mcp`。

## 卡片架构（5 张 Sensor 卡 + 7 张 Actuator 卡，含实验历史和脚本上传）

`live_readonly` 与 `live` 两种模式均注册与 `driver.yaml` 完全一致的 **12 张卡片**；卡片命名遵循仓库惯例不带驱动前缀（Agent Core 自动挂载 `mcp__mgiteach-prepall-driver__<card>__<action>` 命名空间）：

### 实验脚本上传与执行 experiment_script

默认操作为“检查上传”。上传成功后，画布会自动填入保存的文件名。选择“查看已有脚本（list）”并点击下方按钮，卡片会列出驱动已保存的脚本名称、上传日期和文件大小。列表在未配置 ISW 时也可用。

点击“重命名”，在弹窗中输入含扩展名的新文件名。确认后同步更新列表、已选名称和上传路径。同名（不区分大小写）时拒绝覆盖。只更改驱动端的文件名。

点击列表行的“删除”后，弹窗会显示脚本文件名。确认后永久删除驱动中对应的上传文件，取消则保留。删除不影响本机原文件，也不会停止已提交的实验。驱动要求 `delete` 同时提供列表返回的 `name`、`upload_id` 和布尔值 `confirm=true`，防止旧列表误删同名新文件。

点击“选用”仅填入名称并切换到执行操作。也可直接输入完整文件名（含扩展名，不区分大小写）。找不到文件或有多个同名文件时会拒绝执行。点击“执行脚本（实机）”（`run_script`）会将已上传的 UTF-8 脚本提交给 ISW，可能直接启动仪器。仅执行已审核的可信脚本。驱动需配置 ISW 地址并处于 `live` 模式，仪器须空闲。旧动作 `simulate_execution` 已停用，不会自动转换为实机执行。

驱动按接口参数表调用 `POST /v1/LhsInstrument/RunScriptByContent`，查询参数包含 `id=0`、空的 `language`、文件名 `scriptName` 和脚本正文 `scriptContent`。正文可能进入服务器或代理的 URL 日志，请勿包含密钥。上传大小限制与服务端 URL 长度限制相互独立，较长脚本可能被拒绝。

提交后通过 ACP 异步返回结果。`confirmed` 仅表示 ISW 确认请求成功，实验进度和最终结果请在 ISW 核实。超时或结果不明确时不会自动重试，请先核对仪器状态，避免重复运行。

将一个非空脚本拖到卡片，或点击“选择文件”，立即通过 Agent Core 上传至驱动。单文件上限 2 KiB（本地保守估算，URL 编码可能扩大至原字节数的三倍，非 ISW 实测值）。已有超限文件仍可列出、改名和删除，不能提交。上传，不限制扩展名。按存储文件名跨日期查重，不区分大小写。同名时拒绝覆盖，可改名另存或取消。点击“检查上传”（check_upload）仅检查已上传文件，返回文件名、大小和驱动内路径，不解析、运行或下发脚本。需配套支持 x-drop-file 的画布。

按 `deploy/service.yml` 部署时，开发板目录 `/opt/phanthy-motus/data/prepall-scripts` 挂载到容器的 `/work/uploads`。脚本按日期分组，不自动清理。保留该目录并在同一开发板上重新挂载后，重建容器仍能读取原文件，重名检查继续生效。请留意磁盘空间。

首次从未挂载目录的旧版本升级时，若已有脚本，先暂停上传，在删除旧容器前将 `embodied-mgiteach-prepall:/work/uploads/.` 的内容复制到开发板上的空目录 `/opt/phanthy-motus/data/prepall-scripts`，保留日期和子目录结构。核对文件后再重建容器。若目标目录已有文件，请先单独备份并检查重名，避免覆盖。

当前 Agent Core 按整张卡片读取 `x-resource`。脚本卡保留设备资源锁，本地列表、改名和删除也可能等待设备任务完成。

### 实验历史执行卡 experiment_history

在画布选择 ACTION 后点击执行，结果显示在卡片下方。名称是本地记录的唯一标识，区分大小写，去除首尾空格，最长 200 个字符。无需输入内部 ID。

| ACTION | 用法 |
| --- | --- |
| list | 自动同步后按开始时间倒序显示。search 搜索名称、别名或备注，from 和 to 可选（YYYY-MM-DD）。每页最多 10 条，用 cursor 翻页。 |
| steps | 只读检查 GetWorkFlowStepInfo 的返回结构（V16 第 350–351 页）。 |
| settings | 只读检查 GetWorkFlowSettingInfo 的返回结构（第 351 页）。 |
| folder | 检查 DownloadFolder 单次响应的分块元数据（第 348–349 页）。不保存文件，不自动续传。 |
| delete | 在 name 输入完整名称，confirm 默认 F（保留），选择 T 后点击执行，仅删除本地记录。 |

画布的 view 默认选 summary，按名称展示结果、开始时间和耗时。选择 json 可查看来源、完整起止时间及备注。直接调用未传 view 时保留原结构。

三项诊断仅在手动选择时请求。填写 ISW 提供的 folder_path、protocol_name、protocol_start_time，folder 另需有访问权的 user_name。历史摘要无法确认这些字段的映射，不能用脚本路径或本地重名后缀代替。诊断不修改历史库，不发起实验。单次响应最多读取 4 MiB。结构预览仅列出部分字段名、类型和数组长度，数组只看首项，不展示 InfoStr 原文、文件正文和路径值。字段名可能来自动态键，分享前请检查。

received 表示收到数据，不证明资料完整。partial 表示无法确认最后一块，empty 表示空值，missing 表示缺失 InfoStr，non_json 表示文本无法解析为 JSON，unexpected 表示分块格式不符，failed 表示仪器报告失败。response_bytes 表示收到的字节数。non_json 的 stage 区分整个响应（response）和内部字段（InfoStr），二进制响应不展开。

默认同步并显示驱动本地当年 1 月 1 日至今天的记录，同时保留无开始时间的旧记录。只填 to 时从该年 1 月 1 日查到指定日，只填 from 时从指定日查到今天。手动筛选排除无日期记录，支持 2026-12-1 等简写。日期筛选按开始日期，跨相邻年份拆分查询。超过两个自然年或仪器不可用时提示仅查询本地。总数为本地匹配数，含不同来源的缓存，来源短码对应 ISW 地址。仅保存异常分类，不导入异常原文与路径。

同步写入受阻时显示警告并返回已提交的本地记录。若本地库也无法读取，则提示稍后重试，不会把读取失败显示为空列表。

每页最多 10 条。首次查询将 `cursor` 留空。翻页时保持筛选条件不变，将上次结果中的 `next_cursor` 复制到 `cursor` 后再次执行 `list`，不会重复同步。返回空值表示已到末页。改变筛选条件时清空 `cursor`。

不支持手动新增、修改或另存记录。升级旧库和同步仪器时，重名记录自动追加 (2)、(3) 等后缀，空名称使用“未命名”。同一设备地址和记录 ID 重复同步保留本地名称，删除本地副本后再次同步会重新导入。同步接口尚待真机确认。

容器持久化目录为 `/opt/phanthy-motus/data/prepall-history`。本地开发默认使用 `~/.prepall/history.sqlite3`，可通过 `PREPALL_HISTORY_DB` 覆盖。记录由这台板上的同一驱动实例共享，切换设备不会自动清除历史。

### Sensor 卡（纯感知、无可执行动作按钮、免 ACP 屏障、直接返回分域实时快照）

5 张 `sensor` 卡的 `inputSchema` 不声明 `action`（画布不显示“执行”按钮），调用时无参直接返回该域的聚合实时快照：

| 卡片名 | 职责类别 | 返回快照字段 |
|---|---|---|
| `safety_interlock` | 安全联锁传感 | `emergency_stop`（急停开关）、`sliding_door`（推拉门）、`flip_door`（翻盖门） |
| `device_status` | 整机运行状态 | `device_status`（100~700）、`initialization_status`、`module_modes`、`module_positions`、`sample_flux` |
| `worktable_state` | 台面实时状态 | `workstations`、`current_workstation`、`labware` |
| `pipette_sensors` | 移液器硬件传感 | `tips_status`（全通道吸头在位）、`channel_temp`（全 8 通道温度） |
| `module_telemetry` | 选配模块遥测 | `temp`（`TempControl1`）、`heater_shaker`（`HeatShaker1` 温度与运行态）、`pcr`（`PCR1` 状态） |

### 设备 Actuator 卡（英文参数接口、共享 `x-resource: "prepall_deck"`、长耗时动作走 ACP 异步完成）

以下 5 张设备执行卡的动作名、参数名、下拉枚举与描述均为英文；带参数的定向只读查询（标注 `readOnly: true`）同时支持 `live_readonly` 模式且不加写锁：

| 卡片名 | 职责 | 包含动作 |
|---|---|---|
| `device` | 整机控制 | `initialize`、`home_all`、`move_robot_to_safe`、`move_claw_to_safe`、`initialize_data`（全 ACP 异步）；`stop_all_device`（急停，通过 `on_interrupt_motion` 免 ACP 屏障直达且不触发对话打断）、`resolve_dialog`（解除状态 700 阻塞对话框，必须显式选择，未选择时拒绝请求，驱动侧免锁短超时直达） |
| `worktable` | 工作台与台面 | `compatible_locations`（只读查询）；`switch_workstation`（默认 `sync_calibrator=false`）、`load_deck`（`POST /v1/DeckApi/LoadDeck`）、`load_deck_by_path`、`reset_deck`（全 ACP 异步） |
| `pipette` | 8 通道移液 | `tip_status`、`channel_temp`（只读查询）；无状态单步移液（全 ACP 异步）：`load_tip`、`unload_tip`、`aspirate`、`dispense`、`mix`、`goto` |
| `labware` | 夹爪耗材搬运 | 单步搬运（全 ACP 异步）：`transfer`、`pickup`、`putdown` |
| `modules` | 选配模块控制 | `temp_query`、`heater_shaker_query`、`heater_shaker_running`、`pcr_methods`、`pcr_status`（只读查询）；`scan`（机械臂扫码返回 `Bacode`）、`stop_scan`、`temp_set`/`temp_stop`、`heater_shaker_set`/`heater_shaker_stop`、`pcr_door`/`pcr_run`/`pcr_stop` |

## ISW 状态联调与 Web 配置（默认 `live_readonly`）

镜像内已打包默认 `config.yaml`（`mode: live_readonly`、`timeout_s: 5`、`control_timeout_s: 120`）。支持以下两种方式配置 ISW 地址与运行模式（供 10 张设备卡、脚本执行和历史同步共用）：

只读启动的进程无法通过网页或配置接口升级为可写模式。未选择运行模式时保留当前模式。未传 `isw_url` 保持当前地址，显式提交空字符串断开连接，动作执行期间禁止变更或清空地址。未配置时各卡片的启动和状态查询均提示错误，历史和脚本的本地管理仍可用。

1. **Web 控制台共享配置（推荐，免重启）**：在 Agent Core 侧边栏点击 `device` 卡片的设置图标，直接填写 **ISW Server URL**（`isw_url`，如 `http://<ISW_IP>:10090`）并选择部署允许的 **Operating Mode**，保存后通过 `action="config"` 热生效于设备卡、脚本执行和历史同步。
2. **宿主机环境变量**：也可在宿主机 `/opt/phanthy-motus/.env`（或 Agent Core compose 环境）中配置 `PREPALL_ISW_URL=http://<ISW_IP>:10090` 与 `PREPALL_MODE=live_readonly` / `live`（协议默认端口为 `10090`）。

- `live_readonly` 模式下，全部 12 张卡均按 `driver.yaml` 注册（保持画布布局与资源中心清单一致）：5 张 `sensor` 卡的聚合快照均直连 ISW 生效；此外，挂在 `worktable` / `pipette` / `modules` 执行卡上且在 `x-action-params` 中标记 `readOnly: true` 的 8 项带参数定向查询（`compatible_locations`、`tip_status`、`channel_temp`、`temp_query`、`heater_shaker_query`、`heater_shaker_running`、`pcr_methods`、`pcr_status`）同样在 `live_readonly` 模式下开放且不加写锁；所有写控制动作均 fail-closed 拒绝并返回当前模式提示，需显式切换到 `live` 后启用。

## 外挂板实机部署（`live` 模式）

在 Agent Core 的部署环境（或 compose `.env`）中配置：

```sh
PREPALL_MODE=live
PREPALL_ISW_URL=http://<ISW_IP>:10090
```

### 离线验证边界

| 参数 | 估算值 | P8 实测值 |
| --- | --- | --- |
| `timeout_s` | 5 s | 未测 |
| `control_timeout_s` | 120 s | 未测 |
| `stop_timeout` | min(timeout_s, 5 s) | 未测 |

本驱动沿用仓库的 ros-base 和内置 PyYAML，不增加运行时依赖。DDS 配置用于通过部署清单检查，驱动本身只使用 HTTP。共享上传入口保留统一鉴权、大小检查和解析，仅注入文件存储策略与保留期，以便跨日期检查重名并保留历史上传。其他驱动保持原有默认值。

安全与异步机制：

- **ACP 异步完成协议与 CA 校验**：除局部急停/阻塞解除外的全部状态变更写动作在完成参数校验与仪器状态预检后立即返回 `{"state": "running", "action_id": ...}`，由后台线程执行 ISW 请求并在 HTTP 响应写出后（通过 `common/vendor_runtime.py` 的 `response_sent` 钩子消除竞态）复用 `common.snapshot_archive.acp_notify(retries=2, verify_ack=True, require_ca_cert=True)` 向 `$AGENT_CORE_URL/api/acp/complete` 上报 `completed` / `error`。与 `qarmbot/armcafe`、`realman/rm75_6f_v` 一致，`require_ca_cert=True` 强制要求 `https://` 与有效的 `AGENT_CORE_CA_CERT` 文件（`CERT_REQUIRED`，同时关闭 `check_hostname` 以兼容 Agent Core 无 SAN 的自签名证书）；若部署时覆盖 `${PREPALL_CA_DIR}` 或 `AGENT_CORE_CA_CERT`，请确保证书文件存在且可读，否则完成回调会失败并等到 `x-completion` 超时。
- **超时与不重试**：`timeout_s`（默认 5 秒）与 `control_timeout_s`（默认 120 秒，上限 300 秒）以及急停短超时 `stop_timeout = min(timeout_s, 5)` 均为待 P8 实机实测校准的未实测默认估算值（必须在开启 `live` 模式供 LLM 调度前完成实机测量，并确认真实 `aspirate` / `pcr_run` 耗时不超过 `control_timeout_s` 以避免触发 `x-completion` 超时）。代码中 `ISWClient` 强制校验 `5 * timeout_s < 30`（默认 5 路串行读取共留 5 秒总余量，确保 `device_status` 低于 Agent Core 30 秒传感器超时），全部非急停写动作走后台线程与 ACP `x-completion`（上限 `control_timeout_s + timeout_s + 30` 秒），绝不阻塞 MCP 调用。状态变更请求若发生超时、连接复位、未明确返回 `isSuccess=true` 或回读状态不一致，**绝不自动重试**，转为返回 `state: accepted` 并向 ACP 上报 `status="error"`（仅 `state == "confirmed"` 上报 `completed`）。
- **急停 Hook 的注册与触发**
  - 驱动只在已配置 ISW 地址且处于 `live` 模式时声明 `on_interrupt_motion`，绑定 `device.stop_all_device`。Agent Core 在心跳更新工具清单时注册新绑定。切回只读模式或清空地址后，旧绑定可能仍在注册表中，驱动会拒绝请求。
  - 对话打断只自动触发 `on_interrupt_all` 和 `on_interrupt_speak`，不会自动触发 `on_interrupt_motion`。普通语音打断不能当作急停。
  - 显式调用 `stop_all_device` 时，Agent Core 的 `_needs_barrier` 会检查中断绑定，匹配时跳过 ACP 等待。手动触发 `on_interrupt_motion` 也依赖已注册的绑定。跳过等待不能证明仪器已停止，端到端行为仍待真机验证。
  - `resolve_dialog` 与模块局部停止动作没有绑定全局中断。驱动对停止与解阻请求使用短超时，超时返回 `accepted`，不代表动作已完成。
  - 由于 `_sync_control_no_lock` 不会等待在途异步写请求结束，显式触发急停/局部停止时可能与前一条运动 HTTP 请求并发抵达 IController（ISW 的 `StopAllDevice` / `SetDialogDealInfo` 设计即为阻塞态并发中断接口，仍需在 P8 实机联调时确认其并发行为）。
- **共享资源屏障说明**：5 张设备 `actuator` 卡共享同一个 `x-resource: "prepall_deck"`（单台移液工作站台面与机械臂互斥），因此挂在 `worktable` / `pipette` / `modules` 上的 8 项带参只读查询在运动动作执行期间会按 ACP 屏障排队，而 5 张纯 `sensor` 卡完全不受屏障阻塞，可随时并发读取整机状态。
- **网络与浏览器隔离**：MCP 回环服务启用 `block_browser=True` 拒绝跨源浏览器简单请求（防 CSRF）；`ISWClient` 显式使用 `ProxyHandler({})` 绕过容器代理环境变量，禁止 HTTP 重定向、限制响应体不超过 4 MiB、对远端错误信息做 `unicode_escape` 转义和 200 字符截断；ACP 回调复用 `common.snapshot_archive.acp_notify(retries=2, verify_ack=True, require_ca_cert=True)`。

## ISW V16 协议映射与注意事项

所有路径、参数名和状态码均对照《MGI PrepALL P8 IController接口协议-V16-中文.pdf》（避开文档标注 `【已弃用】` 与 96 通道 `LHS96SingleStep_*` 接口）：

- **安全联锁与整机**：`GetInstrumentDeviceStatus`（p.217–218，`100`未复位/`200`或`Idle`空闲/`300`运行/`400`暂停/`500`错误/`600`复位/`700`阻塞，文档提示该接口可能阻塞）、`GetInitializeStatus`（p.93–94，返回示例 `{"id": 0, "Status": true, "IsSuccess": true, "Message": ""}`）、`Initialize`（p.93，query 键名按协议原文拼为 `Instrumentname`）、`HomeAll`（p.97–98）、`MoveRobotToSafe`（p.103）、`MoveClawToSafe`（p.103–104）、`InitializeData`（p.95）、`StopAllDevice`（p.108）、`SetDialogDealInfo`（p.218–219）、`GetSlidingDoorStatus`（p.198）、`GetFlipDoorStatus`（p.199）、`InstrumentGetEmergencyStopRealStatus`（p.207）、`GetModuleModeSetting`（p.10）、`GetModulePosInfo`（p.319–320）、`GetSampleflux`（p.319）。
- **工作台与台面耗材**：`GetAllWorkstationNames`（p.57–58，返回 `names` 列表）、`GetCurrentUsedWorkstationName`（p.58–59，返回示例 `{"id": 0, "usedWorkstationName": "Config1", "usedWorkstationContent": {...}}`）、`SwitchWorkstation`（p.56–57，`isSyncCalibrator` 协议未明确覆盖方向，默认传 `false`，实机联调需现场确认）、`POST /v1/DeckApi/LoadDeck`（p.19–22）、`LoadDeckByPath`（p.23–26）、`ResetDeck`（p.27）、`GetAllExperimentLabware`（p.41–45）、`GetAllCompatibleLocation`（p.66–68）。
- **8 通道移液与移液传感**：`InstrumentGetTipsStatus`（p.211，`No` 0~8）、`POST /v1/LhsInstrument/GetChanelTemp`（p.175，请求体键名按协议原文拼为 `Chanels`）、`LHSSingleStep_LoadTips`（p.221–222，原始 `Labware` UUID）、`LHSSingleStep_UnloadTips`（p.226–227，原始 `Labware` UUID）、`LHSSingleStep_Aspirate`（p.235–238，按协议示例封装为 `{"LabwareId": "..."}` JSON 字符串）、`LHSSingleStep_Dispense`（p.245–248，按协议示例传原始字符串，待实机确认）、`LhsSingleStep_Mix`（p.257–259，按协议示例传原始字符串，待实机确认）、`LhsSingleStep_GoTo`（p.264–265）。
- **夹爪搬运**：`LhsSingleStep_Transfer`（p.267–269，源板位键名按协议原文拼为 `SourcePOSoSourceLevel`，`Labware`/`TargetLabware` 封装为 `{"LabwareId": "..."}`）、`LhsSingleStep_PickUp`（p.270–271）、`LhsSingleStep_PutDown`（p.273–274）。
- **选配模块与遥测**：`RobotScan`（p.134–136，返回字段 `Bacode`）、`StopScan`（p.134，`ScanerName`）、`QueryTemp`（p.140–141）、`TempSet`（p.186–187，4~105℃）、`TempStop`（p.187）、`TempAndShaker/Query`（p.436–437，`tempname`）、`TempAndShaker/IsRunningStatus`（p.453–454，`shakername`）、`HeaterShakerSet`（p.163–164，100~2000 rpm、方向 1~6）、`HeaterShakerStop`（p.164–165）、`Pcr/GetAllMethods`（p.412–413）、`Pcr/GetPcrOperation`（p.407–408）、`Pcr/OpenDoor` & `CloseDoor`（p.404–405）、`Pcr/RunMethod`（p.406–407）、`Pcr/StopMethod`（p.408–409）、`Pcr/Stop`（p.409）。
