# Bumi 固定点巡检：接线、配置与验证

适用 PR #510 当前分支。运行镜像及源提交以对应的 Build Result 为准。更新日期为 2026-12-13。真机部署和验收结果仍需对应设备的实际回执。

[返回 Bumi 驱动说明](README.md) · [PR #510 与各轮镜像构建记录](https://github.com/4paradigm/phanthymotus-driver/pull/510)

## 1. 先选对卡：这次要试哪一个

如果要试“检查机器人状态 → 在固定通道口拍照 → 判断通道是否畅通 → 保存本轮报告”，选择 **Bumi 固定点巡检 `patrol`**，完整步骤见第 4 节。

| 卡片 | 工具名 / 类型 | 输入与输出 | 适合的用途 |
| --- | --- | --- | --- |
| Bumi 固定点巡检 | `patrol` / actuator | 输入点位、本轮编号及人工或 Agent 的图像结论；输出拍照回执、检查记录和报告文件路径 | 第一次试完整的固定点巡检流程 |
| 巡逻正常基线与报告草稿 | `patrol_baseline` / processor | 输入外部已有观测及其证据；输出未发送的偏离或复核草稿 | 旧巡逻 Skill 已负责取图，只需要读取标准、整理草稿 |

这里的“固定点”指由现场人员先把机器人放到约定位置、确认视角。本卡没有自动走到点位的动作。是否正常由看到本次照片的操作员或 Agent 判断；卡片负责检查状态、绑定证据和整理报告。报告保留 `sent: false`，没有自动通知或发工单的步骤。

## 2. 看不到卡片时，先检查这里

### 2.1 核对本轮正式构建与实际运行镜像

在 [PR #510](https://github.com/4paradigm/phanthymotus-driver/pull/510) 找到最新一轮 **noetix/bumi Build Result**，核对其 Commit 与当前提交一致，再复制该轮完整镜像引用。在目标机器的部署页面或容器信息中核对实际镜像，不用历史镜像验收新提交。

Card 随 Bumi 驱动代码和镜像发布；团队清单或本文的更新不会自动更新机器人程序。PR 的代码评审、云构建、机器部署审批、实际部署和真机验收是独立阶段，按各自回执记录。

正式提交和本轮构建入口为同一原 PR；供维护者评审和现场人员按对应版本操作。无兼容机器或缺少部署回执时，先解决实际设备接入，不能据此认定已经部署。

### 2.2 默认显示固定点巡检卡

使用本版随附的配置时，`plugins.patrol.enabled` 为 `true`，`plugins.patrol_baseline.enabled` 为 `false`。驱动在线后，在 Canvas 的 Bumi 驱动分组下展开 **ACTUATOR**，搜索 `patrol`。巡检卡启动时只订阅电量和运动状态，等待显式调用 `begin` 开始巡检、`inspect` 拍照。

旧镜像 `release.261201.91046ea` 默认关闭两张巡检卡。挂载旧配置或指定 `CONFIG_PATH` 时，驱动沿用该文件里的开关。换镜像不会改写它。若没有指定路径，镜像读取 `/work/config.yaml`。请核对**该容器实际生效的驱动配置**，保留现场阈值和路径，按需调整开关。以下仅列出相关字段。

~~~yaml
plugins:
  patrol:
    enabled: true
    baseline_path: examples/patrol-baseline-bumi-fixed.json
    min_battery_percent: 20
    telemetry_max_age_s: 3
    report_dir: /opt/phanthy-motus/data/patrol
  patrol_baseline:
    enabled: false
  state:
    enabled: true
  motion_state:
    enabled: true
  camera:
    enabled: true
  vision_capture:
    enabled: true
~~~

保存后重启对应的 Bumi 驱动进程或本次测试容器，才会重新加载插件；画布上的 `start` 不能替代这一步。若修改的是容器可写层，容器重建后该修改会丢失，需要核对配置是否持久化。

本驱动默认相机配置会尝试停止并禁用宿主 `noetix-video-capture.service`。重启整个驱动涉及相机占用，应由现场负责人按本次测试安排及原服务状态处理。

**每个驱动实例只加载其中一张巡检卡。** 要试旧版 `patrol_baseline`，将 `patrol.enabled` 设为 `false`，再将 `patrol_baseline.enabled` 设为 `true`。如果两项都为 `true`，代码优先加载 `patrol`，不会再额外出现 `patrol_baseline`。旧示例 Skill 的依赖是 `patrol_baseline`，不能直接当作新版 `patrol` 的调用说明。

### 2.3 区分“驱动没有工具”和“Dashboard 没显示”

在**目标 Bumi 的 Linux 终端**执行下面的只读查询：

~~~bash
docker inspect --format '{{.Config.Image}}' embodied-noetix-bumi
docker logs --tail 120 embodied-noetix-bumi
curl -fsS --connect-timeout 5 --max-time 15 http://127.0.0.1:15704/mcp -H 'Content-Type: application/json' --data '{"jsonrpc":"2.0","id":1,"method":"tools/list","params":{}}'
~~~

这两个 Docker 命令适用于当前部署片段的容器名；现场容器名不同时，以实际记录为准。

- 日志应包含 `[bundle] PatrolPlugin loaded`；试旧卡时是 `[bundle] PatrolBaselinePlugin loaded`。还要检查后续是否有 `start() FAILED`。
- `tools/list` 的 `result.tools` 应出现 `name: patrol`，标题为“Bumi 固定点巡检”；旧卡的 `name` 为 `patrol_baseline`。
- 工具列表里没有：先查版本、实际配置、基线文件加载及启动日志。
- 工具列表里有，Dashboard 没有：再查目标 Dashboard 是否连接这台机器、Bumi 驱动向 Agent Core 的注册日志及页面工具列表。默认注册名为 `Noetix Bumi`，默认向同机 `https://localhost:15678` 注册，成功后约每 30 秒发送一次；以现场 `AGENT_CORE_URL` 为准。
- `/mcp` 是 POST JSON-RPC 接口。浏览器直接 GET 返回 404 不代表驱动失效；HTTP 200 中仍可能含 `error`，要看响应正文。

## 3. 卡片怎么连、怎么配置、机器人怎么处理

### 3.1 画布上手工连接的两条线

在目标机器的画布放入 `remote_message`、`decision_core` 和 **Bumi 固定点巡检 `patrol`**。已有等价文字触发入口时，可沿用原入口。

~~~mermaid
flowchart TB
    M["remote_message：本轮文字任务"] -->|"data/json 数据线"| C["decision_core：决策核心"]
    C -.->|"底部连接执行器端口 → 巡检卡本体"| P["patrol：Bumi 固定点巡检"]
~~~

| 从哪里连 | 连到哪里 | 怎么操作 | 用来做什么 |
| --- | --- | --- | --- |
| `remote_message` 右侧 `data/json` 输出 | `decision_core` 左侧同格式输入 | 拖普通数据线；已有触发链路时沿用原线 | 把本轮文字任务送到 Agent |
| `decision_core` **底部“连接执行器”端口** | `patrol` **卡片本体** | 从底部端口拖线，松到巡检卡上；当前界面绘为虚线 | 允许 Agent 调用巡检卡的动作 |

`patrol` 没有 DDS 输入或输出孔，第二条是工具执行器连接，不是 `decision_core` 右侧 `data/json` 输出线。仅把巡检卡摆在画布上，不能据此确认 Agent 已绑定该工具。

只试旧版时，将虚线目标换成 `patrol_baseline`。旧卡不拍照；旧流程确实由 Agent 另外调用 `vision_capture` 时，再从核心底部端口给它单独连接一条执行器线。新版 `patrol.inspect` 由驱动内部调用采集插件，不要求 Agent 另发一次拍照命令。

接线依据为已核对的 Core `9681cf4c` 的画布和工具绑定实现；现场 Core 版本仍需记录。工具列表里的 `vision_capture`、`motion_state` 是已有配套能力，`vla`、`navi` 也不是本 PR 的巡检卡。应查找工具名 `patrol`，或按旧流程查找 `patrol_baseline`。

### 3.2 哪些由驱动内部连接，照片在哪里看

`patrol` 是可调用工具，没有对外声明 DDS 输入或输出端口。让需要使用它的 Agent / `decision_core` 获得该工具的调用入口。

- `state` 提供电量，`motion_state` 提供工作模式和关节状态；巡检卡在 `start` 后自行订阅同一驱动命名空间下的电量、运动状态话题，无需在画布手工给 `patrol` 接这两路数据线。
- `camera` 提供图像，`vision_capture` 负责保存照片；`inspect` 会调用采集能力，不能用一段随手填写的路径代替它的返回结果。
- 可以把 `camera` 的 JPEG 输出接到 Monitor 检查视角和实时画面。要填写本次照片的结论，仍需打开 `inspect` 返回的那张原图，核对照片路径及采集时间。
- `capture.file_path` 是机器人或容器内的文件路径，不是自动可访问的网页链接，也不代表 Agent 已收到图像。若现场没有把该文件交给 Agent 的入口，就由操作员查看本次原图后填写 `assessment`。

默认基线是演练模板，现场先确认通道区域、固定机位和完整覆盖范围：

| 字段 | 默认值 / 含义 |
| --- | --- |
| `point_id` | `fixed-passage`，现场选定的通道口 |
| `check_id` | `clear-walkway`，检查指定通道是否连续畅通 |
| `view_id` | `bumi-front-fixed`，现场确认的固定正面视角 |
| `revision` | 默认 `fixed-point-v1`，实际以本轮 `plan` 返回值为准 |
| `mode` | `rehearsal`，当前默认演练模式 |
| `max_age_seconds` | 90 秒；照片过期、缺少有效时间或时间在未来时进入复核 |

修改点位或正常标准时，应由操作员改驱动配置指向的基线 JSON、更新版本并重启。动作参数不接受 `baseline_path` 或 `report_dir`。

### 3.3 配置分别填在哪里

| 配置位置 | 本次核对的内容 | 什么时候生效 |
| --- | --- | --- |
| Bumi 驱动实际配置 | 第 2 节 plugins 开关、baseline_path、报告目录及阈值 | 保存并重启驱动后；画布 start 不会改这些开关 |
| `decision_core` 配置 | 现场已验证能响应的模型连接；模型自主读图时另核对实际读图入口及 vision_input | 按现场配置入口保存；任务、工具和图片是否到达分别验证 |
| `patrol` 卡动作参数 | 每次选择 action，按第 4 节填写该动作的 run_id、point_id、inspection_id 等 | 本次点击“执行”或 Agent 发起工具调用时 |
| 点位基线 JSON | 点位、视角、检查项、正常标准和 revision | 操作员修改基线、更新 revision 并重启驱动后 |

保存画布，并通过项目运行入口启动本轮项目。当前界面的手动“执行”按钮在项目未运行时锁定。手动测试时，在巡检卡的 `action` 下拉框依次选择第 4 节的业务动作，填写所需字段、点击“执行”，核对调用结果。

`start/stop/info/config` 是系统动作，当前画布会从普通动作下拉框隐藏；驱动启动已执行插件 start，项目也管理相应生命周期。手动查 `info` 时可打开卡片“详情”或使用第 4.4 节 MCP 入口。下拉框没有 start/info 不代表插件缺少动作。

相机输出是 `image/jpeg`，当前 `decision_core` 的输入是 `data/json`，不能把这两个不同格式的端口直接相连当作看图方案。若希望模型自行看图，需要实际接通“把本次保存照片交给模型”的入口，并使用支持图片输入的模型，`decision_core.vision_input` 也要开启。当前 Core 默认关闭这一项；关闭时图片只以文件信息传给模型。打开开关本身不证明图片已送达。首轮可由操作员查看本次原图后填写结论。

### 3.4 机器人收到任务后怎样处理

~~~text
收到一次巡检任务
  → plan/read：取本轮点位和正常标准
  → preflight：不 ready 就返回实际原因，结束本次尝试
  → begin：创建当前 run_id 的会话
  → inspect：排队拍照，记住 action_id
  → 等待同编号 ACP 或查 info：取得本次 inspection_id 和照片
  → Agent/操作员读取本次真实照片，对照标准
  → record：提交真实判断；无法确认则 needs_review
  → finish：检查是否完整，并取得本地报告路径
  → 汇总本轮结果，再 stop 释放本卡订阅
~~~

可以在已接通的文字入口发送下面这段测试任务；它是使用提示，不会自动安装或替换旧 Skill：

> 做一次固定点通道巡检，使用已绑定的 patrol。机器人位置和视角由现场人员先确认。先用 plan/read 读取当前基线和检查项，preflight 不是 ready 就返回 reasons 并停止本次尝试。检查通过后用新的小写 run_id 开始，inspect 后等待同一 action_id 的完成结果，取得本次 inspection_id 和照片。只有看到了这张真实照片，才能填写图像结论；无法取得或看不清就说明原因并转待复核，不得补写观测。逐项 record 后调用 finish，返回实际 records、all_normal、sent 和 report_path，保存结果后 stop。本轮只做固定点采集和本地报告。

先用手动“执行”逐步跑通工具后，还要单独验证 Agent 是否收到文字任务、获得 patrol 工具并按顺序调用。手动调用成功不能直接记为机器人自主巡检成功。

## 4. 新版 patrol：照着走完一轮

以下表格中的 JSON 是工具 `patrol` 的 **arguments**。在平台的动作参数中填写对应字段，或在 MCP `tools/call` 中使用。所有调用都针对同一个正在运行的驱动实例。

| 顺序 | 要做什么 | arguments 示例 | 看到什么才继续 |
| --- | --- | --- | --- |
| 1 | 建立订阅 | `{"action":"start"}` | `state: ready` 只表示订阅已建立，还不能说明电量、相机等全部合格 |
| 2 | 读取点位列表 | `{"action":"plan"}` | 记录实际的 `revision`、`mode` 和 `points` |
| 3 | 读取检查标准 | `{"action":"read","point_id":"fixed-passage"}` | 核对 `view_id` 和 `checks`，从中取实际 `check_id` |
| 4 | 检查是否可开始 | `{"action":"preflight"}` | 必须是 `state: ready`；否则查看 `reasons` |
| 5 | 创建本轮会话 | `{"action":"begin","run_id":"pr510-20261201-01"}` | `state: active` 且 `run_id` 与本轮一致 |
| 6 | 请求拍照 | `{"action":"inspect","point_id":"fixed-passage"}` | 立即得到 `state: queued` 和唯一 `action_id`，这时照片还未确认完成 |
| 7 | 等待并核对结果 | `{"action":"info"}`，或等待同一 `action_id` 的 ACP 回执 | 本轮 `last_inspection.status: completed`，其 `result.state: awaiting_assessment`；取出 `inspection_id` 和 `capture` |
| 8 | 查看原图并记录结论 | 见下面的 `record` 示例 | 返回 `status: normal`、`deviation_report` 或 `needs_review`；以实际返回为准 |
| 9 | 保存本轮报告 | `{"action":"finish"}` | `state: completed` 且返回 `report_path`；检查 `records`、`all_normal`、`sent` |
| 10 | 结束并释放本卡订阅 | `{"action":"stop"}` | `state: idle`；先保存报告再停用，未完成的内存会话会被清空 |

每轮使用新的小写 `run_id`，最多 64 个字符，仅用小写字母、数字、下划线或连字符。用实际 `plan/read` 结果替换默认点位和检查项。

### 4.1 拍照结果要按 action_id 对上

`inspect` 的 `queued` 是排队回执，不能把它当成照片，也不要拿 `action_id` 去填 `record.inspection_id`。

直接调用 MCP 时，可在声明的 20 秒完成窗口内间隔查询 `info`。确认 `last_inspection.action_id` 等于这次请求返回的编号；不要误用上一轮的结果。

拍照期间执行 `stop` 会立即释放本卡的拍照名额，`info` 将该编号标为 `cancelled`。相机内部已开始的调用可能继续到返回，此时旧任务只发送原编号的取消回执，不会将照片写入新巡检的记录，也不会覆盖新一轮的拍照状态。重新启动后，等待遥测恢复并通过预检，再用新的 `run_id` 开始。

成功结果中需要看的字段：

~~~text
last_inspection.action_id              = 本次 inspect 返回的 action_id
last_inspection.status                 = completed
last_inspection.result.state           = awaiting_assessment
last_inspection.result.inspection_id   = 下一步 record 使用的采集编号
last_inspection.result.capture.ok      = true
last_inspection.result.capture.file_path
last_inspection.result.capture.frame_captured_at
last_inspection.result.capture.timestamp_source
~~~

若收到 `error` 或 `cancelled`，先保留失败结果并处理原因。若 ACP 没到但 `info` 已有本轮成功结果，保留 `info` 结果，同时检查 Agent Core 回调日志；不能仅因照片已保存就认定 ACP 链路成功。

### 4.2 record：用本次照片填写判断

下面是“画面完整可见且通道畅通”时的参数结构。把占位符替换为本次成功拍照返回的真实编号；`assessment` 必须按实际画面填写，不能直接照抄示例来作现场结论：

~~~json
{
  "action": "record",
  "inspection_id": "<本次成功拍照返回的 inspection_id>",
  "check_id": "clear-walkway",
  "decision": "normal",
  "assessment": "已查看本次照片，指定通行区域全段可见，通道连续畅通。"
}
~~~

| 实际情况 | decision | assessment 怎么写 |
| --- | --- | --- |
| 全部检查区域清楚可见，符合 read 的正常标准 | `normal` | 写清可见范围和符合标准的事实 |
| 清楚看见偏离，例如指定通道被箱子占用 | `deviation` | 写可见物、位置及影响；需要时选 `priority: urgent` |
| 遮挡、模糊、覆盖不完整或无法确认 | `needs_review` | 写缺少什么证据，需要谁复核 |

`inspection_id` 必须来自本轮会话；`check_id` 必须属于该照片对应点位。说明为非空单行文本，最多 480 字符。卡片自行绑定照片路径、点位、视角及时间，无需在 `record` 里另填一份外部 `evidence`。

即使输入 `decision: normal`，若照片时间缺失、过旧、在未来或状态已变化，结果也可能被转为 `needs_review`。输入的判断不能覆盖证据检查。

### 4.3 finish：完成与正常是两件事

`finish` 返回 `incomplete` 时，按 `missing_checks` 补齐检查记录；它不会把遗漏项自动记为正常。有拍照任务未完成时返回 `busy`。

返回 `completed` 后检查：

- `report_path`：本轮 JSON 文件，默认位于 `/opt/phanthy-motus/data/patrol`。
- `records`：逐项核对照片引用、时间和实际结论。
- `all_normal`：只有每项记录的 `status` 都为 `normal` 才是 `true`。
- `sent: false`：报告只保存在本地，未发送。

照片默认保存在 `/opt/phanthy-motus/data/vision_capture/photos`。当前部署片段把宿主 `/opt/phanthy-motus/data` 挂到容器同一路径。重建容器前仍需核对现场实际挂载。重复调用同一轮的 `finish` 返回同一份完成报告。

### 4.4 终端 MCP 调用示例

下面在目标 Bumi 的 Linux 终端调用 `patrol.plan`，不会发送运动指令：

~~~bash
curl -fsS --connect-timeout 5 --max-time 15 http://127.0.0.1:15704/mcp -H 'Content-Type: application/json' --data '{"jsonrpc":"2.0","id":2,"method":"tools/call","params":{"name":"patrol","arguments":{"action":"plan"}}}'
~~~

依次将 `arguments` 替换为上表相应 JSON。返回的业务结果在 `result.content[0].text` 中，该字段本身是一段 JSON 字符串；先检查顶层是否有 `error`，再看业务结果。若调用 `stop`，会真实结束本卡当前会话，应在本轮记录保存后执行。

## 5. 只试旧版 patrol_baseline 时怎么用

该卡没有 DDS 端口，不拍照、不保存本轮报告文件；输入来自已有的真实取图链路，输出是草稿对象。

1. 按第 2 节切换配置为仅启用 `patrol_baseline`，重启后确认工具列表出现它。
2. 调用 `{"action":"start"}`，再调用 `{"action":"plan"}`，记住返回的实际 `revision`。
3. 调用 `{"action":"read","point_id":"fixed-passage"}`，取得 `view_id`、`check_id` 和正常标准。
4. 对照外部取得的可靠观测。需要生成偏离或待复核草稿时调用 `prepare_report`，它只接受 `deviation`、`needs_review`，不接受 `normal`。
5. 检查草稿的 `status`、`review_reason`、`route_id`、`delivery`、`sent`；结束后调用 `stop`。

使用默认基线时，下面可以验证“缺少证据进入复核”的分支。这是功能检查，不是现场巡检结论；`revision` 应与本轮 `plan` 返回值一致：

~~~json
{
  "action": "prepare_report",
  "run_id": "pr510-baseline-review-01",
  "revision": "fixed-point-v1",
  "point_id": "fixed-passage",
  "check_id": "clear-walkway",
  "decision": "needs_review"
}
~~~

预期为 `status: needs_review`、`review_reason: missing_evidence`、`priority: review`、`sent: false`。默认演练配置的 `delivery` 为 `rehearsal_only`。

要生成有证据支持的偏离草稿，另填非空 `assessment`，可选 `priority: routine/urgent`，并提供 `evidence`：

| evidence 字段 | 从哪里取 |
| --- | --- |
| `point_id`、`view_id` | 本轮确认的实际点位、视角，与 read 一致 |
| `kind` | 与检查项 `evidence_kind` 一致；默认通道检查为 `visual` |
| `captured_at` | 可信采集结果中的真实时间，ISO 8601 且带时区 |
| `reference` | 本次可核对的图像或观测引用 |
| `observed` | 从该观测中看到的事实 |

不要把照片“保存时间”当作“源帧采集时间”，也不要为了通过检查补写当前时间。缺失或无法证明来源的时间应保留为待复核。手动表单中的 `evidence` 可粘贴 JSON 文本；报告路由只取管理员配置，不是现场输入的消息收件地址。

## 6. 常见返回与下一步

| 现象 / 返回 | 先看什么 |
| --- | --- |
| 找不到两张巡检卡 | 实际镜像、两个 enabled、驱动重启及插件加载日志 |
| 只有 patrol，看不到 patrol_baseline | 本版默认如此。试旧卡时先关闭 patrol，再开启 patrol_baseline |
| start 返回 ready，begin 却不能开始 | start 只表示订阅建立；查看 preflight.reasons |
| `low_battery` / `battery_alarm` | 当前电量和告警；默认低于 20% 阻止开始 |
| `workmode_not_walking` / `robot_is_moving` | 默认要求模式码 2，且所有关节速度绝对值小于 0.15 rad/s；由现场人员确认真实状态后再试 |
| `battery_missing_invalid_or_stale` / `motion_missing_invalid_or_stale` | 数据是否到达同一命名空间、字段是否有效、接收是否超 3 秒 |
| `joint_raw_error_...` | 记录原始关节码并复核厂商含义；历史 error=1 不应自行解释或绕过 |
| `camera_unavailable_or_stale` / `capture_failed` | 相机、vision_capture、实际帧及采集错误；文件生成不等于帧时间有效 |
| `busy`、`capture_in_progress` | 先等本轮拍照结果，按 action_id 查 info |
| `unknown inspection_id for current patrol` | 是否误填 action_id、旧轮编号，或 stop 后继续使用旧照片 |
| `needs_review` | 看 review_reason、preflight、照片源时间和覆盖范围；不能把输入 normal 当作最终结果 |
| `incomplete` | 按 missing_checks 补齐对应点位和检查项 |

## 7. 预期结果按什么顺序验证

从前往后验证。卡在哪一行，就保存该行的输入、返回值和日志，先解决这一环，再继续后面的验收。

| 顺序 | 要验证的环节 | 正常预期 | 保存什么 |
| --- | --- | --- | --- |
| 1 | 版本、配置与工具发现 | 实际镜像为本版，插件加载成功，tools/list 有 patrol | 机器人编号、实际镜像、配置、日志和工具列表 |
| 2 | 接线与项目状态 | 文字入口到核心有 data/json 线，核心底部到 patrol 有执行器线，项目已运行 | 可辨认两种连线和卡名的画布截图 |
| 3 | 任务进入 Agent | 一次文字任务被处理，Agent 获得绑定的巡检工具 | 原始任务和实际工具调用轨迹 |
| 4 | 点位与开始条件 | plan/read 对应现场标准，preflight 为 ready；start ready 不代替此项 | revision、mode、点位、视角、检查项和 preflight |
| 5 | 会话与排队 | begin 为 active；inspect 为 queued 且有唯一 action_id | run_id、begin 和 inspect 原始返回 |
| 6 | 拍照完成 | 同 action_id 的 ACP completed 或 info 成功结果，result 为 awaiting_assessment | 完成回执、inspection_id；ACP 未达要另记待查 |
| 7 | 本次原图 | capture.file_path 对应原图可打开、视角正确、源帧时间有效 | 原图、frame_captured_at、timestamp_source，记录谁实际看过图片 |
| 8 | 图像判断 | 畅通且完整可见时 status 为 normal；明确偏离为 deviation_report；看不清或证据不足为 needs_review | assessment、decision 及工具最终 status |
| 9 | 报告与文件 | finish 为 completed，report_path 文件存在；records 与原图相符；全部 normal 时 all_normal 才为 true，sent 为 false | finish 返回和实际 JSON；incomplete 时保留 missing_checks 并补项 |
| 10 | 收尾 | 保存结果后 stop 返回 idle；新一轮不用旧 inspection_id | stop 返回，下一轮使用新的 run_id |

正常、明确偏离、看不清三种用例分别记录，不把“报告生成成功”当成“现场全部正常”。旧帧、低电量和缺证据分支可先用合成或回放验证，结果单列离线验证；现场实际出现异常时保留真实原因及处理结果。

真机自测只在当前版本确实部署到对应机器人、实际运行且符合用例预期后登记。首次验收和 CTO 结论依据相应回执填写。本文的合成参数核对不能替代真实设备、时钟、图像判断和部署验收。

## 8. 对应版本的实现依据

- [默认启用开关与目录](config.yaml)
- [插件加载顺序、MCP 与注册入口](main.py)
- [新版 patrol 动作与结果](patrol_card.py)
- [基线与草稿动作](patrol_baseline.py)
- [照片时间与 ACP 回传](device.py)

画布与模型图片输入的依据：[执行器端口](https://github.com/4paradigm/phanthymotus/blob/9681cf4cf216c1b74afadce8e47229e2a3fa6cdb/agent-core/web/js/canvas.js) · [工具绑定](https://github.com/4paradigm/phanthymotus/blob/9681cf4cf216c1b74afadce8e47229e2a3fa6cdb/agent-core/src/canvas_binding.py) · [决策核心及文字入口](https://github.com/4paradigm/phanthymotus/blob/9681cf4cf216c1b74afadce8e47229e2a3fa6cdb/agent-core/src/start.py)
