# MGI PrepALL P8

驱动通过 MCP 暴露执行卡。默认采用 fail-closed 的 `live_readonly` 模式（未配置 `PREPALL_ISW_URL` / `isw_url` 时拒绝启动，防止未配置容器误报动作完成）。

在仓库根目录安装依赖：

```sh
python3 -m pip install -r mgiteach/prepall/requirements.txt
```

显式启动内存模拟模式进行画布编排验收（服务重启后模拟状态重置）：

```sh
PREPALL_MODE=simulation PYTHONPATH=. python3 mgiteach/prepall/main.py
```

Agent Core 默认注册地址为 `https://localhost:15678`，可通过 `AGENT_CORE_URL` 指定。MCP 地址为 `http://localhost:15752/mcp`。

## 画布验证（显式 `PREPALL_MODE=simulation`）

1. 在设备卡执行 `initialize`，再用 `device_status` 查看状态。
2. 用工作台卡列出工作台，切换到 `Demo-A` 并加载 `deck-a`。另一个工作台 `Demo-B` 对应 `deck-b`。
3. 加入模拟移液、搬运或模块节点。移液卡会检查模拟台面和吸头状态，耗材搬运（`move`）与模块动作（`scan`/`heat`/`shake`）同样会检查是否已加载模拟台面，适合验证前置步骤及错误传播。

模拟节点只返回流程状态，不模拟实验数据或物理过程。结果包含 `mode: simulation` 和递增的动作序号。

## ISW 状态联调（默认 `live_readonly`）

镜像内已打包默认 `config.yaml`（`mode: live_readonly`、`timeout_s: 5`、`control_timeout_s: 30`）。由于 `deploy/service.yml` 由 Agent Core 通过 `docker compose` 拉起，部署时需在 **Agent Core 的运行环境或 compose `.env`** 中配置 `PREPALL_ISW_URL=http://<ISW_IP>:10090`（协议默认端口为 `10090`），而非宿主机临时终端；本地直接运行或自定义 compose 挂载配置文件时，也可通过 `CONFIG_PATH` 指定自定义 YAML。

`live_readonly` 与 `live` 模式发布 `prepall_device`、`prepall_worktable` 两张卡（与 `driver.yaml` 清单一致；其余三张画布占位卡仅在显式 `PREPALL_MODE=simulation` 时注册）。只读模式支持查询初始化状态、设备状态、模块模式、工作台列表、当前工作台和台面耗材，结果保留 ISW 原始字段并标记为 `live_readonly`。

## 外挂板实机部署

使用 host 网络部署驱动，并在 Agent Core 的部署环境（或 compose `.env`）中配置以下变量。ISW 地址使用从外挂板可访问的仪器 IP，例如：

```sh
PREPALL_MODE=live
PREPALL_ISW_URL=http://<ISW_IP>:10090
```

也可用挂载配置文件的 `mode` 和 `isw_url`。实机模式在设备卡提供初始化，在工作台卡提供已保存工作台切换，并保留两张卡原有的查询。切换前会检查设备空闲及目标工作台存在，并传递 `isSyncCalibrator=false`。`timeout_s`（默认 5 秒）和 `control_timeout_s`（默认 30 秒）当前均为待 P8 实机联调实测校准的初版估算值，且强制满足 `4 * timeout_s + control_timeout_s < 55`（覆盖 `switch_workstation` 最坏 4 次读 + 1 次控制，低于 Agent Core 的 60 秒同步调用超时）。控制请求若发生读超时不会自动重试，而是转为立即回读状态并返回 `state: accepted`（附 `control_timeout: true`）或 `confirmed`；`confirmed` 表示已从 ISW 读回目标状态。ISW 必须允许来自外挂板的请求来源。

移液、耗材搬运和实验模块的流程占位仅在模拟模式提供。模拟模式和实机模式由部署配置选择，画布调用不能更改连接目标。

## ISW 协议依据与返回样例

代码中的接口路径、状态码和字段名均对照《MGI PrepALL P8 IController接口协议-V16-中文.pdf》（适用 IController V1.7.0）：

- **设备状态**（`GET /v1/LhsInstrument/GetInstrumentDeviceStatus`，V16 第 217–218 页）：状态编码定义为 `100`（启动后未复位）、`200`（空闲）、`300`（运行）、`400`（暂停）、`500`（错误）、`600`（复位）、`700`（阻塞），同页返回示例为 `{"id": 0, "Status": "Idle", "IsSuccess": true, "Message": ""}`。因此初始化允许 `100` / `200` / `Idle`，切换工作台仅允许 `200` / `Idle`。注：协议第 217 页提示该接口可能阻塞。
- **初始化与状态**（`GET /v1/LhsInstrument/Initialize`、`GetInitializeStatus`，V16 第 93–94 页）：返回示例分别为 `{"id": 0, "isSuccess": true, "message": ""}` 与 `{"id": 0, "Status": true, "IsSuccess": true, "Message": ""}`。
- **工作台列表与当前工作台**（`GET /v1/DeckApi/GetAllWorkstationNames`、`GetCurrentUsedWorkstationName`，V16 第 57–59 页）：返回示例分别为 `{"id": 0, "names": ["Config5", "Config4", ...]}` 与 `{"id": 0, "usedWorkstationName": "Config1", "usedWorkstationContent": {...}}`。
- **切换工作台**（`GET /v1/DeckApi/SwitchWorkstation`，V16 第 56–57 页）：参数为 `configName` 与 `isSyncCalibrator`（“是否同步校准”，协议未展开说明覆盖方向，驱动默认传 `false` 以避免自动同步位置学习数据，实机联调时需结合现场确认），返回示例 `{"id": 0, "isSuccess": true, "message": ""}`。
- **模块模式与台面耗材**（`GET /v1/CustomSetting/GetModuleModeSetting` 第 10 页、`GET /v1/DeckApi/GetAllExperimentLabware` 第 41 页）：结果原样透传。
