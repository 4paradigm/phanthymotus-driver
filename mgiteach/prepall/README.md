# MGI PrepALL P8

驱动通过 MCP 暴露执行卡。默认使用内存模拟器，可在没有仪器的情况下验收画布接线、节点顺序和失败处理。服务重启后模拟状态重置。页面可从设备卡和工作台卡获取状态和台面信息。

在仓库根目录安装依赖并启动。

```sh
python3 -m pip install -r mgiteach/prepall/requirements.txt
PYTHONPATH=. python3 mgiteach/prepall/main.py
```

Agent Core 默认注册地址为 `https://localhost:15678`，可通过 `AGENT_CORE_URL` 指定。MCP 地址为 `http://localhost:15752/mcp`。

## 画布验证

1. 在设备卡执行 `initialize`，再用 `device_status` 查看状态。
2. 用工作台卡列出工作台，切换到 `Demo-A` 并加载 `deck-a`。另一个工作台 `Demo-B` 对应 `deck-b`。
3. 加入模拟移液、搬运或模块节点。移液卡会检查模拟台面和吸头状态，适合验证前置步骤及错误传播。

模拟节点只返回流程状态，不模拟实验数据或物理过程。结果包含 `mode: simulation` 和递增的动作序号。

## ISW 状态联调

用 `CONFIG_PATH` 指定配置文件。在默认配置基础上将 `mode` 设为 `live_readonly`，并把 `isw_url` 改成部署环境可访问的 IController 地址（协议默认端口为 10090）。此模式发布设备与工作台两张卡，读取初始化、设备状态、模块模式、工作台列表、当前工作台和台面耗材。结果保留 ISW 的原始字段并标记为 `live_readonly`。

## 外挂板实机部署

使用 host 网络部署驱动，并将以下变量传给驱动容器。ISW 地址使用从外挂板可访问的仪器 IP，例如：

```sh
export PREPALL_MODE=live
export PREPALL_ISW_URL=http://<ISW_IP>:10090
```

也可用配置文件的 `mode` 和 `isw_url`。实机模式在设备卡提供初始化，在工作台卡提供已保存工作台切换，并保留两张卡原有的查询。切换前会检查设备空闲及目标工作台存在，保留现有校准。若返回 `state: accepted`，请继续查询相应状态；`confirmed` 表示已从 ISW 读回目标状态。控制超时后先查询仪器。ISW 必须允许来自外挂板的请求来源。

移液、耗材搬运和实验模块的流程占位仅在模拟模式提供。模拟模式和实机模式由部署配置选择，画布调用不能更改连接目标。
