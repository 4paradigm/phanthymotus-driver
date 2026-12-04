# PrimeBot Q1 Explorer Bundle

`battery` is a read-only sensor card. Add **PrimeBot Q1 Explorer Bundle → battery** on the
canvas and open its data stream to see live battery readings. From driver startup the card
publishes JSON on `/primebot_q1/battery` (`data/json`) every 0.5 s.

Readings come from `/aima/hal/bms/state` (`aimdk_msgs/msg/Bms`). The `battery` object holds:

| Reading | Field | Unit |
| --- | --- | --- |
| State of charge | `percentage` | %, the BMS remaining-capacity percentage |
| Voltage, current, output power | `voltage_v`, `current_a`, `power_w` | V, A, W; negative current is discharge |
| Battery temperature | `temperature_c` | °C |
| Remaining capacity | `remaining_capacity_mah` | mAh |
| Full cycles | `cycle_count` | count |
| Cumulative cycled capacity | `cycle_total_capacity_mah` | mAh |
| Vendor status bits | `status_bits` | raw BMS bitmask |

`info` returns the card state, output topic and latest reading. `stop` and `start` pause and
resume publishing. `battery.state` is `waiting` before the first sample, `live` while the
sample is at most 5 s old and `stale` after that; `age_s` gives the sample age.

## light 胸前灯带控制卡片

`light` 是 `actuator` 卡片，采用现有动作卡的操作下拉框、按操作显示的参数与执行按钮。
通过官方 `/aimdk_5Fmsgs/srv/LedStripCommand`（`aimdk_msgs/srv/LedStripCommand`）控制整条灯带；
接口没有灯区或单颗 LED 地址。本机已通过一次蓝色常亮（RGB 0、0、80）的现场验收，
确认该接口控制胸前灯条。操作者随后反馈卡片功能测试正常；各内置灯效未单独留存逐项记录。

卡片统一命名为 `light`，灯效操作与参数保持不变，仅暴露新工具名。
已有画布中的旧 `led` 或 `chest_led` 卡片需移除后重新添加 `light`，并恢复原参数及连接；
刷新页面只能更新选择列表，不能自动迁移已保存的旧工具名。

| 操作 | 参数 | 含义 |
| --- | --- | --- |
| `steady` | `r`、`g`、`b`，各为 0–255 整数 | RGB 常亮，映射到官方模式 255、period=0 |
| `breathe` | RGB、`period_ms`（1–65535） | 模式 254；period 是最亮到熄灭的时间，不是完整呼吸周期 |
| `blink` | RGB、`period_ms`（1–65535） | 模式 255；亮和灭各保持 period，完整循环是其两倍 |
| `effect` | `effect` 下拉框 | 内置灯效，由固件决定颜色和时序 |
| `off` | 无 | 单次发送模式 0，关闭灯带 |
| `info` | 无 | 查询服务连接和最后一次请求，不发送灯效 |
| `start` / `stop` | 无 | 准备／释放卡片连接；不发送灯效、不关灯、不恢复旧灯效 |

内置灯效包括 `green_flow`（绿色流水）、`rainbow`（彩虹）、`dancing`（律动）、
`twinkle`（星光闪烁）、`tail_increase`（尾部渐亮）、`tail_decrease`（尾部渐暗）、
`white_flow`（白色填充）、`white_on`（白色常亮）及 `white_breath`（白色呼吸）。
不暴露故障、充电或低电告警的专用模式编号，不接受任意原始模式号。

启动驱动或画布不会改变灯光。每个用户灯效请求只调用一次官方服务，既不自动重试也不循环刷新。
同步调用从入口计时，连接检查与回应等待共享 2 秒预算；厂商工作进程的服务发现、匹配与
回应等待共用不超过 1.5 秒的截止时间。进程启动和回收在后台执行，不占用同步调用等待；
回收期间显示 `connection_state=stopping`，确认旧进程退出后才允许建立新连接。
初始化或回收期间不提交／排队灯效，停止后的旧初始化不会在再次启动卡片时重新接管。
超时后不延长等待或重发，避免原先 6 秒回应等待叠加进程清理。若连接检查已耗尽预算，
本次不会提交或排队灯效。这些时限只约束请求处理，不限制 `period_ms` 或灯效持续时间，
也不用于伪造灯效完成；发送后的超时仍返回未知，`execution_confirmed=false`。
DDS 初始化期间返回 `initializing`，本次不排队；连接就绪后需重新执行。
并发请求返回 `busy`，不排队覆盖前一个请求。灯效由固件持续播放，`stop` 仅停止卡片，
不会撤销已下发灯效；需要关灯时明确选择 `off`。
按执行器生命周期协议，`start` 返回 `state=ready`、`stop` 返回 `state=idle`。
`idle` 仅表示卡片停用，后台连接回收是否完成需看 `connection_state`；连接错误见 `connection_error`。
这里的 ready 仅表示卡片已启用，不代表厂商服务已发现；DDS 状态由 `connection_state` 单独标注，
可用 `info.service_ready` 查询。生命周期操作不等待灯效响应，也不发送灯效指令。

响应的 `accepted=true` 仅在官方响应 `header.header.code=0` 且 `header.status.value=1` 时成立，
`execution_confirmed` 始终为 false。超时或发送后断线返回 `state=unknown`、`accepted=null`，
不能据此认定灯光未变，不应盲目重试。`command_sent` 是 true／false／null（不确定）三态。
`info.hardware_state.state=unknown`：没有已验证的灯带状态回读接口；
`last_request` 保留请求参数、时间和服务回执，不能作为当前物理灯效。
没有灯效完成回调、自动恢复功能或 Agent 状态钩子。

官方说明系统会在急停、故障和电源状态变化时下发指示灯效，但应用请求仍可能覆盖这些指示。
当前没有覆盖所有安全／电源状态的可靠仲裁接口，卡片不声称自动避让；这些状态期间不要执行自定义灯效。
也不要把 `off`、白灯或 `stop` 当成“交回系统控制／恢复原灯效”的接口。

官方依据：[接口说明](https://github.com/QyroTech/qyro-q1-sdk/blob/main/docs/zh/接口说明.md)、
[LedStripCommand 定义](https://github.com/QyroTech/qyro-q1-sdk/blob/main/aimdk_msgs/hal/srv/LedStripCommand.srv)。

### Try it 部署与验收

在目标 Q1 上保留运行中的 Agent Core，停止其他容器。使用本 PR 最新 bot 构建评论的 **Try it** 链接部署。
镜像按默认命令启动 Q1 驱动，使用端口 `15748` 向同机 Core 注册。在 Core Web 选择 **PrimeBot Q1 Explorer Bundle**，
应能看到 `battery` 和 `light`；添加 `light` 后即可在现场验收灯效。开发调试也使用这个标准入口。

### 本地验证

```bash
python3 -m pip install -r primebot/q1/tests/requirements.txt
python3 -m unittest discover -s primebot/q1/tests -p test_led.py -v
```

上述单元测试不连接 ROS/DDS 或机身，覆盖灯效参数、请求截止时间、后台连接生命周期、
并发与停止、不重发、标准部署入口、卡片注册和构建上下文。实际灯效测试须另行取得现场许可。

## Deployment

Deploy from the web console, which merges [the service fragment](deploy/service.yml) into the
host's Compose file. The driver uses host networking: the BMS reader runs in its own process on
DDS domain 0 with the vendor Fast DDS profile and reaches the robot network directly, while the
card publishes on domain 42 through the host's loopback profile. Core reaches the driver at
`http://localhost:15748/mcp`.

The image builds the `aimdk_msgs` package of the official PrimeBot SDK v1.1.8.0 (commit
`618d995d4362f981ab5945624f8be9343c2cb68b`), downloaded from the
[PrimeBot developer site](https://dev.primebot.com/download) and checked against its SHA-256.
Build argument `Q1_SDK_URL` points to a mirror of the same ZIP.

### 构建基础与 SDK 安装层

默认基础固定为 `bj-warehouse.tencentcloudcr.com/phanthy-motus/ros-base@sha256:82d45949e7c3fd85e6baf4a2b24b384a3ec020a5e237c5f801bc2f2269ca649f`。
标准镜像构建沿用 Dockerfile，只有显式设置 `ROS_BASE_IMAGE` 构建参数才覆盖。
该统一基础已经包含 ROS、PyYAML、Fast DDS 及构建工具；灯光使用官方 SDK 自带的
`LedStripCommand`，不需要动作卡的 `motion_msgs` 覆盖，也没有新增 SDK 或系统包。

Dockerfile 将 SDK 校验、源码和接口生成放在 builder，最终只复制 `/q1_ws/install`。
最终镜像没有 Q1 源码工作空间、build/log 或 SDK ZIP；公共基础已有的构建工具层仍会继承。
运行阶段只在依赖缺失时安装运行包，使用 `--no-install-recommends` 并清理 apt 列表。
生成的厂商接口和新增驱动文件会增加镜像大小，不以旧集成镜像的大小冒充本独立构建结果。

SDK 默认下载地址已随主仓库更新为公司 COS 中的 `q1-sdk-v1.1.8.0.zip`；
保留原 SHA-256 校验，灯光卡未修改 SDK 版本或接口定义。

To check the raw BMS message on a host connected to the Q1 with the vendor workspace sourced:

```bash
timeout 5 ros2 topic echo /aima/hal/bms/state --once
```

See the [SDK quick start](https://github.com/PrimebotTech/primebot-q1-sdk/blob/main/docs/zh/SDK快速入门与集成指南.md)
and [interface reference](https://github.com/PrimebotTech/primebot-q1-sdk/blob/main/docs/zh/接口说明.md).

## Tests

`tests/test_battery.py` runs inside the driver image with a local BMS publisher on isolated
domains 87 and 88; it needs no robot. From the repository root:

```bash
docker run --rm --network none \
  -v "$PWD/primebot/q1/tests:/work/primebot/q1/tests:ro" \
  <driver image> bash -ec 'source /opt/ros/humble/setup.bash && source /q1_ws/install/setup.bash &&
    /usr/bin/python3 /work/primebot/q1/tests/test_battery.py'
```

历史灯光验收范围见 [light 验证记录](light_validation.md)。
