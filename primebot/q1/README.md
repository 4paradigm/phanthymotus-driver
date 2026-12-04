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
内部 Python 模块和调试入口继续沿用 `led.py`、`deploy/led_debug.py`，不影响公开卡片名称。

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

### LED 独立调试与仓库依赖

Q1 基础驱动 #584 已合并；本分支已同步包含该 PR 的主仓库 `main`（`1fda6b72`），
与动作卡 #629 平行开发。标准入口仅注册 `battery` 和 `light`，不包含动作卡、状态卡、
运控消息覆盖目录或其调试入口；灯光的执行、生命周期和请求时限实现保持不变。

灯光 PR 不依赖尚未合并的 #629 或 #636，可独立审查、合并。多个 PR 修改同一个注册入口时，合并应保留双方卡片，而不是用某个
分支的整个文件覆盖另一方。分支独立不等于运行隔离：标准驱动仍沿用端口 15748、
同一 Core 注册及电池话题，不能与另一完整 Q1 驱动直接并行运行。

机身调试入口 `deploy/led_debug.py` 只注册 `light`，默认端口 `15760`、
注册标识 `primebot-q1-led-debug`、显示名称“启元 Q1 灯光卡调试”。
不注册 `preset_postures`、`loco` 或状态卡，不改变共享驱动的端口与注册。
该卡没有 DDS 输出，独立入口不创建 Core DDS 上下文；厂商接口使用自己的进程和官方 Fast DDS 配置。
**同一台机器人只能保留一个可调用的灯光控制实例。** 本分支的标准入口 `main.py` 已包含
`light`，因此不得与 LED 调试入口同时运行。若标准驱动已经提供 `light`（或旧名 `led`、`chest_led`），
必须先停止该标准驱动，再启动调试容器；需要保留标准驱动其他卡片时，应直接使用其中的灯光卡，
不要另启调试实例。仅对卡片调用 `stop` 不会移除其可调用入口，不能作为两个实例并行的隔离措施。

并行调试仅适用于共享驱动尚未提供任何灯光卡的情况。启动前必须检查共享驱动的 `tools/list`、
Core 注册及其他控制应用，确认不存在另一套灯光控制入口；端口不同并不能隔离同一条物理灯带。
本文没有提供跨进程仲裁，部署检查不能替代后续升级时协调灯光实例的启停。

bot 标准镜像同时打包上述独立入口和配置；默认仍启动 battery + light。
只运行灯光卡时，直接使用 bot 的完整来源镜像，并通过启动命令选择镜像内的独立入口，
不需要本地重建、重新打标签或挂载／覆盖 Python 源码。镜像和容器保留同一个完整 Version：

```bash
Q1_LIGHT_VERSION='<bot提供的完整Version>'
Q1_LIGHT_IMAGE="bj-warehouse.tencentcloudcr.com/phanthy-motus/drivers/primebot/q1:${Q1_LIGHT_VERSION}"
docker pull "$Q1_LIGHT_IMAGE"
docker run -d --name "embodied-primebot-q1-light-PR641-${Q1_LIGHT_VERSION}" \
  --network host --ipc host --restart always \
  --log-driver local --log-opt max-size=10m --log-opt max-file=3 \
  -e AGENT_CORE_URL=https://<Core地址>:15678 \
  -e CONFIG_PATH=/work/primebot/q1/deploy/led_debug.yaml \
  -e ROS_LOG_DIR=/tmp/q1-light-ros-logs \
  --tmpfs /tmp/q1-light-ros-logs:rw,nosuid,nodev,mode=1777,size=16m \
  -e FASTRTPS_DEFAULT_PROFILES_FILE=/opt/phanthy-motus/dds-local.xml \
  -v /opt/phanthy-motus/dds-local.xml:/opt/phanthy-motus/dds-local.xml:ro \
  "$Q1_LIGHT_IMAGE" /bin/bash -c \
  'source /opt/ros/humble/setup.bash && source /q1_ws/install/setup.bash && exec /usr/bin/python3 /work/primebot/q1/deploy/led_debug.py'
```

该方式运行未经改写的 bot 镜像，只有启动入口不同；独立实例的 tools/list 只应有 light。
部署记录需核对镜像 ID、RepoDigest、完整来源标签、源提交和容器的 restart=always，
并确认宿主机 Docker 已启用开机启动。只读检查不发送灯效，实际灯效由现场人员验收。
历史 `Dockerfile.led-debug` 仍可用于开发覆盖层，但此类本地构建必须明确标记为派生镜像。
只有满足上述单实例条件才可启动。`CONFIG_PATH` 可指向自定义端口配置。
正式统一部署前必须先停止独立 LED 调试容器，再启动含 `light` 的标准 Q1 入口。

灯光历史现场验收见 [验证记录](验证记录.md)。历史集成镜像与本独立分支应分别记录，
不能用旧镜像验收代替新镜像部署验证。本次分支整理没有重新部署或下发灯效。

### 本地验证

```bash
python3 -m pip install -r primebot/q1/tests/requirements.txt
python3 -m unittest discover -s primebot/q1/tests -p test_led.py -v
```

上述单元测试不连接 ROS/DDS 或机身，覆盖灯效参数、请求截止时间、后台连接生命周期、
并发与停止、不重发、标准／独立入口和构建上下文。实际灯效测试须另行取得现场许可。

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
