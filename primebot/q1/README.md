# 启元 Q1 探索版

`battery` 是只读传感器卡。在 Motus 画布添加「启元 Q1 探索版 → battery」后，打开「查看数据流」可查看实时电池读数。驱动启动后，卡片每 0.5 秒向 Core 发布一次 JSON，默认话题为 `/primebot_q1/battery`，格式为 `data/json`。

数据来自 `/aima/hal/bms/state`（`aimdk_msgs/msg/Bms`）。画布 JSON 的 `battery` 对象包含以下字段。

| 指标 | 字段 | 单位 |
| --- | --- | --- |
| 荷电状态（SOC） | `percentage` | %，直接取自 BMS 剩余容量百分比 |
| 电压、电流、输出功率 | `voltage_v`、`current_a`、`power_w` | V、A、W，电流为负表示放电 |
| 电池温度 | `temperature_c` | °C |
| 剩余容量 | `remaining_capacity_mah` | mAh |
| 完整循环次数 | `cycle_count` | 次 |
| 累计充放电容量 | `cycle_total_capacity_mah` | mAh |
| 厂商电池状态位 | `status_bits` | BMS 原始位掩码 |

`info` 返回卡片状态、输出话题与最近读数。driver 默认持续发布电池数据，Motus 的系统动作 `stop` 和 `start` 可以暂停和恢复发布。`battery.state` 为 `waiting` 表示等待首个样本，`live` 表示样本在 5 秒以内，`stale` 表示最后读数已过期。`age_s` 给出样本年龄。 已保存的旧画布需要将 `status` 卡换成 `battery`，并将下游连接指向 `/primebot_q1/battery`。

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

本分支直接基于同事的 #584（`16e578f7d2fb2a8ac3892e22b0b58f397f90a798`），
与动作卡 #629 平行开发。标准入口仅注册 `battery` 和 `light`，不包含动作卡、状态卡、
运控消息覆盖目录或其调试入口；灯光的执行、生命周期和请求时限实现保持不变。

灯光 PR 只依赖 #584。#584 合并后，将本卡增量同步到更新的 `main`；其他功能 PR
可分别审查、合并。多个 PR 修改同一个注册入口时，合并应保留双方卡片，而不是用某个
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

## ARM64 Docker 部署

Apple 芯片 Mac 和 Linux ARM64（Jetson／板载机）使用同一套 Ubuntu 22.04 / ROS 2 Humble 驱动镜像。先启动同一台部署主机上的 Motus Core，并接通 Q1 的机器人网段。主机需要 Python 3、Docker 和 Docker Compose v2。在驱动仓库根目录运行：

```bash
python3 primebot/q1/deploy/q1.py build
python3 primebot/q1/deploy/q1.py start
python3 primebot/q1/deploy/q1.py status
python3 primebot/q1/deploy/q1.py stop
```

`build` 在首次部署或更新驱动源码时运行，生成 `primebot-q1:local`。正式使用 bot 发布镜像时，镜像标签和容器名称都保留完整 `<Version>` 后缀，例如 `primebot-q1-bot:release.261130.4323fb6` 与 `q1-driver-bot-release.261130.4323fb6`；示例版本来自历史集成构建，本独立分支应使用对应的新 bot 版本。已有 ARM64 驱动镜像时，可用 `start --image <镜像名>`。启动后，`status` 显示 Core 注册情况和最近的电池样本。看到 `registered` 和 `live` 后，在 Motus 画布添加 `battery` 卡片并打开「查看数据流」。`stop` 停止 Q1 服务，Core 继续运行。

- **Apple 芯片 Mac**使用 Docker Desktop。启动命令同时管理宿主机的 DDS 转发、容器内的 UDP 转发和 driver。见 [Mac 有线联调说明](tests/mac/README.md)。
- **Linux ARM64** 上，Core 和 Q1 driver 都使用主机网络，driver 直接通过 Q1 网段读取厂商 DDS。脚本默认读取主机的 `/opt/phanthy-motus/dds-local.xml`，并连接 `https://localhost:15678`。若本机 Core 使用 HTTP 或 XML 在其他位置，可运行 `start --core-url http://127.0.0.1:15678 --core-dds /实际路径/dds-local.xml`。团队的 Linux 部署流程也可继续使用原有 [部署配置](deploy/service.yml)。

镜像编译启元 SDK 提交 `618d995d4362f981ab5945624f8be9343c2cb68b` 的 `aimdk_msgs` 包。构建从[启元开发者社区](https://dev.primebot.com/download)下载官方 v1.1.8.0 SDK，校验 ZIP 的 SHA-256，仅将 `aimdk_msgs` 放进编译工作空间。相同 ZIP 的镜像地址可用构建参数 `Q1_SDK_URL` 指定。colcon 和 rosidl 生成消息接口，`nav_msgs`、`sensor_msgs` 是厂商包声明的消息依赖，Fast DDS 和 PyYAML 分别用于通信与加载驱动配置。机器人读取进程在域 0 使用厂商 DDS 配置，Motus 侧在域 42 使用 Core 的 DDS 配置。Core 通过 `http://localhost:15748/mcp` 访问驱动。驱动沿用 X2 的 Motus 公共运行时。[启元消息源码](https://github.com/PrimebotTech/primebot-q1-sdk/tree/618d995d4362f981ab5945624f8be9343c2cb68b/aimdk_msgs) · [X2 驱动](../../agibot/AimDK_X2/main.py)

### 构建基础与 SDK 安装层

默认基础固定为 `bj-warehouse.tencentcloudcr.com/phanthy-motus/ros-base@sha256:82d45949e7c3fd85e6baf4a2b24b384a3ec020a5e237c5f801bc2f2269ca649f`。
`deploy/q1.py build` 默认沿用 Dockerfile，只有显式传入 `--base-image` 才覆盖。
该统一基础已经包含 ROS、PyYAML、Fast DDS 及构建工具；灯光使用官方 SDK 自带的
`LedStripCommand`，不需要动作卡的 `motion_msgs` 覆盖，也没有新增 SDK 或系统包。

Dockerfile 将 SDK 校验、源码和接口生成放在 builder，最终只复制 `/q1_ws/install`。
最终镜像没有 Q1 源码工作空间、build/log 或 SDK ZIP；公共基础已有的构建工具层仍会继承。
运行阶段只在依赖缺失时安装运行包，使用 `--no-install-recommends` 并清理 apt 列表。
生成的厂商接口和新增驱动文件会增加镜像大小，不以旧集成镜像的大小冒充本独立构建结果。

当前仍使用上文经过 SHA-256 验证的官方 SDK ZIP；尚无该 ZIP 的公司 COS 地址或上传流程。
取得已发布的同字节 COS 对象后，先核对哈希，再用 `Q1_SDK_URL` 验证并更新默认地址。

在已接入 Q1 的 Linux ROS 环境加载启元工作空间后，可用下列命令核对原始 BMS 消息。

```bash
timeout 5 ros2 topic echo /aima/hal/bms/state --once
```

启元官方快速入门给出开发者模式、Ubuntu 22.04 / Humble 环境、网线直连和 BMS 读取步骤。电池消息字段与状态位可查接口手册。[SDK 快速入门与集成指南](https://github.com/PrimebotTech/primebot-q1-sdk/blob/main/docs/zh/SDK快速入门与集成指南.md) · [接口说明](https://raw.githubusercontent.com/PrimebotTech/primebot-q1-sdk/main/docs/zh/接口说明.md)

本地集成测试及真机验证范围见[验证记录](验证记录.md)。
