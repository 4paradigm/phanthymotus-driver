# Adam Pro 点动离线测试与只读验收

当前网页和真机限制见[右肘 1° 点动](arm_jog_real_review.md)。本页保留离线测试和隔离部署说明。

## 运行路径

| 路径 | 输入与输出 |
| --- | --- |
| DRY-RUN | MCP 测试使用内存执行器。网页不显示模拟角度，禁止点动。 |
| REAL READ-ONLY | `LowStateFeedback` 接收 `rt/lowstate`。网页只显示右肘角度，其他反馈保留在 MCP `info` 中。该配置沿用第二阶段的隔离校验，运动 MCP 请求会被拒绝。 |
| 离线运动验证 | `OfflineJogController` 接受合成 `RealLowState`、独立的模拟联锁证据和人工推进的时钟。它复用 `JogActuator` 方法约定，内部仅构造 `RecordingJogActuator`。调试脚本可导出本地 JSON。 |

离线记录器及测试程序留在源码仓库。Dockerfile 将卡片、反馈、共享控制器、真实会话模块和网页打包进 Adam 镜像。离线状态机由单一调用者顺序驱动，无驻留线程、网络接口或硬件发布器。记录帧只包含位置目标，未定义 LowCmd 模式、增益或其他硬件字段。真实运动模式需要独立的设计评审。

## 真实反馈

适配器要求 31 项 `q`、`dq`、`ddq` 和 `tau_est` 全部有效，同时保留帧级 `mode_pr`、逐电机 `mode` 与 `state`、原始 `tick`、主机单调接收时间和墙钟毫秒时间。`info` 将关节的 q 转为度，速度和加速度沿用 rad/s 和 rad/s²，估计力矩用 N·m。反馈年龄从最近一次接受的样本在主机上的接收时刻计算。原始 `tick` 用于识别重复、倒序及 uint32 回绕，其时基与端到端延迟尚未确认。设备重启导致序号不连续时，需按既有生命周期重新开始读取。

缺失、过期或无效的反馈会隐藏实际位置、速度、加速度、力矩与原始状态。`info` 保留最新接受样本的时间与年龄信息，便于判断流是否停滞。原始状态码没有经过厂商故障表解码。控制权保持未验证。

## 离线策略与官方示例的差异

| 主题 | 厂商已读示例 | 本阶段的处理 |
| --- | --- | --- |
| 映射与保持 | 现场新版手臂示例选用机型配置，读取首帧全身位置并保持非手臂关节。旧全身例程的硬编码顺序不同。 | 核对 31 项顺序。每次准备都用新的完整反馈建立全身快照，单次点动仅改变选中关节的目标。同一会话内，已经点动过的关节保持上一指令目标。 |
| 到位 | `move_to()` 比较内部插值位置与目标。 | 同时要求实际位置误差、实测速度、独立反馈样本数和稳定时长满足显式测试策略。最终帧之前的反馈、重放样本及单次写入成功均不能触发到位。 |
| 保持与异常 | 示例持续发送全身目标，退出时用示例自己的降增益时序。 | 到位后的保持继续记录相同位置帧并监测全身。非目标关节位置或速度越界、目标跟踪异常、反馈失效或授权丢失都会停止记录位置目标。 |
| 停止与交接 | 示例的降增益及结束发布未提供所有权释放确认。 | 停止、释放请求和释放确认分别建模。测试替身须单独确认释放，超时或失败会锁存故障。该确认只描述测试记录器。 |

源码依据为现场 SDK 的 `arm_control_example.py:66–118,132–143` 和 `arm_control_config.json:28–39`，以及容器 legacy `/work/device.py:1659–1687,1853–1875,2006–2028`。[厂商手臂控制例程](https://wiki.pndbotics.com/robot/arm_control/) · [厂商 Adam Pro 电机顺序](https://wiki.pndbotics.com/robot/body_joint_motor/#adam-pro)

`OfflinePolicy` 要求调用方提供测试限位、速度、时限、跟踪及稳定性参数。测试所用值为合成数据。在离线报告中，指令已生成、实测已到位、正在保持及释放已确认是四个单独标志。故障之后可核验历史到位记录及当前停止状态。

## 本地验收

在仓库根目录运行：

```bash
uv run --no-project --with pytest --with numpy --with pyyaml --with websocket-client python -m pytest -q pndbotics/adam
node --test pndbotics/adam/test_arm_jog_workbench.cjs
python3 pndbotics/adam/test_arm_jog_offline.py --diagnostics > /tmp/adam-jog-diagnostics.json
```

报告生成需要 Adam 测试依赖中的 NumPy。离线 JSON 仅用于测试检查，当前网页不再加载报告。

## 分阶段现场验收

### A. 真实只读反馈

- 由现场负责人把 `deploy/arm-jog-read-only.yaml` 作为原 Adam 服务的 `CONFIG_PATH`，沿用已有隔离 Compose override，核对项目名和服务名，避免并行启动第二实例。
- 确认工作台标为「只读模式」。通过 MCP `info` 核对反馈。记录左右肘 #20/#27、颈 #15/#16 的设备映射，并检查 31 维反馈长度、实测值单位、tick 及接收时间。检查点动按钮禁用，已有测试也从 MCP 直接验证服务端拒绝运动请求。
- 在隔离测试源上分别验证缺失、过期、非有限字段和恢复。现场只检查自然出现或由负责人认可的只读测试条件。无需切换模式、断开控制网络或运行运动示例。

### B. 现场健康与支撑检查

- 现场负责人按厂商规范确认设备、物理支撑和独立实体急停可用。核查实际机型、执行器与关节映射。
- 查明或记录此前绝编告警与非预期全身运动，复核逐关节诊断和故障记录，列出各控制源及其运行状态。
- PAC 开关、RL 服务和 DDS 匹配分别记录。底层持有者及授权需独立证明。

### C. 审查保持、控制参数及失效处置

- 对照本机固件确认允许的保持策略、参与关节、运动限制、增益、保持退出与控制权交接。离线阈值仅用于测试。
- 评审独立故障检测、反馈超时、停流、异常退出、重复连接、释放未确认和实体急停等情形。为每种情形明确设备行为、责任方、终止条件与复位条件。

### D. 现场人员组织真实运动验收

- 仅在 A–C 验收签字、阻塞项关闭、另行授权并审查真实后端后，由现场人员按厂商规范制定并执行验收。逐项记录接管确认、实测到位、保持范围、停止行为及释放确认。
- 离线记录器和只读配置无法发起真实运动。

## 需要现场负责人最少确认的问题

1. 哪个只读状态能证明当前控制权持有者、准入与释放完成？多控制器同时存在时由谁仲裁？
2. 当前关节、执行器和固件对应的全身保持方式、允许参数和退出过渡是什么？是否有独立上肢通道？
3. 正常停止、停流、崩溃、断连及恢复时，底层保护何时触发，物理状态如何变化，如何确认退出？
4. 如何读取并解释逐关节故障和绝编告警？此前的异常全身运动与告警是否已经完成现场健康审查，独立实体急停如何验收？

## 第三阶段镜像与只读验收操作

本节供现场负责人执行。镜像采用 `linux/arm64`，以本次 PR 第三阶段提交为构建来源。按仓库惯例给镜像标记 `release.<构建日YYMMDD>.<提交前7位>`。构建人员记录完整 Git SHA、镜像 ID 和仓库 digest。有可用 digest 时，`ADAM_JOG_IMAGE` 使用 `<镜像仓库>@sha256:<digest>`。旧镜像标签不能确认包含第三阶段代码。构建上下文需包含 Adam 目录及复制进去的仓库 `common/`，与 `build.sh` 中 `build_context_extras` 的处理一致。使用现有构建流程时，留意脚本在配置了注册表或 Resource Center 凭据后可能主动推送或注册。

1. 从当前 Adam 容器的 Compose 标签记录原项目、配置文件及服务名。留存原镜像引用和 ID、原配置来源与内容、原 Compose 参数。确认两套镜像均已预装。回滚以当次实际记录为准。
2. 将本提交的 `deploy/arm-jog-read-only.yaml` 放在 Jetson 的独立配置路径。指向它的 `ADAM_JOG_CONFIG` 必须是绝对路径。以现有 Compose 文件为基础，在参数末尾附加 `deploy/arm-jog-acceptance.override.yml`。该 override 把 YAML 只读挂载到 `/work/arm-jog-acceptance.yaml`，并设置 `CONFIG_PATH`。核对配置为 `variant: pro`、`mode: real_read_only`，其余插件关闭。
3. 在原项目及原项目目录使用原有全部 Compose 参数，运行合并后的配置检查 `docker compose … config -q`。同时核对 `pndbotics-adam` 的镜像、只读挂载、Domain 1、最终生效 DDS 网卡 `eno1`、ROS 2 Domain 42 和 MCP 端口 `15722`。实际现场项目名、环境和基础文件由原容器记录确定。仓库中的 `service.yml` 是部署片段。
4. 在批准窗口内，只对原项目同名服务执行 `docker compose … up -d --no-deps --no-build --pull never pndbotics-adam`。合并参数中的省略部分应替换为上一步核对过的原参数及验收 override。检查该服务只有一个实例。
5. 用相同 Compose 参数查看 `docker compose … logs --since 5m pndbotics-adam`。预期出现 `DDS initialized (domain=1, iface=eno1)`、`DDS channel ready: rt/lowstate jog read-only reader`、`Bundle loaded (1 tools)` 及 `MCP server → http://localhost:15722`。出现 `rt/lowcmd writer`、`rt/handcmd writer` 或 `gRPC rl client` 表示实例未按验收配置隔离，应停止验收。注册失败时还会有 `[register] failed` 日志。仅凭订阅初始化无法证明已收到反馈。
6. 通过只读 MCP `tools/list` 确认只注册 `adam-keyboard-teleop`，Workbench 动作为 `open/info/stop`。通过 `info` 核对 `real_read_only`、tick、接收时间和真实数据，并与网页右肘实测角度比对。观察自然发生或隔离测试源产生的缺失、过期和无效状态。主机反馈年龄从 SDK 取样时刻计算，进入真实控制前还需验证 DDS 缓存和源端时间语义。
7. **回滚。** 退出验收 override，恢复当次记录的镜像、配置来源与 Compose 参数。若原镜像通过 override 固定，则恢复原 override。用同一项目和原服务名重建该服务，核对原镜像 ID、原配置、MCP 工具及服务数。回滚到原配置可能恢复旧运动卡片，应由现场负责人确认恢复条件。不要在未停用验收实例时另起一个 Driver。
