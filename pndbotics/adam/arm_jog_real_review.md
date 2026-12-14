# Adam Pro 右肘 1° 点动

网页显示右肘实测角度、−1°、+1° 和停止。角度来自 `rt/lowstate` 的 `elbow_Right`（#27）。反馈缺失、无效或过期时显示「—」并禁用点动。默认配置自动订阅真机反馈，与其他卡片使用独立的读取通道。打开或重新打开网页即可读取角度，不会自动申请控制权。已有的隔离配置 `deploy/arm-jog-read-only.yaml` 仍可用于单独验收。显式 `dry_run` 只供离线 MCP 测试，网页不显示模拟角度。

默认 `auto` 在真实运动未启用时只读。启用真实运动时与 `real_control` 使用相同的隔离检查，只有通过既有现场许可和反馈联锁才允许点动。首次点击申请会话并等待初始保持帧，随后只提交一次相对点动。每次以驱动收到的最新有效实测角度计算目标。实测位置和速度连续稳定后才允许下一次点击。停止会取消待发点动并请求交接，软件停止不能替代实体急停。

## arm_control 作为统一执行后端的评估

现场已观察到原有 `arm_control` 能驱动机械臂。本次修复只做了离线验证，网页仍沿用原有路径。

- `set_elbow` 等动作返回 `success: true` 和 `write_confirmed: true` 只确认本次请求有首帧写入成功。写入失败时检查 `DDS_WRITE_FAILED` 和 `info.last_error`。中途写失败后不再推进目标，已建立的输出仅保持最后成功写入的位置，仍需按现场流程停止。最后一帧降增益写入未确认时不能判定停止成功。
- `get_state.joints.right_elbow` 分开报告 `measured_deg`、`commanded_deg`、`target_deg`，`error_deg` 为目标与实测的绝对差。缺失、无效或过期的反馈不提供实测角度和误差。最后一帧目标写入后，所有受控关节须在不同且递增的 LowState 样本中连续满足条件，时间跨度至少为一个控制周期，才报告 `settled: true`。
- 沿用原到位误差小于 0.5° 和现有反馈时效 250 ms。新增的到位速度判据为每秒小于 2°，由位置容差除以反馈时效得到。此判据只用于状态报告，需现场验证。反馈时效从主机接收时刻计算。反馈失效会阻止新目标并清除到位状态，不能据此推断设备已停机。

建议后续复用同一个 `ArmControlPlugin` 实例和 `adam_upper_body` 资源，由它独占写入。当前不并行接入第二个发布器。统一前仍需确认以下事项。

1. 核对首次接管的全身保持参考。现在使用启动时的 31 关节姿态，运动前姿态可能已改变。还需验证腰、头和手臂上一次的目标不会干扰点动。
2. 在同一控制权范围内读取最新实测角度、校验限位并提交相对目标，避免网页先读再写期间被其他卡片改写。保留点动的许可、互斥、失联和控制权交接保护。
3. 由现场负责人验证右肘 ±1° 的实际位移、其他关节保持、到位判据和停止交接。DDS 写入成功不能证明底层已释放控制权。故障注入仅在离线替身上执行。

## 现场依据与实现范围

现场 x86 运控板的 `/home/pnd-humanoid/Documents/pnd_sdk_python/example/low_level/` 已只读核对。

- `arm_control_example.py:56–81,87–109` 从机型配置取得关节顺序和增益，读取全身角度，再通过 SDK 初始化 `rt/lowcmd`。适配器沿用 SDK 的 31 项消息构造器、所有关节启用语义、位置保持和周期发送。每次接管的实测姿态建立全身参考，网页及真机点动接口只允许改变右肘目标。初始化 Publisher 后仍需满足联锁，才会从控制循环发送第一条保持帧。
- `arm_control_config.json:2–3,28–39,50–68` 提供周期、速度、Adam Pro 顺序和逐关节增益。已读取的文件 SHA256 为 `4c6807cfeda39ef0ded62d47c63cfb8ca3f691522a44b308312c40829f0e6b6f`。适配器直接读取该文件并核对校验和与关节顺序。与此文件不一致时，需再次审查配置及代码。运行时 SDK 版本须为 `1.0.1`。
- `arm_control_example.py:132–143` 正常退出时降手臂位置增益，之后保持阻尼发送，等待人工停流。本适配器按该时序只降低右臂位置增益，保持其余 24 关节的目标及增益，待现场负责人确认适用。到位继续使用实际角度、速度和连续稳定样本，不使用示例的内部插值结果。
- 公开 SDK 的 DDS 匹配、写入返回和 Publisher 关闭只证明本地传输状态。Workbench 单独展示现场人工释放确认。[厂商手臂控制例程](https://wiki.pndbotics.com/robot/arm_control/) · [厂商 DDS 消息定义](https://wiki.pndbotics.com/robot/dds_message/)

## 授权与正常退出

既有真机后端要求 Domain 1、`eno1`，并保持其他运动插件关闭。仅复用现场已确认的 `real_control` 部署及其 `enable_real_motion` 与 `official_sdk` 设置。以下为现有部署契约，供核对。

- `official_config` 指向容器内只读挂载的厂商 `arm_control_config.json`。
- `approval_file` 指向现场负责人管理的绝对路径。将授权文件所在目录只读挂载进容器，并与 Driver 可写目录和文件上传目录隔离。文件需为普通文件，禁止组或其他用户写入，更新时由宿主机在同一目录原子替换。
- `lease_s` 和 `motion_policy` 由现场批准。后者提供按 31 关节顺序的 `limits_rad`、相对步长、运动周期容差、反馈年龄、运动与释放期限、跟踪及保持阈值、到位位置和速度容差、稳定样本数及稳定时长。字段和单位见 `MotionPolicy`。指令速度和周期直接读取厂商配置。

当前 Driver 实例的授权编号由 MCP `info.approval_instance` 提供。批准文件的 `instance` 须与该编号一致，`expires_unix` 为有效截止时间。现场确认设备健康、开发者模式、排他控制、全身保持、反馈源时效和停流保护后，才填写 `checks` 中的 `device_health`、`developer_mode`、`exclusive_control`、`full_body_hold`、`feedback_timing` 和 `loss_of_stream_safety` 为布尔真值。许可前须审查此前绝编告警及非预期全身运动、支撑条件、独立急停和 Motus 调用入口的访问范围。

1. 写入 `decision: authorized` 只授予当次 Driver 实例的一次接管尝试。操作者点击 ±1° 才会申请会话，仍需通过反馈联锁。切换 PAC 开关或停止 RL 服务本身无法证明排他控制。
2. 工作台停止后撤销点动会话，仍继续读取反馈。正常退出先降右臂增益再等待停流，网页显示「阻尼保持中，等待现场停流」。在这个状态由现场负责人将授权文件更新为 `decision: stop_stream`，Driver 关闭 Publisher。
3. 现场负责人按厂商流程另行确认交接完成后，再填写 `decision: released`。跳过停流确认阶段无法将会话标为已释放。Driver 重启会产生新的授权编号，旧文件无法自动重用。

故障、撤销许可、设备反馈失效或 Driver 退出会停止写入，释放超期无法自动转成正常空闲。真正的断流及进程退出后保护依赖现场已确认的底层保护。首次上机需明确核对只读反馈时效、SDK Writer 表现、非目标关节一致性、实测到位和上述两阶段交接。发生故障后由现场负责人处置。软件停止不替代实体急停。

## 测试

```bash
uv run --no-project --with pytest --with numpy --with pyyaml --with websocket-client python -m pytest -q pndbotics/adam
node --test pndbotics/adam/test_arm_jog_workbench.cjs
```

SDK 测试使用替身为 `ChannelPublisher`、`Init`、`Write` 和 `Close` 提供可观察行为。测试覆盖授权隔离、31 项消息、右肘单步限制、全身保持、实测到位、退出增益、两阶段人工交接及写入失败。实际运动、固件保护与机器人端接管仍需现场签核。
