# Adam Pro 右臂真机点动审查

本版本包含实际 PNDbotics SDK 适配器。默认仍使用 DRY-RUN，REAL READ-ONLY 保留双臂真实反馈。REAL CONTROL 仅允许右臂 #24–#30 点动，实测到位和运动状态沿用原 Workbench 与 MCP 会话。本次通过 SDK 测试替身验证，真机运动由现场负责人组织。

## 现场依据与实现范围

现场 x86 运控板的 `/home/pnd-humanoid/Documents/pnd_sdk_python/example/low_level/` 已只读核对。

- `arm_control_example.py:56–81,87–109` 从机型配置取得关节顺序和增益，读取全身角度，再通过 SDK 初始化 `rt/lowcmd`。适配器沿用 SDK 的 31 项消息构造器、所有关节启用语义、位置保持和周期发送。每次接管的实测姿态建立全身参考，只有右臂目标可改变。初始化 Publisher 后仍需满足联锁，才会从控制循环发送第一条保持帧。
- `arm_control_config.json:2–3,28–39,50–68` 提供周期、速度、Adam Pro 顺序和逐关节增益。已读取的文件 SHA256 为 `4c6807cfeda39ef0ded62d47c63cfb8ca3f691522a44b308312c40829f0e6b6f`。适配器直接读取该文件并核对校验和与关节顺序。与此文件不一致时，需再次审查配置及代码。运行时 SDK 版本须为 `1.0.1`。
- `arm_control_example.py:132–143` 正常退出时降手臂位置增益，之后保持阻尼发送，等待人工停流。本适配器按该时序只降低右臂位置增益，保持其余 24 关节的目标及增益，待现场负责人确认适用。到位继续使用实际角度、速度和连续稳定样本，不使用示例的内部插值结果。
- 公开 SDK 的 DDS 匹配、写入返回和 Publisher 关闭只证明本地传输状态。Workbench 单独展示现场人工释放确认。[厂商手臂控制例程](https://wiki.pndbotics.com/robot/arm_control/) · [厂商 DDS 消息定义](https://wiki.pndbotics.com/robot/dds_message/)

## 授权与正常退出

从既有隔离配置复制一份现场配置，使用 Domain 1、`eno1` 并保持 legacy 运动插件关闭。由现场负责人设置 `plugins.arm_jog.mode: real_control`、`enable_real_motion: true` 和 `official_sdk`。该段包括以下字段：

- `official_config` 指向容器内只读挂载的厂商 `arm_control_config.json`。
- `approval_file` 指向现场负责人管理的绝对路径。将授权文件所在目录只读挂载进容器，并与 Driver 可写目录和文件上传目录隔离。文件需为普通文件，禁止组或其他用户写入，更新时由宿主机在同一目录原子替换。
- `lease_s` 和 `motion_policy` 由现场批准。后者提供按 31 关节顺序的 `limits_rad`、相对步长、运动周期容差、反馈年龄、运动与释放期限、跟踪及保持阈值、到位位置和速度容差、稳定样本数及稳定时长。字段和单位见 `MotionPolicy`。指令速度和周期直接读取厂商配置。

Workbench 显示当前 Driver 实例的授权编号。批准文件的 `instance` 须与该编号一致，`expires_unix` 为有效截止时间。现场确认设备健康、开发者模式、排他控制、全身保持、反馈源时效和停流保护后，才填写 `checks` 中的 `device_health`、`developer_mode`、`exclusive_control`、`full_body_hold`、`feedback_timing` 和 `loss_of_stream_safety` 为布尔真值。许可前须审查此前绝编告警及非预期全身运动、支撑条件、独立急停和 Motus 调用入口的访问范围。

1. 写入 `decision: authorized` 只授予当次 Driver 实例的一次接管尝试。还需显式发起 Workbench 会话并通过反馈联锁。切换 PAC 开关或停止 RL 服务本身无法证明排他控制。
2. 工作台停止后撤销点动会话，仍继续读取反馈。正常退出先降右臂增益再等待停流，Workbench 显示「阻尼发送中」。在这个状态由现场负责人将授权文件更新为 `decision: stop_stream`，Driver 关闭 Publisher。
3. 现场负责人按厂商流程另行确认交接完成后，再填写 `decision: released`。跳过停流确认阶段无法将会话标为已释放。Driver 重启会产生新的授权编号，旧文件无法自动重用。

故障、撤销许可、设备反馈失效或 Driver 退出会停止写入，释放超期无法自动转成正常空闲。真正的断流及进程退出后保护依赖现场已确认的底层保护。首次上机需明确核对只读反馈时效、SDK Writer 表现、非目标关节一致性、实测到位和上述两阶段交接。发生故障后由现场负责人处置。软件停止不替代实体急停。

## 测试

```bash
uv run --no-project --with pytest --with numpy --with pyyaml --with websocket-client python -m pytest -q pndbotics/adam
node --test pndbotics/adam/test_arm_jog_workbench.cjs
```

SDK 测试使用替身为 `ChannelPublisher`、`Init`、`Write` 和 `Close` 提供可观察行为。测试覆盖授权隔离、31 项消息、右臂限制、全身保持、实测到位、退出增益、两阶段人工交接及写入失败。实际运动、固件保护与机器人端接管仍需现场签核。
