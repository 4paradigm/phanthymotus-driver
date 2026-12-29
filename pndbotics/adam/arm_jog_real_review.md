# Adam Pro 右肘 1° 点动

网页显示右肘实测角度、−1°、+1° 和停止。站立模式与开发者模式互斥，默认配置不变。

## 传统站立模式（仅完成离线验证）

2026-12-14 只读核查了 Adam Pro 运控板。PndControl V1.4.0 的启动日志记录了 `StateRetargetImpl` 构造、加载 `adam_sp_pro.urdf` 和 gRPC 监听 6666。两次状态查询均返回 RL / Stop。现场日志中有进入 Stand 的记录，本次未在 Stand 下观测遥操。运控脚本和已安装的遥操工具都使用 `ROS_LOCALHOST_ONLY=1`。在本机回环上检查 ROS Domain 0 时没有发现目标话题。没有主动切换模式、启动遥操或发布命令。

| 通道 | 约束 |
| --- | --- |
| [传统 MPC](https://github.com/pndbotics/pnd_grpc/blob/master/mpc_client/proto/adam_control.proto) | 只向本机回环 6666 发送 GetControlState、GetRobotState。要求 Traditional、Stand、静止、无动作和动态站立任务。这里的 domain_id 表示运控范式，与 ROS 域分开处理。 |
| [反馈](https://github.com/pndbotics/pnd_adam_ros2_publish/blob/master/src/robot_state_subscriber/robot_state_subscriber/robot_state_subscriber_node.py) | 预期 `/adam_joint_state_publisher` 发布 `/robot_states`，类型为 `sensor_msgs/msg/JointState`。按名称提取 `dof_pos/elbow_Right`。拒绝重放、过期、无效时间戳及多源反馈。 |
| [上肢遥操](https://github.com/pndbotics/pnd_adam_ros2_publish/blob/master/src/robot_state_publisher/robot_state_publisher/robot_state_publisher_node.py) | 预期 `/adam_joint_state_subscriber` 订阅 `/joint_states`，同为 JointState。接收库含这些名称，活跃端点仍待确认。SPPRO 命令包含腰 0–2、颈 3–4、左臂 5–11、右臂 12–18、身高 19 和手指 20–31。右肘索引为 15，单位为弧度，现场限位为 [−2, 0]。 |

**部署边界**。站立后端须与厂商运控共享本机回环网络。现场运控板已有使用主机网络和 Domain 42 的 Motus Core。仅更新 Jetson 镜像无法跨机使用回环话题。后续如获准部署，需使用适配运控主机架构的驱动环境，包含 ROS 2 Humble、rclpy 和 sensor_msgs。站立实例的 MCP 只监听回环地址，不应与已有实例争用端口或重复注册同名卡片。驱动运行时无需公司公网。

**现场核验顺序**

1. 使用原有隔离配置 `deploy/arm-jog-read-only.yaml` 的插件组合，仅将 `plugins.arm_jog.mode` 选为 `standing`。保留只读，在该驱动进程启动环境使用 `ROS_LOCALHOST_ONLY=1`。Motus 的 `ROS_DOMAIN_ID=42` 保持不动。独立 ROS Context 只读时默认尝试域 0。禁止使用域 42 发送遥操命令。此路径不创建 ArmControlPlugin、LowCmd、RL 或 PAC 客户端。
2. 由现场负责人按[厂商说明](https://wiki.pndbotics.com/robot/motion_control_interface_ROS2/)确认传统站立、外部遥操接收状态及实体急停。只读核对实际 ROS 域、端点名称、QoS、反馈时间戳、速度和位置的语义，确认右肘是实测反馈。尤其需检查手指和身高是否存在、单位是否与命令一致。现场手部配置中两种手部控制均关闭，尚未取得实帧。缺项不能用示例值或零补齐。
3. 先由厂商或现场负责人确认失流后的保持、停机及交接行为，确认独占权限和调用范围。6666 状态没有明确的遥操授权位，ROS 订阅匹配也不能证明现场已许可。只有完成核验并获得许可后，才可在原 `arm_jog` 段明确指定 `upper_body_domain` 和启用 `enable_real_motion`。程序不会自行切换模式或开启接收。
4. 首次点击后才创建上肢发布器。每步从最新实测快照计算 ±1°，运动期间按厂商 100 Hz 示例发送固定目标，其他位置原样保留。下半身由厂商控制。到位使用发送后连续 3 个新样本，位置误差不超过 0.5°、速度不超过 2°/秒。反馈时限 250 ms，会话和单步期限各 3 秒。以上是离线验证的判断条件，尚需实测确认。身高和手指没有经验证的容差，变化时停流。检查网页返回值与独立实测值一致，并确认其他关节及站姿无非预期变化。
5. 网页停止会结束本次发送并销毁发布器。收到停止响应只确认软件停止输出，不代表机器人已物理停止。需要现场确认交接并结束外部接收。故障时不自动恢复发送。不可用下文的开发者模式路径替代站立控制。

离线回归见 `test_standing_jog.py`。测试执行原网页脚本，用本机 gRPC 服务检查协议，以模拟 ROS 端点检查真实后端生成的消息。未在运控板安装或运行此驱动。

## 原有开发者模式与默认读取

角度来自 `rt/lowstate` 的 `elbow_Right`（#27）。反馈缺失、无效或过期时显示「—」并禁用点动。默认配置自动订阅真机反馈，与其他卡片使用独立的读取通道。打开或重新打开网页即可读取角度，不会自动申请控制权。已有的隔离配置 `deploy/arm-jog-read-only.yaml` 仍可用于单独验收。显式 `dry_run` 只供离线 MCP 测试，网页不显示模拟角度。

默认 `auto` 在真实运动未启用时只读。启用真实运动时与 `real_control` 使用相同的隔离检查，只有通过既有现场许可和反馈联锁才允许点动。首次点击申请会话并等待初始保持帧，随后只提交一次相对点动。每次以驱动收到的最新有效实测角度计算目标。实测位置和速度连续稳定后才允许下一次点击。停止会取消待发点动并请求交接，软件停止不能替代实体急停。

## 开发者模式统一执行路径

`AdamDeviceBundle` 只创建一个 `ArmControlPlugin`。真机点动和手臂、腰、头卡片共用该实例及 `adam_upper_body` 资源。只暴露点动卡片时，驱动保留内部手臂实例，首次通过许可检查后才初始化写入器。默认只读配置维持原行为。

1. 网页的 `prepare` 在手臂锁内检查现场许可、关节状态和占用情况。已有上肢动作时拒绝接管。接管时从最新 LowState 重新建立全身保持参考，等待第一帧保持写入成功。
2. `jog` 只接受右肘 ±1°。`ArmControlPlugin.jog_relative` 在同一把锁内使用最新实测位置计算目标，核对厂商和现场限位，复用 `_stage_targets`、`_write_command` 和同一请求的首帧写入确认。其余 30 个关节的目标保持不变。网页会话持有控制权时，其他上肢入口无法改写目标。
3. `write_confirmed` 只表示本次请求首帧成功。最终目标写入后，`ArmControlPlugin` 持续检查独立递增的实测样本。到位判据同时满足手臂卡片和现场策略，网页通过 `info` 读取 `measured_deg` 和 `measured_arrival`。反馈失效、许可撤销、异常运动、租约到期或写入失败会使点动进入故障，停止输出。
4. 停止和现场交接复用下文的既有流程。交接完成前仍保持互斥，交接后普通手臂指令须先取得新反馈。网页与独立 SDK 写入器之间没有切换或回退路径。

## 现场依据与实现范围

现场 x86 运控板的 `/home/pnd-humanoid/Documents/pnd_sdk_python/example/low_level/` 已只读核对。

- `arm_control_example.py:56–81,87–109` 从机型配置取得关节顺序和增益，读取全身角度，再通过 SDK 初始化 `rt/lowcmd`。共享控制器沿用 SDK 的 31 项消息构造器、所有关节启用语义、位置保持和周期发送。每次接管的实测姿态建立全身参考，网页及真机点动接口只允许改变右肘目标。初始化 Publisher 后仍需满足联锁，才会从控制循环发送第一条保持帧。
- `arm_control_config.json:2–3,28–39,50–68` 提供周期、速度、Adam Pro 顺序和逐关节增益。已读取的文件 SHA256 为 `4c6807cfeda39ef0ded62d47c63cfb8ca3f691522a44b308312c40829f0e6b6f`。现场策略直接读取该文件并核对校验和与关节顺序。与此文件不一致时，需再次审查配置及代码。运行时 SDK 版本须为 `1.0.1`。
- `arm_control_example.py:132–143` 正常退出时降手臂位置增益，之后保持阻尼发送，等待人工停流。点动会话按该时序只降低右臂位置增益，保持其余 24 关节的目标及增益，待现场负责人确认适用。到位继续使用实际角度、速度和连续稳定样本，不使用示例的内部插值结果。
- 公开 SDK 的 DDS 匹配、写入返回和 Publisher 关闭只证明本地传输状态。Workbench 单独展示现场人工释放确认。[厂商手臂控制例程](https://wiki.pndbotics.com/robot/arm_control/) · [厂商 DDS 消息定义](https://wiki.pndbotics.com/robot/dds_message/)

## 授权与正常退出

既有真机后端要求 Domain 1、`eno1`，并保持 `hand`、`loco`、`motion` 和 `tracking_motion` 关闭。`arm`、`waist`、`head` 可共用同一控制器。仅复用现场已确认的 `real_control` 部署及其 `enable_real_motion` 与 `official_sdk` 设置。以下为现有部署契约，供核对。

- `official_config` 指向容器内只读挂载的厂商 `arm_control_config.json`。
- `approval_file` 指向现场负责人管理的绝对路径。将授权文件所在目录只读挂载进容器，并与 Driver 可写目录和文件上传目录隔离。文件需为普通文件，禁止组或其他用户写入，更新时由宿主机在同一目录原子替换。
- `lease_s` 和 `motion_policy` 由现场批准。后者提供按 31 关节顺序的 `limits_rad`、相对步长、运动周期容差、反馈年龄、运动与释放期限、跟踪及保持阈值、到位位置和速度容差、稳定样本数及稳定时长。字段和单位见 `MotionPolicy`。点动采用厂商与手臂控制器中较低的速度上限，手臂控制周期须匹配厂商配置。运动期限要覆盖原有平滑插值和实测稳定时间。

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

集成测试执行 `open` 返回的网页脚本，分别点击 +1°、−1° 和停止，验证对同一个 `ArmControlPlugin` 的调用和实测回读。另有驱动启动测试核对只创建一个 LowCmd 发布器，使用实际反馈线程和写入线程。测试使用模拟 DDS 和临时现场许可，未验证机器人硬件，真机验收由现场负责人组织。
