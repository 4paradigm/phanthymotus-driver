# Bumi 转腰控制卡

出厂镜像默认显示 `waist_control`。**默认仅模拟，地面站立转腰尚未开放。** 容器启动后即可查找本卡。挂载的旧配置缺少整张卡时也会加载模拟后端，已有配置显式关闭时仍保持关闭。

## 现场先点一次只读检查

把 `waist_control` 拖入画布，无需接线、改配置或输入角度。启动项目，在 `action` 选择 **check · 真机只读检查，不动作**，点击执行。通常约 3 至 4 秒，等结果出现后直接看第一行。再次点击详情按钮可以查看上次结果。请保留第一行的完整内容即可。此动作不触发转腰、回正、使能或步态切换。

- `sampled` 表示从一个 DDS 发布者采集到了状态帧。摘要给出模式、不同时间戳数量和最近的右正腰角。方向、零位、物理到位及平衡均未验证。
- `attention` 表示读到数据但存在疑点。示例包括电机状态码非零、姿态四元数异常、时间戳重复或覆盖不足。此时不展示角度。请保留状态码，不要据此自动清零。
- `unavailable` 表示无可用样本。原因可能是没有发现发布者、发现多个发布者、源切换、时钟回退或数据不完整。此时不会回填模拟目标或高层缓存角。
- `busy` 表示本卡正在执行或低层控制还未释放。`stop` 会取消检查并清理上次检查记录。只读采集不使用运动控制器，成功与否都不会开启地面站立转腰。

检查使用独立进程在厂商 DDS 域 0 发现唯一的 `RobotStatus::StatusData` 发布者，采约 1 秒，最多 1200 帧，父进程限时 6 秒。每帧包括模式、21 个关节的编号、角度、速度、状态码，以及同一条消息内的 IMU 姿态、角速度和加速度。电机数组原始时间戳单位未知，不能证明 IMU 同步。接收端间隔是本机处理样本的时间差，不能用来推断链路延迟。只使用状态消息的读取接口。采集和类型核对参考 [#448](https://github.com/4paradigm/phanthymotus-driver/pull/448)。

画布只返回摘要，`hardware_command=false`、`position_verified=false`。若 `trace_saved=true`，本次原始记录仅暂存在容器进程私有临时目录，供获准的本地排查使用。不会自动上传。下次开始检查、停止卡片或进程正常退出时清理，不需要现场人员导出。

## 在画布执行模拟动作

1. 搜索 `waist_control` 或「Bumi 转腰控制」，拖入画布，无需接线。启动项目后，在卡片的 `action` 下拉框选择本次动作。无需在添加前配置，也无需打开齿轮。
2. 选 `run`，在 `angle_deg` 输入 30，点击执行。角度相对腰部机械零位，范围为 −90° 至 90°，右转为正。模拟返回 30°。
3. 改选 `reset`，角度框隐藏。点击执行，模拟返回 0°。即使画布保留上次输入，驱动也忽略它。再次选 `run` 会按当次输入执行。

两次都应看到 `state=simulated`、`backend=simulation`、`hardware_command=false` 和 `position_verified=false`。此处的 `angle_deg` 是模拟目标，机器人不会动。旧画布若仍显示 `execute`，请刷新工具列表并重新添加卡片。旧 `config` 和 `execute` 调用返回错误，不会沿用保存的模式。

## 核对反馈

点击画布卡片右上角的详情按钮，查看上次模拟目标和腰部缓存角度，或读数不可用的原因。已有检查结果时，优先显示该次只读检查，避免混用不同来源。未执行检查时每次点击查询一次高层缓存。SDK 缺少采样时间戳，缓存读数不能证明动作已到位。

MCP 的 `info` 分开返回 `last_result` 和 `waist_feedback`。后者只读取驱动已有的高层控制器缓存。可用时列出当前 `workmode`、20 号腰关节原始弧度和按模型换算的右正角度。读不到控制器、关节编号不完整、腰关节状态码非零或数值异常时，返回 `available=false` 和原因。`start` 仅准备卡片，`stop` 会释放本卡控制进程。

[厂商 SDK](https://web.noetixrobotics.com/docs/) 的高层转向控制整机，不能用于单独设置腰角。低层接口写入全部 21 个关节，需自行承担站立平衡。本卡不在普通站立时切换控制模式或接管全身，也不会将真实动作请求降级为模拟成功。

## 本机模拟

```powershell
python noetix/bumi/waist_control.py --action run --angle-deg 30
python noetix/bumi/waist_control.py --action reset --angle-deg 999
```

以下是相互独立的 MCP 调用参数。

```json
{"name":"waist_control","arguments":{"action":"run","angle_deg":30}}
```

```json
{"name":"waist_control","arguments":{"action":"reset"}}
```

## SDK 台架后端

SDK 模式下，`run` 和 `reset` 每次执行都要由现场人员单独确认。驱动逐次检查两个动作的 `confirm` 字段，只接受布尔值 `true`，不从卡片设置继承。画布可能保留表单选择，执行后请恢复为“未确认，不执行”。该字段不能验证操作者身份。

受理后立即返回 `state=queued` 和唯一的 `action_id`。同一时间只接受一个动作。使用 `info` 可查看 `active_action_id` 和上次结果。动作完成、出错或被停止后，驱动向 Agent Core 的 `/api/acp/complete` 发送相同编号的 `completed`、`error` 或 `cancelled` 回执。收到编号只表示受理，不能据此判断腰部到位。模拟模式直接返回结果。

公开 LowController 的 [`set_joint`](noetix_sdk_bumi/src/lowcontrol_pybind.cpp#L95) 接受完整的 21 条电机命令，SDK 发送线程会持续发布。独立子进程只加载低层绑定，每次写入前向主进程的 HighController 查询模式。成功、异常或 `stop` 均结束该发送器，指令之间不持续保持。执行过程中其余 20 个关节的目标为本次动作开始时的实测位置，回执标为 `all_21_joints`。

SDK 模式用于有物理支撑、已由操作员配置为独占低层控制的台架。启用它需要 `backend: sdk`、`supported_low_level_bench: true`，同时关闭 `loco` 与 `loco_servo`，结束厂商动作并核对启用模式 `workmode=0`。低层 SDK 在动作预检通过后才初始化。插件自身不会切换厂商模式。

目标右转角取负号后写入模型的 z 向上腰轴。SDK 目标保守限制在随附 URDF 的 `±1.57 rad`，所以输入 `±90°` 时目标约为 `±89.95°`，回执标出 `model_limit_applied`。命令限速为 `20°/s`。轮询值持续 0.2 秒落在目标 1° 内才返回 `feedback_in_tolerance=true`。SDK 未提供反馈时间戳，可能重复读到同一帧，故保留 `position_verified=false`。非腰关节偏离保持位置超过 0.15 rad、原始电机错误、缺失或重复电机编号、反馈无效及超时都会结束控制。释放后的腰部位置和厂商控制模式仍需现场确认。

当前增益 `kp=10`、`kd=1` 属于待标定的台架实验值。软件验证使用 SDK 桩，真机的方向、支撑条件、增益、全身稳定性和控制释放行为均待验证。[厂商低层接口与关节范围](https://web.noetixrobotics.com/docs/en/)
