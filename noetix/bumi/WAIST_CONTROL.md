# Bumi 转腰控制卡

出厂镜像默认显示 `waist_control`。**默认仅模拟，地面站立转腰尚未开放。** 容器启动后即可查找本卡。挂载的旧配置缺少整张卡时也会加载模拟后端，已有配置显式关闭时仍保持关闭。

## 在画布执行

1. 搜索 `waist_control` 或「Bumi 转腰控制」，拖入画布，无需接线。启动项目后，在卡片的 `action` 下拉框选择本次动作。无需在添加前配置，也无需打开齿轮。
2. 选 `run`，在 `angle_deg` 输入 30，点击执行。角度相对腰部机械零位，范围为 −90° 至 90°，右转为正。模拟返回 30°。
3. 改选 `reset`，角度框隐藏。点击执行，模拟返回 0°。即使画布保留上次输入，驱动也忽略它。再次选 `run` 会按当次输入执行。

两次都应看到 `state=simulated`、`backend=simulation`、`hardware_command=false` 和 `position_verified=false`。此处的 `angle_deg` 是模拟目标，机器人不会动。旧画布若仍显示 `execute`，请刷新工具列表并重新添加卡片。旧 `config` 和 `execute` 调用返回错误，不会沿用保存的模式。

## 核对反馈

点击画布卡片右上角的详情按钮，查看上次模拟目标和腰部缓存角度，或读数不可用的原因。每次点击时查询一次。SDK 缺少采样时间戳，缓存读数不能证明动作已到位。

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
