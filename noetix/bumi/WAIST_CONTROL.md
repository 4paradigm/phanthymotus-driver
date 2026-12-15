# Bumi 转腰控制卡

`waist_control` 是单独调用的执行器，无需连接数据线。角度是相对腰部机械零位的绝对目标，范围为 `[-90, 90]` 度，右转为正。卡片设置提供 `run`、`reset` 两种模式。设置保存后点击 `execute`，`run` 执行 `angle_deg`，`reset` 回到零位并忽略角度，包括未填或无效的角度值。`start` 只准备卡片，`stop` 释放本卡持有的控制进程。

## 在画布试用

1. 在画布搜索 `waist_control` 或「Bumi 转腰控制」，将卡片拖入画布，无需连线。打开齿轮，将 `mode` 选为 `run` 并保存。设置在下一次执行时生效。
2. 在执行面板填写 `angle_deg=30` 并执行，核对结果为 30°。再把 `mode` 改成 `reset` 并保存，保留原输入再次执行，核对结果为 0°。

出厂配置默认显示这张卡，两次执行都应返回 `backend=simulation` 和 `hardware_command=false`。模拟只计算结果，机器人不会动作。旧配置完全缺少转腰卡时也默认使用模拟。已有的转腰配置保持原样，包括显式关闭。

## 在本机试用

在仓库根目录运行以下命令。回执的 `backend` 为 `simulation`，`hardware_command` 为 `false`。

```powershell
python noetix/bumi/waist_control.py --mode run --angle-deg 30
python noetix/bumi/waist_control.py --mode reset --angle-deg 999
```

模拟模式也支持通过 MCP 依次调用以下操作。

```json
{"name":"waist_control","arguments":{"action":"config","mode":"run"}}
{"name":"waist_control","arguments":{"action":"execute","angle_deg":30}}
{"name":"waist_control","arguments":{"action":"config","mode":"reset"}}
{"name":"waist_control","arguments":{"action":"execute"}}
```

## SDK 台架后端

SDK 模式下，`run` 和 `reset` 每次执行都要由现场人员单独确认。驱动逐次检查 `execute` 的 `confirm` 字段，只接受布尔值 `true`，不从卡片设置继承。画布可能保留表单选择，执行后请恢复为“未确认，不执行”。该字段不能验证操作者身份。

受理后立即返回 `state=queued` 和唯一的 `action_id`。同一时间只接受一个动作。使用 `info` 可查看 `active_action_id` 和上次结果。动作完成、出错或被停止后，驱动向 Agent Core 的 `/api/acp/complete` 发送相同编号的 `completed`、`error` 或 `cancelled` 回执。收到编号只表示受理，不能据此判断腰部到位。模拟模式直接返回结果。

公开 LowController 的 [`set_joint`](noetix_sdk_bumi/src/lowcontrol_pybind.cpp#L95) 接受完整的 21 条电机命令，SDK 发送线程会持续发布。独立子进程只加载低层绑定，每次写入前向主进程的 HighController 查询模式。成功、异常或 `stop` 均结束该发送器，指令之间不持续保持。执行过程中其余 20 个关节的目标为本次动作开始时的实测位置，回执标为 `all_21_joints`。

SDK 模式用于有物理支撑、已由操作员配置为独占低层控制的台架。启用它需要 `backend: sdk`、`supported_low_level_bench: true`，同时关闭 `loco` 与 `loco_servo`，结束厂商动作并核对启用模式 `workmode=0`。SDK 模块到首次 `execute` 才初始化。插件自身不会切换厂商模式。

目标右转角取负号后写入模型的 z 向上腰轴。SDK 目标保守限制在随附 URDF 的 `±1.57 rad`，所以输入 `±90°` 时目标约为 `±89.95°`，回执标出 `model_limit_applied`。命令限速为 `20°/s`。轮询值持续 0.2 秒落在目标 1° 内才返回 `feedback_in_tolerance=true`。SDK 未提供反馈时间戳，可能重复读到同一帧，故保留 `position_verified=false`。非腰关节偏离保持位置超过 0.15 rad、原始电机错误、缺失或重复电机编号、反馈无效及超时都会结束控制。释放后的腰部位置和厂商控制模式仍需现场确认。

当前增益 `kp=10`、`kd=1` 属于待标定的台架实验值。软件验证使用 SDK 桩，真机的方向、支撑条件、增益、全身稳定性和控制释放行为均待验证。[厂商低层接口与关节范围](https://web.noetixrobotics.com/docs/en/)
