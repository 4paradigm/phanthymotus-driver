# Bumi 转腰控制卡

出厂镜像默认显示 `waist_control`。**默认仅模拟，地面站立转腰尚未开放。** 容器启动后即可查找本卡。挂载的旧配置缺少整张卡时也会加载模拟后端，已有配置显式关闭时仍保持关闭。

## 现场先点一次只读检查

把 `waist_control` 拖入画布，无需接线、改配置或输入角度。启动项目，在 `action` 选择 **check · 真机只读检查，不动作**，点击执行。看到 `queued` 说明检查已开始。约 4 秒后点卡片右上角的 ⓘ，截下“上次检查”一行及完整中文提示即可。若仍显示正在采集，稍后重新点 ⓘ，无需重新执行。此动作不触发转腰、回正、使能或步态切换。

- `sampled` 表示从一个 DDS 发布者采集到了状态帧。摘要给出模式、不同时间戳数量和最近的右正腰角。方向、零位、物理到位及平衡均未验证。
- `attention` 表示读到数据但存在疑点。示例包括电机状态码非零、姿态四元数异常、时间戳重复或覆盖不足。此时不展示角度。请保留状态码，不要据此自动清零。
- `unavailable` 表示无可用样本。原因可能是没有发现发布者、发现多个发布者、源切换、时钟回退或数据不完整。此时不会回填模拟目标或高层缓存角。
- `check` 在 `x-completion` 声明 15 秒超时。受理后立即返回唯一 `action_id`，MCP 响应写出后向 Core 的 `/api/acp/complete` 回传同一编号。采到反馈和检测到异常的回调状态均为 `completed`，具体结论看 `result.state` 的 `sampled` 或 `attention`。无法采集返回 `error` 和 `unavailable`，停止取消返回 `cancelled`。回调丢失时仍可通过 `info.last_check` 读最近一次未取消的结果。
- `busy` 表示本卡正在执行其他操作。`stop` 会取消检查并清理上次检查记录。只读采集不使用运动控制器，成功与否都不会开启地面站立转腰。

检查使用独立进程在厂商 DDS 域 0 发现唯一的 `RobotStatus::StatusData` 发布者，采约 1 秒，最多 1200 帧，父进程限时 6 秒。每帧包括模式、21 个关节的编号、角度、速度、状态码，以及同一条消息内的 IMU 姿态、角速度和加速度。电机数组原始时间戳单位未知，不能证明 IMU 同步。接收端间隔是本机处理样本的时间差，不能用来推断链路延迟。只使用状态消息的读取接口。采集和类型核对参考 [#448](https://github.com/4paradigm/phanthymotus-driver/pull/448)。

画布只返回摘要，`hardware_command=false`、`position_verified=false`。若 `trace_saved=true`，本次原始记录仅暂存在容器进程私有临时目录，供获准的本地排查使用。不会自动上传。下次开始检查、停止卡片或进程正常退出时清理，不需要现场人员导出。

## 在画布执行模拟动作

1. 搜索 `waist_control` 或「Bumi 转腰控制」，拖入画布，无需接线。启动项目后，在卡片的 `action` 下拉框选择本次动作。无需在添加前配置，也无需打开齿轮。
2. 选 `run`，在 `angle_deg` 输入 30，点击执行。角度相对腰部机械零位，范围为 −90° 至 90°，右转为正。模拟返回 30°。
3. 改选 `reset`，角度框隐藏。点击执行，模拟返回 0°。即使画布保留上次输入，驱动也忽略它。再次选 `run` 会按当次输入执行。

两次都应看到 `state=simulated`、`backend=simulation`、`hardware_command=false` 和 `position_verified=false`。此处的 `angle_deg` 是模拟目标，机器人不会动。旧画布若仍显示 `execute`，请刷新工具列表并重新添加卡片。旧 `config` 和 `execute` 调用返回错误，不会沿用保存的模式。

## 核对反馈

点击画布卡片右上角的详情按钮，查看上次模拟目标和腰部缓存角度，或读数不可用的原因。已有检查结果时，优先显示该次只读检查，避免混用不同来源。未执行检查时每次点击查询一次高层缓存。SDK 缺少采样时间戳，缓存读数不能证明动作已到位。

MCP 的 `info` 分开返回 模拟结果 `last_result`、检查结果 `last_check` 和备用缓存 `waist_feedback`。仅在没有检查记录且未在检查时，备用缓存才读取驱动已有的高层控制器缓存。可用时列出当前 `workmode`、20 号腰关节原始弧度和按模型换算的右正角度。读不到控制器、关节编号不完整、腰关节状态码非零或数值异常时，返回 `available=false` 和原因。`start` 仅准备卡片，`stop` 会取消本卡检查并释放临时记录。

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

## 硬件控制边界

当前镜像只提供真机状态读取与动作模拟。没有打包腰部写入进程，也不构建 `lowcontrol_py`。旧配置若指定 `backend: sdk`，本卡只保留 `check` 检查，旧的动作请求会明确报错，其他卡片可照常启动。调整台架开关、工作模式或 `confirm` 均不能开启写入。保留在源码中的协议测试只使用注入的测试替身，没有初始化真实控制器的入口。

松延公开低层接口需要整组写入 21 个关节。启用模式无法证明有物理支撑。完成方向、关节范围、增益、稳定性、反馈时效及安全交接的受控验证前，不提供该控制功能。[厂商说明](https://web.noetixrobotics.com/docs/)
