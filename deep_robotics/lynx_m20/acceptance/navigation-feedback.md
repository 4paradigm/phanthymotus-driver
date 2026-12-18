# 山猫 M20 Pro 导航任务反馈

`navigation` 沿用驱动的 `basic_server` 客户端和单点导航工具。设置 `model_variant: pro` 并启用 `basic_server` 后，在画布添加该执行卡即可单独操作。当前地图与定位状态由机器人管理。

## 操作顺序

1. 打开卡片后执行默认的「查询导航状态」，查看 `task_state` 和中文 `message`。
2. 核对当前地图、定位和目标。选择「下发单点导航」，填写地图坐标 `x`、`y`（米）和朝向 `yaw`（弧度），可填写已核实的 `map_id`。留空时使用原厂默认值 `0`。选中「确认执行」后，驱动写入一帧目标请求并返回 `state=submitted` 和 `request_id`。
3. 收到「目标已发送」后，可直接查询或取消，画布无需等待任务结果。原厂可能在任务结束后才回复目标请求。设备接收和执行进度以「查询导航状态」为准。
4. 选择「取消当前导航」后，驱动通过同一 TCP 连接发送取消请求。收到「已应答」后再次查询，确认设备报告已取消，并在现场核对机器人停止。
5. 需要重置定位时，填写机器人在当前地图中的实际位姿，选择「确认执行」后发送。通过原厂界面确认定位已恢复。

MCP 使用 `navigation` 工具，支持 `status`、`pose`、`goal`、`cancel` 和 `localize`。旧调用中的 `goal` 和 `localize` 需要补充布尔参数 `confirm=true`。自主导航默认使用平地步态和低速（`speed=1`）。使用直线导航时，默认速度沿用常速（`speed=0`）。[原厂导航协议](https://developer.deeprobotics.cn/docs/m20/interfaces/navigation/task/) · [原厂定位协议](https://developer.deeprobotics.cn/docs/m20/interfaces/navigation/localization/)

## 采集目标点坐标

在已激活的地图上，让机器人停在要记录的点位并朝向预期方向。选择「获取当前坐标」并点执行，无需填参数或确认。卡片通过 `basic_server 1007/2` 读取当前位置，定位正常时直接显示 `x`、`y`（米）和 `yaw`（弧度）。保存这三个值，之后可复制到同一地图的「下发单点导航」表单。定位丢失、坐标不完整或查询超时会显示原因，省略坐标字段。 [原厂定位协议](https://developer.deeprobotics.cn/docs/m20/interfaces/navigation/localization/)

## 回执字段

- `state=submitted` 表示驱动已将目标写入 TCP 连接。`request_id` 是报文 ID，接收和执行结果可能稍后返回。下发超时或通信错误时，先查询设备状态再决定是否重试。
- `status.last_goal` 提供驱动最近一次发出的目标回执。用 `request_id` 与目标调用的返回值对应。`reply_state=pending` 表示尚未收到对应目标回执。`received` 时可查看 `result`。`connection_lost` 表示连接已断开且未收到对应回执。该历史记录独立于状态查询本身的 `task_state`。
- `state=reported` 表示设备报告了可识别的任务状态。依次看 `task_state`、`status_code`、`vendor_error_code` 和原始 `PatrolDevice`。例如 `task_state=navigating` 表示导航中，`task_state=cancelled` 表示设备报告了取消终态。
- `state=acknowledged` 表示设备收到请求或返回操作应答，后续状态以查询为准。`state=rejected` 带设备错误码。`state=unconfirmed` 表示当前回执缺失、超时、格式异常或无法识别。
- `target_value` 是设备回传的目标点编号，单点请求通常为 `0`。状态查询反映设备当前或最近一次任务，协议没有提供全局唯一任务 ID。读取到完成状态时，`arrival_confirmed` 仍为 `false`，实际到达须结合原厂界面和现场验证。

## 实机验收

- 在 M20 Pro 验证只读查询和未确认的目标操作，记录当前地图和返回字段。执行「获取当前坐标」，与原厂地图核对 `x`、`y`、朝向和单位。
- 在现场监督下验证短距离任务的下发、导航中及完成。另起一轮，在目标回执尚未返回时发出取消，记录取消请求发出、设备应答和实际停机的时间。核对 `status` 的任务状态与 `last_goal` 回执，并保留原始报文。
- 记录固件版本、默认地图编号的实际含义、无任务时的状态，以及目标回执未到时查询返回的是当前任务还是历史终态。
