# 嘈杂环境视觉呼唤：visual_call

本卡复用主仓 pose 的 `hand waving` 标签与 `gesture_start/end`，连续确认后在
机器人空闲时发送一次出厂 `wave`，发布呼唤人的画面方位，并向已接好的 TTS
提交一句简短文本。它不运行姿态模型，不做上肢镜像跟随，不自动转身或切换使能模式。

## 接线和首次启动

1. 在本目录 `config.yaml` 设置 `plugins.visual_call.enabled: true` 后构建部署。
   镜像默认关闭该插件；即使开启，bundle 重启也不会自动订阅或使能动作。
2. 保留 Bumi `loco`，需要正常的 HighController。将相机 RGB 连接主仓 `pose`。
   本实现核对的主仓基线为 `9681cf4cf216c1b74afadce8e47229e2a3fa6cdb`，不要求修改它。
3. 为 pose 设置 `action_backend=rules`、`hands=false`、`fps=12`、
   `publish_keypoints=full`、`publish_bbox=true`、`publish_gesture_events=true`，
   `gesture_whitelist=["hand waving"]`。若显式启用静态举手，将 `raising hand` 加入上游白名单。
   `rules` 复用已有骨架几何能力，不额外加载动作或手部模型。
4. 将 pose 的逐帧 `I/poses` 连接 visual_call。可同时连接同实例 `I/poses/gesture`；
   只有 pose 口时按真实后缀规则推导 gesture 口。不能只接手势口。
   画布可发送 `input_topic` 或 `input_topics`；两个话题连线顺序不限，跨实例配对会报错。
5. visual_call 的 `/{namespace}/visual_call/response_text` 连接主仓 TTS，TTS 的
   `/{namespace}/visual_call/response_text/tts` 连接 Bumi speaker。先启动这条音频链路，
   再启动 visual_call。文本 JSON 为 `{"text":"你好…","event_id":"…"}`。
   保持 speaker 的音频输入固定；不要用本卡重绑或抢占已有对话播放。
   events 与 response_text 两个 publisher 均使用 RELIABLE，兼容要求 RELIABLE 的下游；
   pose 与 gesture 两个 subscription 保持 BEST_EFFORT，匹配现有姿态流。
6. 可向下游连接 `/{namespace}/visual_call/events`。仅 `event=call_detected` 是呼唤事件，
   priority=1；状态变化、忽略和应答进度为 priority=0。不要把 events 口接到 TTS。
7. 启动后先在新鲜画面中观察到至少 `release_s` 的中性/无手势状态，再挥手。
   若在启用前已经持续挥手，应先放下手再重新呼唤。

## 配置

所有字段支持 `configSchema` 表单，`dispatch("config", {字段:值})` 或
`dispatch("config", {"config": {字段:值}})`。重复字段、未知字段、NaN/Infinity、
错误类型、非法联合范围整批拒绝；成功更新清空确认并取消尚未提交的应答。
下面默认值是初始设置，未经实验室距离/识别效果标定。

| 字段 | 默认值 | 作用 |
|---|---|---|
| allow_static_raise | false | 默认只认 `hand waving`；静态举手必须显式开启。 |
| min_confirm_frames | 6 | 同人同手势连续确认帧数，最小 2，最大 120。 |
| min_confirm_s | 0.8 | 确认的发布时间跨度和本地经过时长均需达标，0.2–10 s；同时满足帧数门限。 |
| confidence_threshold | 0.75 | 真实 `activity_score` 门限，0–1。几何分数不是意图概率。 |
| posture_confidence_threshold | 0.6 | 只接受达到门限的 standing，0–1。 |
| keypoint_confidence_threshold | 0.5 | 肩、髋、双腕均需可见，0–1；缺点不猜测。 |
| max_center_drift | 0.1 | 确认期间中心相对起点允许的归一化位移，0–2。 |
| cooldown_s | 8 | 全局冷却，0–300 s；换人/换 ID 也不能绕过。 |
| release_s | 0.5 | 新鲜逐帧流必须观察到的手势释放时长，0.1–10 s。 |
| bbox_height_ratio_min/max | null/null | 两者均为 null 表示关闭；启用须满足 `0 < min < max <= 1`。 |
| image_height_px | 480 | pose 输入图像高度，1–16384 px；Bumi 当前 RGB 为 640×480。更换输入必须同步配置。 |
| response_text | 你好，我看到你啦！有什么可以帮你？ | 非空、最多 120 字符，提交给已有 TTS。 |
| response_action | wave | 首版唯一合法动作；没有 nod 接口。 |
| stale_timeout_s | 0.75 | pose 发布时间/本地接收过期门限，0.1–10 s。 |
| max_frame_gap_s | 0.25 | 逐帧发布时间或本地接收间隔超过它即清空连续证据，且不能大于 stale_timeout_s。 |
| future_tolerance_s | 0.2 | 允许的发布时间超前量，0–1 s；跨主机时需时钟同步。 |

人体框比例是 `(bbox[3]-bbox[1])/image_height_px`，不是米。请在固定镜头与安装位上，
用不同身高人员在 1.5、2、3、4 米处取样设置范围，另测范围外样本；没有统一的“人体框=距离”常数。更改镜头/输入分辨率后需重新标定。

## 输入、状态与输出

实际输入均为 `std_msgs/msg/String`：

- pose JSON：`timestamp`（Unix 秒、结果发布时间）、`count`、`persons[]`。
  每人使用 `id`、`position=[x,y]`、`posture`、`posture_confidence`、
  `activity`、`activity_score`、`keypoints`（full 三元组，COCO-17）、可选 `bbox`。
  没有 `person.confidence` 或米制 `distance`；缺少必要证据时不触发。
- gesture JSON：`event=gesture_start/gesture_end`、`gesture`、`track`、`t`。
  允许事件口正常静默；`gesture_end` 可没有 position/score。
  start 必须与同人同标签的有效 pose 发布时间匹配（上游 t 舍入至毫秒）；
  只收到 start 不能代替持续姿态帧，也不能恢复已过期状态。

业务状态为 `idle -> confirming -> triggered -> cooldown -> idle`，过期进入 `stale`。
同人/同手势连续帧和持续时长均达标，且新鲜配对 gesture_start 存在时才能响应。
出现丢帧间隔、标签切换、缺点、低分、典型双臂伸展、明显位移、非法或重复/倒序
发布时间，均不能继承旧确认。两名确认合格者同时出现时以 ambiguous_callers 暂缓。
断流只由逐帧 pose 判定，手势口静默不是断流。定时器只使数据过期，不增加确认帧数。
冷却后必须观察到释放再重新确认；持续挥手不会周期性重触发。

生命周期在 dispatch 返回的 `state=idle/running/stopping/error` 中单独报告。
所有 dispatch 返回普通字典，由 bundle HTTP 层统一包装 MCP content。
info 还报告配置、实际 topic_in/out、counters、last_event 和以下边界字段：

```json
{
  "freshness_scope": "pose_publication_and_local_receipt_only",
  "capture_delay_checked": false,
  "distance_mode": "bbox_ratio"
}
```

未开启框筛选时 distance_mode 为 disabled。当前主仓丢弃了图像 header，pose 的 timestamp
是结果发布时间。本卡可以拦截 pose 断流、接收超时、过期/未来/重复/倒序发布时间，
**不覆盖上游相机采集延迟或重新打上新时间戳的旧图像**。不能将当前时间字段说成采集时间。
静态举手默认关闭；显式启用后，外观相同的单臂伸展仍可能被当成举手，需另行验收。

events 的 JSON 字段：schema=`bumi.visual_call/1`，event、priority、status、reason、event_id、
track_id、gesture、position、horizontal_offset、offset_convention、timestamp、
source_timestamp、freshness_scope、capture_delay_checked、response。timestamp 是本卡事件
发布时间，source_timestamp 是上游 pose 发布时间。没有人物的状态事件关联字段为 null。
horizontal_offset 来自 position[0]，`image_center_0_right_positive`，范围 -1–1，
不冒充机器人坐标系方位角。response 含 action、action_status、command_sent、speech_status。

只有 SDK 已发送并接受/观察到动作开始时，才提交一次文本；speech_status=`submitted`
只表示文本已发布。上游没有本次文本的播放/听到回执或按 event_id 撤销接口；
本卡不报告 completed，不在未知接收状态下重试文本或挥手。

若现场出现“只挥手、不说话”，先检查两处：文本 publisher 与 TTS subscriber 的 QoS
是否兼容、话题是否实际匹配；以及等待动作模式反馈期间 pose 是否超过 stale_timeout_s。
try_visual_greeting 最多等待 3 秒确认模式，期间 watchdog 仍检查 pose；若超过默认 0.75 秒，
会取消尚未提交的文本，也不发布 call_detected。已发出的 wave 自然结束，事件保留
status=stale、response.command_sent=true、speech_status=cancelled 供排查。
这是保留的过期保护行为，不通过放宽默认超时掩盖断流。

## 忙碌和停止

视觉回应只能在现有 walking workmode=2，且 move/rotate/servo/示教/其他动作均空闲时
取得共享执行权。servo 即使 paused 但仍在运行也按占用处理。拒绝时记录 robot_busy /
robot_not_ready，不调用普通语义动作里的自动准备/抢占路径。已有各 actuator 的
inputSchema.x-resource 一并补齐；标签不能代替实际共享仲裁。

stop 首先禁用回调和新任务，取消未提交的动作/文本，再移出 executor 并调用
node.destroy_node()；自有线程在状态锁外回收。并发和重复 stop 不会重复销毁。
若有尚在创建/清理的节点或未退出 SDK 调用，诚实报告 stopping，后续 info/stop 跟进，
不遗失句柄。移出 executor 失败时仍销毁节点；销毁失败保留引用供重试。
已发送的单次 wave 自然结束，不自动 reset，也不停止全局 TTS/speaker。
如厂商 wave 执行后仍停留在语义动作模式，需操作者确认动作完成后按已有
semantic_action.reset 流程回到 walking；本卡不会猜测物理动作完成。

## 离线测试

在驱动仓根目录、已安装 pytest/PyYAML 的 Python 环境执行：

```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python -m pytest noetix/bumi/tests/test_visual_call_contract.py noetix/bumi/tests/test_visual_call.py -q
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python -m pytest noetix/bumi/tests tests/test_bumi_bundle.py tests/test_bumi_loco_servo.py tests/test_bumi_camera_specs.py tests/test_dockerfile_copies.py -q
```

测试使用 fake 时钟、ROS 和 SDK；不下载模型、不连接真机、不发真实 HTTP。
通过表示规则、仲裁、调用次数和释放语义正确，不能代替真实视觉准确率、距离覆盖或音效证据。

## 实验室 Bumi 真机验收表

以下均为待执行步骤，离线单测不填写真机“通过”。保存配置、视频、事件和 SDK/音频日志。

| 项目 | 实验步骤 | 通过标准 |
|---|---|---|
| 初始条件 | 监督人员确认站姿与动作空间，walking=2；连接 pose、TTS、speaker，启用 visual_call。 | 无新调用/动作；先观察 release_s 的中性画面才允许确认。 |
| 1.5–4 米覆盖 | 固定相机，在 1.5/2/3/4 m 各用至少 3 名不同身高人员，每人明确挥手 10 次，保留日志。 | 记录每个距离/人员的触发率、确认延迟与漏触原因；阈值由实测冻结，不以 bbox 推断米数替代测量。 |
| 框比例标定 | 同时记录各距离 bbox 高/图高，在范围外做对照，设置比例上下限后复测。 | 配置名和日志均为比例；清楚记录不同身高带来的距离近似误差。 |
| 礼仪与语音 | 单人确认达标，观察一次 SWING、DEFAULT 边沿和一条 response_text。 | 一次 wave、一句短答；事件偏移方向与画面一致；状态只报 submitted。实际是否听见另由验收人员记录。 |
| 防误触 | 每类至少 30 次：普通路过、静态单臂伸展、双臂伸懒腰、抓头/擦脸、短暂抬手、单帧遮挡。 | 默认 allow_static_raise=false，无动作/文本；保存负样本和实际误触数，不以配置阈值代替视频证据。 |
| 全局冷却 | 持续挥手超过两倍 cooldown；换人、换 track 重复；再释放并重挥。 | 持续手势不重复；冷却和释放条件都满足后才再次响应。 |
| 多人 | 两人同时挥手，再只保留一人重新完整确认。 | 同时满足时 ambiguous_callers；不把两人的证据拼成一次呼唤。 |
| 忙碌仲裁 | 分别在导航 servo（含 paused）、move、rotate、示教、人工语义动作期间挥手。 | robot_busy/robot_not_ready；无抢占、自动使能或模式准备；结束后重新释放/确认才能响应。 |
| 断流与恢复 | 确认中断开 pose 数据流超过 stale_timeout_s；单独保留事件口，随后恢复。 | stale、计数清零、无旧确认触发；中性释放后才可重新确认。 |
| 时间异常 | 测试代理注入旧/未来/重复/倒序 pose 发布时间；另记录相机采集延迟属于本版未覆盖范围。 | 对注入异常拒绝触发，边界字段始终 capture_delay_checked=false。 |
| 停止与重启 | 确认中、SDK 发送前、wave 已发送后三个窗口执行 stop，并重复 stop、重启服务。 | 无新增动作/文本；已发送 wave 自然结束；无悬挂订阅/自有线程，节点销毁计数正确；重启不自动使能。 |
| 回归 | 恢复正常导航、显式语义动作、麦克风、相机及原有语音链路。 | 与本卡无关的功能正常；本卡停止不停止共享模型或音频插件。 |
