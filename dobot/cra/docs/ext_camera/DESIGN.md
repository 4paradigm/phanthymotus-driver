# 越疆 CR3A 外接相机卡完整设计

[交互原型](index.html) · [验收用例和实测记录表](ACCEPTANCE.md) · [快速开始](README.md)

**目标**　在画布中拖入一张 `ext_camera` 就能选择相机和一路图像。需要同时看彩色和深度时，再拖入同一工具。保留 RM75 的主卡、实例齿轮、详情和单路查看器。采集只依赖相机，不需要配置机械臂 IP，不发运动或夹爪指令。

**交付范围**　本目录提供离线交互、界面依据和接入规范。下文所有设备 ID、图像、响应和计数示例均为模拟。[驱动实现](../../EXT_CAMERA.md)已在模拟设备和 Jetson 隔离环境验证。本期不做拍照、录像、点选测距、手眼标定、抓放和多画面拼接。

| 依据 | 结论 | 适用边界 |
| --- | --- | --- |
| 已有画布 | 多实例配置、画布启停、一个输出口、详情、按话题放大、JPEG 和深度渲染 | 标准详情没有独立的相机诊断区。原型的单路启停、显式修复、清图和计数在卡外演练 |
| 已有驱动 | [RM75 相机插件](../../../../realman/rm75_6f_v/camera.py) 可参照。[CRA 清单](../../driver.yaml) 含 `joints`、`joint_move`、`teach`、`model` 和 `ext_camera` | 海康需要单独的 SDK 适配，不能照搬 RealSense 的设备路径、红外索引、模式、帧率 |
| 已有 USB 记录 | 腕部 MV-DB02SNU，Jetson Orin NX，Ubuntu 22.04.5、aarch64、L4T 36.4.3。初测 `480M`，Jetson 复测三次均为 `5000M` | 隔离容器仅映射一台 `2bdf:0001`，SDK 实测输出 1536 × 1280 彩色和 C16 深度 |
| 已实现并验证 | 海康设备发现、实例绑定、按物理设备复用、格式转换、故障诊断和恢复 | ARM64 SDK 与本地 ROS 2 双路通过，现场网络及超时阈值待测 |
| 待实测 | 正式画布、断线重插、持续帧率、已知距离、IR 侧别、时间和配准 | 已有隔离测试记录跳帧，现场服务保持原版本 |

## 1. 用户怎么操作

![左侧为 RM75 原卡，右侧为原画布按拟议 CR3A 字段生成的卡。设备均为模拟。](images/card.png)

**主卡**　桌面抽检尺寸 260 × 95 CSS 像素。传感器标识、工具名、驱动名、齿轮、详情、移除、查看数据流、右侧一个图像输出口均走通用画布。无输入、执行按钮、手动填写实例名、通道开关或单独重试按钮。长驱动名沿用截断规则。拖卡头移动卡，点击头部按钮不触发拖动。

![左侧为 RM75，右侧为 CR3A，使用同一画布表单。截图选中了 depth。](images/config.png)

**齿轮**　按原表单顺序显示 `Instance Config: ext_camera`、工具说明、海康相机下拉框、`channel` 下拉框与帮助、取消和保存。原型中的 SIM 编号只为区分两台同型号设备。

| 动作 | 可见结果 | 保存与采集 |
| --- | --- | --- |
| 停止状态拖入 | 出现新实例和一个输出口，齿轮可点 | 新 ID，默认 `rgb`，首次设备可空。无会话 |
| 齿轮选设备、选通道 | 设备项显示型号和稳定 ID。通道沿用原始枚举值 | 选择过程不替换实际订阅。取消或关闭不提交 |
| 保存后重开齿轮 | 只回显该实例的值。再次保存相同值无副作用 | 只更新配置。启动前不采集。离线设备仍保留原值 |
| 开启智能控制 | 项目进入启动流程，运行中或项目状态未知时禁止编辑 | 先恢复实例配置，再按实例启动。等待有效新帧 |
| 点详情 | 看到描述、驱动、输出 Topics 和 Input Schema | 仅查询，不能据此判断帧是否新鲜 |
| 点查看数据流 | 右侧显示当前话题、格式、一路画面。点另一卡切换 | 只切换查看对象。关闭右栏不会停流 |
| 停止智能控制后换路 | 重新选 `depth` 并保存。核对输出格式、连线，再启动并重新打开查看器 | 停止项目作用于全部实例。旧查看器在现有画布上可能保留原订阅 |
| 停止后移除 | 移除当前卡和相应连线 | 只清理该实例的订阅。删除配置与停流分开处理 |

![同一模拟设备上两张卡运行，右栏只显示 B 的深度。下方区域为测试控件。](images/dual.png)

**双实例**　A 选 `SIM-001 / rgb`，B 选 `SIM-001 / depth`。成功时为 1 个会话、2 个采集通道、2 个订阅。两卡同选 `rgb` 时为 1、1、2，仍有两个话题。换成两台设备时为 2、2、2。查看器切换不改变任何计数。演示最多放两张卡，实际并发能力由 SDK、带宽和负载验证决定。

## 2. 设备发现与字段

### 工具清单示例

```json
{
  "name": "ext_camera",
  "type": "sensor",
  "multiInstance": true,
  "description": "海康机器人 MV-DB02SNU，每个实例输出一路图像。",
  "inputSchema": {"type": "object", "properties": {}},
  "topic_in": [],
  "topic_out": [{"format": "image/jpeg", "desc": "单路图像，实际格式由实例返回"}],
  "configSchema": {
    "type": "object",
    "properties": {
      "device_path": {
        "type": "string",
        "scope": "instance",
        "description": "海康相机（按序列号选择）",
        "oneOf": [
          {"const": "hikrobot://SIM-001", "title": "Hikrobot MV-DB02SNU (SIM-001)"},
          {"const": "hikrobot://SIM-002", "title": "Hikrobot MV-DB02SNU (SIM-002)"}
        ]
      },
      "channel": {
        "type": "string",
        "scope": "instance",
        "title": "channel",
        "enum": ["rgb", "depth"],
        "default": "rgb",
        "description": "rgb 彩色，depth 深度（毫米）。近红外待验证。"
      }
    }
  }
}
```

工具级 `topic_out` 为创建单口所需的占位。实际端口取该实例 `info` 返回的 `topic` 和 `format`。`instance_id` 和 `action` 随调用传入，沿用 RM75 的空业务输入表单。增加额外动作可能让通用画布生成执行按钮。

| 字段 | 约束与处理 |
| --- | --- |
| `instance_id` | 画布生成。`config/start` 必填，完整匹配 `[A-Za-z_][A-Za-z0-9_-]{0,127}`。话题片段只把 `-` 换成 `_`。同插件内对原 ID 和规范化结果加唯一约束，包括已停但保留配置的实例。拒绝 `cam-a` 与 `cam_a` 共存 |
| `device_path` | 字符串。逻辑路径取自 SDK 稳定标识，沿用枚举返回的原值，区分大小写。若含保留字符，用可逆的编码，SDK 查找用原始 ID。拒绝无法识别的路径、`/dev/video*`、`realsense://` 以及缺失或重复的硬件唯一标识。不能按型号、USB 编号、VID/PID 或枚举位置长期绑定 |
| `channel` | 严格枚举。首次缺省为 `rgb`。更新省略字段沿用原值。未知值和未开放的 `infrared` 明确报错，不能自动回落彩色。每次启动都要核对目标设备能力 |
| 保留字段 | 两项配置均为实例级。机械臂地址、帧率、分辨率、SDK 路径、序列号文本输入、IR 左右选择均不加入当前齿轮。协议内部元数据不写入实例配置 |

### 首次选择和离线回显

1. 插件全局启动只准备缓存和同步对象。后台延迟加载 SDK、限时枚举、按稳定标识去重并固定排序。`get_tools()` 只读取快照。`DriverBundle` 每次分发都可能再次调用它，禁止在此处直接等待 USB。枚举失败保留时间和原因，把旧记录标为过期。
2. 首次设备为空时，按 RM75 规则从新鲜快照选第一台可用设备。没有有效设备时返回明确原因，不创建空路径会话。已有绑定上收到空值或省略字段时保留原 ID。只有明确选择其他设备并保存才允许改绑。
3. 可用设备为空时仍保留 `device_path` 键，用 `{"const":"","title":"无可用海康设备"}` 占位。已绑定设备离线，`oneOf` 保留原 `const`，标题加“离线”。工具清单是共享的，可合并在线项与已知离线绑定，禁止新实例误选他人的离线项。恢复历史项目时，如果清单缺少已存的值，表单需保留原值或暂阻保存。不能让改通道的操作把设备清空。
4. 画布齿轮读取已有 schema 和缓存，打开时不保证重新探测。建议由工具清单刷新和重新打开表单更新可选项。`config` 保存已知离线设备的意图，`start` 再验证其存在和权限。SDK 缺失、枚举失败、空列表和目标离线应分别报告。
5. 画布只保存用户提交的字段。首次自动选择并不会自动写回设备 ID。原型在本页内保持绑定。正式接入建议将首次解析出的路径随原实例配置持久化，带版本校验防止覆盖后来的手选。该能力落地前，跨重启复用同一设备应在齿轮显式选中并保存。未知旧绑定不得静默替换。

**红外开放条件**　先核对 SDK 的模式、灰度位宽、有效像素、物理左右和并发，再验证真实预览。确有稳定单侧来源时才考虑增加 `infrared`，在帮助和 `info` 中写明侧别，输出灰度 JPEG。来源不明或只支持互斥组合时分别隐藏或限制组合。不得把近红外标为热成像，不能套用 D435 的左侧索引。

## 3. 实例调用与画布同步

沿用 [共享运行时](../../../../common/vendor_runtime.py) 的 `tools/call`。示例是配置 B 的完整请求。`arguments` 中字段平铺，插件由 `DriverBundle` 分发。正常响应的 `result.content[0].text` 为 JSON 字符串，下文展示其解码内容。

```json
{
  "jsonrpc": "2.0",
  "id": 1,
  "method": "tools/call",
  "params": {
    "name": "ext_camera",
    "arguments": {
      "action": "config",
      "instance_id": "wrist-depth",
      "device_path": "hikrobot://SIM-001",
      "channel": "depth"
    }
  }
}
```

| `arguments` 其余调用 | 预期行为 |
| --- | --- |
| `{"action":"start","instance_id":"wrist-depth"}` | 复核最新有效配置。受理后可返回 `{"state":"running","readiness":"starting","fresh":false,"frames_published":0,"last_frame_age_s":null}`。重复调用不重开、不清计数 |
| `{"action":"info","instance_id":"wrist-depth"}` | 只读当前快照，无硬件副作用。等待阶段 `state=starting`，有本轮新帧才为 `running`。无 ID 查工具级信息时，`topic` 为空，不冒用任一实例 |
| `{"action":"stop","instance_id":"wrist-depth"}` | 取消本实例意愿及未完成的启动，释放订阅。重复停止安全。停止确认后 `state=idle, fresh=false`，保留配置和预期输出。RM75 无 ID 的 stop 具有全停语义，只能用于明确的整体清理 |

**双路稳定时的 B 实例**　下例为模拟快照。`error_code`、`generation`、`source_size`、`preview_mapping` 和部分时间语义为建议扩展。`active_instances` 指本插件持有活动订阅的实例，不能据此判断每路都在出新帧。

```json
{
  "instance_id": "wrist-depth",
  "state": "running",
  "readiness": "running",
  "fresh": true,
  "generation": 2,
  "channel": "depth",
  "device_path": "hikrobot://SIM-001",
  "device_name": "Hikrobot MV-DB02SNU",
  "serial_number": "SIM-001",
  "available_devices": [
    {"name": "Hikrobot MV-DB02SNU", "path": "hikrobot://SIM-001", "serial_number": "SIM-001"}
  ],
  "active_instances": ["wrist-rgb", "wrist-depth"],
  "topic_in": [],
  "topic_out": [{"topic": "/dobot_cra/ext_camera/wrist_depth/depth", "format": "image/depth-zlib"}],
  "frames_published": 42,
  "last_frame_age_s": 0.08,
  "width": 640, "height": 480, "fps": 8.0, "usb_type": null,
  "source_size": [1280, 1024],
  "preview_mapping": {"method": "nearest", "content_xywh": [20, 0, 600, 480]},
  "encoding": "16UC1", "unit": "mm", "invalid_depth_value": 0,
  "depth_aligned_to_rgb": null,
  "timestamp_source": "publication_clock",
  "hardware_capture_timestamp_available": null,
  "error_code": null, "error": null
}
```

**配置下发次序**

1. [实例表单](https://github.com/4paradigm/phanthymotus/blob/b17abd6a46c30943505675982cc3479631b6ce9f/agent-core/web/js/sidebar.js#L1355-L1617) 对单卡保存，键包含 MCP、工具名和实例 ID。空选项可能省略，写入是整行替换。不可用的绑定应保留旧选项，不能从 schema 删掉这个字段。
2. [画布后端](https://github.com/4paradigm/phanthymotus/blob/b17abd6a46c30943505675982cc3479631b6ce9f/agent-core/src/api/canvas.py#L184-L223) 写库后异步调用 `config`。`tool_config_updated` 表示本轮推送已结束。它不能证明设备可用或配置已生效。失败时保留用户意图、回报错误，禁止误用上次成功配置启动。

   **建议增加顺序保护。** 同一实例连续保存 A、B 时，画布应按持久化顺序串行推送，或把递增修订号随配置和启动重放一起传递。启动必须等待最新修订确认成功。过期请求即使最后到达也不能回写。仅依赖驱动收到请求的先后顺序无法解决该问题。

3. [启动前配置重放](https://github.com/4paradigm/phanthymotus/blob/b17abd6a46c30943505675982cc3479631b6ce9f/agent-core/src/api/mcp_manage.py#L1328-L1376) 会在 `start` 前再次发送当前配置。无效参数须明确抛出校验错误。单独返回 `state=error` 不能可靠拦截配置重放。例如 `{"jsonrpc":"2.0","id":1,"error":{"code":-32602,"message":"不支持此通道"}}`。启动时再查 ID、通道与能力。未知动作由运行时返回 `-32601`。硬件打开失败可返回 `{"state":"error","error_code":"DEVICE_BUSY","message":"设备被占用，请先关闭独占相机的工具。"}`。
4. [画布刷新端口](https://github.com/4paradigm/phanthymotus/blob/b17abd6a46c30943505675982cc3479631b6ce9f/agent-core/web/js/canvas.js#L2688-L2814) 会重新查询同一 MCP、同一工具的多张卡。必须逐卡按 ID 返回单一路径及格式，并传播给下游。查看器优先查询当前 `info`，失败时可能回退缓存。旧面板不会随改配可靠地自动换订阅，重新点“查看数据流”核对。原型自动更新预览标题属于演示便利。
5. [项目启动判定](https://github.com/4paradigm/phanthymotus/blob/b17abd6a46c30943505675982cc3479631b6ce9f/agent-core/src/api/config.py#L741-L808) 仅对 `loading` 启动异步轮询。沿用 RM75 的 `running + readiness=starting` 会先收到项目启动反馈，仍需观察本实例新帧。同步启动失败或重复输出话题可能触发全项目回滚。原型中单路故障隔离展示的是驱动会话目标，不能用来承诺项目启动失败后其他卡一定继续运行。

## 4. 共享取流与并发

```mermaid
flowchart LR
    D["MV-DB02SNU · SIM-001"] --> S["按稳定标识共用一个设备句柄"]
    S --> R["彩色采集与 JPEG 编码"]
    S --> Z["深度换算、缩放与 zlib 编码"]
    R --> A["实例 A · wrist_rgb/rgb"]
    Z --> B["实例 B · wrist_depth/depth"]
    A --> V["右栏按当前实例选一路"]
    B --> V
```

| 保存位置 | 关键数据 | 生命周期 |
| --- | --- | --- |
| 项目实例配置 | 原始 ID、稳定设备路径、通道 | 与项目配置一同保存，停止后保留。原型仅存页面内存 |
| 插件实例表 | 已验证配置、目标订阅、版本号、当前路由、状态和计数 | 以 `instance_id` 索引。成功切换或重启时进入新一轮，迟到结果不得更新 |
| 设备会话表 | SDK 句柄、能力快照、已启用模式、连接状态、取消标记、重试计划 | 按稳定设备 ID 唯一。最后一个订阅离开后释放，断线时保留等待重连的意图 |
| 通道与发布者 | 每个物理通道一份采集和编码，实例各有自己的发布话题与统计 | 发布只取最新完整帧，慢订阅者丢弃积压。引用为零时撤销发布者和无用工作 |

**启动**　先在实例表里校验并预留唯一 ID 和话题。按物理设备串行处理开机及模式变化。SDK 调用放在设备工作线程或可回收的独立进程内，分发、`info` 和其他设备无需持有全局锁等待。并发首开合并成一次。每个启用中的通道只做一次读取和一次编码，编码结果只读共享。仅在实例成功发布后增加该实例计数。

**采集与编码**　每台相机的取帧线程独占 SDK 句柄。它把具有独立存储的帧交给本设备的编码线程，不等 JPEG 或深度压缩完成就可以继续取帧。每路最多等待一帧，新帧只替换同路待处理帧。分发目标取自读取前的订阅列表，防止新实例收到加入前的帧。断线时清空待处理帧，并按连接代次过滤迟到的编码结果、编码错误和发布错误。最后一个实例停止时唤醒并回收编码线程。

**加路和换路**　先核对设备支持的模式组合和带宽。若必须重启已有流才能加路，且无法保证原流不中断，拒绝新增请求并告知冲突。已有路不重开、不归零。用户标准操作是先停止项目再修改。后台若收到运行中改配，首版可拒绝变更并要求先停。若以后支持热切换，须先准备候选、确认有效帧，再原子替换路由并释放旧订阅。失败只销毁候选，保留原配置和流。

**退出竞态**　停止先撤销本实例意愿并递增版本，再移除订阅。打开、解码、重试或切换完成时复核版本、设备、通道和订阅身份。已取消的结果直接释放。停止最后一路时取消待启和重连，唤醒并限时回收取帧工作，关闭句柄。关闭未确认时报告原因，不得提前宣称空闲并再次打开同一台。在服务退出时按插件反序释放。若使用独立进程，继承运行环境的 ROS 域和命名空间。

## 5. 消息、数值与预览

使用 `sensor_msgs/msg/CompressedImage`，沿用传感器 QoS。命名空间按 `ROS_NAMESPACE`、配置、主机名的顺序取值，由共享运行时清理非法字符。话题为 `/{namespace}/ext_camera/{规范化实例名}/{channel}`。设备变更但通道不变时话题名可保持不变，必须隔离新旧数据。

| 通道 | 示例话题 | 画布格式 | 消息 `format` 与 `data` |
| --- | --- | --- | --- |
| 彩色 | `/dobot_cra/ext_camera/wrist_rgb/rgb` | `image/jpeg` | `jpeg`。完整 JPEG 字节，检查实际像素格式、行跨度、颜色顺序和方向 |
| 深度 | `/dobot_cra/ext_camera/wrist_depth/depth` | `image/depth-zlib` | `16UC1; compressedDepth zlib`。直接 zlib 压缩小端毫米矩阵，无额外文件头 |
| 近红外，待验证 | 末段 `/infrared` | `image/jpeg` | `jpeg`，灰度强度。未经验证不出现在齿轮中 |

`header.stamp` 取 ROS 本机发布时钟，硬件时间能力、时间对齐和彩深配准未经验证时为 `null`。`frame_id` 建议复用 [optical_frame_id](../../../../common/camera_contract.py)，以命名空间、稳定标识和物理通道区分光学帧。同机同路共享，不同设备不混用。不能原样套用该模块对 RealSense 的左红外、原始深度和时间判断。

### 深度处理顺序

1. 读取原始尺寸、行跨度、位宽、字节序、无效码和比例。未知比例、无法解包或长度错误时拒绝该帧并诊断。先屏蔽厂商无效值，不能把未知单位当毫米。
2. 用足够宽的数值计算 `mm = raw × scale_m × 1000`。本设计在转换为整数前将非有限值、负数、低于 1 或高于 65535 的结果置 0。有效值四舍五入到毫米。若 SDK 使用其他单位先换算。必须在窄化类型前检查范围。
3. 优先协商验证过的 640 × 480 模式。其余模式等比缩放后居中补零。取 `s = min(640/W, 480/H)`，缩放尺寸 `w = round(Ws)`、`h = round(Hs)`。左、上偏移为剩余空间的一半向下取整。输出有效区域内局部坐标 `(x,y)` 映射到 `(floor((x+0.5)W/w), floor((y+0.5)H/h))`。使用最近邻，避免跨物体边界插值。记录源尺寸、有效矩形和映射方法。
4. 例中 1280 × 1024 变为 600 × 480，内容占横向列 20 到 619，左右各 20 列全为 0。例值是模拟输入，不代表海康已提供这个模式。不得把预览像素直接代入原始内参或推断机器人坐标。
5. 按行连续写出小端 `uint16`，无行尾填充。640 × 480 × 2 = **614400 字节**。例如 `0x1234` 的前两字节是 `34 12`。压缩后长度不固定，可先参照 [RM75 编码器](../../../../realman/rm75_6f_v/realsense.py) 采用 zlib 级别 1。解码按预期大小限制，过长、过短和损坏均报错。
6. [画布渲染器](https://github.com/4paradigm/phanthymotus/blob/b17abd6a46c30943505675982cc3479631b6ce9f/agent-core/web/js/renderers/camera.js) 中 0 透明，黑色背景透出。预览颜色在 5000 mm 处饱和。此阈值只影响显示，不能截断有效原始数值，也不代表相机量程。深度话题始终保留数值，不能以伪色 JPEG 代替。

## 6. 状态与恢复

```text
未绑定 / 已停止 → 保存配置 → 已停止 → 启动受理 → 等待首帧 → 取流中
                                            ↓           ↓
                                         首帧超时      中断或拔线
                                            └── 修复并重新订阅 → 等待首帧
任何阶段收到停止 → 撤销订阅和重试 → 确认资源释放 → 已停止
```

**判断出图**　单调时钟记录本轮请求和最后成功发布时间。`fresh` 仅在版本、设备和通道一致，帧来自本次请求之后且帧龄未过期时成立。`frames_published` 按本轮实例成功发布计数，`last_frame_age_s` 未出帧前为 `null`。连续读取快照核对计数增长、帧龄回落，并实际解码图像。静止场景不能仅凭图像像素不变判定停滞。

| 状态或建议错误码 | 影响与提示 | 恢复路径 |
| --- | --- | --- |
| `idle` | 未绑定或已停止，可有预期话题，无有效帧 | 停止时可回到齿轮确认设备 |
| `starting` | 已受理，等待本轮有效图像 | 保持等待，首帧前不显示旧缓存 |
| `running` 且 `fresh=true` | 当前实例正在发布 | 检查实际通道、尺寸、测得帧率和帧龄 |
| `SDK_MISSING / ENUM_FAILED` | 库不可用或枚举异常，仍可列卡 | 核对 ARM64 包、依赖、可加载性和枚举日志 |
| `NO_DEVICE / DEVICE_OFFLINE` | 无可用设备，或已绑定的设备离线 | 检查供电、线缆、相机行和稳定 ID，只尝试原设备 |
| `ACCESS_DENIED / DEVICE_BUSY` | 无访问权，或设备被其他进程独占 | 核查实际进程、厂商规则和映射，退出占用工具后重试 |
| `UNSUPPORTED_CHANNEL / MODE_CONFLICT` | 功能未验证或模式不兼容。拒绝新路，保留在用路 | 停止后改选支持的单路，或选择验证过的并发组合 |
| `FIRST_FRAME_TIMEOUT` | 本轮从未收到有效帧 | 查 SDK 模式、链路和取帧结果，修复后重新等待 |
| `STREAM_STALLED` | 曾出图，现计数不增且超过帧龄阈值 | 停发旧图，检查带宽、进程和目标通道，优先只恢复故障路 |
| `FRAME_INVALID / ENCODE_FAILED` | 原始数据异常或编码失败 | 丢弃坏帧，不更新成功时间。持续失败按中断处理，保留原因 |
| `STOP_TIMEOUT` | 已取消发布意愿，资源释放未确认 | 报告待清理资源并隔离旧句柄，确认关闭后才允许再开 |

**计时分层**　RM75 的首帧 10 秒、过期 3 秒可作为假设备初值，需按 Jetson 实测修订。建议同一设备只有一个重连计划，按 2、4、8 秒递增并封顶，成功后复位，最后一个订阅撤销即取消。权限、依赖和不兼容模式等待显式修复。正式画布可通过停止、修复、重新开启智能控制重试，单路显式重试仅用于模拟区。重连时同一设备上仍有意愿的实例恢复，其他实例保持停止。

**平台提示的边界**　[现有查看器](https://github.com/4paradigm/phanthymotus/blob/b17abd6a46c30943505675982cc3479631b6ce9f/agent-core/web/js/detail-panel.js#L24-L123) 的无帧提示约 10 秒，WebSocket 重连间隔约 3 秒，可能保留旧图。这两个值与 SDK 超时、相机重连无关。现有详情只合并部分通用字段，不能把某个实例的错误写进所有卡共享的工具描述。若要自动清图、单独显示帧龄或中文恢复提示，需要通用查看器另行支持。

**原型时序**　调度周期 125 ms，模拟启动约 800 ms 后开始生成数据，两帧后显示取流中，断线每 2 秒演练一次检查。模拟器从下拉框注入首帧超时和中断，主动清图。单次只注入一种故障。切换示例会从头载入，选择故障不会启动已停实例或重置自定义配置。

## 7. 驱动实现位置

驱动基线为 `f765b008`，画布为 `b17abd6a`。

| 位置 | 职责与验收范围 |
| --- | --- |
| [camera.py](../../camera.py) | 插件、工具清单、实例配置、校验、状态机、发布话题。对齐 RM75 四个操作 |
| [hikrobot_camera.py](../../hikrobot_camera.py) | 延迟导入厂商库，按序列号枚举、打开、取帧和释放。沿用设备现有模式 |
| [camera_session.py](../../camera_session.py) | 按设备共享采集和重连，按通道编码，按实例发布 |
| [camera_codec.py](../../camera_codec.py) | 彩色 JPEG 和深度毫米值转换、等比缩放与 zlib 编码 |
| [device.py](../../device.py)、[driver.yaml](../../driver.yaml) | 保留 `DobotSensors`，另注册一次相机插件。清单与聚合工具一致，沿用 MCP 端口 15746。原有运动、关节和示教实现不变 |
| [config.yaml](../../config.yaml)、[service.yml](../../deploy/service.yml) | 相机不依赖控制器 IP。配置文件默认空，部署模板未设置时使用 LAN2 地址，显式传空则保留空值。纯相机部署还应核对平台是否重放旧的机械臂地址 |
| [Dockerfile](../../Dockerfile)、[requirements.txt](../../requirements.txt) | 复制清单已包含四个相机模块，已在本地验证包导入及脚本导入。核对 JPEG、厂商库授权、ARM64 动态依赖、运行账号和最小 USB 访问范围。保留现有 DDS、证书、示教挂载 |
| [清单测试](../../../../tests/test_dobot_cra_sensors.py) | 单插件原测试保留。整机清单用 `DriverBundle(build_plugins(...))` 与 MCP 比较。以核对版计共五个工具、两个传感器，按名称区分关节和图像输出。若基线增加其他工具按实际清单增量核验 |

验收按 [离线、驱动和 Jetson 三个阶段](ACCEPTANCE.md) 分开记录。USB 识别、枚举、打开、首帧和双路稳定性分别给出证据。
