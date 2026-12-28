# Phanthy 办公室场景（phanthy/office）

Office 卡片共用 MCP 端口 15750，可与不同机型的硬件驱动一起部署。

Office 在分发任何 MCP `tools/call` 之前统一鉴权，包括各卡的首次配置。
本机 Agent Core 从回环地址发起且不带 `Origin` 的调用可直接使用。远程调用或带 `Origin` 的调用
要求 Office 已配置 `ACCESS_TOKEN`，且请求头 `X-Access-Token` 与其匹配。
这也适用于局域网直接调用 `visitor_badge` 的客户端。画布通过本机 Agent Core 调用。
工具发现（`tools/list`）和健康检查（`GET /health`）仍可免令牌访问。

机器人查询当天的访客（默认未入场，也可按状态查已入场/已离场/全部），并在前台打印机上打印访客贴。

```
Agent ── visitor_badge 卡片 ──SSH──> 前台 Windows 电脑：专用 Edge（访客系统网页） + 打印机
```

机器人和前台电脑之间只用 SSH：机器人不保存访客数据，前台电脑也不开放任何业务端口。
打印就是在访客系统网页上点「打印访客贴」，Edge 以 kiosk 方式直接打印到 Windows 默认打印机。
卡片设置里选了打印机，就在打印前把它设成 Windows 默认打印机。Edge 本来会沿用上次打印用过的打印机，
所以安装时会给 Edge 设 `PrintPreviewUseSystemDefaultPrinter` 策略，让它跟随系统默认打印机。

查询访客用的是无界面的 Edge，只有真正打印时才会在桌面上打开窗口。

## 卡片

`visitor_badge` 卡片（actuator）使用 Office 驱动端口 15750。

| 动作 | 用途 |
|---|---|
| `list` (`status`) | 当天访客列表：姓名、被访人、时间、来访事由、手机尾号、状态；`status` 可选，默认 `未入场`，也可传 `已入场`、`已离场` 或 `all` |
| `print` (`name`, `host`) | 打印一位未入场访客的访客贴；同名时用 `host`（被访人）区分。异步执行，结果经 ACP 回报 |

检测前台电脑（连接、首次安装、打印机、访客网页）不是卡片动作，只在设置里点「检测」时执行，
结果填进设置的下拉框（驱动内部的 `detect`）。

不需要单独的安装步骤。每次 `list`/`print` 都会核对前台电脑上的自动化版本，缺失或版本旧了就先自动装好再执行：
升级十几秒，第一次安装两三分钟。`print` 是异步的，会等安装完再打印；`list` 要在 60 秒内返回，
第一次安装还没装完时会返回 `preparing`，稍后再试即可。

访客系统没登录或登录过期时，`list`/`print` 返回 `login_required`，同时在前台电脑上打开专用 Edge 窗口，
前台同事在里面登录后再试即可（窗口已经开着就不会重复打开）。

`print` 只在访客系统里该访客的状态变成「已入场」后才报成功。同一位访客再打一次会得到
`already_admitted`，所以不会重复打印。打印机缺纸之类的物理故障是看不到的。

## 前台电脑的前提

- Windows 10/11 x64，已安装 Microsoft Edge 和打印机驱动
- 开启 **OpenSSH 服务器**（设置 → 可选功能），用一个**管理员账户**的用户名和密码登录
- 这个账户要**保持登录在桌面上**：Edge 在这个用户的桌面里运行和打印
- 不需要外网：Python 和 Playwright 随驱动镜像带过去，安装在 `C:\ProgramData\VisitorBadge`

## 首次配置

1. 部署驱动，打开 `visitor_badge` 的设置，填前台电脑 IP、Windows 用户名、密码。
2. 点「访客列表网页」右边的「检测」。它会先保存已填的内容，再去前台电脑检测，结果直接显示在设置里：
   - 第一次（或驱动升级后）会先安装前台电脑上的程序，约两三分钟，装好后再点一次；
   - 前台电脑会打开一个专用 Edge 窗口：在里面登录访客系统，打开访客列表，再点一次「检测」；
   - 连不上、密码不对等问题，会直接写在这一项下面。
3. 「访客列表网页」下拉框里是专用 Edge 当前打开的网页（以及它记得的网页），「打印机」里是前台电脑上的打印机。
   选中访客列表那一页和标签打印机，保存。打印机不选就用 Windows 默认打印机。登录状态保存在这个专用 Edge 里。
4. 第一次打印前，在 Windows 的打印首选项里核对一次标签纸尺寸、方向和边距。

要换网页：在前台电脑的专用 Edge 里打开它，回到设置再点一次「检测」。驱动不会自己去连前台电脑。
驱动重启后要重新检测一次，才会再列出选项（已保存的选择不受影响）。

## 适用范围

`windows/visitor_site.py` 是针对一套具体访客系统写的：它通过 `/smart-admin-api/visitInfo/page/query`
读访客，靠「查看」和「打印访客贴」这些页面文字定位按钮。换一套访客系统，只需要改这一个文件。

## 范式+群消息接收

`fanshi_message_receive` 位于画布的 sensor 模块，使用平台的 EncodingAESKey 解密群成员 @ 本机群机器人
或使用其斜杠命令时产生的回调。
账号密码用于在范式+客户端登录并管理这个群机器人，画布只保存部署所需的群机器人凭据。

### 一台实体机器人绑定一个范式+群机器人

五台设备可以加入同一个群。每台各有一个 Office 实例、一个范式+账号和一个由该账号管理的群机器人。

1. 用分配给这台设备的账号登录范式+客户端，打开目标群的「群机器人」，创建或选择一个由该账号管理的专属机器人。
   建议用能识别实体设备的群机器人名称，便于群成员准确 @。记录该群的数字 ID，以及「接收消息」里的 EncodingAESKey。
2. 打开**这台设备**的 Agent Core，部署包含本功能的 Phanthy Office 镜像。在画布的 sensor 模块添加
   `fanshi_message_receive`，填写下表四项并保存。
   每台设备可用 `openssl rand -hex 24` 独立生成一个回调路径密钥。
3. 给范式+服务器准备一个可达的 HTTPS 地址，例如
   `https://<公司回调域名>/fanshi/callback/<本机账号>/<本机回调路径密钥>`。
   如果五台共用一个网关，按 `/fanshi/callback/<本机账号>/` 分别转发到对应机器人 Office 的
   `http://<机器人内网IP>:15750`，保留完整路径、查询参数和请求正文。网关只转发回调路径，并关闭该路径的访问日志以保护路径密钥。
   MCP 保留在内网。Office 自身端口提供 HTTP，HTTPS 由网关终止。
4. 回到对应的范式+群机器人设置，打开「接收消息」，粘贴上述完整地址并保存。卡片配置生效后即可原样回显平台的 `echostr`；
   接收卡启动后接收消息。平台配置页上的 Token 与本卡自设的回调路径密钥是独立设置。
5. 在群内 @ 这个群机器人，发一段专属测试文字。智能控制运行时，Activity 中应出现来源为
   `mcp:fanshi_message_receive` 的 trigger。可在接收卡查看 ROS 2 输出或执行 `receive` 核对消息。

| 画布字段 | 每台设备填什么 |
|---|---|
| `robot_account` | 分配给本机的账号名，与回调 URL 中的账号一致 |
| `group_id` | 该设备服务的群 ID；同群设备此项相同 |
| `callback_key` | 本机专属随机路径密钥，32–128 位，仅用字母、数字、下划线或连字符 |
| `encoding_aes_key` | 此群机器人「接收消息」页面对应的 EncodingAESKey |

群成员直接 @ 普通成员账号和 @ 自定义群机器人是两个不同的收件目标。这里接入的是范式+文档提供的群机器人回调。
普通成员账号直接登录 IM、作为成员发言或订阅群内所有聊天，需要租户提供对应的账号接口。

### 调用

| 卡片 | 动作 | 参数 | 含义 |
|---|---|---|---|
| 接收卡 | `receive` | 可选 `after_id`、`limit`（1–32，默认 10） | 按到达顺序补读收件箱，返回 `messages` 和 `next_after_id` |
| 接收卡 | `config` | 四项配置字段 | 校验接收设置 |
| 接收卡 | `start` / `stop` / `info` | 无 | 启用、停用或查询本卡状态 |

在接收卡调用 `{"action":"receive"}` 时，省略 `after_id` 会从自动游标继续。
要从某条指定消息之后重新核对
（例如怀疑漏读），显式传 `after_id` 即可临时覆盖一次，不影响下次省略 `after_id` 时的自动续读位置。
重复读取同一页不会删除消息，空列表表示当前没有新消息。每条返回发送者、群、消息 ID、文字及元素类型。
图片和链接返回类型，文字最多保留 8192 字符。收到的消息可交由智能体处理。
收件箱按消息 ID 去重并保留最近 128 条，更换绑定或重启进程会清空，自动游标随之重置。
若得到 `cursor_expired`（游标指向的消息已被滚出收件箱），显式传 `after_id=""` 即可从现存最早一条重新开始。

#### ROS 2 输出和智能体唤醒

接收卡每收到一条通过群校验的新消息，就将 JSON 编码为 `std_msgs/msg/String`，
发布到 `/<ROS_NAMESPACE>/office/fanshi_message_receive`。画布可按 `data/json` 格式订阅。
`ROS_NAMESPACE` 默认取主机名，数字开头时加 `robot_` 前缀。部署使用 Office 现有的 ROS 2 Domain 42。
`info` 返回 `topic_out` 和 `ros_publishing`。本机开发环境缺少 ROS 2 时，仍可测试回调和补读。

每条带文字的新消息入收件箱后，Office 会立刻向本机 Agent Core 的 `POST /api/event` 推送一条事件，
`source` 为 `mcp:fanshi_message_receive`。事件的 `text` 是 JSON 字符串，包含消息字段和驱动设置的整数 `priority: 1`。
Agent Core 优先读取这个优先级，将消息交给主智能体。群成员的原文保存在内层 `text` 字段，处理和回复规则由技能决定。
`payload` 与 `receive` 返回的单条消息相同，另加 `type: fanshi_group_message` 和 `robot_account`。

- 推送在后台线程按到达顺序进行，不拖慢对平台回调的应答；同一消息 ID 的重复回调只推送一次。
- 只有 `@` 没有文字的消息仍会发布到 ROS 2 并可补读。带文字的消息才会唤醒 Agent Core。
  接收卡停止或更换绑定时，尚在队列中的 Agent Core 通知会被丢弃。
- Agent Core 配置了 `ACCESS_TOKEN` 时，`/api/event` 需要 `Authorization: Bearer <ACCESS_TOKEN>`。
  Compose 从部署环境或项目目录的 `.env`（默认位于 `/opt/phanthy-motus`）解析 `ACCESS_TOKEN`，
  将它传给 Office。未提供令牌时使用空值；缺少 `.env` 也可创建容器。
  更新令牌后需重新创建 Office 容器。
- 推送失败时日志打印 `agent_notify_failed`，消息仍留在收件箱。`info` 的 `agent_notify` 给出 `sent`、`failed`、`dropped` 计数。
- 群内任何能 @ 这个群机器人的成员都能发起请求。只把机器人放进可信的群。

### 跨机型使用

在画布上保存接收卡的四项配置；手动运行时，将同样的字段填入
`config.yaml` 的 `plugins.fanshi_message_receive`。

各机器人保留原有硬件驱动，同时部署同一份 Office 驱动即可调用该卡。
代码不绑定天轶、A3 或 Q5，但镜像仍需匹配主机架构；仓库当前 Docker 构建目标为 ARM64。
### 开发验证

本地开发时，在 Python 虚拟环境中从仓库根目录安装 Office 依赖。
`cryptography` 用于范式+回调的 AES 解密。Office 镜像构建时先检查 ROS 基础镜像能否导入所需模块，
仅在缺少时通过 apt 安装 `python3-cryptography`。本地安装和测试命令如下。

```bash
python3 -m pip install -r phanthy/office/requirements.txt pytest
python3 -m unittest discover -s tests -p 'test_office_fanshi_message_receive.py' -v
python3 -m pytest tests/test_office_fanshi_message_receive.py tests/test_phanthy_office.py -q
python3 -m pytest tests/test_dockerfile_copies.py -k office -q
```

测试使用本机模拟回调和 Agent Core HTTP 服务。实际群回调和不同机器人部署仍需联调验证。
群机器人协议参考：[范式+群机器人设置文档](https://www.qingzhouim.com/st0/robotSetDoc/index.html)。

## 结构

| 文件 | 运行在 | 作用 |
|---|---|---|
| `fanshi_message_receive.py` | 机器人 | 范式+回调收件箱、ROS 2 发布和 Agent Core 通知 |
| `fanshi_callback.py` | 机器人 | 回调校验、解密和群消息解析 |
| `device.py` | 机器人 | MCP 卡片、异步打印和 ACP 回报 |
| `fanshi_message_send.py` | 机器人 | 文字和图片发送、结果查询及 ACP 回报 |
| `frontdesk.py` | 机器人 | SSH/SCP（密码走 `SSH_ASKPASS`，主机指纹固定在数据卷里） |
| `windows/install.ps1` | 前台电脑 | 校验依赖、装 Python/Playwright、注册桌面会话里的计划任务、写入版本号 |
| `windows/run_job.ps1` | 前台电脑 | SSH 调用入口：把任务交给桌面会话里的 worker 并取回结果 |
| `windows/worker.py` | 前台电脑 | 在用户桌面会话里执行 `list`/`print`/`login`，空闲几秒后退出 |
| `windows/visitor_site.py` | 前台电脑 | 访客系统适配：查询、定位访客、打印、确认状态 |
| `windows/deps.txt` | 构建时 | Windows 依赖清单（sha256 固定），构建镜像时下载 |

前台电脑上的日志在 `C:\ProgramData\VisitorBadge\app\data\worker.log`。

## 范式+群消息发送

Office 的 `fanshi_message_send` 卡片通过 HTTPS Webhook 向指定群发送文字、PNG/JPEG 图片，
也可以在群内 @ 一位成员。群内显示的发言者是 Webhook 所属的群机器人。

### 首次部署和配置

1. 在目标机器人的 Agent Core「部署」页面安装包含本改动的 **Phanthy Office** 驱动版本。
   已部署旧版 Office 的机器人需升级镜像；它的 MCP 地址仍是 `http://localhost:15750/mcp`。
   容器名仍是 `embodied-phanthy-office`，服务名仍是 `phanthy-office`。
2. 在画布添加驱动提供的 `fanshi_message_send`，保存以下两项配置。
3. 启动画布项目，再执行 `send`。保存配置、启动和停止都不会发测试消息。

| 配置 | 内容 |
|---|---|
| `webhook_url` | 范式+群机器人完整 HTTPS Webhook；作为密钥保存，不写入代码或提交到 Git |
| `group_id` | 目标群正整数 ID，不能用群名、用户名代替，禁止空值和多群列表 |

配置变更后重新启动卡片。`scope: shared` 表示同一 Agent Core 的共享配置，
不代表自动把密钥分发到其他机器人。要让多台机器人使用，每台都须加载 Office 驱动，
并由配置管理系统分发设置或分别保存一次；之后每次只需提供消息内容。

也可在本机 `config.yaml` 的 `plugins.fanshi_message_send` 提供配置作为手动运行时的默认值，
构造插件不会自动启用发送，仍需 `start`。画布设置可以覆盖该值。
仓库中的 YAML 保留空值，不包含真实 Webhook。

### 调用

| 卡片 | 动作 | 参数 | 含义 |
|---|---|---|---|
| 发送卡 | `send` | `text`、`image_path` 至少一个，可选 `at_userid` | 发群消息，返回 `queued` 和 `action_id` |
| 发送卡 | `result` | `action_id` | 查询进度及最终结果，保留当前进程最近 32 条记录 |
| 发送卡 | `config` | 各项配置字段 | 校验并保存发送设置 |
| 发送卡 | `start` / `stop` / `info` | 无 | 启用、停用或查询卡片状态 |

文字示例：

```json
{"action": "send", "text": "【巡检报告】二层走廊已检查，无异常。"}
```

图文示例（路径须替换为本次实际拍照或上传返回的路径）：

```json
{"action": "send", "text": "【巡检报告】发现杂物，请处理。", "image_path": "/opt/phanthy-motus/data/images/photo.jpg"}
```

```json
{"action": "result", "action_id": "替换为send返回的action_id"}
```

`at_userid` 只用于群内 @，不是私聊。本功能不需要 CorpID、CorpSecret 或 AgentID。
`send` 中的其他目标字段不会覆盖已保存的目的群。

### 图片和结果

- 从局域网或带 `Origin` 的客户端上传，Office 在读取正文前验证 `X-Access-Token`。未配置令牌时，
  仅接受不带 `Origin` 的本机回环上传。配置了令牌后，本机上传也须携带它。
- 图片选择器标注 `uploadTo: mcp`，通过 Office 的 `POST /file/upload` 上传，
  返回的路径属于 Office 容器，可直接用于 `image_path`。
  Office 将单文件限制为 749,997 字节，另为 multipart 封装保留 64 KiB；
  超过请求上限时不读取请求正文，超限文件或扩展名/文件头不匹配的图片在保存前拒绝。
- 拍照工具产出的文件需要在 Office 能读取的共享目录：
  `/opt/phanthy-motus/data/images`；已有 `/work/resource/images/` 路径映射到该目录。
  其他容器的私有 `/tmp` 文件须上传/转存后再发送，不能仅凭同名路径读取。
- 文件必须为 PNG/JPEG、具有对应文件头，且 Base64 长度小于 1,000,000 字节。
  超限请先缩小图片；不在本驱动内自动修改照片。
- 同时传文字和图片时，先发文字（含可选 @），再发图片，共两条消息，
  共用一个 `action_id`。前一条失败或结果不明时不会继续后一条。
- `queued` / `sending` 不是成功。`accepted` 表示平台接受且未报告失败群，
  最终到达和图片展示仍以群内为准；`partial` 表示只成功了一部分；
  `unknown` 表示超时、网络异常或无法确认的平台结果，先核对群聊，禁止自动重发。
  每部分结果位于 `parts`，群投递错误码位于该部分的 `failed_groups`。
- 同时只处理一组消息，本进程限制每分钟 30 个请求（图文占两次）。
  多机器人共用 Webhook 时，平台合计限额仍由平台执行，本地计数不跨机器人共享。
- 通过 ACP 回报完成结果；回调失败仍可用 `result` 查询。
  停止或改配置会取消尚未提交的部分，已提交消息不能撤回。

### 跨机型使用和迁移

各机器人保留原有硬件驱动，同时部署同一份 Office 驱动即可调用该卡。
代码不绑定天轶、A3 或 Q5，但镜像仍需匹配主机架构；仓库当前 Docker 构建目标为 ARM64。
图片能否跨容器读取取决于对应拍照工具的存储路径及数据卷，需在目标机上验证。

从天轶旧 `fanshi_group_send` 迁移时，在画布添加 Office 的 `fanshi_message_send`，
迁移 Webhook 和群 ID，更新技能内的工具名称，再停用旧发送节点以避免重复发送。
`send(text, image_path, at_userid)` 和 `result(action_id)` 保持对应语义。
不删除旧驱动实现，其他仍使用它的项目不受此次补丁影响。
若正在试用旧的同名 Channel 实现，需确认画布绑定的是 Office 提供的工具，
并停用旧实现的发送流程；如工具名存在注册冲突，先由维护者停用旧 Channel 注册。
历史 `action_id` 不迁移，新进程无法查询旧进程记录。

### 开发验证

本地开发时，在 Python 虚拟环境中从仓库根目录安装 Office 依赖。
```bash
python3 -m pip install -r phanthy/office/requirements.txt pytest
python3 -m unittest discover -s tests -p 'test_office_fanshi_message_send.py' -v
python3 -m pytest tests/test_office_fanshi_message_send.py tests/test_phanthy_office.py -q
python3 -m pytest tests/test_dockerfile_copies.py -k office -q
```

测试使用模拟 Webhook/ACP 和本机 HTTP 服务，不向真实范式+群发送消息。
实际群文字、图片展示和不同机器人部署仍需联调验证。
群机器人协议参考：[范式+群机器人设置文档](https://www.qingzhouim.com/st0/robotSetDoc/index.html)。
