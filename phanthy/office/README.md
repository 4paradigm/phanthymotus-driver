# Phanthy 办公室场景（phanthy/office）

办公室场景的设备驱动（端口 `15750`），包含三张 `actuator` 卡片：

1. **`visitor_badge`** — 前台访客查询与访客贴打印：通过 SSH 操作前台 Windows 电脑，查询当天的访客（默认未入场，也可按状态查已入场/已离场/全部）并打印访客贴。
2. **`remote_screen`** — 电脑大屏投屏：配对局域网电脑待机脚本，投屏文字/倒计时、图片、视频、画布连线的实时 ROS 2 视频/JSON 流，以及 HTTP(S) 网页。
3. **`avatar_screen`** — 大屏数字人：跟着对话听、想、说，口型对着机器人的语音动，并显示双方说的话。

---

## 一、`visitor_badge`（前台访客贴打印）

```
Agent ── visitor_badge 卡片 ──SSH──> 前台 Windows 电脑：专用 Edge（访客系统网页） + 打印机
```

机器人和前台电脑之间只用 SSH：机器人不保存访客数据，前台电脑也不开放任何业务端口。
打印就是在访客系统网页上点「打印访客贴」，Edge 以 kiosk 方式直接打印到 Windows 默认打印机。
卡片设置里选了打印机，就在打印前把它设成 Windows 默认打印机。Edge 本来会沿用上次打印用过的打印机，
所以安装时会给 Edge 设 `PrintPreviewUseSystemDefaultPrinter` 策略，让它跟随系统默认打印机。

查询访客用的是无界面的 Edge，只有真正打印时才会在桌面上打开窗口。

## 卡片

一张 `visitor_badge` 卡片（actuator），端口 15750。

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

## 结构

| 文件 | 运行在 | 作用 |
|---|---|---|
| `device.py` | 机器人 | MCP 卡片、异步打印和 ACP 回报 |
| `frontdesk.py` | 机器人 | SSH/SCP（密码走 `SSH_ASKPASS`，主机指纹固定在数据卷里） |
| `windows/install.ps1` | 前台电脑 | 校验依赖、装 Python/Playwright、注册桌面会话里的计划任务、写入版本号 |
| `windows/run_job.ps1` | 前台电脑 | SSH 调用入口：把任务交给桌面会话里的 worker 并取回结果 |
| `windows/worker.py` | 前台电脑 | 在用户桌面会话里执行 `list`/`print`/`login`，空闲几秒后退出 |
| `windows/visitor_site.py` | 前台电脑 | 访客系统适配：查询、定位访客、打印、确认状态 |
| `windows/deps.txt` | 构建时 | Windows 依赖清单（sha256 固定），构建镜像时下载 |
| `remote_screen.py` | 机器人 | `remote_screen` 卡片、配对持久化、`ScreenHub` 与懒加载 ROS 2 流中继 |
| `screen_http.py` | 机器人 | 端口 15750 扩展 HTTP 路由（`/file/upload`、PC 待机轮询、SSE、MJPEG、Range 媒体流、启动器下载） |
| `avatar_screen.py` | 机器人 | `avatar_screen` 卡片：把语音、识别文字和系统钩子转给大屏 |
| `screen/avatar/` | 电脑浏览器 | 数字人页面；`main.js` 管对话和口型，`character.js` 是人物本身 |
| `screen/stage.html` | 电脑浏览器 | 零外部依赖的全屏投屏页（文字/倒计时、图片、视频、实时流、网页） |
| `screen/screen_agent.{ps1,py}` | 目标电脑 | 零依赖后台待机脚本，支持首次交互配置与开机自启动 |

前台电脑上的访客打印日志在 `C:\ProgramData\VisitorBadge\app\data\worker.log`。

---

## 二、`remote_screen`（电脑大屏投屏）

```
Agent / 画布 ── remote_screen 卡片 ──HTTP/SSE/MJPEG──> 电脑待机脚本 ──> 独立全屏浏览器窗口
```

平时目标电脑静默后台待机，完全不占桌面；调用 `connect` 时自动弹出独立隔离配置的全屏浏览器窗口，调用 `disconnect` 或停止卡片时自动关闭该窗口恢复桌面。

### 首次配对（支持开机自启动）

1. 在画布打开 `remote_screen` 卡片设置，点「已配对屏幕」右侧的按钮。没有待机电脑时，下面会显示 Windows 和 macOS / Linux 的安装命令。
2. 在目标电脑上运行对应的命令。可以设置屏幕名称，并选择「开机自启动」（用户级，无需管理员权限）。窗口里会显示这台电脑的**配对码**。
3. 把配对码填到设置里的「配对码」，再点一次按钮，看到「已配对」后保存。结果存在 `/opt/phanthy-motus/data/remote_screen/paired.json`。

忘了配对码：在目标电脑上重新运行安装命令，会再显示一次。

### 安全边界

- 配对码由目标电脑随机生成。没填、填错或对应不到唯一一台电脑时都不配对，未配对的屏幕不能连接。
- 屏幕编号和配对码绑定，别的电脑报同一个编号会被拒绝。
- 安装命令里的 SHA-256 来自画布设置页，不和脚本走同一个下载。脚本被替换时校验不过，不会运行。
- 卡片动作和文件上传只接受本机（Agent Core）调用，局域网只能访问投屏用的接口。
- 投屏内容和令牌仍走局域网明文 HTTP，能监听或篡改这段网络的人可以看到或改动画面。不要投敏感内容。

### 动作列表

| 动作 | 参数 | 用途 |
|---|---|---|
| `list_screens` | 无 | 查看在线及已配对的电脑屏幕 |
| `connect` | `screen_id`（可选，默认已配对屏幕） | 弹出目标电脑全屏窗口并建立连接 |
| `disconnect` | `screen_id`（可选） | 关闭全屏窗口并恢复待机 |
| `show_text` | `title`, `subtitle`, `countdown_s`, `screen_id` | 展示大字公告或倒计时 |
| `show_image` | `image_file`, `image_url`, `title`, `screen_id` | 展示上传图片、本地图片或 HTTP(S) 图片 |
| `show_video` | `video_file`, `video_url`, `title`, `screen_id` | 播放上传视频、本地视频或 HTTP(S) 视频（支持 HTTP Range 拖动） |
| `show_stream` | `input_topic`, `title`, `screen_id` | 投屏画布连线的实时 ROS 2 `image/jpeg` 视频流或 `data/json` 结构化数据流 |
| `show_url` | `url`, `title`, `screen_id` | 在沙箱 iframe 中展示 `http://` 或 `https://` 网页 |
| `clear` | `screen_id`（可选） | 清空当前画面并保持连接 |

---

## 三、`avatar_screen`（大屏数字人）

```
tts ──audio/pcm-16k──> avatar_screen ──SSE──> 大屏上的数字人（口型跟着声音动）
asr ──data/json──────>      │                （显示顾客说的话）
Agent Core 系统钩子 ────────┘                （听 / 想 / 说 / 待机）
```

和 `remote_screen` 共用配对和窗口，先按上一节配对好屏幕。启动后会自动打开大屏；电脑或浏览器重启后也会自动连回来，
主动 `disconnect` 过就不再自动打开，直到下次 `connect` 或重新启动卡片。
`remote_screen` 投别的内容时会盖住数字人，`clear` 之后回到数字人。

**画布连线**：把 TTS 的音频输出和 ASR 的文字输出都连到这张卡，顺序不限。只连 TTS 也能用，只是不显示顾客说的话。
声音仍由扬声器卡播放；没有扬声器时，可以在设置里打开「由屏幕出声」。

| 动作 | 参数 | 用途 |
|---|---|---|
| `show_item` | `title`, `note`, `image_url` | 在数字人旁边展示正在聊的一样东西（如一杯饮品） |
| `hide_item` | 无 | 收起它 |

听、想、说、待机由系统钩子驱动，不是大模型的动作。

| 设置 | 说明 |
|---|---|
| 左上角名称、待机大字、待机小字 | 没人说话时的画面 |
| 待机展示 | JSON 列表，每项含 `title`（必填）、`image_url`、`note`，最多 40 个，超过 6 个会自动横向循环滚动。对话时商品会缩小继续滚动，说到商品全名，或名称结尾的品类（如「拿铁」）时，对应商品会换到吧台上展示。例如：`[{"title": "热美式", "image_url": "https://example.com/americano.png", "note": "热"}, {"title": "冰拿铁", "note": "冰"}]` |
| 口型延后（毫秒） | 嘴比声音先动时调大，蓝牙音响通常要几百毫秒 |
| 由屏幕出声 | 默认关；接了扬声器再打开会听到两遍 |

**机器人回复的字幕**来自 `on_speaking` 钩子的 `text` 参数。钩子没带文字时，说话期间显示声波，口型不受影响。

**换人物**：只替换 `screen/avatar/character.js`，接口写在 `main.js` 开头。`vendor/three.min.js` 是 three.js（MIT）的打包文件，大屏不需要外网。
