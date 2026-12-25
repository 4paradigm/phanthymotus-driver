# Qarmbot ArmCafe 驱动（云端咖啡机）

千臂智能咖啡机（ArmCafe）云端驱动，通过千臂云端 API 与设备交互，暴露 2 张默认启用的 MCP 卡片，以及 1 张默认关闭的 `ext_speaker`：

| 卡片 | 类型 | 职责 |
| --- | --- | --- |
| `coffee_maker` | `actuator` | 下单与查询控制卡（`make` 选可制作的普通饮品、`make_latte_art` 选可制作的印花饮品并提供自定义图片、`make_batch` 批量下单、`status`/`menu`） |
| `coffee_ops` | `actuator` | 店长及设备运营管理人员使用的运维卡，提供共享设置和设备列表查询（设备启停/复位/清洗/门控/迎宾/试做、物料管理、订单运维与退款、自定义印花图片上传、饮品单价覆盖管理 `prices_list`/`set_price`/`clear_price`） |
| `ext_speaker` | `actuator` | 多实例外接扬声器卡，默认关闭，参照 `ext_mic` 设计：`start` 订阅画布连接的 `audio/pcm-16k` 音频流并播放到所选的宿主机输出设备，`stop`、`info`、`config`（实例级选择 `device_index`）、`get_volume`/`set_volume`；不访问云端，不需要账号与运维密码 |

## 架构与约束

- **单进程单通道**：仅保留云端咖啡机通道（HTTPS API），无需本地机械臂 SDK 编译或安装，单阶段精简构建。
- **全局配置共享**：仅 `coffee_ops` 暴露 `configSchema`（`scope: shared`），填入一次账号/密码/设备 ID/运维密码后供两张卡片使用；支持环境变量注入（`ARMCAFE_ACCOUNT`、`ARMCAFE_PASSWORD`、`ARMCAFE_CORP_UUID`、`ARMCAFE_WXMINI_ADMIN_TOKEN`、`ARMCAFE_EQUIPMENT_ID`、`ARMCAFE_PRICE_OVERRIDES_JSON`、`ARMCAFE_OPS_PASSWORD`）。
- **云端地址约束**：`base_url` 仅支持通过环境变量 `ARMCAFE_API_BASE_URL` 配置（默认 `https://coffee.qarmbot.cn/api`，强制 HTTPS），禁止通过运行时配置接口覆盖，防止 SSRF 与凭据泄露。
- **运维密码保护**：每次执行运维业务动作（含只读查询）都必须向当前操作者询问密码，并通过 `ops_password` 传入。密码无默认值，标记为 `x-sensitive: true`，可在 `coffee_ops` 全局设置中填写，或通过 `ARMCAFE_OPS_PASSWORD` 提供。未配置或校验失败时拒绝动作。密码用于操作确认。画布自动调用的 `info`、`start`、`stop` 和共享设置入口 `config` 按框架协议处理。
- **价格与下单安全**：`coffee_maker` 不接受调用方传入单价，且下单下拉列表仅展示在售且可制作的饮品；运维侧 `coffee_ops.set_price` / `clear_price` 展示完整菜单下拉列表（含在售与 `[已下架]` 饮品）并受 `ops_password` 保护，也可通过启动环境变量 `ARMCAFE_PRICE_OVERRIDES_JSON` 预置。默认部署将卡面设置或清除后的覆盖保存至 `/opt/phanthy-motus/data/prices/armcafe.json`，重启和重建容器后继续生效。启动预置仅在文件不存在时使用，已保存的空对象表示清空。直接运行 Python 时可通过 `ARMCAFE_PRICES_DIR` 启用持久化。若单价覆盖与云端菜单单价均缺失则 fail-closed 拒绝下单。
- **拉花图片上传安全**：`print_image_path` 仅允许读取 `ARMCAFE_UPLOAD_DIR` 目录内的真实 JPEG/PNG 文件且小于 2MB；`print_image_base64` 同样校验魔数与 2MB 限位。
- **ACP 异步完成**：`coffee_maker.make` / `make_latte_art` / `make_batch` 与 `coffee_ops.try_make` 均采用 `common/snapshot_archive.py` 的 `CompletionGate` + `acp_notify(..., verify_ack=True, require_ca_cert=True)`。
- **DDS 隔离与日志轮转**：`deploy/service.yml` 固定 `ROS_DOMAIN_ID=42`、FastDDS loopback profile 与 `local` 10m×3 日志轮转。
- **外接扬声器**：`ext_speaker` 默认关闭，不经过千臂云端 API，只把画布音频写入宿主机 PulseAudio 的所选输出设备；咖啡机自带的迎宾语音仍由 `coffee_ops.set_welcome` 控制。卡片声明 `x-resource: mouth`。

## 本地验证

```bash
python3 -B -m pytest tests/test_qarmbot_armcafe_driver.py tests/test_qarmbot_armcafe_ext_speaker.py tests/test_deploy_restart_policy.py -v
python3 -B scripts/check_service_yml.py qarmbot/armcafe
```

`make_latte_art` 使用 `art_goods_name` 选品，并接受图片 URL（`flower`）、允许目录下的 JPEG/PNG 路径或 Base64 图片（小于 2 MB）。也可以先用 `coffee_ops.print_image_upload` 上传，再使用返回的 URL。

默认部署将主机的 `/opt/phanthy-motus/data/armcafe_uploads` 只读挂载到容器内的同名目录。将图片放到主机该目录，再把容器路径（如 `/opt/phanthy-motus/data/armcafe_uploads/logo.png`）填到 `print_image_path`。可通过 `ARMCAFE_UPLOAD_HOST_DIR` 指定主机源目录，通过 `ARMCAFE_UPLOAD_DIR` 指定容器挂载路径和允许目录。直接运行 Python 且未配置允许目录时，仍使用原有临时目录 `/tmp/armcafe_uploads`。

升级旧画布时，移除 `coffee_state` 和 `coffee_menu`，在 `coffee_ops` 全局设置重新填写原有配置。两张卡共用设备配置，可通过 `coffee_maker.status` 查询状态，通过 `coffee_maker.menu` 查询在售、下架或可制作饮品，通过 `coffee_ops.equipments` 管理侧查询设备列表。驱动保留已有直接 RPC 调用的可选设备与订单参数。

默认部署可用 `ARMCAFE_PRICES_HOST_DIR` 指定价格文件的宿主机目录。MCP 仅监听本机 `127.0.0.1:15752`，由同机 Agent Core 调用。

## 外接扬声器（`ext_speaker`）

`ext_speaker` 的实例管理、设备选择和 `config` 语义与 `engineai/t800` 的 `ext_mic` 一致，用于把画布中的 `audio/pcm-16k` 音频流（如 TTS 输出）播放到主机外接的扬声器。

卡片默认关闭，`driver.yaml` 的卡片清单里也暂不列出它，关闭时驱动只提供 `coffee_maker` 和 `coffee_ops`。要在某一台主机上启用，给容器设置环境变量 `ARMCAFE_EXT_SPEAKER_ENABLED=1`（`deploy/service.yml` 会把它传入容器），然后重建容器。没有设置该变量时，以 `config.yaml` 中 `ext_speaker.enabled` 为准，默认为 `false`。真机验证通过后，再把默认值改为启用，并把卡片加进 `driver.yaml` 的 `cards`。

1. 在主机上接好扬声器，确认宿主机 `pactl list sinks` 列出了对应的输出设备。
2. 按下面「部署要求」把宿主机的音频服务提供给容器，并启用卡片。
3. 在画布添加 `ext_speaker`，在该卡的齿轮配置中选择输出设备（`device_index`，实例级），连接 `tts → ext_speaker`。每个实例只使用一个输出设备，多个实例应选择不同设备。
4. 启用卡片后，`start` 订阅画布传入的 `input_topic` 并开始播放。仅放置卡片不会播放任何声音。
5. `stop` 立即终止播放并释放订阅，已缓冲但尚未播出的音频随之丢弃。`info` 返回状态、`chunks_played`、`dropped`、`queued_chunks` 和 `available_devices`。

- 设备列表包含 PulseAudio 报告为 `device.class = "sound"` 的输出设备，没有报告 `device.class` 的也计入，与 `ext_mic` 相同；`auto_null` 这类会丢弃声音的虚拟设备不在其中。
- 未选择设备时，仅在主机恰好只有一个输出设备时自动选择，否则 `start` 返回 `Select a speaker`。
- `start` 每次都重新读取设备列表。已选择的设备不在列表中时返回 `Selected speaker is unavailable`；`paplay` 已经退出时，`start` 会重新启动播放。
- 运行中保存新设备后，`config`、`info` 和 `status` 返回 `pending_restart: true`；当前播放仍使用原设备，停止该实例后重新启动才生效。`config` 不带 `instance_id` 时保存所有实例共用的默认设备。
- 输入为单声道 S16LE/16kHz 的 `audio_msgs/msg/AudioChunk`，每块不超过 1 秒；G1 约定的结束标记 `\x01\x00\xff\xff\x01\x00\xff\xff` 会被忽略。收到格式不符的音频后，实例立即停止：`paplay` 被终止，订阅和节点被释放，设备可以让给其他实例，`info` 的 `state` 为 `error`，需重新 `start`。
- `info` 的 `state` 为 `idle`、`starting`、`ready`、`playing`（0.3 秒内收到过音频块）或 `error`。
- 待播缓冲最多 50 块，写满时丢弃最旧的块，使播放跟随最新音频。
- `get_volume` / `set_volume` 通过 `pactl` 读写所选输出设备的系统音量，只接受 0–100 的整数（不带小数部分的浮点数也可以），会同时影响使用该设备的其他程序。
- 所选设备处于系统静音时，`start` 返回 `Selected speaker is muted`，卡片不会自行更改静音状态。
- `paplay` 进程退出（例如设备被拔出）后，实例同样被释放，`info` 的 `state` 为 `error`，`error` 中带有 `paplay` 的退出码和错误输出。重新接好设备后再次 `start`。

### 部署要求

`ext_speaker` 通过宿主机的 PulseAudio 播放，镜像内安装了 `pulseaudio-utils`。使用这张卡时，在部署的 compose 环境里设置：

- `ARMCAFE_EXT_SPEAKER_ENABLED=1`：启用卡片。
- `ARMCAFE_PULSE_RUNTIME_DIR`：运行 PulseAudio（或 PipeWire 的 PulseAudio 兼容服务）的宿主机用户的运行目录，通常是 `/run/user/<uid>/pulse`。
- `ARMCAFE_PULSE_COOKIE_PATH`：同一用户的 PulseAudio cookie 文件，通常是该用户主目录下的 `.config/pulse/cookie`。容器内的进程以 root 身份连接宿主机用户的音频服务，挂载这个 cookie 用于通过认证，做法与 `engineai/t800`、`unixai/panther` 相同。

两个路径必须在宿主机上事先存在。它们不设置时的默认值在驱动自己的数据目录下（`/opt/phanthy-motus/data/armcafe-pulse` 和 `/opt/phanthy-motus/data/armcafe-pulse-cookie`），这时 Docker 只会在那里创建空目录，不改动主机上的其他位置；启用卡片后 `start` 会报 `PulseAudio discovery failed`。宿主机没有音频服务时，这张卡无法启动，`coffee_maker` 和 `coffee_ops` 不受影响。

## 验证范围

用户已确认设备 12 可制作咖啡，已试用的运维动作表现正常。当前记录未列明逐项运维动作，也未单独记录印花出杯结果。

`ext_speaker` 目前只经过单元测试验证（用管道模拟 `paplay` 进程、用桩对象模拟 ROS 订阅），以及合并请求的自动构建和镜像内测试；尚未在实机上验证播放效果和 PulseAudio 挂载。

共享运行时的注册刷新由 ArmCafe 显式启用，用于在菜单选项变化后提前更新工具定义。ACP 回调显式启用挂载证书的校验，以适配容器内的 Agent Core HTTPS 地址。两项参数均为可选，其他驱动的默认行为保持不变。

任一卡片启用时后台采用自适应轮询刷新菜单：初始间隔 1 秒，菜单无变化或连续失败时按 1s → 2s → 4s → 8s → 16s → 30s 指数退避（上限 30 秒），检测到菜单变化后立即恢复 1 秒。短暂失败时保留最近一次成功的选项，实际下单仍重新检查库存与接单状态。价格文件损坏时状态和菜单仍可查询，下单暂停。恢复文件后重启，或由运维人员确认后清空全部覆盖。

部署前须将 Agent Core 的有效证书挂载到容器内，默认路径为 `/opt/phanthy-motus/data/certs/cert.pem`。驱动启动时对无效 ACP 配置输出告警，并继续启动 MCP。下单和试做在发送云端制作请求前仍要求有效的 HTTPS 地址及 CA 证书。

## 运维互锁和访问边界

- 启停、归零、门控、泵清洗及迎宾会先取得进程内互锁，再通过云端查询同一设备的接单状态。查询失败、状态未知、制作中（`423`）、离线（`410`）或配置错误（`409`）时拒绝发送命令。涉及机械臂/门/泵/迎宾运动的动作（`armreset`、`zero_init`、`unit_door`、`pump_clean`、`set_welcome`）以及下单、试做均仅允许 `200 / idle`；启停、电源、故障恢复及清洗类动作按动作表允许 `200 / idle`、`406 / out_of_materials`、`415 / not_operating`。云端查询与命令是两次请求，其他客户端仍可能在两次请求之间提交订单。
- 运维密码用于现场操作确认。具有本机 MCP 访问权限的客户端可以通过共享配置入口修改运维密码。
- 菜单变化可提前触发正常注册心跳，以缩短画布的下拉更新延迟；成功路径按最小间隔（默认 5 秒）合并连续变化并保留最后一次更新。已有心跳也会刷新工具定义。注册失败时保留 5 秒的固定重试间隔。
