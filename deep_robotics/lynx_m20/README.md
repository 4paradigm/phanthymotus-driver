# 云深处山猫 M20 Driver

本 Driver 依据供应商《山猫 M20 开发指南》（适用系统版本 V1.1.8）实现。

## 固定版本构建依赖

镜像构建不会在容器内访问 GitHub，也不会执行 `git clone`。仓库已包含固定版本的官方 `deep-robotics-msg` ZIP，无需手动下载：

- 提交版本：`a0d1a29eec5c4db5a9107595bb51e3be8122b86c`
- 文件名：`deep-robotics-msg-a0d1a29eec5c4db5a9107595bb51e3be8122b86c.zip`
- 放置位置：`deep_robotics/lynx_m20/deep-robotics-msg-a0d1a29eec5c4db5a9107595bb51e3be8122b86c.zip`
- 上游来源：`https://github.com/DeepRoboticsLab/deep-robotics-msg/archive/a0d1a29eec5c4db5a9107595bb51e3be8122b86c.zip`
- SHA256：`1d268a76e80af8ea5aa3dc28de0c236de87bce55a5d397fdad1e23515f02a537`

示例：

```bash
shasum -a 256 deep_robotics/lynx_m20/deep-robotics-msg-a0d1a29eec5c4db5a9107595bb51e3be8122b86c.zip
bash build.sh --mirror tuna deep_robotics/lynx_m20
```

Dockerfile 会在解压和编译前再次校验 SHA256。归档内保留上游 `LICENSE`，更新依赖时必须同时更新提交版本、文件名和 SHA256。

## 已实现接口

- `basic_server` 原生协议：TCP `10.21.31.103:30001` 可靠指令与 1 Hz 心跳，UDP `10.21.31.103:30000` 高频运动指令；包含官方 16 字节帧头、JSON ASDU、响应关联与状态上报缓存。
- ROS 2 / Fast DDS：`/MOTION_STATE`、`/GAIT`、`/NAV_CMD`、`/MOTION_INFO`、`/IMU`、前后雷达、硬急停、选配充电和 GNSS。
- 运动：起立、趴下、软急停、4 种官方步态、归一化轴控制、导航速度与停止。`axis`/`velocity` 支持 `duration`：留空默认 1 秒，大于 0 时持续刷新并到期自动归零，明确设为 0 时持续到独立 `stop`；底层 0.5 秒失联看门狗保持生效。ROS 2 起立会按文档等待反馈后执行 `state=1 → state=17`。
- 运动事件：新增只读 `motion_events` Sensor，发布动作请求/接受、真实运动状态与步态变化、运动开始/更新/停止、定时结束和命令失败；请求接受与真实反馈确认分开记录。
- 选配自主充电：开始、退出和异常强制复位。
- 设备与状态：前后灯、常规/导航/辅助模式、休眠与自动休眠、16 关节反馈、双电池、温度和错误列表。
- 原生状态卡：将心跳触发的 `1002/4`、`1002/5`、`1002/6` 主动上报以 `data/json` 发布到画布。查询未收到或超过 3 秒的上报时，分别返回等待或过期。
- 双路相机：启动卡片时拉取官方 H.265 RTSP `video1`/`video2`，以 `image/jpeg` 向画布发布图像，最高 30 FPS。源帧率低于上限时不补帧，连续收不到有效帧时自动重连。直接查询卡片仍可获得原始 RTSP 地址和编码格式。
- M20 Pro：将 `model_variant` 改为 `pro` 后，额外开放里程计、定位初始化、单点导航、取消和状态查询。画布上的 `odometry` 通过 `state/odom` 输出 `/MOTION_INFO` 测得的机体前向、侧向和偏航速度，并附定位状态。原始 `/ODOM` 继续转发至 ROS `odometry` 话题，也可在 `state` 快照查询。

## 型号边界

默认 `model_variant: standard`。供应商文档明确建图、定位和内置导航仅 M20 Pro 支持，因此标准版不会注册导航工具。建图由 Pro 机载 `drmap` 命令管理，不通过本 Driver 远程执行高权限 shell。

镜像将 `deploy/service.yml` 打包为 `/deploy/service.yml`，供 Motus 画布部署和 PR Bot 的 `run-pr-image.sh` 使用。服务默认启动 M20 Pro，注册 Sensor 和 Actuator 卡。标准版机器可设置 `M20_MODEL_VARIANT=standard`。机身 DDS 使用通往 `basic_server` 的本机网卡，画布 DDS 由独立进程使用宿主机的 loopback 配置。

供应商文档未提供舞蹈、自定义特技或关节位置控制接口，本 Driver 不虚构这些能力。

## 验证状态

已在 M20 Pro 上读取 `basic_server` 状态上报和 `/ODOM`。两路相机曾返回 RTSP `404`，前后视频仍需在机器人侧恢复推流后联调。运动状态机、速度方向、选配件、充电及 Pro 导航也需真机验证。联调前请确认系统版本和机器人网段，并确保控制时没有与 `planner` 或 `charge_manager` 并发发布 `/NAV_CMD`。

## 前相机单次取证（M20 / M20 Pro）

`vision_capture` 是独立 Actuator，仅提供 `capture_photo`、`info`、`start`、`stop`，不提供录像或后相机拍照。先启动 `camera_front`，等待预览流运行，再调用 `capture_photo`。抓拍不会启动、停止或重启预览流。

入参 `photo_name` 可省略；提供时是无 `.jpg` 后缀的 1–100 字符安全名称，仅允许 ASCII 字母、数字、点、下划线和连字符，首字符必须是字母或数字；拒绝 `..`、尾随点及 Windows 保留名称。接口不接受目录或完整路径。默认生成时间戳与 UUID 名称。

输出为配置 `vision_capture.output_dir` 下的 `photos/`；环境变量 `M20_VISION_CAPTURE_OUTPUT_DIR` 可覆盖根目录。默认 `/opt/phanthy-motus/data/vision_capture/photos/`，部署将宿主机 `/opt/phanthy-motus/data` 挂载到容器同路径。`vision_capture.timeout_s` 默认 5 秒，范围 `(0, 30]`。

每次请求记录单调时间，并等待帧序号推进；请求前缓存帧无法满足拍照。未启动相机、断流、解码进程退出或等待超时返回 `{"ok":false,"code":"CAPTURE_FAILED","message":"..."}`。成功返回 `ok`、`media_type: photo`、`file_path`、`captured_at`、`frame_age_s`。时间代表驱动产出 JPEG 的时间，不是机器人曝光时间。

Pillow 的 `verify()`/`load()` 完整解码后，再以 `ffmpeg -loglevel error -xerror -err_detect explode -f image2pipe -vcodec mjpeg` 将帧解码到空输出，并要求进程码为 0 且标准错误为空。该配置拒绝损坏或提前 EOI 的帧，同时忽略 FFmpeg 4.4 在 error 级别以下的无害 warning；Pillow 仅将 `UserWarning` 视为错误。镜像已安装 FFmpeg；Windows 手动运行抓拍也需要 PATH 中有 `ffmpeg`，缺失时返回 `CAPTURE_FAILED`。校验进程最多运行 2 秒，且不超过请求剩余超时；标准库 `subprocess.run` 在超时后杀死并回收子进程。离线单测使用真实 JPEG 和 Pillow，模拟 FFmpeg 的成功、warning、失败、超时及未安装分支。

校验通过后才写盘。同目录临时文件写完并 `flush`/`fsync` 后，以硬链接原子创建目标文件并移除临时文件；已有目标（含符号链接）及并发同名请求拒绝覆盖。文件系统必须支持硬链接（Linux 本地文件系统或 Windows NTFS）；不支持时返回错误，不回退到覆盖式提交。父目录不允许符号链接或 Windows reparse point；Linux 使用目录描述符限定操作，Windows 持有禁止删除共享的目录句柄防止路径替换。零残片保证针对正常执行中可处理的错误，不包含断电、进程被强杀或文件系统拒绝清理。

真机验收：将秒表或移动物体放在镜头前，先在画布启动 `camera_front`，确认预览运行，再连续调用 `vision_capture` 的 `capture_photo`（每次省略名称或使用不同名称），对照照片中的秒表确认逐次更新。具体 MCP HTTP 调用见下面命令（在机器人宿主机执行，工具名以 `tools/list` 返回为准）：

```bash
curl -s http://localhost:15716/mcp -H 'Content-Type: application/json' -d '{"jsonrpc":"2.0","id":1,"method":"tools/list","params":{}}'
curl -s http://localhost:15716/mcp -H 'Content-Type: application/json' -d '{"jsonrpc":"2.0","id":2,"method":"tools/call","params":{"name":"camera_front","arguments":{"action":"start"}}}'
for n in 1 2 3; do
  curl -s http://localhost:15716/mcp -H 'Content-Type: application/json' -d '{"jsonrpc":"2.0","id":3,"method":"tools/call","params":{"name":"vision_capture","arguments":{"action":"capture_photo"}}}'
  sleep 1
done
```

停止前相机后拍照应立即报 `CAPTURE_FAILED`；模拟实际断流可在抓拍等待时拔掉相机链路/机器人网线，最迟在配置超时后失败。恢复网络并重新确认预览后可继续抓拍。

```bash
curl -s http://localhost:15716/mcp -H 'Content-Type: application/json' -d '{"jsonrpc":"2.0","id":4,"method":"tools/call","params":{"name":"camera_front","arguments":{"action":"stop"}}}'
time curl -s http://localhost:15716/mcp -H 'Content-Type: application/json' -d '{"jsonrpc":"2.0","id":5,"method":"tools/call","params":{"name":"vision_capture","arguments":{"action":"capture_photo","photo_name":"disconnect_should_fail"}}}'
test ! -e /opt/phanthy-motus/data/vision_capture/photos/disconnect_should_fail.jpg
find /opt/phanthy-motus/data/vision_capture -type f -name '.capture-*.tmp'
```

最后一条命令应无输出。相机停止或抓拍卡片启停不应影响 `camera_rear` 预览。
