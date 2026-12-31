# CR3A 外接相机 · ext_camera

[操作步骤](docs/ext_camera/README.md) · [卡片设计](docs/ext_camera/DESIGN.md) · [验收清单与历史记录](docs/ext_camera/ACCEPTANCE.md)

本卡沿用 [RM75](../../realman/rm75_6f_v/camera.py) 的多实例传感器接口，目标设备为通过 USB 连接的海康机器人 MV-DB02SNU。每个实例独立配置一台设备和一路图像。没有机械臂控制命令，也不需要相机用户填写控制器 IP。

**旧版验证范围**　`96737109` 的[验收记录](docs/ext_camera/ACCEPTANCE.md)包含 Jetson Orin NX、MV-DB02SNU、USB 5000M 和 Linux SDK V1.4.0.3 的联调结果。真实 ROS 2 订阅者解码了同机彩色和深度，停一路后另一路持续发布，全部停止后可重开。现场画布已显示彩色图。SDK 取帧有跳号，仍需检查持续帧率、已知距离和画布深度渲染。

## 画布操作

1. 项目停止时拖入 `ext_camera`。齿轮中选择带序列号的设备和 `rgb` 或 `depth`，再保存。主卡没有输入口，右侧只有一个图像输出口。近红外的侧别和模式尚未确认，暂不开放。
2. 开启智能控制，点“查看数据流”。右侧一次显示一路。关闭预览后订阅继续。要看两路，停止后再拖一张同样的卡，选择相同设备和另一通道。重新启动后分别查看。
3. 使用正式画布修改绑定前先停项目。换路后重新打开右栏，核对话题与格式。如有同步启动错误，画布可能回滚整个项目。

`device_path` 与 `channel` 都是实例字段。设备值为 `hikrobot://` 加按 UTF-8 百分号编码的稳定序列号。首次留空在启动时选择第一台可用设备。进程内停流保留选择，重连只匹配原 ID。需要跨重启保持绑定时，请显式选择设备并保存。设备离线时若画布尚未恢复历史选项，请勿清空原设备值重新保存。列表来自缓存，重新探测后需刷新工具清单。

## 接入前提

- 彩色 JPEG 编码和校验需要运行环境安装 [requirements.txt](requirements.txt) 固定的 `Pillow==12.2.0`，深度转换使用 NumPy。Pillow 随 CRA 镜像安装，只使用机械臂时也会占用这部分空间。旧版 CRA 镜像可能缺少 Pillow。挂载厂商 SDK 不会补装 Python 依赖，联调前需核对容器内的版本和 JPEG 支持。
- 机械臂和相机分别使用越疆 Python SDK 与海康 RGB-D SDK。海康运行库由使用方在 Jetson 上预置，标准镜像仅包含驱动适配代码和图像处理依赖。
- 适配器延迟导入厂商的 `Mv3dRgbdImport.Mv3dRgbdApi` 和 `Mv3dRgbdImport.Mv3dRgbdDefine`。按厂商提供的结构调用，参考 [RGB-D SDK 说明](https://www.v-club.com/home/article/1467)、[SDK 头文件](https://gitee.com/Hikrobot/Mv3dRgbdSDK/blob/master/Include/Mv3dRgbdApi.h) 和 [Python 调用示例](https://www.iotword.com/34784.html)。每次取帧后复制数据再请求下一帧。使用现有设备模式，不改相机参数。
- 标准部署启动完整驱动。`DOBOT_CONTROLLER_IP` 未设置或为空时，仍使用原 LAN2 默认地址。只在主机环境中留空无法禁用反馈。临时单相机检查见下文。
- 经验证的模式参数放在 [config.yaml](config.yaml) 的 `ext_camera` 节中，或由 `CONFIG_PATH` 指向的配置提供。四项默认均为 `null`。不同设备若标定或输出模式不同，不应共用同一份参数。

### GitHub 标准部署

1. **每台使用相机的 Jetson 首次接入时**，按[宿主机准备说明](third_party/README.md)把已获授权的海康 SDK 放在 `/opt/dobot-camera`。仅有旧版内置 SDK 镜像或临时测试目录的设备也要核对这一步。空目录只影响相机，其他工具仍可注册。
2. 用 `lsusb -d 2bdf:0001` 确认三位 Bus 编号，`lsusb -t` 核对速率，旧版实测为 5000M。按[首次启用相机 USB](third_party/README.md#首次启用相机-usb)明确授权总线。旧版已预置 SDK 的主机也需确认这一步。默认使用 `/opt/dobot-camera-usb/002`，空目录不提供物理设备。部署环境可指定总线父目录 `DOBOT_CAMERA_USB_DIR`、总线号 `DOBOT_CAMERA_USB_BUS` 和 SDK 源目录 `DOBOT_CAMERA_SDK_DIR`。改变挂载源或总线后需重建服务。
3. 停止项目，确认机械臂停稳，使用 GitHub 本次构建回执中的一条 `run-pr-image.sh` 命令。原有 PR 项目可原地更新，其他项目中的同名容器或占用 15746 的旧服务需先安排切换。刷新画布，选择设备和通道后开启智能控制。日常升级不再运行 SDK 准备脚本。

[服务配置](deploy/service.yml)默认不挂载主机的真实 USB 总线。保留 `c 189:* rw` 用于已授权节点的字符设备访问，移除 `MKNOD`，不开启特权模式。**启用整条总线后，该总线上所有可见 USB 节点均可读写**。`:ro` 只限制目录的文件系统写入。该方式允许同一总线内重插后设备号变化，建议相机独占总线。严格隔离时可使用仅含指定相机节点的受管目录或下述单节点配置。

[相机子进程](camera_worker.py)使用 `python -IB`，可加载镜像中已安装的 NumPy 等依赖，忽略用户安装目录和父进程的 Python 路径。[运行路径](camera_layout.py)由取流和临时覆盖配置共用。主进程及机械臂不使用海康的 Python 路径或 `LD_LIBRARY_PATH`。枚举使用短时子进程，同一相机的所有订阅共用一个取流子进程。进程间只通过私有套接字传递有长度限制的元数据和原始帧，增加了一次跨进程传输。持续帧率和 CPU 占用需在 Jetson 上复测。

排查时先看 `info.discovery_error` 和 `info.discovery_message`。以下命令只查看映射和节点。主进程没有绑定搜索路径，在普通 `docker exec python3` 中直接导入厂商包无法反映相机进程的加载结果。

```bash
sudo docker inspect -f '{{range .Mounts}}{{println .Source .Destination .RW}}{{end}}' embodied-dobot-cra
sudo docker exec embodied-dobot-cra ls -l /opt/dobot-camera/python/Mv3dRgbdImport
sudo docker exec embodied-dobot-cra ls -lR /dev/bus/usb
```

### Jetson 临时单相机联调检查

标准部署跳过本节。[临时脚本](deploy/ext_camera_compose.py)仅生成覆盖配置，按 VID、PID 和型号选取相机，并核对字符设备号。它要求 Linux ARM64 主机，多台时用 `--port` 指定脚本列出的物理路径。两个实例可共享同一节点，画布仍按序列号绑定。

在源码仓库根目录执行下列命令，只检查 Compose 合并结果。第一个输入必须是平台已生成的完整 Compose 文件，仓库中的 `deploy/service.yml` 只是服务片段。核对基础配置和覆盖配置都使用同一个总线号，且合并后的相机路径只包含目标设备节点。

```bash
set -euo pipefail
probe=dobot/cra/deploy/ext_camera_compose.py
base=/opt/phanthy-motus/docker-compose.yml
overlay=$(sudo python3 -IB "$probe" --sdk-dir /opt/dobot-camera)
printf '%s\n' "$overlay" | docker compose -f "$base" -f - config dobot-cra
```

- `--sdk-dir` 核对[标准目录](third_party/README.md)后只读挂载。改用 `--usb-only` 可隐藏 SDK，只检查 USB 映射，此时 `SDK_MISSING` 符合预期。
- 覆盖配置用 tmpfs 遮住基础服务所挂的总线，单独绑定指定节点，继承基础服务的设备规则。显式清空控制器地址，关闭自动重启。镜像仍有机械臂插件，不要在运行中的机械臂项目上应用。
- 重插相机、重启主机、更换运行库或改变总线后，需要重新生成覆盖配置并安排重建服务。驱动只能重连容器当前可见的设备。

### 相机模式参数

| 键 | 约束 |
| --- | --- |
| `depth_scale_m` | 每个 C16 单位对应的米数。未配置时每次打开后查询浮点型 ZUnit。自动识别只接受 0.1 至 100 毫米（含边界），除以 1000 得到米。该范围用于排除量纲误报，非厂商标定范围。超界时禁发深度，彩色可用 |
| `depth_invalid_values` | 厂商无效码列表，元素为 0 到 65535 的整数。显式配置优先。仅在 ZUnit 通过上述范围检查且固件为 `V2.5.1 250228 1488529` 时自动使用 `[0]`。其他固件需明确提供无效码 |
| `yuv422_order` | 仅对 YUV422 生效，按已确认布局设为 `yuyv` 或 `uyvy`。YUV 转换假设 BT.601 有限范围。JPEG、平面 RGB 无需此项 |
| `mode_channels` | 可选，填设备当前模式已确认开启的通道列表，如 `["rgb"]`。不设置时按实际到帧判断。此项不下发设备模式切换 |

## 调用与发布

工具清单保留空业务输入和单个 JPEG 占位输出。实例的实际输出取 `info.topic_out`。使用 `tools/call`，以下为模拟的 `params`。

```json
{
  "name": "ext_camera",
  "arguments": {
    "action": "config",
    "instance_id": "wrist-depth",
    "device_path": "hikrobot://SIM-001",
    "channel": "depth"
  }
}
```

| 操作 | 结果 |
| --- | --- |
| `config` | 保存实例配置，不开设备。无效配置以参数错误返回。运行中仅允许重放相同值 |
| `start` | 可只传实例 ID。受理时可返回 `state=running`、`readiness=starting`、`fresh=false`。重复启动不重开 |
| `info` | 返回绑定、通道、话题、活跃实例、帧计数、帧龄、实际尺寸、错误和发现状态。用 `fresh`、`frames_published` 持续增加及真实解码确认图像。重连后重新等待首帧 |
| `stop` | 传 ID 只停一路，最后一个订阅退出才关闭句柄。与 RM75 一致，省略 ID 将停止全部相机实例 |

实例名须完整匹配 `[A-Za-z_][A-Za-z0-9_-]{0,127}`。例如 `cam-a` 和 `cam_a` 规范化后冲突，不能同时保留。多个实例可以使用同一台相机、同一通道，采集和编码只做一次。

`available_devices[].usb_type` 与已绑定设备的 `info.usb_type` 来自同一份枚举结果。海康 SDK 报告的 USB 协议映射为 `2.0` 或 `3.0`，缺少描述或无法识别时为 `unknown`。实例未绑定或设备不在当前清单时，实例值为 `null`。取流期间沿用缓存，实际协商速率请在宿主机核对 `lsusb -t`。

`config.yaml` 中省略 `ext_camera`、仅写 `ext_camera:` 或使用空映射时均采用默认设置。深度仍需有效的量纲和无效码，缺少依据时不会猜测。

每台相机分别用一条线程采集、一条线程编码。编码繁忙时，每个通道只保留最新一帧待编码图像。每个发布者也只保留最新一帧，慢实例不会造成其他订阅积压。断线后丢弃旧连接的待处理帧和迟到的编码结果。该策略适合实时预览，无法保证逐帧存档或两路消息严格配对。

| 通道 | 默认命名空间下的话题示例 | 画布 | `CompressedImage.format` |
| --- | --- | --- | --- |
| 彩色 | `/dobot_cra/ext_camera/wrist_rgb/rgb` | `image/jpeg` | `jpeg` |
| 深度 | `/dobot_cra/ext_camera/wrist_depth/depth` | `image/depth-zlib` | `16UC1; compressedDepth zlib` |

使用核心域的 `sensor_msgs/msg/CompressedImage` 和传感器 QoS。通过 [stream_semantics](../../common/camera_contract.py) 声明光学帧 ID、编码和单位。消息采用本机 ROS 发布时间，未提供硬件采集时间，深度流未执行到彩色图的配准。因此 `hardware_capture_timestamp_available` 和深度通道的 `depth_aligned_to_rgb` 均为 `false`。这两个字段描述当前输出，设备能力需另行验证。

与 RM75 一样，工具清单的 `image/jpeg` 是静态占位。画布（agent-core `79e5402`）在 `web/js/canvas.js` 的 `_openTopicDetailFor` 中用实例 ID 查询 `info.topic_out`，将实际话题和格式交给右栏。深度实例按 `image/depth-zlib` 选择 `web/js/renderers/camera.js` 的深度渲染器。若查询失败可能沿用旧端口。换路后重新打开右栏，确认帧计数持续增长，避免把初次缓存误认为新帧。

按实例查询时，`info.camera_info` 中的一条[相机声明](../../common/camera_info.py)与 `topic_out` 的话题和格式一致。彩色尺寸在首帧发布后填写，深度始终声明 **640 × 480**。首帧后可从实例 `info.source_size` 核对采集尺寸，停止或重连时清除上轮测量值。镜头未标定，`source="unknown"`，视场角、内参和畸变系数留空。预览不能直接推导机械臂坐标。

彩色只接收适配器输出的平面 RGB8、JPEG、已确认顺序的 YUV422。NV12、NV21 未经实测，返回 `COLOR_FORMAT_UNKNOWN`，不影响同批次深度。深度仅接收小端 C16，输出小端 uint16 毫米值，zlib 解压后 614400 字节。无效码、换算溢出和低于 1 mm 的读数置零。仅对同一通道连续重复的非零帧号去重，避免帧号一直为零时预览卡住。

深度按最近邻等比缩放，居中补零。旧版实测 1536 × 1280 缩至 576 × 480，左右各补 32 列。今后填入 `K` 或视场角时须换算到 640 × 480 输出坐标系，计入缩放与补边。预览元数据不提供有效矩形，像素值 0 同时用于无效读数和补边。

### 海康字段依据

对照 V1.4.0.3 原包的 `Res/demo/python/Mv3dRgbdImport/Mv3dRgbdDefine.py`。第 328 行的 `MV3D_RGBD_FRAME_DATA.nValidInfo` 为 0 表示有效，位 0 表示丢包，位 1 表示触发标识符无效。适配器拒绝非零标志的整组图像。适配器按当前绑定的具名常量识别错误码。只有相应常量缺失、且数值未被其他错误占用时才回退到下表所列的旧值。

| SDK 常量 | 数值 | 驱动错误 |
| --- | --- | --- |
| `MV3D_RGBD_E_RESOURCE` | `0x80060005` | 启动阶段提示 USB 传输资源不足，返回 `START_FAILED` |
| `MV3D_RGBD_E_NODATA` | `0x80060006` | 读取阶段继续等待新帧 |
| `MV3D_RGBD_E_ABNORMAL_IMAGE` | `0x8006000A` | `FRAME_INVALID` |
| `MV3D_RGBD_E_LOAD_LIBRARY` | `0x8006000B` | `SDK_LOAD_FAILED` |
| `MV3D_RGBD_E_DEVICE_OFFLINE` | `0x8006000D` | `DEVICE_OFFLINE` |
| `MV3D_RGBD_E_ACCESS_DENIED` | `0x8006000E` | `ACCESS_DENIED` |

## 诊断和恢复

检查 `discovery_error` 和 `discovery_message` 确认发现阶段，再按实例查 `error_code` 和 `error`。全局插件启动只预热枚举，取流按需进行。可用 `docker logs embodied-dobot-cra` 查看打开、读取和清理错误码。连续相同的打开或读取错误去重，恢复有效帧后重新记录。相机子进程异常退出时，实例错误提示在可用时附上退出码或终止信号。通信超时单独提示，不返回原始厂商日志。

保存新设备绑定时最多等待枚举 1.5 秒，超时保留原绑定并提示稍后重试。启动时仍最多等待 0.75 秒。设备清单缓存 2 秒。取流、重连或等待释放时，列卡和查询状态沿用缓存，避免后台 USB 枚举干扰取流。判断在线状态请查实例的 `fresh` 和错误码。所有采集线程退出、缓存到期后，刷新工具清单即可发现新设备。

采集子进程通信超时或异常退出时，保留读取错误。驱动先回收旧进程，确认已退出后才按原序列号重连。停止期间若仅丢失通信，确认回收后即可完成停止。

若 SDK 明确报告停止或关闭失败，或无法确认相机进程已退出，当前驱动进程会禁止重开这个序列号。已绑定的卡片保留设备名和错误，齿轮选项标注“关闭失败”。未绑定的卡片自动跳过故障设备。停止原卡片后可手动改绑其他相机。排查并确认故障设备已释放后，重启驱动再试。

| 状态 | 操作 |
| --- | --- |
| `SDK_MISSING` | 挂载目录内未找到绑定入口。核对只读挂载和 `Mv3dRgbdApi.py`。其他工具仍可注册 |
| `SDK_IMPORT_FAILED` | 绑定或 Python 依赖无法导入。按提示核对模块名、绑定版本和镜像内依赖 |
| `SDK_LOAD_FAILED` | 核对 ARM64 动态库、MVS 依赖及库搜索路径 |
| `ENUM_FAILED`、`ENUM_TIMEOUT`、`NO_DEVICE` | 确认已启用相机 USB，核对挂载内实际设备、总线、型号和访问权限。枚举未结束时稍后重试 |
| `START_FAILED` 且提示 `MV3D_RGBD_E_RESOURCE` | 检查 USB 传输资源，以及装载的 SDK 副本是否启用了 `[U3V] TransferWays=1` |
| `DEVICE_BUSY`、`ACCESS_DENIED` | 退出独占程序，核对进程账号和设备规则，修复后停启。厂商只返回通用拒绝时不推断被占用 |
| `COLOR_FORMAT_UNKNOWN`、`DEPTH_UNIT_UNKNOWN`、`FRAME_INVALID` | 核对采集模式、比例、无效码、字节顺序和缓冲长度。不用伪色或未经证实的比例替代数值深度 |
| `MODE_CONFLICT` | 保留已开通道，核对当前模式。未知组合只按实际出帧判断，缺路可能报首帧超时 |
| `FIRST_FRAME_TIMEOUT`、`STREAM_STALLED` | 10 秒未收到首帧或已有图像 3 秒未更新。停止把旧帧视作有效，检查模式和带宽。若设备继续输出新帧可自行恢复 |
| `DEVICE_OFFLINE`、`READ_FAILED` | 按原序列号重开，默认依次等待 2、4、8 秒，随后维持 8 秒。当前连接成功编码有效帧后才重置。仅打开句柄、无效帧和旧连接迟到帧都不会重置。停止最后一路取消重连 |
| `STOPPING`、`STOP_TIMEOUT` | 正在释放或超过驱动的等待时间时，`stop` 和 `info` 返回 `state=stopping`，期间拒绝重启。继续查询 `info`，释放完成后返回 `idle` |
| `CLOSE_FAILED`、`STOP_FAILED` | 停止取流或关闭设备失败。两步均失败时保留停止错误码，`error` 同时列出 STOP 和 CLOSE 的原因。检查对应设备的释放情况 |

## 离线复验

按 [驱动开发环境说明](README.md) 准备依赖。以下命令不加载真实相机或操作机械臂。HTTP 用例只在回环地址启动临时 MCP 服务，ROS 消息用测试替身接收。

```sh
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q tests/test_dobot_*.py \
  tests/test_camera_contract.py tests/test_vendor_runtime*.py \
  tests/test_realman_ext_camera.py tests/test_realman_realsense.py
python3 scripts/check_service_yml.py dobot/cra
```

下阶段在现场画布检查配置重放和两路预览，使用已知距离核实深度，记录长时间运行中的帧号缺口及物理重连表现。
