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
- 机械臂和相机分别使用越疆 Python SDK 与海康 RGB-D SDK。标准 ARM64 镜像自带相机运行库。部署方应核对厂商许可及设备访问范围。
- 适配器延迟导入厂商的 `Mv3dRgbdImport.Mv3dRgbdApi` 和 `Mv3dRgbdImport.Mv3dRgbdDefine`。按厂商提供的结构调用，参考 [RGB-D SDK 说明](https://www.v-club.com/home/article/1467)、[SDK 头文件](https://gitee.com/Hikrobot/Mv3dRgbdSDK/blob/master/Include/Mv3dRgbdApi.h) 和 [Python 调用示例](https://www.iotword.com/34784.html)。每次取帧后复制数据再请求下一帧。使用现有设备模式，不改相机参数。
- 标准部署启动完整驱动。`DOBOT_CONTROLLER_IP` 未设置或为空时，仍使用原 LAN2 默认地址。只在主机环境中留空无法禁用反馈。临时单相机检查见下文。
- 经验证的模式参数放在 [config.yaml](config.yaml) 的 `ext_camera` 节中，或由 `CONFIG_PATH` 指向的配置提供。四项默认均为 `null`。不同设备若标定或输出模式不同，不应共用同一份参数。

### GitHub 标准部署

停止画布项目，确认机械臂停稳后，使用 GitHub 本次构建回执中的 `run-pr-image.sh` 命令。标准镜像已包含相机运行库，Jetson 无需安装 SDK、运行准备脚本或下载厂商包。刷新画布，选择海康设备和通道后开启智能控制。原有 PR 项目可原地更新，其他项目中的同名容器或占用 15746 的旧服务需要先安排切换。

- [多阶段构建](Dockerfile)默认从腾讯云镜像仓库按固定摘要复制[海康 ARM64 运行目录](third_party/README.md)，仅包含库、配置、绑定与开源许可声明。构建机须能读取该摘要。可选的归档源通过校验后复用[暂存逻辑](deploy/stage_ext_camera_sdk.py)。构建时断网检查 Python 导入和 USB3 Vision 传输库。标准服务不挂载宿主机 `/opt/dobot-camera`，请移除自行添加过的同路径挂载，以免遮住镜像内文件。
- `DOBOT_CAMERA_USB_DIR` 默认取 `/dev/bus/usb`。目录只读挂载，允许读写其中的 USB 字符设备（主设备号 189）。这允许热插拔后发现新编号，**容器的 USB 权限覆盖总线内的其他设备**，型号过滤只在适配器中生效。未开启特权模式，移除 `MKNOD`，不映射整个 `/dev`。要求更小范围时可将该变量指向只含指定相机节点的受管目录，保留 `BBB/DDD` 层级。纯机械臂可指定空目录。

以下为可选排障命令，仅核对容器挂载、加载 SDK 并列出 USB 节点，不启动取流。正式验收还需检查设备序列号、彩色和深度解码、停止与重开。

```bash
sudo docker inspect -f '{{range .Mounts}}{{println .Source .Destination .RW}}{{end}}' embodied-dobot-cra
sudo docker exec embodied-dobot-cra python3 -B -c 'from Mv3dRgbdImport.Mv3dRgbdApi import Mv3dRgbd; print("RGB-D SDK OK")'
sudo docker exec embodied-dobot-cra ls -lR /dev/bus/usb
```

### Jetson 临时单相机联调检查

标准部署跳过本节。保留单节点配置用于两种现场检查。一是让联调容器只接触一台已确认的相机并关闭控制器反馈，二是将候选 SDK 与镜像内置版作对照。覆盖文件用空的 tmpfs 遮住总线目录，只映射选中的设备节点。基础服务的 189 通配规则仍由 Compose 继承，容器已移除创建节点的 MKNOD 能力。设备编号改变时须重新生成覆盖文件。构建和标准启动均不使用这个脚本。

[检查脚本](deploy/ext_camera_compose.py)在 Linux ARM64 主机上执行，读取 sysfs，按 VID、PID 和型号选中相机并核对字符设备号。多台时请用 `--port` 指定脚本列出的物理路径。路径用于本轮挂载，画布仍按 SDK 序列号绑定。两个实例可共享这一个节点。

在源码仓库根目录运行以下命令，仅检查 Compose 合并结果。第二个输入是脚本输出的临时覆盖配置。第一个输入必须是平台已经生成的完整 Compose 文件，仓库中的 `deploy/service.yml` 只是一段服务定义。

```bash
set -euo pipefail
probe=dobot/cra/deploy/ext_camera_compose.py
base=/opt/phanthy-motus/docker-compose.yml
overlay=$(python3 -IB "$probe" --usb-only)
printf '%s\n' "$overlay" | docker compose -f "$base" -f - config --quiet dobot-cra
```

若要检查完整运行库，请准备来源和授权已核实的本地 Linux ZIP。以下命令与上例在相同环境下运行。[暂存脚本](deploy/stage_ext_camera_sdk.py)仅支持本次验证的 V1.4.0.3 目录与绑定布局。使用新的私有目录，现有目录不会被覆盖。脚本不运行厂商安装程序，也不修改原始压缩包、系统库或 USB 内存设置。

```bash
sdk_zip=/path/to/SDK_Mv3dRgbd_Linux_V1.4.0.3_250213.zip
stage=$(mktemp -d)/runtime
python3 -B dobot/cra/deploy/stage_ext_camera_sdk.py "$sdk_zip" "$stage"
overlay=$(python3 -IB "$probe" --sdk-dir "$stage")
printf '%s\n' "$overlay" | docker compose -f "$base" -f - config --quiet dobot-cra
```

- `--usb-only` 只读挂载主机的 libusb。新版暂存目录使用 SDK 自带的 USB 库，并将下列三个目录分别只读挂载至 `/opt/dobot-camera/` 下的相同位置。保留旧版手工准备的扁平目录兼容。两个模式都只映射选中的一个 USB 节点，权限为 `rw`。
- `Mv3dRgbdSDK/lib/aarch64` 提供 RGB-D 动态库及配置。暂存脚本检查 ARM64 文件头，未做厂商签名认证。
- `MVS/lib/aarch64` 提供相机控制库、USB 传输库和相对链接。在 `CommonParameters.ini` 副本的 `[U3V]` 下设置 `TransferWays=1`。实测保留默认传输块 1 MiB 与缓存 5 即可启动，未调整主机 `usbfs_memory_mb`。
- `python/Mv3dRgbdImport` 提供两个厂商绑定文件。仅在副本中把写死的 linux64 主库路径改成容器内对应的 ARM64 绝对路径。
- 临时配置用两个空的 tmpfs 遮住标准服务的 USB 目录和镜像内置 SDK，再加入指定节点和已检查的库。它显式清空控制器地址并关闭自动重启。核对合并后的配置没有其他设备映射，平台未恢复旧关节参数。完整镜像仍包含机械臂插件。不要将该配置直接用于运行中的机械臂项目。

### 何时重新生成临时覆盖配置

使用暂存目录的 `--sdk-dir` 会将 `PYTHONPATH` 设为 `/work:/opt/dobot-camera/python`，将 `LD_LIBRARY_PATH` 设为 `/opt/dobot-camera/Mv3dRgbdSDK/lib/aarch64:/opt/dobot-camera/MVS/lib/aarch64`。`--usb-only` 仅将库搜索路径 `LD_LIBRARY_PATH` 设为 `/opt/dobot-camera/usb`。Compose 会替换基础服务中对应变量的整项值，不会自动拼接原有路径。

每次重新插拔 USB、重启主机、更换 SDK 目录，或基础镜像、服务配置、生成脚本中的 `PYTHONPATH` 或 `LD_LIBRARY_PATH` 发生变化后，都需重新运行检查脚本生成覆盖配置。若原服务依赖其他 Python 或动态库目录，需在覆盖配置中显式保留。去掉上例的 `--quiet`，在本机检查合并结果中的路径、挂载和 USB 节点，避免沿用旧映射。

重新生成文件不会更新运行中的容器。应用变更需另行安排重建服务。驱动自身的重连仅在目标设备仍对容器可见时生效。

### 相机模式参数

| 键 | 约束 |
| --- | --- |
| `depth_scale_m` | 每个 C16 单位对应的米数。未配置时每次打开后查询浮点型 ZUnit。自动识别只接受 0.1 至 100 毫米（含边界），除以 1000 得到米。该范围用于排除量纲误报，非厂商标定范围。超界时禁发深度，彩色可用 |
| `depth_invalid_values` | 厂商无效码列表，元素为 0 到 65535 的整数。显式配置优先。仅在 ZUnit 通过上述范围检查且固件为 `V2.5.1 250228 1488529` 时自动使用 `[0]`。其他固件需明确提供无效码 |
| `yuv422_order` | 仅对 YUV422 生效，按已确认布局设为 `yuyv` 或 `uyvy`。YUV 转换假设 BT.601 有限范围。JPEG、平面 RGB、NV12、NV21 无需此项 |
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

每台相机分别用一条线程采集、一条线程编码。编码繁忙时，每个通道只保留最新一帧待编码图像。每个发布者也只保留最新一帧，慢实例不会造成其他订阅积压。断线后丢弃旧连接的待处理帧和迟到的编码结果。该策略适合实时预览，无法保证逐帧存档或两路消息严格配对。

| 通道 | 默认命名空间下的话题示例 | 画布 | `CompressedImage.format` |
| --- | --- | --- | --- |
| 彩色 | `/dobot_cra/ext_camera/wrist_rgb/rgb` | `image/jpeg` | `jpeg` |
| 深度 | `/dobot_cra/ext_camera/wrist_depth/depth` | `image/depth-zlib` | `16UC1; compressedDepth zlib` |

使用核心域的 `sensor_msgs/msg/CompressedImage` 和传感器 QoS。通过 [stream_semantics](../../common/camera_contract.py) 声明光学帧 ID、编码和单位。消息采用本机 ROS 发布时间，未提供硬件采集时间，深度流未执行到彩色图的配准。因此 `hardware_capture_timestamp_available` 和深度通道的 `depth_aligned_to_rgb` 均为 `false`。这两个字段描述当前输出，设备能力需另行验证。

与 RM75 一样，工具清单的 `image/jpeg` 是静态占位。画布（agent-core `79e5402`）在 `web/js/canvas.js` 的 `_openTopicDetailFor` 中用实例 ID 查询 `info.topic_out`，将实际话题和格式交给右栏。深度实例按 `image/depth-zlib` 选择 `web/js/renderers/camera.js` 的深度渲染器。若查询失败可能沿用旧端口。换路后重新打开右栏，确认帧计数持续增长，避免把初次缓存误认为新帧。

按实例查询时，`info.camera_info` 中的一条[相机声明](../../common/camera_info.py)与 `topic_out` 的话题和格式一致。彩色尺寸在首帧发布后填写，深度始终声明 **640 × 480**。深度首帧发布后，`vendor.content_xywh` 给出有效区域的左上角坐标和宽高。停止或重连时清除上一轮测得的尺寸和区域。镜头未标定，`source="unknown"`，视场角、内参和畸变系数留空。预览不能直接推导机械臂坐标。

彩色只接收适配器输出的平面 RGB8、JPEG、已确认顺序的 YUV422 或 NV12/NV21。深度仅接收小端 C16，输出小端 uint16 毫米值，zlib 解压后 614400 字节。无效码、换算溢出和低于 1 mm 的读数置零。仅对同一通道连续重复的非零帧号去重，避免帧号一直为零时预览卡住。

深度按最近邻等比适配，保留源尺寸及有效矩形。旧版实测 1536 × 1280 缩至 576 × 480，左右各补 32 列。今后填入 `K` 或视场角时须换算到 640 × 480 输出坐标系，计入缩放与补边。若使用原始标定参数，须先通过 `vendor.content_xywh` 把有效像素映射回源图。

### 海康字段依据

对照 V1.4.0.3 原包的 `Res/demo/python/Mv3dRgbdImport/Mv3dRgbdDefine.py`。第 328 行的 `MV3D_RGBD_FRAME_DATA.nValidInfo` 为 0 表示有效，位 0 表示丢包，位 1 表示触发标识符无效。适配器拒绝非零标志的整组图像。第 50、51、53、54 行定义的错误码如下。

| SDK 常量 | 数值 | 驱动错误 |
| --- | --- | --- |
| `MV3D_RGBD_E_ABNORMAL_IMAGE` | `0x8006000A` | `FRAME_INVALID` |
| `MV3D_RGBD_E_LOAD_LIBRARY` | `0x8006000B` | `SDK_MISSING` |
| `MV3D_RGBD_E_DEVICE_OFFLINE` | `0x8006000D` | `DEVICE_OFFLINE` |
| `MV3D_RGBD_E_ACCESS_DENIED` | `0x8006000E` | `ACCESS_DENIED` |

## 诊断和恢复

检查 `discovery_error` 和 `discovery_message` 确认发现阶段，再按实例查 `error_code` 和 `error`。全局插件启动只预热枚举，取流按需进行。

保存新设备绑定时最多等待枚举 1.5 秒，超时保留原绑定并提示稍后重试。启动时仍最多等待 0.75 秒。设备清单缓存 2 秒。只要仍有相机会话，包括正在重连或等待释放的会话，列卡和查询状态都沿用缓存，避免后台 USB 枚举干扰取流。判断在线状态请查实例的 `fresh` 和错误码。要发现新接入的设备，等所有会话释放且缓存到期，再刷新工具清单。

| 状态 | 操作 |
| --- | --- |
| `SDK_MISSING`、`ENUM_FAILED`、`ENUM_TIMEOUT`、`NO_DEVICE` | 核对厂商库、型号和 USB 枚举。其他工具可继续使用 |
| `START_FAILED` 且返回 `0x80060005` | 检查 USB 传输资源，以及装载的 SDK 副本是否启用了 `[U3V] TransferWays=1` |
| `DEVICE_BUSY`、`ACCESS_DENIED` | 退出独占程序，核对进程账号和设备规则，修复后停启。厂商只返回通用拒绝时不推断被占用 |
| `COLOR_FORMAT_UNKNOWN`、`DEPTH_UNIT_UNKNOWN`、`FRAME_INVALID` | 核对采集模式、比例、无效码、字节顺序和缓冲长度。不用伪色或未经证实的比例替代数值深度 |
| `MODE_CONFLICT` | 保留已开通道，核对当前模式。未知组合只按实际出帧判断，缺路可能报首帧超时 |
| `FIRST_FRAME_TIMEOUT`、`STREAM_STALLED` | 10 秒未收到首帧或已有图像 3 秒未更新。停止把旧帧视作有效，检查模式和带宽。若设备继续输出新帧可自行恢复 |
| `DEVICE_OFFLINE`、`READ_FAILED` | 按原序列号重开，默认依次等待 2、4、8 秒，随后维持 8 秒。当前连接成功编码有效帧后才重置。仅打开句柄、无效帧和旧连接迟到帧都不会重置。停止最后一路取消重连 |
| `STOPPING`、`STOP_TIMEOUT` | 正在释放或超过驱动的等待时间时，`stop` 和 `info` 返回 `state=stopping`，期间拒绝重启。继续查询 `info`，释放完成后返回 `idle` |
| `CLOSE_FAILED` | SDK 明确报告关闭失败。返回 `state=error`，阻止重开和后台枚举，需排查设备释放情况 |

## 离线复验

按 [驱动开发环境说明](README.md) 准备依赖。以下命令不加载真实相机或操作机械臂。HTTP 用例只在回环地址启动临时 MCP 服务，ROS 消息用测试替身接收。

```sh
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q tests/test_dobot_*.py \
  tests/test_camera_contract.py tests/test_vendor_runtime*.py \
  tests/test_realman_ext_camera.py tests/test_realman_realsense.py
python3 scripts/check_service_yml.py dobot/cra
```

下阶段在现场画布检查配置重放和两路预览，使用已知距离核实深度，记录长时间运行中的帧号缺口及物理重连表现。
