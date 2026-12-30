# CR3A 外接相机 · ext_camera

[卡片设计与离线原型](docs/ext_camera/README.md) · [验收记录](docs/ext_camera/ACCEPTANCE.md)

本卡沿用 [RM75](../../realman/rm75_6f_v/camera.py) 的多实例传感器接口，目标设备为通过 USB 连接的海康机器人 MV-DB02SNU。每个实例独立配置一台设备和一路图像。没有机械臂控制命令，也不需要相机用户填写控制器 IP。

**当前验证范围**　Jetson 上的 MV-DB02SNU（`2bdf:0001`）由 480M 复测到 5000M。隔离容器已通过单节点映射和 libusb 枚举检查。未取得目标型号的 ARM64 SDK，未打开相机或验证真实帧率、双路及 DDS。模拟图像只在测试中使用。

## 画布操作

1. 项目停止时拖入 `ext_camera`。齿轮中选择带序列号的设备和 `rgb` 或 `depth`，再保存。主卡没有输入口，右侧只有一个图像输出口。近红外的侧别和模式尚未确认，暂不开放。
2. 开启智能控制，点“查看数据流”。右侧一次显示一路。关闭预览后订阅继续。要看两路，停止后再拖一张同样的卡，选择相同设备和另一通道。重新启动后分别查看。
3. 使用正式画布修改绑定前先停项目。换路后重新打开右栏，核对话题与格式。如有同步启动错误，画布可能回滚整个项目。

`device_path` 与 `channel` 都是实例字段。设备值为 `hikrobot://` 加按 UTF-8 百分号编码的稳定序列号。首次留空在启动时选择第一台可用设备。进程内停流保留选择，重连只匹配原 ID。需要跨重启保持绑定时，请显式选择设备并保存。设备离线时若画布尚未恢复历史选项，请勿清空原设备值重新保存。列表来自缓存，重新探测后需刷新工具清单。

## 接入前提

- 机械臂已有的越疆 Python SDK 与相机的海康 RGB-D SDK 各自独立。默认依赖只增加 Pillow。仓库不分发海康二进制包。实机需核实支持本机型、系统和 Linux aarch64 的厂商发行包、授权、动态库、Python 版本以及运行账号的最小 USB 访问范围。
- 适配器延迟导入厂商的 `Mv3dRgbdImport.Mv3dRgbdApi` 和 `Mv3dRgbdImport.Mv3dRgbdDefine`。按厂商提供的结构调用，参考 [RGB-D SDK 说明](https://www.v-club.com/home/article/1467)、[SDK 头文件](https://gitee.com/Hikrobot/Mv3dRgbdSDK/blob/master/Include/Mv3dRgbdApi.h) 和 [Python 调用示例](https://www.iotword.com/34784.html)。目标发行包的函数签名、初始化与缓冲区生命周期仍须对照实物核验。使用现有设备模式，不改相机参数。
- 部署配置不自动挂载全部 USB，也不放开设备权限。`DOBOT_CONTROLLER_IP` 未设置时部署模板仍使用原 LAN2 默认地址。仅使用相机时可显式传空字符串，并确认平台没有恢复旧的关节连接参数。
- 经验证的模式参数放在 [config.yaml](config.yaml) 的 `ext_camera` 节中，或由 `CONFIG_PATH` 指向的配置提供。四项默认均为 `null`。不同设备若标定或输出模式不同，不应共用同一份参数。

### Jetson 单相机联调检查

[检查脚本](deploy/ext_camera_compose.py)在 Linux ARM64 主机上执行，读取 sysfs，按 VID、PID 和型号选中相机并核对字符设备号。多台时请用 `--port` 指定脚本列出的物理路径。路径用于本轮挂载，画布仍按 SDK 序列号绑定。两个实例可共享这一个节点。

在源码仓库根目录运行以下命令，仅检查 Compose 合并结果。第二个输入是脚本输出的临时覆盖配置。第一个输入必须是平台已经生成的完整 Compose 文件，仓库中的 `deploy/service.yml` 只是一段服务定义。

```bash
set -euo pipefail
probe=dobot/cra/deploy/ext_camera_compose.py
base=/opt/phanthy-motus/docker-compose.yml
overlay=$(python3 -IB "$probe" --usb-only)
printf '%s\n' "$overlay" | docker compose -f "$base" -f - config --quiet dobot-cra
```

- 现场主机和测试容器均为 Ubuntu 22.04 aarch64。覆盖文件将单个 USB 字符设备按原路径映射为 `rw`，将主机 `libusb-1.0.so.0` 的实际文件只读挂载到私有库目录。跨系统版本时须重新核对动态库依赖。此检查不会写设备或更改权限。
- 取得可信的厂商包后，按下方约定准备专用目录，改用 `--sdk-dir /path/to/staged-runtime`。脚本检查所列文件、主库的 ELF 架构和目录边界，将两个子目录只读挂载。该布局是本项目的联调约定。通过静态检查仍需确认发行包支持目标型号、所有依赖可加载、Python 3.10 绑定和初始化流程匹配。

```text
staged-runtime/
  lib/libMv3dRgbd.so           # 同目录放置配套的 ARM64 动态库
  python/Mv3dRgbdImport/
    Mv3dRgbdApi.py
    Mv3dRgbdDefine.py
```

- 这是独立相机联调配置，显式清空控制器地址、关闭自动重启并移除 MKNOD。默认服务保持不变，平台不会自动应用它。不要将其直接用于运行中的机械臂项目。检查前确认基础服务未启用特权或全量设备挂载，合并后的配置不会自动移除已有映射。
- USB 重连可能改变节点号。每次重插、重启后重新生成并核对，旧映射不能用于新节点。应用映射需要后续单独安排重建服务。驱动自身的重连机制仅在目标设备仍对容器可见时生效。

| 键 | 约束 |
| --- | --- |
| `depth_scale_m` | 每个原始 C16 单位对应多少米，有限正数。未知时禁发深度 |
| `depth_invalid_values` | 厂商无效码列表，元素为 0 到 65535 的整数。确认无额外无效码时可用空列表。不能在未知时套用其他设备的数值 |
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

实例名须完整匹配 `[A-Za-z_][A-Za-z0-9_-]{0,127}`。例如 `cam-a` 和 `cam_a` 规范化后冲突，不能同时保留。多个实例可以使用同一台相机、同一通道，采集和编码只做一次。每个发布者只保留一份待发最新帧，慢实例不积压其他订阅。

| 通道 | 默认命名空间下的话题示例 | 画布 | `CompressedImage.format` |
| --- | --- | --- | --- |
| 彩色 | `/dobot_cra/ext_camera/wrist_rgb/rgb` | `image/jpeg` | `jpeg` |
| 深度 | `/dobot_cra/ext_camera/wrist_depth/depth` | `image/depth-zlib` | `16UC1; compressedDepth zlib` |

使用核心域的 `sensor_msgs/msg/CompressedImage` 和传感器 QoS。光学帧 ID 按物理设备与通道生成，时间戳为本机 ROS 发布时间。硬件时间能力和彩深配准状态未知。深度输出为 **640 × 480 小端 uint16 毫米值**，zlib 解压后 614400 字节。无效码、非有限、溢出和低于 1 mm 的读数置零。按最近邻等比适配，保留源尺寸及有效矩形。例如 1280 × 1024 缩至 600 × 480，左右各补 20 列。预览未经标定，不能直接推导机械臂坐标。

## 诊断和恢复

检查 `discovery_error` 和 `discovery_message` 确认发现阶段，再按实例查 `error_code` 和 `error`。全局插件启动只预热枚举，取流按需进行。

| 状态 | 操作 |
| --- | --- |
| `SDK_MISSING`、`ENUM_FAILED`、`ENUM_TIMEOUT`、`NO_DEVICE` | 核对厂商库、型号和 USB 枚举。其他工具可继续使用 |
| `DEVICE_BUSY`、`ACCESS_DENIED` | 退出独占程序，核对进程账号和设备规则，修复后停启。厂商只返回通用拒绝时不推断被占用 |
| `COLOR_FORMAT_UNKNOWN`、`DEPTH_UNIT_UNKNOWN`、`FRAME_INVALID` | 核对采集模式、比例、无效码、字节顺序和缓冲长度。不用伪色或未经证实的比例替代数值深度 |
| `MODE_CONFLICT` | 保留已开通道，核对当前模式。未知组合只按实际出帧判断，缺路可能报首帧超时 |
| `FIRST_FRAME_TIMEOUT`、`STREAM_STALLED` | 10 秒未收到首帧或已有图像 3 秒未更新。停止把旧帧视作有效，检查模式和带宽。若设备继续输出新帧可自行恢复 |
| `DEVICE_OFFLINE`、`READ_FAILED` | 按原序列号重开，间隔从 2 秒递增至最多 8 秒。停止最后一路取消重连 |
| `STOP_TIMEOUT`、`CLOSE_FAILED` | 未确认释放时禁止同一设备再次打开。等待清理或检查 SDK 关闭结果 |

## 离线复验

按 [驱动开发环境说明](README.md) 准备依赖。以下命令不加载真实相机或操作机械臂。HTTP 用例只在回环地址启动临时 MCP 服务，ROS 消息用测试替身接收。

```sh
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q tests/test_dobot_*.py \
  tests/test_camera_contract.py tests/test_vendor_runtime*.py \
  tests/test_realman_ext_camera.py tests/test_realman_realsense.py
python3 scripts/check_service_yml.py dobot/cra
```

后续实机阶段需分项留证。先核对实际 SDK 与权限，再记录枚举、打开、单路首帧、深度单位和实际速度，最后验证彩深共用、停一路、断线恢复和资源释放。
