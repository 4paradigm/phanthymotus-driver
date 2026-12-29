# Phanthy Motus 硬件驱动

[English](README.md) | [官网](https://motus.phanthy.com)

**[Phanthy Motus](https://github.com/4paradigm/phanthymotus)** 具身智能平台的硬件驱动集合。

每个驱动是一个独立的 [MCP](https://modelcontextprotocol.io) HTTP 服务器，将硬件能力暴露为工具。驱动启动后自动注册到 [Phanthy Motus Agent Core](https://github.com/4paradigm/phanthymotus)。

## 可用驱动

| 驱动 | 硬件 | 端口 | 说明 |
|------|------|------|------|
| [`dobot/cra`](dobot/cra/README.md) | 越疆 Dobot CRA V4 | 15746 | 官方 SDK；30 Hz 六轴骨架、关节角度与绝对关节运动 |
| `unitree/g1` | Unitree G1 人形机器人 | 15701 | 运动控制、机械臂、麦克风、扬声器、LED、状态监控 |
| [`primebot/q1`](primebot/q1/README.md) | 启元 Q1 探索版 | 15748 | 电池遥测、原厂姿态、上肢动作录制与选取回放、机身麦克风、行走状态、原生基座里程计、移动控制、头部相机拍照录像和原生语音播报 |
| `engineai/t800` | 众擎 T800 开发版 | 15708 | ROS2/Native SDK、全身状态、舞蹈/手势序列、虚拟手柄、运动与高低层控制 |
| [`unixai/panther`](unixai/panther/README.md) | UniX AI Panther | 15792 | CycloneDDS/domain 0 真机链路、进程隔离的 Agent Core 桥接、状态感知与安全门控的移动操作能力 |
| `deep_robotics/lynx_m20` | 云深处山猫 M20 | 15716 | 官方 ROS 2/Fast DDS 接口与 basic_server TCP/UDP 原生控制，隔离标准版和 Pro 能力 |
| `deep_robotics/s10_pro` | 云深处山猫 S10 Pro | 15745 | 明文 TCP 原生协议、状态/故障上报、运动、设备和导航控制 |
| `chasing/qianjiao_p200_pro` | 潜行科技潜鲛 P200 Pro ROV | 15739 | MAVLink v1/UDP 6DOF 运动控制、锁定/解锁、心跳和连接状态 |
| [`limx/tron2`](limx/tron2/README.md) | 逐际动力 TRON2 双臂机器人 | 15791 | 头部/左右腕RGB摄像头、关节骨架与夹爪示意、双臂 MoveJ及自动验证复位 |
 | `brainco/revo2` | BrainCo Revo 2 灵巧手 | 15706 | 手指位置/预设手势/LED 控制、状态遥测，触觉版附带指尖触觉遥测 |
| `linkerhand/l20_lite` | 灵心巧手 L20 Lite | 15733 | USB-RS485/Modbus 115200、10 关节控制与状态读取 |
| [`phanthy/office`](phanthy/office/README.md) | 办公室场景：前台 Windows 电脑 + 打印机 | 15750 | 经 SSH 查询当天访客并在访客系统网页上打印访客贴 |
| [`linkerhand/l20`](linkerhand/l20/README.md) | 灵心巧手 L20-10 | 15734 | USB-CAN、16 主动关节控制、数字手势、自适应接触停止抓握与独立触觉感知，共四张卡片 |
| `phanthy/remote_control` | 远程控制桥接 | 15710 | 远程控制中继 |
| [`qarmbot/armcafe`](qarmbot/armcafe/README.md) | 千臂智能咖啡机（QarmBot ArmCafe） | 15752 | 云端 REST API（两张 actuator 卡片）：状态与菜单查询、单/多杯下单制作与艺术拉花上传、口令门控全量云端运维 |

**Panther 升级提示**　旧挂载已启用 `plugins.base_drive` 且速度上限有效时，若未设置 `plugins.base_servo.enabled`，升级重启后画布会显示 [`base_servo`](unixai/panther/README.md)。这种情况下卡片只能空跑，运行时配置不能开启实动。要隐藏卡片，在挂载配置中明确设置 `plugins.base_servo.enabled: false` 后重启驱动。升级后先核对工具列表和 `info` 的空跑状态。

## 快速开始

### 环境要求

- Docker（ARM64）
- 一个运行中的 [Phanthy Motus Agent Core](https://github.com/4paradigm/phanthymotus) 实例

### 通过 Web Dashboard 部署（推荐）

最简单的方式是通过 Agent Core 的 Web Dashboard 部署驱动。在顶部菜单进入 **部署** —— 可以浏览已审核发布的驱动版本，选择版本后一键部署，无需手动构建。

### 构建和部署自定义驱动

如果需要从源码构建或开发自定义驱动：

```bash
cp .env.example .env  # 填写镜像仓库凭据

# 构建指定驱动
./build.sh unitree/g1
./build.sh engineai/t800
```

不传参数时，`build.sh` 会显示交互式多选菜单，选择要构建的驱动。也可以直接传路径用于 CI：

```bash
# 构建多个驱动
./build.sh unitree/g1 phanthy/remote_control
```

驱动容器启动后会自动向 Agent Core（`http://<agent-core>:15678/api/mcp`）发送注册请求。注册成功后即可在 Web Dashboard 中看到设备及其工具。

### 本地运行（无需 Docker）

```bash
cd unitree/g1
pip install -r requirements.txt
python main.py
```

## 工作原理

1. 驱动作为 MCP HTTP 服务器在指定端口启动
2. 驱动向 Agent Core 发送注册请求
3. Agent Core 通过 MCP `initialize` 和 `tools/list` 发现驱动的工具
4. 工具对 LLM Agent 可用，并显示在 Web Dashboard 中
5. LLM Agent 通过 MCP `tools/call` 调用工具
6. 需要文件的工具声明 `format: file` + `uploadTo: "mcp"`，字节经 `POST /file/upload`
   进到本容器（`common/file_intake.py`），回包给出的是**容器内部**的绝对路径 ——
   不需要任何共享挂载。详见 [README_dev.md 的 File Arguments 一节](README_dev.md#file-arguments-format-file-and-post-fileupload)。

## 开发新驱动

想要为新硬件添加驱动？请参阅 **[驱动开发指南](README_dev.md)** 获取完整规范，包括：

- MCP 协议实现（JSON-RPC 2.0 方法）
- 工具定义规范（`inputSchema`、`configSchema`、`multiInstance`、`x-action-params`）
- 实例管理（`multiInstance` 标志、configSchema `scope` 字段）
- 配置字段格式 —— 敏感字段（`format: "password"`、`x-sensitive`），以及「扫码装 App」
  「用手机连上这台机器人」的二维码（`format: "qr"`）
- Plugin 生命周期（`__init__`、`get_tool`、`start`、`stop`、`dispatch`）
- `driver.yaml` 和 `config.yaml` 元数据格式
- 注册与心跳机制
- 端口分配（15700–15799 范围）

简要概述：
- 每个驱动实现 MCP JSON-RPC 2.0 over HTTP（`initialize`、`tools/list`、`tools/call`）
- 工具命名规范：`{设备}_{动作}`（如 `loco_move`、`mic_start`）
- 驱动端口范围：**15700–15799**

参见 [CONTRIBUTING.md](CONTRIBUTING.md) 了解开发环境搭建和 PR 指南。

---

## 音频驱动与 ASR 兼容性要求

任何向感知层 ASR 插件发布音频的驱动，必须满足以下要求。不满足要求的驱动会导致 ASR 收到音频但始终无输出（VAD 静默丢弃不合规的帧）。

### ROS2 消息类型

```
audio_msgs/AudioChunk
  std_msgs/Header header
  string format          # 必须为 "audio/pcm-16k"
  uint8[] data           # 原始 PCM 字节
```

### PCM 格式

| 参数 | 要求 |
|------|------|
| 编码 | 16-bit 有符号整数，小端序（PCM_S16_LE） |
| 采样率 | **16 000 Hz** |
| 声道数 | **单声道（1 channel）** |
| `format` 字段 | `"audio/pcm-16k"` |

### 帧大小

| 参数 | 约束 |
|------|------|
| 最小值 | **1 024 字节**（512 个采样点 ≈ 32 ms） |
| 推荐范围 | 1 024 – 4 096 字节（32 – 128 ms） |

**小于 1 024 字节的帧会被 VAD 静默丢弃**，这是"ASR 有音频输入但没有文字输出"最常见的原因。

### 48 kHz USB 麦克风的常见陷阱

大多数 USB 音频设备的原生采样率为 48 000 Hz。降采样到 16 000 Hz 后，一个 512 帧的 ALSA period 只有 **170 个采样点（340 字节）**——低于最小值。必须将重采样输出积累到缓冲区，凑够 512 个采样点后再发布：

```python
TARGET = 1024  # 字节 — 512 个 int16 采样点 @ 16 kHz
_buf = bytearray()

# 在采集循环内，重采样到 16 kHz 之后：
_buf += resampled_bytes
while len(_buf) >= TARGET:
    chunk, _buf = bytes(_buf[:TARGET]), _buf[TARGET:]
    msg = AudioChunk()
    msg.format = "audio/pcm-16k"
    msg.data = list(chunk)
    publisher.publish(msg)
```

`unitree/g1/ext_devices.py` 的 `ext_mic` 插件已应用此模式。

完整的 VAD 调参选项参见主仓库 [perception/README.md](https://github.com/4paradigm/phanthymotus/blob/main/perception/README.md)。

## 许可证

[Apache License 2.0](LICENSE)
