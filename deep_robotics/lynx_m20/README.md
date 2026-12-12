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
- 双路相机：返回官方 H.265 RTSP 地址 `video1`/`video2`；文档明确相机不发布 ROS 2/DDS 话题。
- M20 Pro：将 `model_variant` 改为 `pro` 后，额外开放里程计、定位初始化、单点导航、取消和状态查询。

## 型号边界

默认 `model_variant: standard`。供应商文档明确建图、定位和内置导航仅 M20 Pro 支持，因此标准版不会注册导航工具。建图由 Pro 机载 `drmap` 命令管理，不通过本 Driver 远程执行高权限 shell。

供应商文档未提供舞蹈、自定义特技或关节位置控制接口，本 Driver 不虚构这些能力。

## 验证状态

机器人目前还没到位。协议编解码、能力契约、配置和 Python 语法已在开发机验证；Fast DDS 发现、真实状态机、速度方向、选配件存在性、充电及 Pro 导航仍需真机验真。首次联调前请确认系统版本为 V1.1.8、外接主机接入 `10.21.31.x` 或 `10.21.33.x` 网段，并确保没有与 `planner` 或 `charge_manager` 并发发布 `/NAV_CMD`。

## Optional microphone

Uses the existing Core audio/pcm-16k (AudioChunk, mono S16_LE, 16 kHz).
ALSA remains the default, and this card is disabled until explicitly enabled.
For verified M20 Pro HIKMICRO deployments, choose audio.backend=hikvision with
the approved isolated network, exclusive device audio access and a read-only
credential mount at /run/secrets/m20_hikvision.json. Use the existing CONFIG_PATH
deployment mechanism with the complete configuration, including model_variant:
pro. For HTTP, explicitly set allow_http=true; HTTPS verification stays enabled.
Never put credential values in Git. Audio starts only after an explicit MCP
start action; stop releases the direction and closes/restores the last session.
The other audio card is delivered separately and uses the same shared backend.
Local tests do not establish production image or physical audio acceptance.

HIKMICRO HTTPS now requires the same mounted device certificate and certificate CN as the camera/PTZ cards (`/run/secrets/m20_hikvision_device_cert.pem`); certificate chain and hostname checks remain enabled. The shared speaker PUT uses standard HTTP chunked framing, which still requires physical verification on its exact image. The component installs `requests` from `requirements.txt`, ALSA utilities for its optional ALSA backend and the shared `AudioChunk` message package. These dependencies increase the component image; apt uses `--no-install-recommends`, and source/build/log artifacts are removed after the ROS install tree is produced. The default ALSA backend needs host `/dev/snd` if explicitly enabled; this M20 Pro has no proven host ALSA device, so the current HIKMICRO acceptance path keeps ALSA disabled and uses the approved network-audio configuration.


## Optional HIKMICRO deployment files

The standard `service.yml` does not enable any HIKMICRO hardware. The image also ships `/deploy/hikvision.override.yml` as an explicit Compose override for an approved HIKMICRO deployment. Supply absolute paths to three existing host files using `M20_HIKVISION_CREDENTIAL_FILE` (credential JSON), `M20_HIKVISION_CA_FILE` (device certificate) and `M20_HIKVISION_CONFIG_FILE` (complete Driver YAML based on this image's config). All mounts are read-only and missing files are not silently created. The override sets `CONFIG_PATH=/run/secrets/m20_hikvision_driver.yaml` and Pro model selection; preserve the standard DDS service configuration. Enable only the Card being tested in that complete YAML; keep PTZ controls disabled until onsite safety checks pass. No credential values belong in Git, PR descriptions or shell arguments.

Use this override only through the approved Compose/Dashboard route. The project container workbench now has an opt-in HIKMICRO configuration panel for these three existing files. It validates the complete JSON configuration (also valid YAML), adds only the three read-only mounts and checks them after startup. Its 40 local tests pass; real Driver replacement through that path remains to be verified. Merely switching the image without preparing these files does not enable the hardware. Do not hand-edit company-generated Compose files. With the process-isolated bridge enabled, the parent runtime skips Core-domain participant creation; only the spawned child uses the fleet loopback profile.


The normal `service.yml` now consumes the three `M20_HIKVISION_*_FILE` host-path variables directly. When unset, read-only `/dev/null` placeholders leave hardware disabled and preserve the image's default config. To activate an approved complete configuration, also set `M20_HIKVISION_CONFIG_PATH=/run/secrets/m20_hikvision_driver.yaml`. Set these deployment environment values before company Compose/Dashboard creation; the separately shipped override is an alternative for an explicitly composed deployment, not an automatically loaded fragment. The project workbench validates the same concrete files and supplies the equivalent mounts/CONFIG_PATH directly.


For the optional host ALSA backend, the standard deployment intentionally supplies no sound device. To enable ALSA on a separately approved machine that actually has a sound card, apply `/deploy/alsa.override.yml` (maps `/dev/snd:/dev/snd` and sets `M20_ALSA_PASSTHROUGH=true`) along with an explicit enabled/device configuration. The factory rejects enabled ALSA before hardware initialization unless both the flag and mapped sound directory exist. The current M20 Pro HIKMICRO network-audio route needs no `/dev/snd` mapping.


The optional ALSA backend is intentionally retained for explicitly mapped supported machines, so `alsa-utils` remains in this component image to supply aplay/arecord without runtime package installation. Splitting a second ALSA-specific image would duplicate this Driver; the current bounded package growth is accepted as the cost of the retained backend. A failed device close never prevents a separate configuration-restore attempt; readback is required before discarding the original configuration, and unresolved close/restore phases remain latched for retry.
