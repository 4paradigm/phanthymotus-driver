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

部署环境变量 `M20_MODEL_VARIANT` 优先于 YAML 的 `model_variant`；公共镜像保留 `standard` 默认值。M20 Pro 真机部署应明确设置 `M20_MODEL_VARIANT=pro`，使里程计、导航及设备注册名称与实际型号一致。非法型号值会在硬件节点初始化前报错，不静默降级。供应商文档明确建图、定位和内置导航仅 M20 Pro 支持，因此标准版不会注册导航工具。建图由 Pro 机载 `drmap` 命令管理，不通过本 Driver 远程执行高权限 shell。

供应商文档未提供舞蹈、自定义特技或关节位置控制接口，本 Driver 不虚构这些能力。

## 验证状态

机器人已到位。2026-12-11 在 M20 Pro GOS 对 `host_health` 候选代码完成隔离式只读真机验证：真实 procfs/sysfs/rootfs 指标、临时 MCP query/start/stop/restart，以及 Core 跨容器 DDS 数据流通过；共收到 7 帧，停止期间 0 帧。该测试未切换正式镜像，生产 MCP 当前仍未注册本轮候选 `host_health`；官方镜像、生产 MCP 与 Dashboard/Canvas 验收仍待完成。其他 Fast DDS 状态机、速度方向、选配件、充电及 Pro 导航仍需各自独立真机验真。首次联调前请确认系统版本为 V1.1.8、外接主机接入 `10.21.31.x` 或 `10.21.33.x` 网段，并确保没有与 `planner` 或 `charge_manager` 并发发布 `/NAV_CMD`。

## host_health

Registered by default, including when an older configuration omits the `host_health` section. Set `host_health.enabled: false` to disable the card explicitly. Use the `query` action to read current metrics.

Read Linux procfs CPU delta, memory, thermal zones, root filesystem capacity and raw fan PWM on demand and in the periodic data stream. `pwm_raw` is read only from the container-visible `/sys/class/hwmon`; only the single `pwmfan` device's `pwm1` (0–255) is accepted. The GOS Driver container exposes `/sys` as a read-only sysfs mount; the Card never writes PWM or fan-control attributes. Missing, invalid or ambiguous values are null. It is not RPM, and no fan control is exposed. No remote SSH or arbitrary commands. Scope explicitly driver-visible, not proven host identity. Historical CPU104/106 types absent in pinned message package; remote AOS/NOS remain unknown, no fabricated three-host results.
The live DDS stream intentionally uses a compact flat view for the existing Canvas renderer: `cpu_usage_pct`, `mem_used_pct`, `mem_used_gib`, `mem_total_gib`, `disk_used_pct`, `disk_used_gib`, `disk_total_gib`, `max_temp_c`, `soc_temp_c`, `gpu_temp_c`, `npu_temp_c`, and `pwm_raw` (not RPM). Memory/disk capacities use GiB (2^30 bytes). Temperatures are measured zones, not inferred CPU readings. Missing measurements are null, including error samples, and AOS/NOS remain unknown. MCP `query` and `info` preserve the original full-precision raw schema (byte counts and all thermal zones). The stream keeps its topic, data/json format, and lifecycle but changes its payload from nested raw diagnostics to flat display fields. Consumers needing the raw diagnostics should use MCP. No Core/front-end changes.


## Optional inspection_camera

- Default disabled; register only when `inspection_camera.enabled: true` and the approved credential/certificate mounts are present.
- Preview repeatedly reads the device's native JPEG snapshot endpoint and publishes each fresh frame to the existing `image/jpeg` Topic. It uses no RTSP URL or FFmpeg child process. The device response bounds actual rate; failures stop after three consecutive attempts, and `stop` waits for the worker to exit.
- `snapshot` performs one independent bounded GET and publishes the original JPEG to `/snapshot`. JPEG SOF supplies actual dimensions; no device settings change.
- HTTPS uses the mounted device certificate and certificate CN with chain and hostname checks. Credentials never appear in process arguments.
- Real channel 101 visually matches visible light. A short direct Card preview received three distinct 2688×1520 JPEG frames, then stopped and completed a separate snapshot. Official image, MCP/Core/Canvas and user acceptance remain outstanding.

## network_status

Driver 网络命名空间的只读状态卡默认注册，`network_status.enabled: false` 可显式禁用。`query/info` 保留每个接口和路由的原始结构；启动后的 DDS 流输出适合 Canvas 展示的扁平标量，不改变网络配置。可选网关 ICMP 探测默认关闭，仅在显式启用后按需查询。


## Optional HIKMICRO deployment files

The standard `service.yml` does not enable any HIKMICRO hardware. The image also ships `/deploy/hikvision.override.yml` as an explicit Compose override for an approved HIKMICRO deployment. Supply absolute paths to three existing host files using `M20_HIKVISION_CREDENTIAL_FILE` (credential JSON), `M20_HIKVISION_CA_FILE` (device certificate) and `M20_HIKVISION_CONFIG_FILE` (complete Driver YAML based on this image's config). All mounts are read-only and missing files are not silently created. The override sets `CONFIG_PATH=/run/secrets/m20_hikvision_driver.yaml` and Pro model selection; preserve the standard DDS service configuration. Enable only the Card being tested in that complete YAML; keep PTZ controls disabled until onsite safety checks pass. No credential values belong in Git, PR descriptions or shell arguments.

Use this override only through the approved Compose/Dashboard route. The project container workbench now has an opt-in HIKMICRO configuration panel for these three existing files. It validates the complete JSON configuration (also valid YAML), adds only the three read-only mounts and checks them after startup. Its 40 local tests pass; real Driver replacement through that path remains to be verified. Merely switching the image without preparing these files does not enable the hardware. Do not hand-edit company-generated Compose files. With the process-isolated bridge enabled, the parent runtime skips Core-domain participant creation; only the spawned child uses the fleet loopback profile.


The normal `service.yml` now consumes the three `M20_HIKVISION_*_FILE` host-path variables directly. When unset, read-only `/dev/null` placeholders leave hardware disabled and preserve the image's default config. To activate an approved complete configuration, also set `M20_HIKVISION_CONFIG_PATH=/run/secrets/m20_hikvision_driver.yaml`. Set these deployment environment values before company Compose/Dashboard creation; the separately shipped override is an alternative for an explicitly composed deployment, not an automatically loaded fragment. The project workbench validates the same concrete files and supplies the equivalent mounts/CONFIG_PATH directly.
