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

## 相机卡（camera_front / camera_rear）

供应商只给 RTSP：`rtsp://<host>:8554/video1`（前视）与 `video2`（后视），编码是 **H.265**。
把地址原样声明给画布取不到画面——RTSP 不是浏览器协议，H.265 在浏览器端解码支持也不完整。

因此这张卡做真实取流：容器内的 `ffmpeg` 解 H.265，转成 **`image/jpeg`** 发布到
`/{namespace}/lynx_m20/camera_front|rear`，画布按 `image/jpeg` 渲染。源码流仍是 H.265，
在 `source_codec` 里如实标注。镜像因此装了 `ffmpeg`（见 Dockerfile）。

**契约**

- `start` / `stop` 是 **per-lane** 的：画布上前后视是两张独立的卡，`start` 前视只起前视那一路，
  `stop` 前视也不会碰到后视的 ffmpeg。返回值仍是 `{"state": "running"}` / `{"state": "idle"}`。
- 每一路各自持有取流线程、`ffmpeg` 进程和一个停止标志；某一路的线程因为 spawn 失败退出后，
  再 `start` 这一路会重新拉起，不会被上一次的失败永久锁死。
- `info`（或直接读卡）返回扁平标量：`lane`、`topic`、`source_rtsp`、`source_codec=h265`、
  `output_format=image/jpeg`、`decoder=ffmpeg`、`fps`、`max_width`、`quality`、`frames`、`restarts`、
  `width`、`height`、`last_frame_bytes`、`last_frame_age_s`、`last_error`、`last_error_at`，
  以及 `camera_info`（`motus.camera/1` 声明）。
- `width`/`height` 在拿到首帧之前是 **null**：出厂没给分辨率，猜一个会让下游按错误尺寸算偏移；
  首帧后用 JPEG 的 SOF 实测值填充。

**什么算故障 / 什么情况 null**

- 只有拼成完整 JPEG（`FFD8…FFD9`）才发布，半帧不发给 DDS——否则画布会一直等下一帧。
- ffmpeg 退出（相机重启、网线断、地址错）记一次 `restarts` 并在 1 秒后重连；`last_error` 保留 stderr 最后一行。
- 镜像里没有 `ffmpeg` 时 `start` 仍返回 running，但 `last_error` 写明 `ffmpeg not found`，不做静默失败。
- 出厂未提供内参，`camera_info` 的 `K`/`half_fov_rad` 为 **null**、`distortion_model=unknown`；不抄别的镜头数据。
- `fps` ∈ [1,30]、`max_width` ∈ [160,1920]、`quality` ∈ [2,31]，越界启动即 `ValueError`，不 clamp。
- 相机 IP 与 `basic_server.host` 不同时，用 `plugins.camera.rtsp` 按 lane 覆盖地址。

## 型号边界

默认 `model_variant: standard`。供应商文档明确建图、定位和内置导航仅 M20 Pro 支持，因此标准版不会注册导航工具。建图由 Pro 机载 `drmap` 命令管理，不通过本 Driver 远程执行高权限 shell。

供应商文档未提供舞蹈、自定义特技或关节位置控制接口，本 Driver 不虚构这些能力。

## 验证状态

机器人目前还没到位。协议编解码、能力契约、配置和 Python 语法已在开发机验证；Fast DDS 发现、真实状态机、速度方向、选配件存在性、充电及 Pro 导航仍需真机验真。首次联调前请确认系统版本为 V1.1.8、外接主机接入 `10.21.31.x` 或 `10.21.33.x` 网段，并确保没有与 `planner` 或 `charge_manager` 并发发布 `/NAV_CMD`。
