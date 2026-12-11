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
