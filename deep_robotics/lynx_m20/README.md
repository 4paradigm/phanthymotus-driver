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

## 雷达与聚合状态

- `lidar` 订阅 `topics.lidar`（默认 `/LIDAR/POINTS`）。M20 Pro 的 `rsdriver` 默认合并前后雷达，因此这一路包含两颗雷达的数据。固件已配置独立发布后雷达时，在 Driver 配置中设置 `lidar_rear_enabled: true`，其点云话题由 `topics.lidar_rear` 指定（默认 `/LIDAR/POINTS2`）。两张卡使用 Best Effort 接收 PointCloud2，按最高 20 Hz 输出 `sensor/pointcloud` 供画布查看。
- 点云卡返回原始点数、输出点数、坐标帧和机器人域发现的发布者数量 `source_publishers`。等待首帧为 `waiting`，断流为 `stale`，最近一帧无有效坐标为 `invalid`。`info` 同时返回 `topic_out` 和 `source_status`。
- M20 Pro 机身 DDS 使用镜像内的 `fastdds-pro.xml`，以 8 MiB UDP 收发缓冲接收大点云，并在 loopback 和 GOS 机内地址 `10.21.31.104` 显式声明发现及数据地址。其他部署地址可通过 `FASTRTPS_DEFAULT_PROFILES_FILE` 或 `FASTDDS_DEFAULT_PROFILES_FILE` 指定对应配置。
- 雷达开关表示设备使能。M20 Pro 的原始点云还依赖 NOS 的 DDS 点云中继和部署环境的 Fast DDS 配置。若雷达已开启但 `source_publishers` 仍为零，核对 NOS 上的 `multicast-relay.service` 与运行驱动的 DDS 配置。现场连接方式见[厂商 M20 Pro 点云准备说明](https://github.com/DeepRoboticsLab/lightning-lm-deep-robotics#61-m20-pro)。

镜像包含 `/deploy/service.yml`，供 Motus 和 PR 镜像部署使用。服务默认以 M20 Pro 只读模式启动，MCP 监听本机地址，机身 DDS 继续使用 Pro 点云配置，Core DDS 在独立进程中使用宿主机只读挂载的 loopback 配置。标准版可设置 `M20_MODEL_VARIANT=standard`。
- `state` 保留原始 ROS 数据及原生报告。`stream_status` 记录每路的机器人话题和接收时效，`basic_server.report_status` 记录原生报告的时效和协议错误。`age_s` 按 Driver 本地单调时钟计算，连续流和原生报告超过 3 秒标记为 `stale`。急停、充电及 GNSS 在发布周期未经验证时显示最后一次读数 `last_known` 和接收时长。读取实时状态时应同时检查这些字段。里程计的 `pose_validity` 独立于数据时效，收到定位置信度为零的有效报告时标记为 `invalid`，其余情况标记为 `unverified`。

## 型号边界

默认 `model_variant: standard`。供应商文档明确建图、定位和内置导航仅 M20 Pro 支持，因此标准版不会注册导航工具。建图由 Pro 机载 `drmap` 命令管理，不通过本 Driver 远程执行高权限 shell。

供应商文档未提供舞蹈、自定义特技或关节位置控制接口，本 Driver 不虚构这些能力。

## 验证状态

机器人目前还没到位。协议编解码、能力契约、配置和 Python 语法已在开发机验证；Fast DDS 发现、真实状态机、速度方向、选配件存在性、充电及 Pro 导航仍需真机验真。首次联调前请确认系统版本为 V1.1.8、外接主机接入 `10.21.31.x` 或 `10.21.33.x` 网段，并确保没有与 `planner` 或 `charge_manager` 并发发布 `/NAV_CMD`。
