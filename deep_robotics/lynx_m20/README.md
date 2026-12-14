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
- ROS 2 / Fast DDS：`/MOTION_STATE`、`/GAIT`、`/NAV_CMD`、`/MOTION_INFO`、`/IMU`、选配启用的统一雷达只读通道、硬急停、选配充电和 GNSS。
- 运动：起立、趴下、软急停、4 种官方步态、归一化轴控制、导航速度与停止。`axis`/`velocity` 支持 `duration`：留空默认 1 秒，大于 0 时持续刷新并到期自动归零，明确设为 0 时持续到独立 `stop`；底层 0.5 秒失联看门狗保持生效。ROS 2 起立会按文档等待反馈后执行 `state=1 → state=17`。
- 运动事件：新增只读 `motion_events` Sensor，发布动作请求/接受、真实运动状态与步态变化、运动开始/更新/停止、定时结束和命令失败；请求接受与真实反馈确认分开记录。
- 选配自主充电：开始、退出和异常强制复位。
- 设备与状态：前后灯、常规/导航/辅助模式、休眠与自动休眠、16 关节反馈、双电池、温度和错误列表。
- 双路相机：返回官方 H.265 RTSP 地址 `video1`/`video2`；文档明确相机不发布 ROS 2/DDS 话题。
- M20 Pro：将 `model_variant` 改为 `pro` 后，额外开放里程计、定位初始化、单点导航、取消和状态查询。

## 统一 lidar（只读原始传感器）

单个 `lidar` Sensor 取代原 `lidar` + `lidar_rear` 两个公开入口，并吸收双雷达 IMU 实现。四个独立输出：

| 通道 | 厂商输入 | Core 输出后缀 | 格式 |
|---|---|---|---|
| front | /LIDAR/POINTS | lidar/front | sensor/pointcloud |
| rear | /LIDAR/POINTS2 | lidar/rear | sensor/pointcloud |
| imu201 | /LIDAR/IMU201 | lidar/imu201 | data/json |
| imu202 | /LIDAR/IMU202 | lidar/imu202 | data/json |

- 默认 `lidar.enabled: false`，不开机自动订阅。确认 DDS/硬件后按配置启用，再调用 start；stop 仅停止本卡订阅，不控制雷达电源。两路原始点云默认禁用，只有确认 ROS 兼容的实际源后才启用；两路 IMU 以 201/202 标识，不假设物理前后位置。
- info 返回各通道 enabled/running/fresh/age_s/sample/error、源 Topic 和输出。ready 表示至少一条已启用通道有新鲜样本，all_enabled_fresh 才表示已启用通道全部新鲜。3 秒无新样本标记陈旧并清除返回样本；不制造数据，不用融合点云替代原始数据。
- 点云输出仅为 Canvas XYZ 预览（每帧最多 50000 点、每路最多 10 Hz），过滤非有限值，保留源帧和源时间元数据；Canvas 显示轴变换不是雷达外参。非 XYZ 原始字段不在首版输出范围。IMU 保留原始源标识、时间戳、姿态/角速度/加速度，无效协方差标记为空。
- 旧画布中 `lidar_rear` 及旧 `lidar` Topic 连线需要迁移。历史 #186 改用 /grid_map_3d 融合点云；本 PR 不修改或接管该上层功能，合并前须协调共享 ID 与集成冲突。建图、地图展示、地形、定位、导航保持独立。
- 目前原始前后雷达 bare DDS 的 ROS 兼容性未确认；IMU 历史有样本，但真实 Driver、Core、Canvas 多输出连接以及物理安装位置仍需验收。默认禁用不代表硬件不存在。

## 型号边界

默认 `model_variant: standard`。供应商文档明确建图、定位和内置导航仅 M20 Pro 支持，因此标准版不会注册导航工具。建图由 Pro 机载 `drmap` 命令管理，不通过本 Driver 远程执行高权限 shell。

供应商文档未提供舞蹈、自定义特技或关节位置控制接口，本 Driver 不虚构这些能力。

## 验证状态

机器人目前还没到位。协议编解码、能力契约、配置和 Python 语法已在开发机验证；Fast DDS 发现、真实状态机、速度方向、选配件存在性、充电及 Pro 导航仍需真机验真。首次联调前请确认系统版本为 V1.1.8、外接主机接入 `10.21.31.x` 或 `10.21.33.x` 网段，并确保没有与 `planner` 或 `charge_manager` 并发发布 `/NAV_CMD`。
