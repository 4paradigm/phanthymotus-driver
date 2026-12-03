# Y1 两板只读检查记录（2026-12-03）

本次通过 SSH 检查系统、文件、配置和容器，并在原厂 ROS 容器内短时只读订阅。未修改硬件模式、停止容器、重启服务、使能关节或发布运动命令。订阅探测只创建临时 DDS 配置和短时 ROS participant。

## 导航板 192.168.1.4

- hostname `ubt`，Debian 12；有线接口 `end0=192.168.1.4/24`。
- ROS bridge：`ros-adapter.service`，配置 `/etc/robot/ros-adapter/config.toml`。
- 机器人 ROS domain **23**；有线 FastDDS profile 白名单 `.4`，initial peer `.254`。
- 已启用里程计、IMU、ToF、地图、路径、足迹、障碍点云、姿态 TF；arm pose / arm joint bridge 当前禁用。
- 宿主机检查的 Python 环境中没有当前 driver 所需的官方 SDK。宿主机搜索范围未找到可直接使用的 SDK wheel 或 Y1 URDF。

## 运控板 192.168.1.112

- hostname `vision`，Ubuntu 22.04；有线接口 `eth0=192.168.1.112/24`（另有 192.168.11.* 地址）。
- `/etc/robot/hardware/config.toml` 的 `[hardware_interface].mode="container"`。
- 配置明确说明：container 模式不初始化 ROSA CameraService / JointControlService，也不注册这些服务；rosa 模式会先停止 udoke 容器，二者不能同时持有相机 USB 和关节通道。不能为了让 SDK worker 工作而无条件切换模式。
- 原厂相机和运动容器正在运行。存在 `walker-task.grpc_rosa_bridge-1`，其 `rosa_bridge` 是原厂内部桥接，不能据名称认定为当前 worker 的兼容 RPC 服务。
- 宿主机系统 Python 和 `/opt/python3.12/bin/python3.12` 均无 `rosa`、`cruzry1`、`grpc`。

### 容器里的 ROSA 与文档 SDK 不同

在 `walker-task.grpc_rosa_bridge-1` 加载原厂 entrypoint 后：

- Python 模块：`/opt/rosa/rosa_py/lib/python3.10/site-packages/rosa`。
- 包版本：`rosa_py 2.0.0`。
- `hasattr(rosa, "RobotAppContext") == False`。
- `importlib.util.find_spec("rosa.hardware") is None`。
- 提供 Node、Reader、Writer、Client、Service、Action 等基础 API，不能直接运行当前使用高层 hardware API 的 worker。

因此“没有 SDK”的准确边界是：**尚未找到当前 worker 所需、与文档接口匹配的高层 Python SDK**。不能说板上完全没有 ROSA。

### 已找到模型与协议候选

`walker-motion.hw-1` 内：

- `/opt/walker/avatar_description/share/avatar_description/urdf/avatar_v1/avatar_v1.urdf`，robot name 为 `avatar_description`，有外部 mesh 引用。
- `/opt/walker/manipulation_platforms/share/manipulation_platforms/config/urdf/` 下多套 Walker、Cruzr S2/S3 等 URDF。
- `/opt/walker/motion/share/motion/proto/motion_control.proto`，实际内容为 `linear_ervo_control.LinearServoService`，只有 LinearServo 命令与状态定义；不能按文件名认为它是完整双臂/底盘控制协议。

上述资产尚未确认与本机 Y1 的关节命名、标定、尺寸及实际运行模型一致；不自动拷贝为本驱动默认 URDF，也不凭候选 proto 发运动指令。下一步需追踪当前活动配置引用，并确认厂商可交付的完整模型及依赖。

## 有线 ROS 只读实测

位置：运控板原厂 `walker-ros.ros2-1` 容器，ROS Humble。

普通默认发现配置仅发现 `/rosout` 和 `/parameter_events`。随后使用与外挂 reader 同样的隔离方式：domain 23、UDPv4、接口白名单 `.112`、initial peer `.4`、显式单播 locator；成功发现实际桥接数据。

10 秒订阅窗口（BEST_EFFORT）：

| Topic | 类型 | 收到条数 |
|---|---|---:|
| `/odom` | `nav_msgs/msg/Odometry` | 496 |
| `/imu` | `sensor_msgs/msg/Imu` | 2023 |
| `/scan` | `sensor_msgs/msg/LaserScan` | 152 |

同时发现：`/map`、`/slam/pose`、`/tf`、`/tf_static`、`/tof/tof0/points`、`/tof/tof1/points`、`/pnc/local_map`、`/pnc/global_path`、`/pnc/local_path`、`/pnc/arm_footprint`、`/pnc/robot_footprint`、`/pnc/forbidden_zones`、`/pnc/obstacle_cloud`。

这些发现不等于已实现全部卡片：当前外挂模式仅适配 `/odom`、`/imu`、`/scan`。ToF 是 PointCloud2，不能冒充深度图卡；地图、路径、姿态 TF 也不能冒充导航控制或底盘急停反馈。跨板读取三路标准数据已验证，但外挂 Jetson 的网卡、实际 DDS 版本、ARM64 镜像及端到端发布仍待接线验证。


## 待提交代码的端到端验证

在运控板的既有 ROS Humble 容器内，通过 `/tmp` 临时放入待提交代码运行 `smoke_external.py --interface eth0 --check-core`，验证同一份 `external_ros.py`、`WorkerClient`、`ImuSensorPlugin`、`LidarSensorPlugin`、`LocoStatePlugin`，没有安装服务或新依赖。

- `health.state=ready`，三路 source age 均小于 1 秒。
- 激光每帧 2000 个 ranges，odom frame 为 `odom`，激光 frame 为 `laser`。
- 本机 loopback domain 42 observer 收到 IMU、里程计与 LaserScan 卡片消息，测试结果 PASS。
- 实测发现并修复 SIGTERM 退出时的 `ExternalShutdownException` 和重复 shutdown；烟测使用独立 RPC 端口，测试文件在结束后清理。
- ROSA `/mc/joint_states` 能读到左右各 7 个关节及 `prismatic_joint` 共 15 项，说明旧版运行栈存在关节状态路径；它没有自动成为外部 ROS domain 23 的 `/joint_states`，仍需额外协议/桥接适配。
- 旧版 ROSA 相机话题确认是 `shm_msgs/msg/Image512k`，位于 `/sensor/camera/{head_front_rgbd,wrist_left_rgbd,wrist_right_rgbd}/{color,depth}/raw`。它们不是当前外挂标准 ROS reader 可直接订阅的 `sensor_msgs/Image`，也不能把共享内存地址当成跨机图像数据。

现阶段无法确认完整控制与相机能力已完成；剩余接入需要厂商提供兼容高层 SDK，或针对旧版原厂运行栈实现并验证专用适配器。默认外挂模式只注册可可靠提供的三张传感器卡及可选模型卡，SDK 模式保留现有完整卡片定义。


## 外挂 Jetson 卡片格式与时间语义复测

外挂板 `192.168.123.15`，机器人网卡 `eno1=192.168.1.77/24`。现有 Y1 容器更新前的 `/work` 备份到 `/home/nvidia/cruzr-y1-backups/20261203-232304/work`。通过独立临时 reader 先验证新代码，再更新 Y1 容器；未修改机器人两板服务或发出运动命令。

- Kuavo5-w 格式：laser_scan 首口为 `sensor/pointcloud`/UInt8MultiArray，第二口为 `data/json`/String。原生 LaserScan 的 `/scan` 保留但不再冒充 JSON 可视化端口。
- 5 秒直接订阅测得 IMU 150 条（30Hz）、激光点云 50 条、原始扫描 JSON 50 条、位姿展示 50 条、motus.odom/1 50 条。
- 抽查点云 envelope 为 `(point_step=16, count=1298)`，保持二维扫描 z=0、真实 laser 轴。
- 源 ROS 整数纳秒时间与 Jetson 接收时间分别保存，未宣称时钟映射经过验证。重复/倒退采集时间不能刷新缓存年龄。
- `/slam/pose` 尚无有效样本；单独只读探测 `/tf` 也只收到机械臂/升降链，没有有效 map→base_link。当前显示明确标记 `pose_source=odometry, frame_id=odom, localization_state=loading`，不能宣称已接通 map 定位。
- MCP 能列出 23 个工具；未接通的 SDK 相机/执行卡返回 unavailable，动作拦截，不会因为恢复可见而启用物理控制。model 是资源工具，可能不显示在传感器卡片列表。
- 同步加入 reader 启动竞争恢复：laser_scan 不会因首次连接失败永久留在 idle。

本次实测覆盖数值传输与格式/频率，不等于前端旧画布缓存已更新或 PR519 的相机计算能力已完成。已有 laser_scan 节点需要刷新/重新绑定 pointcloud 输出，已有 loco_state 节点需区分展示与 Navi 端口。未来相机的 registered RGB-D、真实 K/尺度/外参、源时钟和计算 IMU 能力仍需要单独验证。
