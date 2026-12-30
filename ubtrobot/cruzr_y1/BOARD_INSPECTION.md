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


## 原厂原生接口适配与外挂板复测（本次补全）

以下结果更新前述“仅三张传感器/依赖 SDK”的历史结论。检查通过外挂 Jetson 进入三板，没有切换原厂运行模式或执行真实运动。

- 导航板原生 gRPC 的 protobuf 元数据来自当前 `0.10.0+build.78` 固件；反射未实现，静态接口加 ServiceResolver 注册发现可用。仅保留实际需要的五份裁剪 descriptor，不复制 SDK 或可执行文件。
- ServiceResolver 使用显式空 `key={}` 列出服务；注册中心的 JointControl、Workflow 等端口动态分配，按精确 service_fqn 发现。Navigation v1/v2、Localization v1、Lift v1、Motion v1 存在；当前 InFlightWorkflowStatus 为 current_none。
- 电池 PowerManager 实测 99%、charging=true；急停 false、底盘 autonomous/moving=false。电压/电流/温度原值单位未核实，Android 电池绝不是机器人电池。
- 运控原厂 rosbridge `192.168.1.112:9090` 可以传递 Image512k 的固定容量 base64 字节；按 step×height 截断，不能把容量当图像长度。头部、左右腕 RGB/深度六路均收到真实 640×360，彩色 YUY2、深度16UC1，CameraInfo存在。关节收到15项，包含prismatic_joint。
- 导航板前后双目彩色 1280×720，左右ToF深度240×90：读取、编码和按卡片启停均已验证。仅停止本驱动启动的流，保留原厂预先开启的流。
- JointControlService 仅列出 joint-torso-lift；实测绝对关节位置0.3799996m。原厂配置限位[-0.4,0.43]；未发送SetTargets，不能宣称升降动作已验收。
- 原厂 manipulation_controller 已拥有双臂/升降资源。`udoke-containers.sh stop` 删除原厂容器并改变自动启动策略，重建约数十秒，不做 start/stop 自动切换。arm 使用已注册 Motion 工作流，未猜测任意关节目标协议。
- 当前原厂avatar_v1 URDF通过固定只读SSH命令获得28855字节、19个关节，实测15项关节名称均可匹配。没有复制mesh，完整视觉模型尚不保证；前端prismatic渲染能力也不等于关节反馈已接通。
- 交互板 `.111:5555` ADB 已由操作员开启。rk809声卡只接受双声道；speaker标准输入仍为单声道S16LE/16kHz，主机复制为双声道，通过FIFO供tinyplay读取。直接打开ADB stdin的/proc/fd失败，已改为固定命名FIFO。主机RPC静音流实测64000字节、进程存活，stop后进程退出。没有播放可听声音，未验收音质/系统提示音并发。
- 移除屏幕预览/亮度卡；speaker提供audio/pcm-16k AudioChunk输入，兼容Core pcm_16k_16bit_mono标识，过滤EOF魔数，session/sequence校验、有界队列、断流租约，不提供WAV文件工具、TTS或麦克风的虚假能力。
- 现有驱动镜像缺少audio_msgs，已在Jetson用现成编译工具构建标准AudioChunk接口，产物约1000KB；定义与框架ros-base一致。Dockerfile用独立构建阶段，只复制安装产物，不新增apt包。
- 新增grpcio/protobuf/websocket-client固定版本在ARM64 Python3.10实测可安装，临时目标目录含依赖约19MB；现有容器PyYAML5.4.1、Pillow12.3.0。完整新镜像构建/分层体积仍待CI，不把这些数值当镜像新增层精确大小。

外挂容器更新前备份：`/home/nvidia/cruzr-y1-backups/20261204-010548/work`。只更新、重启Y1容器；原厂三板服务和框架其他容器未重启。

生命周期复测：MCP列出25工具；进程启动后imu/camera_head/joints/battery/speaker均idle。显式start后13个被测采集卡均running、无错误；stop均idle。另一次domain42观察收到head22帧、head_depth22帧、front16帧、rear15帧、左右ToF19/20帧、joints26条、battery5条；标准AudioChunk静音输入speaker发送15块、error=null，stop返回idle。测试结束已停止所有测试卡片。

loco/nav/localization/arm/lift已补原生协议与离线回归，但没有真实执行运动。原厂工作流空闲检查不是原子控制权租约；仍需操作员在场验证方向、限位、停车、取消与其他控制端互斥。light服务ID、夹爪协议、任意关节目标及完整mesh资产仍未确认。


## mic 卡补全

交互板采集设备为card0/device0，支持双声道S16LE/16000Hz；原始 Capture MIC Path 为 MIC OFF，直接tinycap获得全零。临时选择Main Mic后1秒录音出现非零样本；探测录音已删除、通路恢复。

实现mic按需采集：主机tinycap→命名FIFO→双声道取平均→mono PCM16k→loopback RPC→ROS AudioChunk。实机证实tinycap在FIFO末尾写44字节WAV头，因此采集器始终保留末尾44字节，不将其发布为声音。无录音文件落盘，无新增依赖。

完整框架DDS验证4秒收到38帧/121600字节，帧长度3200、格式audio/pcm-16k，invalid=0，peak=96，dropped=0；stop返回idle后1秒内新增帧0，tinycap进程退出且通路恢复MIC OFF。进程启动后mic为idle；断流租约、缓冲丢旧、重复帧拒绝、PCM混音与通路恢复有离线覆盖。仅验证收音链路，未做说话识别率、远场和回声消除验收。

更新前备份：`/home/nvidia/cruzr-y1-backups/20261204-012337-mic/`。默认工具数增加为26；结束测试时mic已停止。麦克风通路是Android共享状态，恢复只针对本卡从OFF修改且仍为Main Mic的情况；不是系统独占的控制权租约。


## joints 双输出、本地模型与必要性复核

按当前需求，灯控不急，机械夹爪无需控制，不再把夹爪列为待补的软件能力。

原实现仅一个端口且在JSON/skeleton之间切换，并依赖Jetson主机SSH读取URDF；这不满足本次确认的双输出要求。现已固定声明`state/joint_state`（JointState data/json）与`state/joints`（sensor/skeleton），从同一实测快照输出；模型缺失或名称不匹配时仅抑制关节图，原始反馈不中断。URDF原样打包resource/cruzr_y1.urdf，19关节，与15项实测名称匹配，mesh未打包。此名称/关节树验证不等于所有几何/标定均已验证，安装内还有规划用球形URDF。

实机复测：MCP模型从本地读取，无SSH；两路各20条，15关节，末帧timestamp_ms一致，prismatic_joint两路均0.379999995m。stop后1秒新增(0,0)。Core原前端只注册revolute且仅旋转，已在本地框架及外挂Core静态文件补充prismatic平移、continuous旋转及无效值拒绝；前端Node行为回归通过。无需网格即可画URDF关节链；完整外观模型才需要mesh。升级后需刷新画布端口/页面缓存。

清理了运行时模型SSH、model RPC、Android info RPC、重复模型重试/每轮订阅、无用导入和无用音频停止记录；保留SDK兼容路径，不声称默认部署需要这些兼容代码。独立DDS reader隔离机器人domain23与框架domain42，其余gRPC/rosbridge/ADB分别服务不同原厂接口，不能只为减少文件数把它们去掉。

机械臂查到原厂MetaMove/follow_joint_space_trajectory配置（含14个目标角、durations、规划器开关）、ArmTask(task_name,yaml_args)、/mc/manipulation/action/service，以及librobot_motion_sdk.so等共享库/示例二进制。部署未提供可核实Y1目标角接口的完整SDK头文件/示例源码；直接JointControl服务目前仅有升降。没有运行可能立即运动的SDK示例，没有发布RawRobotCommand或切换controller。现有arm为Motion预置工作流，尚不能宣称arm_control任意角度完成；还需核实Y1在线任务schema、joint顺序/单位/限位、取消/反馈及原厂控制权协作。

本轮热更新备份：`/home/nvidia/cruzr-y1-backups/20261204-014537-joints/`。驱动/主机桥已同步，Core仅更新skeleton.js静态资源，未重启其他框架服务；两路测试均已停止。


## 仅driver的相机合并与代码精简

用户要求不改框架：本地skeleton.js恢复原状、删除本轮前端测试；Jetson从`20261204-014537-joints/skeleton.js`备份恢复，两侧SHA256均为88f4cd74b9c932aa3002de580053bbeafa099cc7568aa4a3b605ecc48cbd5484。前述“同步前端补丁”属于已撤回的历史操作，当前交付仅driver。

参考Panther的真实URDF索引/模型哈希约定，joints补idx、type、position_unit和model_sha256，升降始终保留米。Panther当前代码也未将平移伪装成角度；不承诺现有前端可实时画升降平移。

参考RealMan的实例配置，合并为单一multiInstance camera，选择device_path/channel；共享流归属计数，最后一个实例才关闭流。Jetson实测16工具、camera.multiInstance=true、启动无活跃实例。head_a/head_b同RGB各13帧、depth14帧、front14帧、ToF15帧；停head_a后head_b继续增加5帧，config-only腕部保持idle，stop_all后活跃实例为空。

移除未使用SDK worker/安装脚本/隧道及其测试、旧角度控制和灯控占位；RPC必要服务器部分保留为rpc.py。去除后端模式开关，只运行实际验证的原生服务路径。此次工具由26收敛为16，实际可用的传感器/控制/音频能力保留；未验证的任意角度控制不冒充可用。

本轮备份：`/home/nvidia/cruzr-y1-backups/20261204-020248-compact/`。所有测试实例已停止，未执行运动。


## base_drive / controlled_spatial / base_servo

执行loco更名base_drive；nav和localization合并controlled_spatial，新增Navi伺服base_servo，仍16张工具。loco_state是反馈卡，名称及双端口保持。

从SLAM当前可执行文件提取导航proto元数据，只保留接口定义。配置明确MapRepository为127.0.0.1:3005、Navigator为3004；外挂Jetson只读探测确认Mapper/Localizer/MapRepository均在3005，Navigator在3004。当前FindAllMaps=[]，GetActiveMapUuid空，Mapper IDLE，Navigator STOPPED，Localizer MAP_LOADING。MAP_LOADING中的pose竟有约7.39e20/1.65e19坐标，故非tracking位姿不交付给打点/导航。

Localization v1的instruction schema为可选timeoutMs和pose(position.x/y,rotation)，supports_pause=false，supports_restore=false；其职责是已有地图上定位/重定位，不是odom reset。Navigation v2支持navigateTo/moveLineTo、mapUuid、destination、linearSpeed等，使用原厂工作流核对终态。

controlled_spatial接入建图完成保存、地图列举/选择/删除、按UUID持久打点、重定位、导航到点/坐标及状态/取消。打点存Jetson数据目录，不猜测厂商Marker.type整数含义，不覆盖原厂墙线/路网。地图服务具名错误字段已按存在性解析为失败。地图/动作超时不重放命令，不报告假终态；地图加载请求与活动UUID确认明确区分。

base_servo使用共享ControlSink的motus.control/1检查链和独立线程的过期/看门狗；只有显式start且dry_run=false才发速度。实际ROS域42空跑收到20条Navi格式指令，accepted20/rejected0，pause/resume/stop正常，未执行真实运动。后续补expected_hz限制接收检查频率、恢复清空旧队列，避免高频输入放大步长或重放暂停命令。

本轮备份`/home/nvidia/cruzr-y1-backups/20261204-022135-base-spatial/`。未写入原厂地图、未建图、未发导航/重定位/底盘运动命令；实际地图闭环需在有地图和操作员在场时验收。framework仓库未修改。

最终回归110项通过；无效位姿过滤后，controlled_spatial start/list_maps/get_pose/get_localization_quality/stop实机只读复测正常，get_pose明确available=false。最终base_servo空跑再次accepted20/rejected0，暂停恢复及停止正常，所有被检查传感器保持idle。新增原厂Navigator忙态检查和按本驱动实际速度请求归属的隐式停车，拒绝接管后不制动其他任务。未改framework。


## Review修复：YUY2依赖与音频桥鉴权

两项反馈成立。YUY2原先隐式import NumPy，现改Pillow有限范围BT.601 Y/Cb/Cr展开，使用已声明依赖，无新增镜像包。离线子进程主动阻止NumPy导入，覆盖YUY2三种编码名、行padding、黑白像素和无效几何。Jetson真实头部帧在同样禁用NumPy条件下编码成功：640×360 JPEG、72458字节、约32.7ms（单帧值，非性能基准）。

Jetson音频桥安装时生成32字节随机secret（64位hex）并保留于主机用户私有目录，文件0600，通过systemd LoadCredential交给服务；driver凭据复制至已有数据卷`/opt/phanthy-motus/data/cruzr_y1/audio.token`（root/0600）。未读取/打印凭据内容到会话，不进入仓库、compose环境或命令行。请求要求Bearer、JSON-RPC2.0、32位请求ID、具名method/params准确字段；服务拒绝未经授权/畸形请求，客户端核对响应ID。日志不记录headers、body或原始路径。loopback仍保持，凭据隔离其他普通本机用户，不声称隔离同一用户/root。

实机未授权POST返回401；经driver客户端授权speaker.status成功，mic采集10帧并stop idle。systemd服务active，主机用户token和driver token权限均600；令牌由安装器生成，升级保持稳定并重启服务。114项driver测试、compileall、DDS检查通过。未执行底盘运动，未改framework或前端。

本轮备份：`/home/nvidia/cruzr-y1-backups/20261204-131138-review-auth/`。新增认证是主机服务的访问边界，不增加运行镜像依赖；保留Dockerfile内DDS XML作直接容器启动默认值，正常Compose仍使用规范host只读挂载。


## 2026-12-04 关节、相机、底盘状态与音频复测

仅修改 driver；无框架/前端改动、无底盘/升降/手臂运动。备份：`/home/nvidia/cruzr-y1-backups/20261204-sensors-audio/`。

- 原始 URDF 连接完整；当前 skeleton renderer 仅为 revolute/fixed 绘制骨段，prismatic 被跳过。model 返回显示专用固定快照补齐躯干；实测 prismatic_joint=0.379999m。原始文件和控制语义不改，未采样时标记 reference-only；升降后需重载模型，不承诺实时平移。
- 移除 chassis_state 卡，2Hz 查询状态合并 loco_state 展示口。实机 moving=false、fault=false、estop=false、模式 AUTONOMOUS。IMU/关节/位姿展示无嵌套 dict；Navi odom 保留 motus.odom/1。DDS 6秒订阅约 IMU170、joints59、loco60、odom60条，含发现时间。
- 相机独立采集和编码线程，单槽最新帧、源去重、stop等待两线程、best-effort/depth1；默认10Hz，rosbridge queue1/throttle80ms。RGB+depth同开10秒99/98帧，最近年龄35/2ms；不是浏览器端到端延迟。未增加镜像依赖。
- speaker 原先 Playback Path=OFF，新增按需SPK及归属感知恢复（保留继承SPK，不覆盖其他路由）。标准 PCM topic 15帧经完整链路、无传输错误，但操作员反馈短音未听见，不能算声学验证成功。单独5秒流式探针读到SPK、ALSA RUNNING、硬件指针推进；操作员随后离开现场，按其要求暂停声音测试，5秒听感待重新验证。最早直接有限WAV两声提示音操作员确认听见。info增加host进程/通路状态，不凭发送帧数冒充硬件正常。
- mic 在操作员确认说话的20秒测试中，Main Mic/Hands Free Mic 左声道去直流RMS约16.6–16.7、右约2.5，只有底噪；48kHz对照播放提示音仍无明显响应。Android mic mute=false，只有rk809录音设备，无USB麦克风；导航/运控板无ALSA录音设备，运控Pulse只有null.monitor。原厂语音尚未测试，实际麦克风接线/可用通路待确认。保留原始PCM，不放大底噪伪造波形；info增加DC/AC RMS和near_silence诊断。临时诊断录音已删除、路由均恢复OFF。

本机122项离线回归、compileall、DDS服务检查通过。容器中整仓关联测试不适用于/work平铺目录（缺少其他驱动/build.sh），另有运行时环境覆盖测试配置的失败；使用部署环境下组件测试单独复核（51项通过），不将其隐藏为全部测试通过。未构建新镜像；Jetson当前为源文件热更新，容器重建会回到旧镜像，需发布新构建后升级。


## Review 修复：升降控制与 URDF 限位

反馈中的限位不一致成立：原生配置 [-0.4,0.43]m，avatar URDF 为 [-0.35,0.4]m。两个名称是不同接口中的命名：JointControlService 为 joint-torso-lift，/mc/joint_states 与 avatar URDF 为 prismatic_joint；此前读取二者约0.38m。现在显式记录原生→模型的等比例/无偏移 SI 映射，status/model 均声明两个名称，控制不改写原始模型。

默认配置和工具参数改为 [-0.35,0.4]m；控制卡从原始模型读取限位并取配置/硬件交集，worker 在 SetTargets 前独立检查原始模型/硬件交集（含 hold）。配置/环境指定的自定义模型路径同时传给 reader。缺失/非 prismatic/无效/不相交模型禁止控制；超范围实测值仍读出并标记，但不会作为未经校验的 hold 指令下发。回归覆盖0.42/-0.38拒绝、精确边界、宽配置不得绕过模型、自定义更窄模型、无效模型和映射元数据。这轮不执行实机升降或声音测试。

修复后125项离线回归、compileall、DDS检查通过；Jetson只读复测lift.info限位[-0.35,0.4]、实测0.3799994m且within_limits=true，工具schema和model映射一致。Jetson新增3项合约测试通过（硬件调用均mock），未发送实机SetTargets。备份`/home/nvidia/cruzr-y1-backups/20261204-lift-contract/`；源文件热更新，不替代新镜像发布。


## 2026-12-04 多路相机延迟、卡片接口及供数/TLS

对齐Kuavo5-W的base_drive共有接口：move(vx,vy,vyaw,duration)，move_relative(x,y,yaw,speed)，stop_move；旋转为度制，duration0.1–10秒或-1持续，speed low/medium/high为30/60/100%。相对移动读取实际odom、固定frame、5m/180°目标上限、8秒停滞/120秒超时，到位后核对停车，不用时间估计假装到位。公共接口不再增加confirm字段。仅离线验证，没有发实机运动。

官方产品页额定1.5m/s；实机GetDeviceInfo返回X/Y5.0、角速度1.0rad/s，板端config同时注明出厂参数待整机确认。默认只提高到合速度0.8m/s、角速度1.0rad/s，不采用5m/s为安全上限；base_servo仍SI，导航比例1.0对应默认0.5m/s。

arm改arm_gesture，下拉greetings/arms_down/ready/home，对应avatar/greetings、avatar/avatar_downward、avatar/clamp_avatar_ready、avatar/avatar_home；原厂XML均在运控镜像存在，历史日志也有ready/downward实际调用记录。本轮未执行动作，不能当作手臂闭环验收。lifting仿Panther set_position(position_m)/home/start/info/stop，限位仍交集[-0.35,0.4]；参考零点默认0，不是归零标定。controlled_spatial按天轶共有功能：map_name/name/description/tag_name、坐标m/rad、speed比例0.1–1，建图和删除用password，取消逐项confirm；Y1未验证的墙线、轨道、区域、卸图及专用导航选项不暴露。

相机实测：七路同时开，250ms限流前头部/左右腕source→receipt差值15秒内从约2.1增长至6.2–8.3秒；DDS→本机Core WS用相同JPEG hash配对41帧，最小/中位/最大1.3/2.9/7.8ms，JPEG约67KB。未证明浏览器/网络无延迟，但主要复现积压在原图rosbridge上游。源订阅queue1、throttle250ms后七路同时开，最初15秒source→receipt约0.08–0.34秒；长时间运行约2500帧后仍约0.48–0.56秒，无持续多秒积压。两板时钟有偏移，不将该差值当绝对物理延迟。原图现在约3–4fps，metadata.transport明确声明；关节单独100ms不随图像降频。源端控速加上每实例单槽/并行编码/低深度DDS；不改原厂服务。额外发现Core预览全局丢弃奇数字节binary，JPEG通过合法1字节COM段保持偶数长度，像素不变，无前端修改。

speaker参考Kuavo/Panther的队列和非阻塞写/独立worker：发送端提前100ms，修复RPC耗时逐帧累积；Android端固定20ms连续供数、空闲补零、tinyplay p320/n4。只复制mono为stereo不放大/削波。已有有线HP通路可复用，OFF才切SPK并按归属恢复。实机标准topic发送50帧、无错、停止idle；六次ALSA采样trigger_time完全一致（1796373663.983954286），hw_ptr从3968增至87208，未见此前反复重启。操作员本轮未留意听感，音质/TTS最终验收仍未完成；只确认欠载重启现象改善，不声称所有失真已解决。mic实际拾音仍未通，不在本轮虚报修复。

ACP反馈成立：移除CERT_NONE。远程HTTPS默认或指定CA同时验证证书和主机名，拒绝remote HTTP与所有重定向；默认loopback信任现有data/certs/cert.pem，只对loopback关闭SAN匹配，仍CERT_REQUIRED。Jetson实际验证本机Core HTTPS得到200/CERT_REQUIRED。无新增依赖/apt包/模型文件，未改框架。备份`/home/nvidia/cruzr-y1-backups/20261204-aligned/`与`20261204-camera-latency/`。

最终版本134项本机回归、compileall、DDS检查通过。Jetson tools/list核对base_drive角速度57.2958deg/s、合速度0.8m/s，arm_gesture四个中文下拉、lifting position_m限位[-0.35,0.4]、controlled_spatial共有参数；新名卡片状态均idle。最终七路相机15秒复测：源/接收差值约0.10–0.61秒，无多秒增长，transport显示源订阅250ms/queue1；测试后七路全部stop idle。speaker最终供数按Kuavo/Panther增加100ms提前量、保留独立20ms设备writer；操作员没有留意最后纯音听感，明确仍需后续音质验收。本轮未执行底盘、双臂、升降、建图或导航动作，框架/前端未修改，无新依赖或镜像构建。

## Review：确认策略适用范围与地图操作密码

Go1 CONTRIBUTING中的逐动作confirm是该目录对关电/特殊动作/低层控制的约定；仓库通用CONTRIBUTING要求actuator使用Core策略。按用户此前明确要求，本驱动继续对齐Kuavo/Panther/天轶共有接口，不恢复逐运动confirm参数。去掉公共dispatch伪造confirm_motion=True；共享工作流适配器显式区分需要逐次确认的内部调用与由CanvasCard/Core准入的Y1公共卡。开启卡片不等于每个动作均有新人工确认；直接MCP调用者仍可操作已开启卡片，不能将生命周期当网络鉴权。

密码问题接受修复：删除已提交的默认值，不再把配置值转为schema default，输入/config字段均password+sensitive。未配置/空白配置时受保护建图、删除地图/标记拒绝，允许部署或卡片config显式设置；空字符串可安全禁用（兼容Solution导出后凭据留空）。密码类型与比较严格校验（constant-time compare），错误不回显秘密，不向worker转发password。已有部署/旧画布若保存旧值，需要由操作者清理并设置私有值；无自动生成或公开新口令。新增回归覆盖缺失/空值/旧默认拒绝、正确值通过/错误值拒绝、schema/返回值/worker不泄漏、卡片未start拒绝运动以及不伪造确认字段。

139项离线回归、compileall、DDS服务检查通过；本轮不执行实机运动/音频，也不变更机器人或Jetson运行状态。

## 相机身份与无效通道回退

实机只读CameraService/ListCameras和ListSupportedStreamProfiles：底盘前/后SC1346仅left/right COLOR，1280×720/rgb8/25fps；无depth配置。头部原厂rosbridge为640×360/yuv422_yuy2、frame=head_front_rgbd_color_frame。各取一帧哈希不同，证明当前原生映射的数据来源不同；实际安装位置仍依据原厂camera_id，未通过遮挡/物理标定确认。

画布DB中发现前/后双目被保存为depth，左右ToF被保存为rgb。原驱动拒绝config后未保存失败状态，随后start(instance_id)会按默认头部RGB启动，造成设备和通道名与实际内容不符。现拒绝配置会阻止该实例后续start，必须重新提交有效config；未配置实例须显式选择device_path或先config，不再默认回退。info无配置不返回头部topic，旧有效配置后再拒绝配置也显式标error。没有给双目制造depth或把左右彩色冒充RGB-D。旧错误节点需修正/删除，不能在driver里静默改写画布。

arm_gesture4项是筛选列表。运控原厂avatar目录统计155个顶层XML，包含greetings、参考姿态、夹持/搬箱、标定及控制器启停，不能视为155个已验证通用手势。本轮不执行任何双臂动作、不自动扩充待参数化任务。141项完整离线测试通过，新增2项覆盖无效前双目depth→start必须失败、旧配置失效不得启动另一设备及未配置禁止启动。

## 2026-12-04 左右双目卡与工业预设分类

从通用camera删除前/后SC1346，新增多实例camera_left、camera_right；device_path只选前/后，分别固定VIEWPOINT_LEFT/RIGHT，无channel/depth字段。topic与ROS节点含卡名，两个卡同名front实例也不会串流。旧通用camera配置前/后双目直接拒绝，不保留隐式兼容或回退。

实机四路同开均为1280×720，camera_left实际stream=left、camera_right实际stream=right，初轮8秒约27帧/路。发现原厂StopStreams只停left会让right随后CaptureFrame超时；因此worker同一双目组最后一个请求流退出时才停止其拥有的硬件流，前一目停止只结束该卡发布。stop失败保留归属供重试，不关闭继承的原厂相机。回归覆盖最后一目批量停止、不得停止继承流、不同卡topic/viewpoint和误配置不得回退。

工业卡命名industrial_action，preset下拉导航准备、短边夹持准备、长边夹持准备，与arm_gesture的问候/下垂/双臂参考/纯双臂准备姿态分开，复用原厂Motion工作流但独立生命周期和动作状态，共用全身MotionGate。读取原厂XML：clamp_avatar_ready/avatar_home均为左右type=arm的固定目标；short_side/long_side另含MetaClamp，navigation_ready为具名工业准备，因此归industrial_action。不把全部155个标定、控制器启停及带箱体参数的任务直接开放，本轮未执行任何手臂/工业/底盘/升降动作。

146项离线回归、compileall、DDS服务检查通过；Jetson源码已同步（含前轮密码保护修复），没有生成/公开默认密码。备份`/home/nvidia/cruzr-y1-backups/20261204-stereo-industrial/`，无新依赖或前端修改，未构建新镜像。

按组启停实机复测通过：前/后四路实际stream左右匹配、1280×720，8秒约27–28帧；stop前双目左目idle后，前双目右目2秒内计数29→37，继续正常采集。随后四路全部stop idle。工业动作仅核对工具下拉，不执行工作流。


## Review：音频错误响应边界

重复的逐动作confirm两条继续按用户此前要求处理：不恢复与Kuavo/Panther/天轶共有接口不一致的逐动作确认字段；已开启卡片的直接MCP调用可以执行动作，CanvasCard/Core策略不等于每次新人工确认。此前伪造confirm_motion字段已移除；worker地图confirm仅为内部修改意图，不能解释为用户同意。此轮不修改既定接口。

接受音频异常泄漏反馈：HTTP RPC原先type(exc)+str(exc)返回详细文本，speaker.status和mic后台错误也有相同路径。现在统一固定错误码映射，已知sequence/lease/route代码保留，未知错误按类型映射audio_operation_failed/invalid_audio_argument/audio_io_failed/adb_command_failed/adb_timeout。后台cleanup错误只存固定标识，status不携带原始异常。详细诊断只写host journal，unicode_escape后上限200字符、脱敏HTTP令牌；subprocess不记录完整命令/输出，只记录returncode/timeout。新增真实回环HTTP回归覆盖CalledProcessError/TimeoutExpired/任意设备文本、控制字符及令牌不得泄漏响应，后台status固定错误。149项全量离线回归、compileall、DDS检查通过。

未更新Jetson音频主机服务，避免重启影响正在使用的音频；升级该修复需同步deploy/android_worker.py并按安装说明重启host服务。无运动/音频实机测试，无新增依赖、镜像或前端变更。


## Review：限制直接MCP网络访问

按用户既定参考驱动接口继续不添加逐运动confirm字段；该决定不等同于声称生命周期start提供逐动作人工确认。反馈指出的host-network MCP局域网直接可达问题成立，独立加固：共享run_driver只增加向后兼容的keyword-only listen_host（默认空字符串保持其他驱动行为），Y1 main固定传127.0.0.1，仍按localhost注册，端口15751不再监听机器人LAN/Wi-Fi。未修改框架或镜像依赖。loopback上的本机调用者仍可操作已start卡片，不把回环监听当本机认证。

新增回归核对共享运行时显式/默认监听地址、Y1入口固定loopback及生命周期清理。151项Y1离线测试、6项共享vendor_runtime测试、compileall、DDS服务检查通过。Jetson192.168.123.15当前SSH连接超时，未同步或重启运行中驱动；须升级/重启新版本后核对ss仅显示127.0.0.1:15751，本轮无运动或音频测试。

## Review：ADB清理脚本传输与共享运行时理由

现场通过subprocess argv调用adb做无害赋值/printf探针：旧shell sh -c带外层单引号输出cleanup_probe；评审建议的直接-c script仅输出空行，single remote command与stdin sh -s均输出正确。原因是adb shell在远端拼接并经shell解析，不等同于本地subprocess直接exec sh。评审声称旧引号必定失败不符合该设备实测，不能机械删除引号。

为去除双重解析，speaker._remote_stop和mic._cleanup统一adb shell -T sh -s，通过subprocess input字节发送脚本。保留数值PID+本驱动流路径cmdline核对，不杀无关进程。新增exact argv/stdin回归，执行无害进程检验匹配PID被终止、无效PID和无关PID保留；Android现场stdin脚本探针最终STOPPED，临时PID文件清理。153项离线测试、compileall和DDS检查通过，无录音播放/机器人运动。

共享common/vendor_runtime.py修改的明确理由：原helper硬编码通配监听；keyword-only listen_host允许Y1固定loopback而不复制注册/HTTP/ROS生命周期。默认空字符串保持所有旧调用行为，Y1是显式唯一选择者；兼容测试核对旧默认和显式监听、注册与清理。未增加依赖/构建层/镜像产物，driver-only仓库修改，框架仓库未改。README已补此说明，保留test_mcp_binding.py。

## 2026-12-04 多双目造成RGB-D积压：原图二进制传输

Jetson 10.100.129.96实测：6路头/腕RGB-D+2路ToF稳定，增加前后左右4路1280×720双目后，15秒内RGB-D source→receipt差值增至4–5秒。对照在reader端缩至640/JPEG60仍积压4–6秒，故弃用压缩方案。最终原生CaptureFrame从protobuf取bytes，绕过MessageToDict对大图base64和HTTP JSON大字符串，使用4字节metadata长度+小JSON envelope+原始bytes本地传输；ID相关性、元数据、限长保留，非图RPC与工厂rosbridge继续JSON兼容。接收端只保留最新帧，输出仍原1280×720/JPEG85，无新缩图/有损层。

原图二进制版12路同开后，6路RGB-D source→receipt差值恢复约-0.07～0.13秒；继续用14实例（ToF各以rgb默认值和depth重复添加）运行40秒，最后6路约-0.07～0.12秒，未重现随时间增长到多秒。跨板时钟未校准，这些是同一时钟条件下前后相对证据，不是标定的端到端延迟。最后双目各106～110帧/约40秒，仍1280×720；持续显示帧率受设备/采集开销影响，不宣称稳定4fps。负载采样约202% CPU/369MiB，所有探针最后均stop idle，无运动或音频测试。

ToF只支持depth。为兼容画布全局rgb默认值，单通道ToF归一化为depth，返回真实channel/topic_out，绝不伪造RGB；3路RGB-D+2路ToF实际是3彩色+5深度，不是5彩色+5深度。前后双目仍仅camera_left/right彩色，无depth，非法双目配置继续拒绝。

157项离线测试通过，含二进制逐字节回环、截断/超限拒绝、原图尺寸/像素保留、ToF默认值归一化；DDS检查、compileall和diff检查通过。仅改Y1驱动，无新增依赖或镜像层；Jetson容器源码热更新，备份~/cruzr-y1-backups/20261204-multicamera/，未构建新镜像。

## 2026-12-04 按用户要求将ToF移至左右相机卡

通用camera仅头部/双腕RGB-D；camera_left增加左ToF、camera_right增加右ToF。左右卡不暴露channel，按设备固定输出前后双目rgb或ToF depth；切换设备不继承旧通道。ToF不传VIEWPOINT_LEFT/RIGHT，避免将双目过滤条件套到单通道设备；info声明真实深度topic。旧camera ToF节点需要删除并在左右卡重建，未修改框架或画布。

Jetson现场两侧ToF经对应新卡start均running，输出image/depth-zlib，约6秒各24帧、16UC1，无错误，随后均stop idle。157项离线测试、DDS检查及diff检查通过，无新增依赖/画质变化。已热更新容器，未构建镜像。

## 2026-12-04 继续降低延迟与修正RGB-D/ToF显示几何

本地RGB-D路径原先rosbridge base64解码后又base64编码、HTTP JSON、客户端解码，现只在板端rosbridge边界解码一次，后续保留bytes走既有二进制RPC。请求携带after_stamp_ns，无新源帧返回小型frame_unchanged响应，避免重复大图传输。双目JPEG质量仍85、源1280×720；不增加压缩层或依赖。125ms（8Hz）源订阅对照40秒重新出现RGB约1–3秒积压，弃用。167ms（约6Hz）+侧卡轮询6Hz，12路120秒稳定：RGB-D约501–565帧、双目419–427帧，结尾source→receipt差值RGB-D约-0.061～0.112s、双目0.044～0.053s；这些跨板差值仅供同条件比较，不代表标定端到端延迟。所有探针最后stop idle。未修改原厂配置/服务。

只读检查运控板原厂/opt/walker/config_ob_avatar_head_front及config_ob_avatar配置：三组depth_registration=true，启动日志HardwareD2CProcessor=1；实际三组RGB/depth都640×360，CameraInfo K/D/frame一致，深度已进入彩色坐标系，不应再次软件配准。此前RGB 640×360直接预览，depth却补为640×480造成显示比例错位。现在RGB也上下补60行，像素不缩小/裁剪；K.cy都加60，源几何仍保留。独立最新帧不是同步帧：只读采样8次每对源时间差，头部48ms，左腕中位275.5/最大409.3ms，右腕中位141.7/最大474.7ms。未引入等待旧帧的同步队列，保留源时间和计算unavailable声明，不能宣称动态RGB-D已严格配对或精度完成标定。

ToF原生240×90（8:3）此前居中原样补到640×480，因此内容只占240×90。改为最近邻保持视场比例放大到640×240，再上下补120行，所有深度数值保持原值、无插值虚构距离。geometry_transform和K同步缩放/平移，不把显示放大标成传感器分辨率提升。

159项离线测试通过，覆盖缓存条件读取、RGB/深度画布、ToF数值不变/边界/内参变换、二进制RPC；DDS检查、compileall、diff检查通过。Jetson已热更新源码，备份~/cruzr-y1-backups/20261204-camera-preview/，未构建新镜像、未改框架或前端，无运动/音频测试。

## Review：容器入口显式exec

Docker CMD在source两个ROS环境后改为exec python3 /work/main.py，显式以Python替换启动shell，保证容器停止信号进入run_driver的SIGTERM/SIGINT清理路径，不依赖Bash对末尾命令的隐式优化。仅修改组件入口，不新增依赖、镜像层或共享运行时改动。test_mcp_binding新增解析实际Docker CMD的回归，要求最终命令为exec Python且之后无其他命令；3项监听/入口回归、DDS服务检查、diff检查通过。

本轮没有重建镜像或重启现场容器。Docker CMD修复需要重建镜像并重新创建容器才生效；源码热更新或docker restart不会更新旧容器的启动命令。共享listen_host变更的兼容性理由见前述记录，未扩展修改范围。

## 2026-12-04 相机topic加入英文位置

按用户要求改为/<namespace>/<card>/<location>/<instance>/<channel>，位置固定ASCII：head、left_wrist、right_wrist、front、rear、tof。保留画布实例ID（连字符转下划线），重复添加同物理设备仍各有独立topic；同一方法生成info.topic_out和实际publisher路径，配置切换位置后更新路径。未添加中文topic、未改框架或画布。

161项离线测试、DDS检查、compileall及diff检查通过。Jetson热更新camera.py并重启后，只配置不启动采集的MCP探针确认camera/head、camera_left/front、camera_right/tof路径正确，reader健康ready，无运动/音频测试。备份~/cruzr-y1-backups/20261204-location-topic/。已有卡重新启停刷新topic_out；手动指定旧topic的连线需重新绑定，未构建新镜像。

## 2026-12-04 固定位置topic与共享发布者

按用户确认去除topic中的实例ID，统一/<ns>/<card>/<location>/<channel>。实例ID保留内部配置/启停管理；同卡同device_path/channel的实例引用同一个CameraPlugin及StreamHandle，故只创建一次采集、编码和DDS发布者。前后左右由卡名/位置隔离，RGB/深度由通道隔离。停止非最后实例仅移除引用，最后一个才执行物理流停止、线程回收及ROS节点销毁；失败保留最后引用供重试。活动实例改设备时只迁移该实例，不停其他拥有者的流。删除不再需要的实例名ROS归一化碰撞限制，ROS节点名称改为固定英文位置/通道。

163项离线测试、DDS检查、compileall、diff检查通过。新增覆盖重复实例只构造一次发布者、非最后stop不停流、活动重配置保留其他所有者、最后stop失败可重试。Jetson热更新camera.py，现场头部RGB两个实例都返回/nvidia_desktop/camera/head/rgb；停止创建者后另一实例仍running且帧数17→36，随后全部stop idle。备份~/cruzr-y1-backups/20261204-shared-camera-topic/。需要重新启停卡刷新topic_out，手动旧topic连线重新绑定；无框架修改/新依赖/新镜像/运动/音频测试。

## 2026-12-04 音频现场定位：扬声器耳机通路与mic过期帧恢复

操作员在旁确认20秒说话，mic链路197块PCM/约20秒、AC RMS约8，只底噪。speaker标准DDS输入50块、host正常、SPK无声；直接有限WAV SPK也无声。对照HP_NO_MIC及SPK_HP两段各3秒，操作员均听见；故此机物理扬声器接耳机输出，旧OFF→SPK选择错误。桥改默认HP_NO_MIC，允许环境CRUZR_Y1_PLAYBACK_ROUTE选择固定白名单路由；记录旧值，只在仍为本卡选择值时恢复，不覆盖后续第三方改动。更新host用户服务后完整标准speaker卡50块PCM、路由HP_NO_MIC，操作员确认“听到了，正常”。本轮未改音量/增益。

mic日志多次mic_frame_stale导致后台退出，现用monotonic接收时间校验，丢弃过期帧继续读取，不重标时间/放大噪声，空队列loading、真实错误仍上报。新增过期→新帧恢复及纯过期队列回归，路由恢复含OFF/SPK/继承HP/第三方变更。164项全量离线测试通过，补充路由断言后16项音频测试、DDS检查、compileall、diff检查通过。host android_worker已更新重启，容器源码不需重启；后续mic8秒76块，无错误，仍near_silence，stop idle，tinyplay/tinycap已退出，Capture MIC恢复OFF。

真实拾音仍未接通，不宣称修好：Main Mic原始左右AC RMS13.37/1.26、峰值147/38，Hands Free Mic13.95/2.76、峰值148/39，无人声响应，非双声道相消。Android只有rk809输入，无USB声卡，导航板无声卡；运控板此前无录音设备。注册表未发现语音/麦克风gRPC服务，交互commonservice只读检索未见独立AudioRecord/语音采集实现，不能据此断言硬件不存在。操作员找不到原厂语音入口，需要厂家/接线信息或外接USB mic才能确定可用入口。临时原始诊断录音与APK均从现场删除，不提交二进制/凭据。无运动测试。

## 2026-12-05 重启后相机卡输出点消失

只读核对现场Core /work/web/js/canvas.js：新版_fetchTopicsFromDriver把info.topic_out整个数组用于重建输出端口，包括空数组；Y1此前未配置/重启失去内存配置时返回[]，因此会删掉卡面输出点。修复正常未配置info保留与静态schema一致的format-only输出声明，不生成默认head路径、不启动采集；有效config后替换为真实位置topic/实际格式。明确拒绝配置仍保持error和空topic，不假装可连通。

165项全量离线回归通过，新增三张卡未配置info端口、无虚构topic/采集、配置后depth格式/路径及后续info一致测试。DDS检查/diff检查通过。Jetson已热更新camera.py并重启，现场MCP确认camera/camera_left/camera_right未配置均保留format-only端口，config后分别返回head/depth、camera_left/tof/depth、camera_right/tof/depth；仅配置，无采集/运动/音频。未修改框架/前端/画布，未构建镜像。备份~/cruzr-y1-backups/20261205-camera-output-port/。用户需刷新画布并保存实例配置，以恢复并绑定真实端口；未直接目视验收浏览器卡面。

## 2026-12-05 Review：急停来源聚合与未知覆盖

接受第二条：原estop.latest仅EStopControl GetStatus即available=true，与整机/双臂声明不符。只读实机确认JointControlService ObserveStatuses的JointStatus含estop/fault，但GetJointIds仅返回joint-torso-lift；不能从ROS关节位置推断双臂安全。现在分别读系统、Chassis ObserveStatus.current、动态发现关节ObserveStatuses.current；失败/stale/缺失布尔字段标unknown，系统一源失败不抹去其他源触发。任一已观测源estop=true则总值true，其他情况只有完整观测才false；当前双臂始终明确no_verified_arm_safety_source，故无触发时总值null/available=false，any_source_available区分部分可用；fault同样保持三态，保留系统trigger_sources，不暴露底层异常文本。

现场worker返回系统/底盘/升降estop=false，双臂estop=null，unknown_sources左右臂，总estop=null、fault=null、available=false。167项全量离线回归通过，覆盖关节触发、stale关节不能当false、其他源仍可报告触发、全部反馈异常返回未知。DDS检查、compileall、diff检查通过。Jetson native_backend热更新并重启，备份~/cruzr-y1-backups/20261205-estop/，未执行运动或操作硬件急停，未构建镜像。

第一条逐动作confirm按用户此前核对参考驱动后的接口决定不变，不声称Canvas start/loopback等于逐动作人工确认。共享listen_host的理由与兼容测试前文已明确；本轮没有共享运行时/基础设施或依赖修改。

## 2026-12-05 手臂预设精简、动作目录与speaker连续PCM

按用户要求home显示改“双臂平举”，动作仍avatar_home，XML左右各7关节零角、10秒，非标定；移除arm_gesture list接口（调用明确拒绝，不落入基类skills.list）。lifting仅工具/position_m description增加“设置0以下请让双臂抬起”，未改运动逻辑/限位。

重新只读运控板manipulation_robot_app容器avatar目录155份XML。industrial_action与arm_gesture使用同一Motion后端，没有不同实现，合并navigation_ready/short_side_ready/long_side_ready到gesture，删除工业卡类/注册/manifest/config。短长边不是同一目标：左第1关节-0.6458/-0.3778、第4关节-1.853/-1.572 rad，均还有不同具名MetaClamp；未执行动作。新增PRESET_CATALOG.md列全155项与XML节点类型，区分固定姿态、夹箱放箱、拆垛、抓取货架、末端视觉及标定/控制器任务。avatar_up/down是升降0.8/0.05目标，不作为抬臂预设开放；其余由用户选择后再核对所需参数/前提。

speaker发现两个可复现缺陷：_chunk争用生命周期/远端info锁，抢锁失败静默丢PCM；host每个不整20ms块（例如2048字节）尾部单独补零，64ms输入会增加16ms空白。改独立短输入锁、跨块拼连续PCM再切20ms；启动/恢复最多100ms预缓冲，硬件改四个40ms period吸收调度抖动，不放大/重采样，保留源PCM。status新增真实音频字节、供数不足period计数（不是硬件XRUN计数）和队列深度。新增被info锁占用仍完整入队、2048字节输入跨块逐样本一致的回归。169项全量离线回归、DDS检查、compileall/diff检查通过。

现场SSH在读取目录后断线，10.100.129.96重连/文件传输超时，本轮新代码未完成传输或部署，未开始用户同意的试听，不宣称已改善现场音质。正在等待用户确认Jetson网络/IP；无手臂/升降/工业运动测试。源码修复可先提交，现场部署/试听待网络恢复。

### 网络恢复后的部署与试听

用户确认Jetson恢复可达，已同步cards/device/lift/interaction/config/driver.yaml及host android_worker，备份~/cruzr-y1-backups/20261205-arm-speaker/，重启host用户音频服务与驱动容器。MCP实测industrial_action消失，arm_gesture下拉7项、home显示双臂平举、无list，lifting描述包含0以下抬臂说明。没有执行任何运动。

完整speaker卡链路测试：DDS发送6秒/192000字节mono PCM16k，分成94个2048字节/尾块，期间每200ms调用info模拟卡面监控；frames_sent94、audio_bytes_written192000、queued_chunks0、error=null、路由HP_NO_MIC，尾部补零1个period，stop idle。操作员确认“连续清晰，没有明显卡顿”。纯音验证不等于任意TTS源语音质量验收，若实际TTS仍模糊需检查其源PCM。新版本已热更新，未构建镜像。

## 2026-12-05 arm_gesture按类别显示动作下拉

用户选择第一层action为类别、第二层动作选择。只读核对现有canvas x-action-params只支持action显隐，故7类各有独立*_preset枚举，action带中文oneOf标题，切换只显示本类字段，不增加前端能力或修改框架。resource/motion_presets.json完整收录155项中文名称/分类/执行限制，Docker添加约20KB运行文本COPY，不新增依赖。category调用规范化为同一execute Motion工作流，category与成员严格匹配、缺失不默认执行、非法/不可用先于资源门禁和线程拒绝，旧execute(gesture)7项保留兼容但不在新下拉显示，list不恢复。分类多阶段作业completionTimeoutMs=280000，小于现有290秒监视器预算，ACP动作声明包括类别。

44项未接通并明确拒绝：14维护、4升降规划、26其他缺参数/电动末端或仿真命名项；其余111项映射具名原厂流程，不能当作逐项硬件验证或无视觉/工位依赖。保留Canvas启停/MotionGate/厂商忙状态/取消与真实终态路径，不制造逐动作confirm参数。PRESET_CATALOG和README同步说明。

176项全量回归通过，新增7项分类测试覆盖155项一一对应、联动显隐声明、111项精确路由、44项拒绝前不占锁/不启动线程/不调用worker、跨类别与任意ID拒绝、生命周期和镜像目录打包。DDS检查/compileall/diff检查通过。Jetson已备份~/cruzr-y1-backups/20261205-motion-categories/，先复制运行JSON再更新cards.py并重启容器；现场tools/list验证各类别16/39/22/45/15/4/14项及拒绝计数0/1/0/16/11/4/14，info idle，无运动调用/音频测试。未目视浏览器；需刷新工具列表/画布，新镜像未构建。

## 2026-12-05 具体限制标签与移除原厂升降预设

按用户最终要求，avatar_up/avatar_down直接从arm_gesture菜单移除，不添加到lifting，不修改原厂文件；lifting实现/接口保持不变。菜单现153项，其中42项受限、111项映射流程。限制标题分别为待接入参数、待确认末端兼容性、维护功能暂未开放、示例用途待确认、仿真用途待确认；machine reason及明确拒绝逻辑保留，不再统称未接通。原始155项文档目录仍保留升降XML说明作为调查记录，并明确不提供执行入口。

176项全量回归、DDS检查及diff检查通过。Jetson备份~/cruzr-y1-backups/20261205-preset-labels/，更新cards.py和resource/motion_presets.json并重启；现场只读确认153项且两个升降ID不存在、五类原因标签正确，无运动调用。未构建镜像/修改框架/放宽限位。

## 2026-12-05 speaker adb_command_failed：启动网络竞争

现场host服务01:54启动时adb connect报Network is unreachable，服务仍active但未建立ADB连接；02:43 speaker调用报adb_command_failed，adb devices为空。有线eno1已恢复192.168.1.77/24后，手动connect固定交互板.111:5555成功、get-state=device，路由可读取。新增speaker/mic新session前ensure_adb_connection：先get-state，失败仅connect固定已授权设备，再核对get-state；不重试已下发播放/录音命令、不kill-server、不改授权，仍不可用返回稳定android_adb_unavailable。startup连接失败不再需要重启服务才能恢复。

177项全量回归通过，覆盖在线不重连、离线connect后验证、失败明确拒绝；DDS/diff检查通过。host worker已备份并更新重启，现场preflight成功，授权speaker.status无error、无活动session。本轮没有播放或录音/运动；用户需stop/start卡清除原失败状态重试。未构建镜像、未改前端/依赖。

## 2026-12-05 joints双臂姿态错误：显示模型RPY顺序

现场只读/mc/joint_states取得15项：双臂14关节+prismatic_joint，名称与模型一致，角度为rad；当前肩pitch左-1.32右1.32、roll均-.13。部署骨架renderer对origin使用Three Euler XYZ（Rx Ry Rz），标准URDF是Rz Ry Rx；源模型肩pitch/肩yaw/腕pitch及轮子等10个origin有多轴RPY，导致下游链旋转错误。按当前静止反馈算标准FK与原renderer解释，双腕位置误差各1.154m，此为数学解释差异，不是实测定位精度。

仅model返回的显示URDF将多轴origin分解为yaw/pitch固定辅助关节+原关节roll，平移只施加一次，原运动关节名/axis及q保持。辅助名避碰，原始URDF文件、sha/控制限位不变；该链在标准URDF解释和现有viewer解释下均等价。保留之前prismatic固定快照适配（升降运动后仍需重载模型），不改框架/前端，不猜测关节零点偏移。

新增独立4x4正向运动学回归：12组随机双臂角度+升降位置，对比所有原始link的标准FK与修复模型标准/renderer两种解释，位置/旋转各元素误差小于1e-10；另复现旧viewer当前姿态误差。179项全量测试、DDS/diff检查通过。Jetson已备份~/cruzr-y1-backups/20261205-joint-rotations/并更新cards.py，重启后实时MCP model确认10项分解及display_rotation声明。无运动/音频测试，尚未目视确认与硬件完全一致；需刷新页面并重新打开关节图加载新模型，未构建镜像。

## 2026-12-05 固定头部显示标识

按用户要求URDF在prismatic_link上增加固定头部轮廓（18cm宽、22cm高，底部位于躯干坐标z=.16m），仅近似示意非测量外形。骨架renderer忽略visual几何，因此用6个fixed辅助连杆形成颈部/矩形轮廓；无执行器、反馈、碰撞几何，不更改原19个运动关节或双臂链。随躯干升降固定安装，不可单独运动。35项模型/关节回归通过（包含随机FK等价），diff检查通过。Jetson备份~/cruzr-y1-backups/20261205-head-marker/，更新URDF并重启；需重新打开关节图加载新模型，无运动测试，未构建镜像。

## 2026-12-05 mic再次现场对照：系统录音机也近静音

用户在旁持续说话/轻敲，疑似麦克风位于颈下背后和交互板背后。三轮原始采集均无明显响应：Main Mic16k左右AC RMS14.93/2.80、峰159/38；Hands Free Mic16k14.76/2.77、峰158/38；Main Mic48k18.63/3.08、峰172/48。非双声道相消，Android microphone mute全部false，USB枚举仅触摸屏/HUB，无USB音频；Jetson仅内置HDA/APE，导航板无音频采集入口。采集时ALSA RUNNING且指针推进，Capture MIC=Main Mic；DAPM Mic Jack/HiFi Capture显示Off、bias Standby，但定制codec可能手工管理供电，不能凭该状态断言故障原因。

发现系统com.android.soundrecorder并打开供用户手动录音。第一段4.09秒AAC44.1k单声道，解码mono16k峰9、AC RMS.99。用户随后明确再录13.49秒、对两个位置说话/轻敲并保存，文件Documents/Records/recording_20261205035059.m4a；逐秒AC RMS.74～3.49、峰最大45，系统路径也接近静音。该对照绕过driver、tinycap及RPC，说明当前所选交互板模拟输入没有正常采到现场声源，不是前端波形或驱动格式单独造成。仍不能区分接线/未启用硬件通路/麦克风接在另一模块，需确认实物接口或厂家输入定义，不能宣称已修复拾音。

未改代码、增益、系统授权或原厂服务，无运动/播放测试。所有driver诊断录音副本已从Jetson /tmp删除，原始tinycap文件已删除，用户主动保存的两段系统录音保留在Android；录音停止、无tinycap/tinyplay进程，mic路由恢复OFF。未更改框架/前端。

## 2026-12-29 双臂安全源的只读核对

运控板只读发现：`ros2 topic list` 有 `/mc/avatar_hw/actuator_state`（14个臂电机，`status/control_mode/error_code` = `0/2/0`）、`/mc/left_arm/joint_command`、`/mc/right_arm/joint_command` 和 `/mc/manipulation/service_feedback`，没有独立的臂急停状态话题或 `JointControlService` 双臂条目；`GetJointIds` 仍只有 `joint-torso-lift`，给 `ObserveStatuses` 传臂关节名返回 `TRANSPORT_ERROR_INVALID_ARGUMENT`。`EStopControl` 的触发源枚举是整机级本地物理开关、无线开关、前后碰撞条、远程软件命令和内部安全检查；没有单独的双臂来源。

当前实现把系统级 `EStopControl` 作为包含双臂的急停覆盖来源，并用两臂执行器反馈补充每臂的 `EMERGENCY_STOP` 控制模式（4）和故障信息（`status` 非零、`error_code` 非零、首帧保留错误或 ERROR 模式6）。执行器字段没有公开的状态枚举，这套映射是保守的额外阻断，不替代系统急停；系统源或 `arm_safety` 任一不可读时 `coverage_complete=false`，不会把未知当解除。ROS 关节位置不用于推断急停。

只读现场状态为 EStopControl 未激活、14个臂电机 `0/2/0`；未操作物理急停，因此尚未验证按下急停时电机反馈和系统源的同时变化。卡片保持关闭，仍需在真机上做一次急停/故障验证后才能启用。
