# Cruzr Y1 驱动

框架和驱动部署在外挂 Jetson，通过有线网络复用机器人原厂服务，不停止或重建原厂容器。MCP 为 `http://localhost:15751/mcp`，本机 reader RPC 为 `127.0.0.1:18748`，可选交互桥为 `127.0.0.1:18750`。HTTP 桥没有认证，只允许 loopback；不要转发到外网。

## 部署

Jetson `eno1` 配置未占用的 `192.168.1.x/24`，该接口不设置默认网关。导航板 `.4`、运控板 `.112`、Android 交互板 `.111`；本次 Jetson 使用 `.77`。互联网使用 Wi-Fi 或另一网口。

使用 `deploy/service.yml`，默认 `CRUZR_Y1_BACKEND=external_ros`、`config.yaml:native_factory=true`。父进程仅在 loopback DDS domain 42 发布框架数据；独立 reader 用实际 eno1 地址加入机器人 domain 23，接收 `/odom`、`/imu`、`/scan` 和可选 `/slam/pose`。原生 gRPC 和运控板 rosbridge 补充相机、关节、状态及控制。动态服务端口由机器人注册中心发现，不硬编码临时端口。

`native_factory=false` 可退回三路 ROS 只读模式；`CRUZR_Y1_BACKEND=rosa_rpc` 保留先前官方 SDK worker 路径。后者要求厂商已经提供的 SDK 环境；安装器不下载此前无法访问的 SDK Git 仓库。SDK worker 与 reader 不可同时占用 18748。

### 卡片生命周期

框架前端“开启智能控制”调用所选卡片 `start`；关闭时调用 `stop`。共享驱动运行时还会在进程启动调用 Python `start()`，本驱动用 `CanvasCard` 将这一步限制为注册，所有卡片保持 idle，绝不自动启动采集或运动。reader 可被动接收原始 DDS，但未开启的卡片不发布输出、不发控制命令。start 确认 running/ready 不等于已经收到首帧；info 中仍保留 loading/stale/error。

升级后重新加载工具列表，并关闭再开启智能控制。旧画布若保留旧 topic/format，需要重新绑定对应端口。

### 可选交互板主机桥

在机器人按[官方连接说明](https://ihdev.ubtrobot.com/zh-cn/get-started/cruzr-y1-quickstart/connect-to-your-robot/)开启 ADB，并授权 Jetson。主机执行：

```sh
sudo apt-get install --no-install-recommends adb
adb connect 192.168.1.111:5555
bash ubtrobot/cruzr_y1/deploy/install_android.sh
systemctl --user status cruzr-y1-android.service
```

该脚本安装 Jetson systemd 用户服务，不修改机器人 APK，不在容器中安装 adb。主机需要在退出登录后继续运行时，可由管理员配置 `sudo loginctl enable-linger "$USER"`。bridge 仅开放固定方法，不提供任意 shell。

交互桥仅用于 mic、speaker，不暴露屏幕/亮度卡。speaker 有 3 秒有界输入队列、session/sequence 校验及 2 秒断流租约，拒绝重放；Core/TTS 结束标记不作为声音播放。

相机、关节、电池、模型及运动原生接口不需要 SSH 私钥。模型默认读取镜像内 `resource/cruzr_y1.urdf`；用户可用 `plugins.model.urdf_path` / `CRUZR_Y1_URDF_PATH` 覆盖，容器已挂载 `/opt/phanthy-motus/data/`。ADB 只用于 mic/speaker，不再承担模型读取。SSH 私钥仅在操作员维护或可选旧 SDK 隧道路径中需要。

## 卡片与验证范围

默认注册 26 个工具；资源 model 可能不显示在传感器卡列表。卡片存在不表示硬件动作已经实测。

| 卡片 | 默认原生模式实现及边界 |
|---|---|
| `imu` | 底盘测量 JSON，最高 30Hz，保留源时间/协方差，重复源样本不重发 |
| `laser_scan` | 对齐 Kuavo5-w：首口 `sensor/pointcloud`，次口 JSON，另保留原生 LaserScan |
| `loco_state` | 当前位姿 JSON 与 Navi `state/odom` 两口；map 展示可回退 odom，导航速度仍来自原始 odom |
| `battery` | 原生 PowerManager 电量百分比及充电状态；电压/电流/温度保留厂商原值，单位未核实 |
| `joints` | 原厂 `/mc/joint_states`，双臂和升降共15项；固定两口：`data/json` JointState + `sensor/skeleton` URDF关节图，同一采集样本 |
| `model` | 默认打包原厂avatar_v1 URDF，15项实测关节名称均匹配；支持本地覆盖，不依赖SSH。关节图不加载mesh，完整外观另需mesh资产 |
| `estop`、`chassis_state` | 原生急停及底盘模式、moving、fault；未知不伪装为正常 |
| `camera_head`、`camera_depth` | 原厂头部彩色/深度流；已读取并验证编码 |
| `camera_left_arm`、`camera_right_arm` 及 `_depth` | 订阅同一原厂 RGB-D 接口，独立启停；左右腕四路均已读取真实帧和 CameraInfo |
| `camera_front`、`camera_rear` | 原生导航板双目左目彩色流；前后已读取，保留厂商已有流 |
| `camera_left_depth`、`camera_right_depth` | 导航板左右 ToF，已读取真实 240×90 深度 |
| `loco` | 限时速度 `move`、`stop_move`，及明确的 brake/park/free-drive；动作未实机执行 |
| `nav`、`localization` | 原生 Navigation/Localization 工作流；目录和状态已读取，未发运动任务 |
| `arm` | 原生 Motion 工作流 `execute(vendor_action_id,vendor_args,confirm_motion)`；不是任意七关节角度接口 |
| `lift` | 原生 `joint-torso-lift` 绝对关节位置，单位米，设备配置限位 [-0.4,0.43]；实测位置已读，未执行升降 |
| `light` | 尚未核实设备服务 ID，明确 unavailable，不假报灯控成功 |
| `mic` | 交互板麦克风，输出标准 `audio/pcm-16k` AudioChunk，可直接连接 ASR；仅 start 后采集，stop 后恢复本卡开启的麦克风通路 |
| `speaker` | 标准 `audio/pcm-16k` AudioChunk 输入，单声道 S16LE/16kHz，可连接 TTS；在主机转双声道适配 rk809，保留系统音量。静音传输验证通过不等于音质验收 |

原生 arm 与旧 SDK 模式不同：SDK 模式仍提供 `move_pos(left_positions,right_positions)`；原生模式保留原厂 Motion 规划和控制器，不猜测关节命令话题。本机末端夹爪为机械结构，不需要控制卡。灯控暂不作为接入目标。

## 源数据与前端格式

参照 [Tianyi PR519](https://github.com/4paradigm/phanthymotus-driver/pull/519) 保留源采集时间、接收时间、帧标识与新鲜度。跨板时钟映射未验证，`clock_mapping.verified=false`；不以轮询时间冒充源时间，不编造相机 IMU 外参。

- IMU 为最高 30Hz 展示口；底盘 IMU 没有已验证的 camera_from_sensor 旋转和杆臂，因此没有虚假的相机 IMU 计算口。
- 激光 `/<ns>/state/laser_scan/points` 使用 UInt8MultiArray，小端 `<II` step=16/count 后接 float32 XYZI，z=0；JSON 为 `/<ns>/state/laser_scan`，原生 `/<ns>/scan` 为 LaserScan。
- 位姿展示 `/<ns>/loco/state` 与 Navi `/<ns>/state/odom` 分开。Navi 保持 `motus.odom/1`、body 速度及 odom 源时间，不混入另一时刻的 map 位姿。
- 头部真实彩色为 640×360 YUY2，转 JPEG；深度为 640×360 16UC1，为现有 640×480 展示协议上下补零，并记录 offset_y=60 及真实源尺寸。ToF 240×90 同样明确补边；不是将它们冒充原生 VGA。
- 实际 CameraInfo K、畸变及几何变换保留。彩色与深度展示尺寸不同，尚未验证 registered RGB-D 和共享采集时钟，`metadata.computation` 明确 unavailable；不能据此宣称已满足 PR519 全部空间计算输入。
- RGB/深度各自停止自身订阅；导航板相机只停止本驱动启动的流，不关闭操作员预先启动的流。发生启动超时保留待核对的本驱动资源记录。

## 动作、控制权和完成反馈

不调用原厂 `udoke-containers.sh stop/start`。它会删除/重建容器并改变自启策略，重启约需数十秒，不适合作为每次 start/stop 的控制权交接。

原生控制复用现有服务；执行前检查原厂工作流是否空闲，发现操作员任务或未知状态即拒绝接管，不取消他人的任务。该检查不是厂商提供的原子控制权租约，无法阻止其他控制端在检查后同时发送指令；实机测试时应停用其他控制入口。所有运动要求 `confirm_motion=true`，卡片未 start 拒绝动作。

`loco.move` 限速默认 0.1m/s、0.2rad/s，100ms 看门狗，结束后 stop 并等待 moving=false 才 ACP 完成。空闲 loco 的 stop/stop_move 不制动 nav/localization；显式 brake 仍为底盘制动。nav/localization/arm/lift 共享保守的资源门禁，避免本驱动多卡争用。

工作流在创建后保存实际 ID，再提交启动；超时不重放命令。取消只表示请求，只有实际终态才能释放资源。lift 依实测位置稳定反馈完成，取消保持当前位置；反馈失败保留资源，后续 cancel 可重新核对。重启驱动后的未知物理动作不会自动恢复/重放，重启前应由操作员核对原厂工作流和硬件状态。

## 可选 SDK worker

`deploy/worker/install.sh` 要求板端已有兼容官方 SDK；用实际账号和 Python 绝对路径安装，不硬编码示例账户：

```sh
WORKER_USER=<账户> WORKER_PYTHON=/absolute/sdk-env/bin/python bash install.sh --check
WORKER_USER=<账户> WORKER_PYTHON=/absolute/sdk-env/bin/python bash install.sh
```

从仓库运行可定位共享 logsafe；单独复制部署目录时需同时放入 `worker/common/logsafe.py`。环境覆写用 `/etc/default/cruzr-y1-rosa-worker`；默认 worker18748。跨板 worker 通过 `deploy/cruzr-y1-tunnel.service` 的 loopback SSH 隧道接入，不开放无认证 LAN HTTP。此路径不作为当前原生模式前置条件。

## 验证与镜像

```sh
PYTHONPATH=ubtrobot/cruzr_y1 python3 -m unittest discover -s ubtrobot/cruzr_y1 -p 'test_*.py'
python3 scripts/check_service_yml.py ubtrobot/cruzr_y1
PYTHONPYCACHEPREFIX=/tmp/cruzr-pycache python3 -m compileall -q ubtrobot/cruzr_y1
curl -fsS http://127.0.0.1:18748/health
```

离线测试覆盖生命周期、流归属、源时间、里程计、工作流未知结果及升降反馈等。原生协议来自实机固件 `0.10.0+build.78` 的 protobuf 接口元数据，见 [protocol](protocol/README.md)。不需要下载 SDK 或反射服务。

PyYAML 用于配置、Pillow 用于 JPEG；原生模式新增固定版本 grpcio/protobuf/websocket-client。在 Jetson ARM64 Python3.10 安装目标中，新增依赖合计约 19MB（不含原有 PyYAML/Pillow）；这不是完整 Docker 层测量。标准 AudioChunk 定义与框架一致，在独立构建阶段编译，ARM64 安装产物约 1000KB；编译工具不额外复制到运行镜像。无新增容器 apt 包，`--no-cache-dir` 避免 pip 缓存；完整 ARM64 镜像构建及新增层体积尚未验证，不声称镜像零增长。主机 adb 单独安装，不进入驱动镜像。

容器内热更新仅供实机试验，重建旧镜像会丢失；应使用包含本次提交的新 CI 镜像。原生运动、升降、工作流、音频播放及紧急停止效果仍需操作员在场的受控实测。


### mic 接线与采集边界

前端将 `mic` 的 `audio/pcm-16k` 输出连接 ASR 输入，再开启智能控制。输出是单声道、16000Hz、S16LE，100ms/3200字节一帧；交互板实际双声道输入取平均，不改变原厂系统音量。topic为 `/<ns>/mic/audio`。

复用已部署的 Jetson ADB 主机桥，无新增镜像依赖。升级需要同步重新运行 `deploy/install_android.sh` 更新主机 worker。麦克风原通路 `MIC OFF` 时，本卡临时选择 Main Mic，停止后仅在通路仍为 Main Mic 时恢复 OFF；原先已有 Main Mic/Hands Free Mic 时复用并保持原状态。不会停止原厂录音进程；设备被占用或通路未知时明确报错。

主机缓冲最多1秒，超出丢弃旧帧并统计 dropped；停止消费2秒会结束采集并恢复通路。断线不自动重开麦克风，需重新start。tinycap通过FIFO实时输出，末尾WAV头不作为PCM发布，不落盘录音。时间标记是Jetson读取完成时间，未宣称硬件采集时钟同步。

已实测主机20帧/64000字节非零PCM，以及ROS输出、停止和通路恢复。该结果证明采集链路，不代表远场收音、回声消除、说话识别率或ASR端到端验收；info提供peak/RMS供现场排查。


### joints 双输出与代码范围

`/<ns>/state/joint_state` 是 `data/json`，包含 JointState 的 header/name/position/velocity/effort、源时间与单位；未测速度或力矩保留null。`/<ns>/state/joints` 是 `sensor/skeleton`，使用同一次测量的name/q。两个端口固定声明，不在启动后切换格式。模型缺失或名称不匹配时仅抑制骨架输出，原始反馈继续可用；不使用默认人形几何冒充Y1。升降实际值单位m，旋转关节为rad。

已同步修正框架skeleton渲染器对prismatic/continuous关节的处理；旧版Core只显示旋转关节，需要更新对应前端才能看到真实升降平移。打包URDF为原厂资产，尚未独立验证所有几何标定，来源见resource/README.md。

运行时模型SSH读取、主机model RPC、无用的Android info RPC及反复模型获取已删除。原生主路径仍需要独立机器人DDS reader、ROS转发、固件gRPC适配、工作流终态与音频桥；这些分别处理不同协议或生命周期。`deploy/worker`、旧ArmPlugin等是可选SDK兼容代码，默认不接硬件，不把它们视为原生模式必需。当前保留该兼容路径及其回归，未做删除兼容能力的全量重写。

arm当前仍是Motion预置工作流。板上找到了`MetaMove/follow_joint_space_trajectory`配置、`ArmTask(task_name,yaml_args)`和`/mc/manipulation`接口，以及只交付.so/示例程序的motion SDK；这些不足以证明任意角度控制的实时入参、取消与反馈流程已验证。没有执行原厂运动示例程序，也没有把向未知raw话题发送角度当作arm_control完成。
