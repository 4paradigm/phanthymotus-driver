# Cruzr Y1 驱动

框架和驱动部署在外挂 Jetson，通过有线网络复用机器人原厂服务，不停止或重建原厂容器。MCP 为 `http://localhost:15751/mcp`，本机 reader RPC 为 `127.0.0.1:18748`，可选交互桥为 `127.0.0.1:18750`。reader RPC仅绑定loopback；音频桥额外要求安装时生成的访问令牌。两者均不得转发到外网。

## 部署

Jetson `eno1` 配置未占用的 `192.168.1.x/24`，该接口不设置默认网关。导航板 `.4`、运控板 `.112`、Android 交互板 `.111`；本次 Jetson 使用 `.77`。互联网使用 Wi-Fi 或另一网口。

使用 `deploy/service.yml`，只使用已验证的外挂原生服务路径。父进程仅在 loopback DDS domain 42 发布框架数据；独立 reader 用实际 eno1 地址加入机器人 domain 23，接收 `/odom`、`/imu`、`/scan` 和可选 `/slam/pose`。原生 gRPC 和运控板 rosbridge 补充相机、关节、状态及控制。动态服务端口由机器人注册中心发现，不硬编码临时端口。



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

该脚本安装 Jetson systemd 用户服务，不修改机器人 APK，不在容器中安装 adb。主机需要在退出登录后继续运行时，可由管理员配置 `sudo loginctl enable-linger "$USER"`。bridge 仅开放固定方法，不提供任意 shell。安装器生成并保留 `~/.local/share/phanthy-cruzr-y1-android/audio.token`（0600），通过 `LoadCredential` 交给 systemd 服务，并以0600复制到 `/opt/phanthy-motus/data/cruzr_y1/audio.token` 供已有数据卷内的driver读取。不在命令行/环境或日志中传令牌；容器使用不同用户时应确保该用户有权读取，不能改成全局可读。可通过 `CRUZR_Y1_AUDIO_TOKEN_FILE` 指定driver的凭据文件路径。升级后重新运行安装器，会重启音频桥。

交互桥仅用于 mic、speaker，不暴露屏幕/亮度卡。speaker 有 3 秒有界输入队列、session/sequence 校验及 2 秒断流租约，拒绝重放；Core/TTS 结束标记不作为声音播放。

相机、关节、电池、模型及运动原生接口不需要 SSH 私钥。模型默认读取镜像内 `resource/cruzr_y1.urdf`；用户可用 `plugins.model.urdf_path` / `CRUZR_Y1_URDF_PATH` 覆盖，容器已挂载 `/opt/phanthy-motus/data/`。ADB 只用于 mic/speaker，不再承担模型读取。SSH 私钥只在操作员维护机器人时需要，正常驱动运行不需要。

## 卡片与验证范围

默认注册 16 个工具；资源 model 可能不显示在传感器卡列表。卡片存在不表示硬件动作已经实测。

| 卡片 | 默认原生模式实现及边界 |
|---|---|
| `imu` | 底盘测量 JSON，最高 30Hz，保留源时间/协方差，重复源样本不重发 |
| `laser_scan` | 对齐 Kuavo5-w：首口 `sensor/pointcloud`，次口 JSON，另保留原生 LaserScan |
| `loco_state` | 当前位姿 JSON 与 Navi `state/odom` 两口；map 展示可回退 odom，导航速度仍来自原始 odom |
| `battery` | 原生 PowerManager 电量百分比及充电状态；电压/电流/温度保留厂商原值，单位未核实 |
| `joints` | 原厂 `/mc/joint_states`，双臂和升降共15项；固定两口：`data/json` JointState + `sensor/skeleton` URDF关节图，同一采集样本 |
| `model` | 默认打包原厂avatar_v1 URDF，15项实测关节名称均匹配；支持本地覆盖，不依赖SSH。关节图不加载mesh，完整外观另需mesh资产 |
| `estop` | 原生急停反馈；底盘模式、moving、fault 已合并到 `loco_state`，不再单独暴露 chassis_state |
| `camera` | 多实例：头部/左右腕 RGB-D、前后双目左目、左右ToF；实例选择device_path和rgb/depth，独立topic和启停 |
| `base_drive` | 限时速度 `move`、`stop_move`，及明确的 brake/park/free-drive；动作未实机执行 |
| `controlled_spatial` | 原厂建图/保存/选图、按地图UUID打点、重定位、导航一体；地图和状态读取已实测，修改地图及运动未实测 |
| `base_servo` | 接Navi control/velocity，motus.control/1 六维body twist；默认dry_run，空跑链路已实测 |
| `arm` | 原生 Motion 工作流 `execute(vendor_action_id,vendor_args,confirm_motion)`；不是任意七关节角度接口 |
| `lift` | 原生 `joint-torso-lift` 绝对关节位置，单位米，硬件配置限位 [-0.4,0.43] 与 URDF `prismatic_joint` 限位 [-0.35,0.4] 取交集，默认仅允许 [-0.35,0.4]；两者同为米、无偏移映射；实测位置已读，未执行升降 |
| `mic` | 交互板麦克风，输出标准 `audio/pcm-16k` AudioChunk，可直接连接 ASR；仅 start 后采集，stop 后恢复本卡开启的麦克风通路 |
| `speaker` | 标准 `audio/pcm-16k` AudioChunk 输入，单声道 S16LE/16kHz，可连接 TTS；在主机转双声道适配 rk809，保留系统音量；start 按需开启 SPK，stop/租约到期恢复本卡改变且未被别人接管的通路 |

arm保留原厂Motion规划和控制器，不猜测关节命令话题；旧SDK任意角度占位路径已删除。本机末端夹爪为机械结构，不需要控制卡。灯控暂不作为接入目标。

## 源数据与前端格式

参照 [Tianyi PR519](https://github.com/4paradigm/phanthymotus-driver/pull/519) 保留源采集时间、接收时间、帧标识与新鲜度。跨板时钟映射未验证，`clock_mapping.verified=false`；不以轮询时间冒充源时间，不编造相机 IMU 外参。

- IMU 为最高 30Hz 展示口，向量和时间等字段展开为 `angular_velocity_x` 等标量，全零协方差数组保留为紧凑占位；底盘 IMU 没有已验证的 camera_from_sensor 旋转和杆臂，因此没有虚假的相机 IMU 计算口。
- 激光 `/<ns>/state/laser_scan/points` 使用 UInt8MultiArray，小端 `<II` step=16/count 后接 float32 XYZI，z=0；JSON 为 `/<ns>/state/laser_scan`，原生 `/<ns>/scan` 为 LaserScan。
- 位姿展示 `/<ns>/loco/state` 与 Navi `/<ns>/state/odom` 分开；展示口为扁平字段，额外包含 `chassis_*` 底盘状态（2Hz 查询），失败明确标记 unavailable/error。Navi 保持 `motus.odom/1`、body 速度及 odom 源时间，不混入另一时刻的 map 位姿。
- 头部真实彩色为 640×360 YUY2，转 JPEG；深度为 640×360 16UC1，为现有 640×480 展示协议上下补零，并记录 offset_y=60 及真实源尺寸。ToF 240×90 同样明确补边；不是将它们冒充原生 VGA。
- 实际 CameraInfo K、畸变及几何变换保留。彩色与深度展示尺寸不同，尚未验证 registered RGB-D 和共享采集时钟，`metadata.computation` 明确 unavailable；不能据此宣称已满足 PR519 全部空间计算输入。
- 相机默认 10Hz，每个实例独立采集、编码线程，编码入口只有一个可覆盖的最新帧槽；慢编码丢弃中间帧并计数 `frames_replaced`，不排队追赶。rosbridge queue_length=1、throttle=80ms，DDS best-effort/depth=1；导航相机标定在 start 缓存，不每帧 RPC。此频率为驱动展示目标，不保证浏览器渲染帧率。
- RGB/深度各自停止自身订阅；导航板相机只停止本驱动启动的流，不关闭操作员预先启动的流。发生启动超时保留待核对的本驱动资源记录。

## 动作、控制权和完成反馈

不调用原厂 `udoke-containers.sh stop/start`。它会删除/重建容器并改变自启策略，重启约需数十秒，不适合作为每次 start/stop 的控制权交接。

原生控制复用现有服务；执行前检查原厂工作流是否空闲，发现操作员任务或未知状态即拒绝接管，不取消他人的任务。该检查不是厂商提供的原子控制权租约，无法阻止其他控制端在检查后同时发送指令；实机测试时应停用其他控制入口。所有运动要求 `confirm_motion=true`，卡片未 start 拒绝动作。

`base_drive.move` 限速默认 0.1m/s、0.2rad/s，100ms 看门狗，结束后 stop 并等待 moving=false 才 ACP 完成。空闲 base_drive 的 stop/stop_move 不制动 controlled_spatial；显式 brake 仍为底盘制动。base_drive/base_servo/controlled_spatial/arm/lift 共享保守的资源门禁，避免本驱动多卡争用。

工作流在创建后保存实际 ID，再提交启动；超时不重放命令。取消只表示请求，只有实际终态才能释放资源。lift 依实测位置稳定反馈完成，取消保持当前位置；反馈失败保留资源，后续 cancel 可重新核对。重启驱动后的未知物理动作不会自动恢复/重放，重启前应由操作员核对原厂工作流和硬件状态。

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

已实测主机20帧/64000字节非零PCM，以及ROS输出、停止和通路恢复。该结果仅证明 PCM 传输链路。后续有人说话实测发现 Main Mic/Hands Free Mic 均只有底噪，尚未验证实际拾音，不能作为 ASR 已可用的依据。info 提供 peak/RMS/去直流 AC RMS/DC 和 signal_state；near_silence 仅表示低幅度，不伪报人声检测，不自动放大噪声。


### joints 双输出与代码范围

`/<ns>/state/joint_state` 是 `data/json`，按真实关节名展开 `<name>_position/velocity/effort/position_unit`、源时间；旋转为 rad，升降为 m；未测速度或力矩保留null。`/<ns>/state/joints` 是 `sensor/skeleton`，使用同一次测量的name/q。两个端口固定声明，不在启动后切换格式。模型缺失或名称不匹配时仅抑制骨架输出，原始反馈继续可用；不使用默认人形几何冒充Y1。升降实际值单位m，旋转关节为rad。

本次仅修改driver，已撤回之前本地与Jetson上的前端修改。参考Panther，骨架按真实URDF索引输出idx/name/q、关节类型、单位及模型SHA256；升降原始数值为米，不转换成虚假的旋转角度。原始 resource/cruzr_y1.urdf 保留 prismatic 类型和限位不变；model 返回用于显示的 URDF，将 prismatic 按最近实测位置折算到 fixed origin，补全躯干连线。尚无实测时显示原始参考位姿，并在 prismatic_reference_only 标记，绝不作为测量值。快照位置、源模型 hash、显示模型 hash 和采样时间均返回；当前前端只加载一次模型，升降变化后需重新加载关节图才能更新躯干长度，不支持实时平移。

删除了未验证SDK worker/安装器/隧道、旧角度控制、灯控占位、重复后端选择、无用RPC和对应过期测试。当前只保留已部署的原生gRPC、rosbridge、隔离DDS reader、音频ADB桥及必要的控制反馈/测试。

arm当前仍是Motion预置工作流。板上找到了`MetaMove/follow_joint_space_trajectory`配置、`ArmTask(task_name,yaml_args)`和`/mc/manipulation`接口，以及只交付.so/示例程序的motion SDK；这些不足以证明任意角度控制的实时入参、取消与反馈流程已验证。没有执行原厂运动示例程序，也没有把向未知raw话题发送角度当作arm_control完成。


### camera 多实例配置

按 RealMan RM75 相机卡的方式，一张camera可创建多个实例；配置字段为`device_path`和`channel`，均为instance作用域。MCP调用示例：

```json
{"action":"config","instance_id":"head_rgb","device_path":"camera-head-rgbd","channel":"rgb"}
{"action":"start","instance_id":"head_rgb"}
{"action":"stop","instance_id":"head_rgb"}
```

config仅存配置，不开启相机；已运行实例修改配置会先停旧流再启动新流。RGB输出`image/jpeg`，depth输出`image/depth-zlib`；路径为`/<ns>/camera/<instance_id>/<channel>`。stop带instance_id只停该实例；无instance_id停止所有实例。原来camera_head/camera_depth等节点需要替换成camera实例。

设备枚举来自已验证原厂实体ID，info列出每台设备支持的通道。头部/左右腕支持rgb和depth；前后双目选左目rgb；左右ToF只支持depth。多个实例选择相同设备/通道时共享底层流租用，最后一个停止才释放；RGB与深度仍各自独立。实例ID经验证并拒绝ROS topic规范化碰撞，实例停止后销毁ROS节点。


## 底盘命名、Navi 伺服和一体化空间卡

执行底盘卡改名 `base_drive`，取消旧 `loco` 别名；`loco_state` 是已有的里程计/位姿反馈卡，继续保留。`base_servo` 是独立的连续速度输入卡，不通过MCP逐帧下发速度。两者与controlled_spatial、arm、lift共用资源门禁；显式brake仍为全底盘制动。

将Navi的`control/velocity`连接base_servo，启动时传入`input_topic`，默认`/actucore/navi/cmd`。descriptor在工具、start和info中声明`motus.control/1`、twist、6轴`[vx,vy,vz,wx,wy,wz]`、base_link及m/s/rad/s。Y1仅执行vx/vy/wz，其余轴必须为0；默认上限0.1m/s、0.2rad/s，与base_drive一致，不宣称已验证实机最高速度。

默认`dry_run=true`：接收并校验但不发硬件RPC，便于先检查Navi输出；在配置中显式改为false并start后才执行实际速度。Navi输入按expected_hz（默认10Hz）取最新指令，使用共享ControlSink检查schema、轴数、值、序列/仲裁、生成时间、观测时间、TTL、限幅和步长。观测最大500ms、TTL最大500ms、未来时间容差50ms；300ms指令看门狗和100ms底盘硬件看门狗共同保护；后台最多20Hz刷新硬件看门狗，但不延长原指令TTL。命令过期立即停车，恢复仅接受resume之后的新指令，不重放暂停期间缓存。停车未确认保留资源，不伪报可交接。空闲stop不制动原厂任务；发送过可能到达硬件的速度请求才承担隐式停车责任。每次接管检查同时核对原厂工作流和Navigator状态，拒绝原厂正在导航时接管。

`controlled_spatial`替代独立的nav和localization卡，采用天轶同类动作命名，实际调用Y1协议：

- `start_mapping(map_name,confirm=true)`启动原厂Mapper；使用base_drive/servo手动带动采集。
- 停止底盘卡后，`stop_mapping(confirm=true)`完成并保存；保存未确认时返回saving/unknown，不伪报完成。卡片stop不会静默丢弃正在采集的地图，需显式stop_mapping。
- `list_maps`读取真实地图UUID；`load_map(map_uuid,confirm=true)`通过原厂SaveDefaultMapUuid请求选图，再读取活动UUID。返回loading表示尚未确认活动地图，不能当作已定位。
- `tag_place`、`list_tags`、`untag_place`操作Jetson持久化点，按真实地图UUID隔离。默认`/opt/phanthy-motus/data/cruzr_y1/tags.json`，可用`CRUZR_Y1_TAGS_PATH`覆盖。未指定x/y/yaw时必须有选中地图中的有效tracking定位；不会把odom或MAP_LOADING里的未初始化位姿作为打点坐标。此版本不改原厂marker类型、虚拟墙或道路网络。
- `relocalize`调用原厂Localization工作流，可选x/y/yaw初始估计及timeout_ms（默认30秒）。它在已有地图上重新估计位姿，不是建立新地图，也不是清零里程计。原技能不支持pause；取消与实际终态通过工作流核对，不能把取消请求当停止完成。
- `navigate_to_tag`、`navigate_to_pose`使用原厂Navigation工作流，要求选中地图有有效tracking位姿；返回action_id，经ACP报告真实终态。`stop_nav`只取消本卡任务，`action_status`可核对超时后的未知结果。运动要求confirm_motion=true。
- `get_pose`仅输出有效地图位姿；`get_localization_quality`输出原厂状态枚举，不编造置信度分数。

原厂SLAM三个服务位于导航板3005，Navigator位于3004，与板端配置一致。此版本实测FindAllMaps为空、活动UUID为空、Mapper IDLE、Navigator STOPPED、Localizer MAP_LOADING；因此只确认只读服务连通，未执行建图/保存/选图、打点写入、重定位和导航实机闭环。原厂MAP_LOADING里曾出现未初始化巨大坐标，已过滤。

升级需删除旧loco/nav/localization节点，替换base_drive/controlled_spatial，并根据需要添加base_servo；刷新工具列表后重新开启智能控制。所有能力仍由卡片start显式启用，框架源码和前端未修改。


音频HTTP请求要求Bearer凭据、JSON-RPC 2.0、32位请求ID、明确的method/params白名单；响应必须带回相同ID。缺少或错误凭据返回401，非法结构返回400，均不进入ADB；服务不记录请求头/请求体。令牌授予该Jetson用户和具有数据卷访问权的driver音频控制能力，并不隔离同一用户或root。音频桥缺少有效私密凭据时不启动，mic/speaker报错；其他传感器不受影响。

YUY2转换使用已声明的Pillow：按行去除padding，拆分Y/Cb/Cr、展开色度并转换有限范围BT.601到RGB。无需NumPy，不新增镜像依赖；回归测试主动阻止NumPy导入并检查黑白像素和无效帧几何。


执行卡的每个输入参数现提供 description，说明单位、允许值、数值范围或目录来源；数值上限取自当前配置，例如 base_drive ±0.1m/s/±0.2rad/s、duration (0,60] 秒、lift [-0.35,0.4] 米、重定位 1000–120000ms。地图坐标必须是有限实数且落在使用的地图中，不虚构通用地图边界。

2026-12-04 实机复测：头部 RGB+depth 同开 10 秒，分别发布 99/98 帧，最近发布年龄约 35/2ms；这是驱动端数值，未测浏览器端到端延迟。speaker 标准 PCM topic 链路接收 15×100ms/48000 字节，驱动无错，stop 返回 idle 并恢复 Playback Path=OFF；操作员反馈这一轮短音未听到，因此不能据此宣称 speaker 声学验收通过。后续 5 秒流式诊断确认 SPK、ALSA RUNNING 和采样指针前进，听感仍待核对。麦克风两路在操作员说话时未出现有效声学响应；48kHz 对照测试播放提示音也未见输入随之变化。导航/运控板没有录音声卡；交互板仅 rk809 输入，无 USB 麦克风，Android mic mute=false。需要进一步确认实际麦克风硬件/接线或原厂可用的收音通路，当前不宣称 mic 已修复。升级后删除旧 chassis_state 节点，刷新工具列表和关节图；driver 容器与 Jetson 音频桥需一起更新。


升降身份与限位：原生 `joint-torso-lift` 显式映射为 ROS/URDF 的 `prismatic_joint`（scale=1、offset=0，单位米），`lift.status` 和 `model` 都返回该映射。控制卡使用配置、原始 URDF 和硬件限位交集；worker 在发送 `SetTargets` 前独立校验原始 URDF/硬件交集，拒绝 0.42m 等超出模型范围的请求。控制卡和 reader 使用相同的模型覆盖路径；缺少对应 prismatic 关节、无效/不相交限位时禁止升降。实测位置越界仍可读取并标记 `within_limits=false`，但不会将越界反馈原样作为 hold 目标下发。不通过扩大 URDF 限位来宣称机械安全范围。


`base_drive` 旋转输入使用角度制：`move.vyaw` 和 `drive.wz` 均为 **deg/s**，正值逆时针。默认范围约 ±11.45916 deg/s（对应内部 0.2 rad/s 上限），如 `vyaw=10` 表示每秒旋转10度。驱动在硬件调用边界转换一次为rad/s；现有配置 `max_angular_speed_rad_s`、底层RPC、Navi/base_servo和odom仍遵循SI弧度制，物理速度上限未放宽。旧画布需刷新工具参数说明并检查已保存的旋转数值。
