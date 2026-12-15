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

## M20 Pro 的 ROS 图诊断

这组工具用于排查接线。比如 IMU 在预期的名字上显示什么类型，以及接入另一个节点后新出现了哪些话题。它们只读取机器人域的发现图，不调用运动或设备命令。

1. 在驱动的 `config.yaml` 或环境变量 `CONFIG_PATH` 指定的配置副本中设置 `model_variant: pro`。确认 `ros.robot_domain_id`、`ros.core_domain_id` 以及 `topics` 下的四个来源。默认 IMU、GPS、关节和里程计分别使用 `/IMU`、`/GPS`、`/JOINTS_DATA`、`/ODOM`。配置在重启驱动后生效。标准版仍保留原有的单次图查询。
2. 在画布上将 `ros_graph` 的 `data/json` 输出分别接到 `graph_sdk_contract` 和 `graph_topic_changes`，将各自的输出接到监视器。接线时处理卡的 `info(input_topic)` 会给出实际输出路径，即输入话题加上处理卡工具名。先准备监视器并启动处理卡，再启动源卡。只想读一次时可直接调用 `ros_graph` 或 `read`，不用启动数据流。
3. 源卡启动后每秒查询一次，每条消息含 `topics` 和 `nodes`。`graph_sdk_contract` 的 `result.checks` 对四个配置名给出 `match`、`absent` 或 `type_mismatch`。`role_checks` 列出各来源的预期类型。检查的是展开后的配置名，运行时重映射可能使原配置名缺席。
4. `graph_topic_changes` 第一条有效快照返回 `baseline_only: true`。在同一 ROS 域启动一个测试话题，等它出现在源快照中，核对 `added`；移除并等待发现图更新后核对 `removed`。两次采样之间的短暂变化可能看不到。收到坏快照后会清除基线，下一条有效快照重新开始比较。
5. 停止处理卡后再停止源，用 `info` 核对状态已回到 idle。只停源时，处理卡仍在等待新输入。图中有匹配类型也可能仅因为驱动自身创建了订阅；确认设备在线还须观察真实发布端、消息及时间戳。

在有 ROS 2 Humble、已构建的 `drdds` 消息和 Core 桥接源码的 Linux 环境，可从仓库根目录运行 `python3 tests/ros_lynx_m20_graph_smoke.py --help` 查看本机双域回放入口。它使用合成发布者，不需要连接机器人。

## 验证状态

机器人目前还没到位。协议编解码、能力契约、配置和 Python 语法已在开发机验证；Fast DDS 发现、真实状态机、速度方向、选配件存在性、充电及 Pro 导航仍需真机验真。首次联调前请确认系统版本为 V1.1.8、外接主机接入 `10.21.31.x` 或 `10.21.33.x` 网段，并确保没有与 `planner` 或 `charge_manager` 并发发布 `/NAV_CMD`。
