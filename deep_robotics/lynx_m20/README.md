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

## PR 镜像试运行

与 Bumi 一样，本目录提供 `deploy/service.yml`，Dockerfile 将其复制到镜像的 `/deploy/service.yml`。现有 `run-pr-image.sh` 从该位置提取 Compose 服务片段，用于 PR 镜像试运行和 Web Console 部署。片段保留 `image: __IMAGE__`，由部署工具替换为本次测试的镜像号。

推送包含该模板的新提交后，在 PR 中评论 `/request_bot_review`，检查构建回复的 `Try it` 段落。若同一提交已审核，需要重新执行时使用 `/request_bot_review force`。试运行命令使用已有的公共脚本；把 `<image-ref>` 替换为本次构建回复中的完整镜像号，在连接机器人的 Linux 主机执行：

```bash
curl -fsSL https://motus.phanthy.com/run-pr-image.sh | bash -s -- <image-ref>
```

部署模板使用 host 网络、现有 MCP 端口 15716 和 `restart: always`，不额外映射设备或授予特权。默认型号仍由 `config.yaml` 的 `model_variant: standard` 决定；M20 Pro 部署需提供 `model_variant: pro` 的配置。

**DDS 隔离待修复：** 当前 `M20Nodes` 在同一进程创建机器人域 0 与 Core 域 42 的 FastDDS 节点，不能照搬 Bumi 的全进程 loopback-only 配置，否则外接主机订阅不到机器人 `/LIDAR/POINTS`。本片段保留现有传输，`scripts/check_service_yml.py` 会明确报告 `GAP`；它不代表 DDS 隔离验收通过。严格隔离需另行采用独立进程桥接。部署前须在隔离的实验网络核对两个域的发现、前雷达输入和画布输出，且不能把生成 curl 命令视为真机链路已验证。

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

## 验证状态

机器人目前还没到位。协议编解码、能力契约、配置和 Python 语法已在开发机验证；Fast DDS 发现、真实状态机、速度方向、选配件存在性、充电及 Pro 导航仍需真机验真。首次联调前请确认系统版本为 V1.1.8、外接主机接入 `10.21.31.x` 或 `10.21.33.x` 网段，并确保没有与 `planner` 或 `charge_manager` 并发发布 `/NAV_CMD`。

## 前雷达 `lidar` 画布输出

前雷达继续订阅 `/LIDAR/POINTS`（`sensor_msgs/msg/PointCloud2`），输入 QoS 为 BEST_EFFORT、depth=1。输出在 Core 域的 `/<namespace>/lynx_m20/lidar`，消息为 `std_msgs/msg/UInt8MultiArray`，`topic_out.format` 为 `sensor/pointcloud`。这是原有 `lidar` 卡的数据链路修复，不新增 Sensor。后雷达继续使用原有 `pointcloud/ros2` 转发。

负载的前 8 字节是小端 `uint32 point_step=12, uint32 count`，随后为 `count` 条小端 float32 XYZ。转换读取实际字段偏移、类型、端序和行填充，保留原始坐标；每帧最多均匀选取 40,000 个有效点，不套用其他机型的安装变换。该上限是画布负载预算，不是硬件采样率或测距范围。NaN、Inf 和超出 float32 范围的点被过滤。合法空点云输出 count=0 的 8 字节负载；缺字段、截断数据、非法尺寸等坏帧被丢弃，`info/read` 返回 `last_error`，下一帧有效数据可恢复。解码和发布异常在前雷达回调内部处理。

`info/start/stop/read` 均返回纯 dict 和一致的 `topic_out`。`stop` 只暂停前雷达画布转发，重复调用安全；`start` 恢复转发并等待新帧，不重放旧帧。转换期间停止会取消待发布结果，已经进入 ROS publish 的单帧可能仍完成。启停不会控制雷达硬件、改变机器人姿态或发送运动命令。`info` 中 `age_s` 是上次成功发布的本地经过时间，供识别断流；`frame_id/stamp` 保留源消息标记。

### 离线回归

在仓库根目录执行，使用已有 Python 3.12、pytest、PyYAML 环境，无需 ROS 或机器人：

```powershell
$env:PYTHONDONTWRITEBYTECODE = '1'
& 'C:\Users\98705\AppData\Local\Temp\bumi-reader-tests\Scripts\python.exe' -B -X utf8 -m pytest -v -ra -p no:cacheprovider tests/test_lynx_m20_driver.py tests/test_lynx_m20_lidar.py tests/test_dockerfile_copies.py -k lynx_m20
```

测试运行真实 `M20Nodes` 注册代码，仅替换 ROS 类型和通信端点；检查前后雷达格式及消息类型、字段偏移/端序/行填充、二进制头、坏帧恢复、生命周期与打包。原有运动回归测试保持执行。仓库索引的旧机型名称测试仅检查 M20 所在行，避免把其他机器人条目误判为 M20 身份污染。

### 实验室验收（待执行）

1. 记录设备、固件、网卡和 ROS 域，机器人保持静止。用 `ros2 topic info /LIDAR/POINTS -v` 确认现场消息类型、发布端 QoS；测量 `/LIDAR/POINTS` 输入帧率时，订阅 QoS 应与现场发布端兼容。
2. 启动 bundle，用 MCP `tools/list` 和 `lidar.info` 检查前雷达输出均为 `sensor/pointcloud`。在 Core 域检查输出类型为 `std_msgs/msg/UInt8MultiArray`；后雷达仍为原始 `PointCloud2`。
3. 把 `lidar` 卡接到画布点云显示。记录 60 秒的输入/输出帧率、有效点数和 `age_s`，检查不积累旧画面；这些实测值是验收记录，不是代码承诺的帧率。
4. 使用固定标靶并保存一帧原始输入和对应输出，离线解析头与 XYZ。应满足 `len(payload)=8+12*count`、`count<=40000`，选中点坐标与源数据相符；同时确认无非有限坐标。显示坐标映射与原始坐标分开核对，不能仅凭画面判断安装朝向。
5. 连续两次 `lidar.stop` 后检查前路不再持续发布，后雷达仍转发；`lidar.start` 后等待新帧。断开再恢复雷达数据链路，核对 `age_s` 增长与恢复后新帧出现。
6. 畸形 PointCloud2 仅在离线测试或隔离重放环境注入，不改写真实机器人话题。核对坏帧无输出、错误可见、正常帧恢复，且未影响其他 ROS 回调。保存记录后方可宣称真机验收通过。
