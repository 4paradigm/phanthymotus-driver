# Q1 视觉导航预检

`navi_preflight` 用于检查单目视觉导航的输入。连接到同一个 Q1 的三路输出后，通过 `info` 查看各流的状态、距最近样本到达的时间、深度有效像素比例，以及 RGB 与深度的 ROS header 是否匹配。

| 上游卡片 | 端口 |
| --- | --- |
| `camera_rgb` | `image/jpeg`，同时连接到 `visual_depth` |
| `visual_depth` | `image/depth-zlib`，话题为 `<RGB topic>/visual_depth` |
| `loco_state` | `state/odom` |

`streams.*.state` 有四种状态：`waiting` 尚未收到数据，`ok` 近期收到并通过载荷检查，`invalid` 格式或内容无效，`stale` 数据已过期。`arrival_age_ms` 用接收端单调时钟测量。`rgb_depth_header_match` 用 RGB 与深度图的 ROS 源时间戳精确匹配同一帧；不同的 `frame_id` 会单独显示在 `rgb_depth_frame_id_match`，不会单独导致失败。`rgb_depth_stamp_delta_ms` 显示深度与最近 RGB 帧的时间差。没有有效时间戳时仍报告 `rgb_depth_frame_unverified`。`input_checks_passed` 只表示三路输入健康且 RGB/深度帧已匹配；`navigation_ready` 还要求有可信的相机内参。内参缺失时 `camera_intrinsics_missing` 会继续保留在 `blockers` 中。

## 监控面板

启动包含 `navi_preflight` 的画布后，在 DATA STREAMS 中打开 `navi_preflight` 面板并切到「最新」。卡片每秒向 `/primebot_q1/navi_preflight` 发布一条 `data/json` 状态。面板显示 `input_checks_passed`、`navigation_ready`、`input_blockers` 与 `blockers`、RGB/深度帧诊断、三路各自的状态和样本年龄，以及深度有效像素比例。停止卡片后，状态会更新为 `idle`，三路数据回到 `waiting`。

如果画布上已有旧版 `q1_navigation_preflight` 节点，升级镜像后请换成 `navi_preflight` 并重新接入三路输入。

## 画布预览

使用已部署的 ActuCore `navi` 预览实例。将 `camera_rgb` 同时接到 `visual_depth`、`vop` 与 `navi`。将 `visual_depth` 的深度图、`vop` 的检测结果和 `loco_state` 的里程计分别接到 `navi`。启动后用 `list_visible_objects` 选定对象，再将对象的 `key` 传给 `navigate_to`。

`/primebot_q1/navigation_preview/plan` 输出 `data/json` 计划速度，`/primebot_q1/navigation_preview/view` 输出调试图。预览配置拒绝底盘控制接口。预览卡和预检卡可以在独立测试画布上并行使用。

## 接入实机局部导航

将 `camera_rgb` 接到 `vop` 与 `visual_depth`。将 `vop` 的检测结果、`visual_depth` 的深度图和 `loco_state` 接入 ActuCore 的 `navi`，由正式运行模式下的 `navi` 生成 `control/velocity`。山猫 S10-Pro 的 `loco_servo` 可作为连续速度接口、超时停车和底盘仲裁的参考。上机行走前完成以下验证。

- 用 Q1 的 RGB 流标定内参，核定相机相对底盘的外参和头部运动时的变换。
- 验证深度的米制误差和空洞，在现场测量图像到深度的延迟。结合 Q1 制动实测确定视野内的安全运动范围。
- 为 Q1 实现 `motus.control/1` 速度接收端，接入现有移动卡的底盘仲裁和可验证的超时停车。

持久地图中的目标点导航还需要建图、持续定位与全局规划。Q1 当前的 `odom` 可提供短程运动反馈。

## 镜像与感知依赖

驱动复用仓库的 `ros-base`，通过 ROS 2 Humble 订阅三路数据。预检进程使用域 42 和 Motus 本机 DDS profile。Orin 上验证的 ARM64 `ros-base`（`sha256:82d45949e7c3fd85e6baf4a2b24b384a3ec020a5e237c5f801bc2f2269ca649f`）已提供 `ros-humble-sensor-msgs` 和 `ros-humble-rmw-fastrtps-cpp`，默认构建无需为这两个包新增安装层。若 `ROS_BASE_IMAGE` 指向缺少依赖的基础镜像，Dockerfile 只安装缺少的包。

`visual_depth` 需要保留 RGB 帧的 ROS header，预检才能核对源图。使用省略帧头的感知版本时，深度数据可以正常接收，`blockers` 会报告 `rgb_depth_frame_unverified`。

## 验证

```sh
python -m unittest discover -s primebot/q1_navigation_preflight/tests -v
python scripts/check_service_yml.py primebot/q1_navigation_preflight
```
