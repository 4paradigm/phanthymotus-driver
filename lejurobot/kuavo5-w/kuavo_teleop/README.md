# 库瓦索 5-W PICO 遥操与示教

画布连接 `teleop_device → teleop_control`；`kuavo5w_teaching` 是同一驱动的独立卡，不需要接线。默认配置为 `mode: live`，双 Grip 建立实测关节基准并接通；松开任一握把暂停下发。需要重新建立基准时，先松握，再长按 X+A 一秒。录制在遥操卡完成，示教卡使用与宇树 G1 相同的网页工作台，支持设备检查、录制、试运行、保存技能、预览和运行。

## 现场使用

机器人应稳定站立，关节反馈和运行时 URDF 可用，急停在手，官方 VR 控制已退出。画布启动后，`teleop_control` 会准备 BaseArm 控制并保持当前实测手臂位置。PICO 头显连接后，双握开始跟随。`teleop_control.info` 的 `mode` 应是 `live`；双握后 `preview_engaged: true`，`live.published` 持续增长，`live.measured` 有左右两条关节链。PICO 的当前姿态取自机器人实测关节反馈，不取 IK 目标。

若设备上已有持久化的 `/config/config.yaml` 且其中仍写 `plugins.teleop_control.mode: preview`，它会覆盖镜像默认配置；改为 `live` 并重启驱动。`mode: preview` 仍可用于纯预览，绝不会驱动机器人。

`kuavo5w_teaching` 选择「录制技能」打开与 G1 相同的工作台。先检查设备，按页面步骤录制并试运行，现场确认效果后保存。技能资产绑定录制文件和运行时模型摘要；每次运行需先预览，使用本次返回的 `preview_id`。导入动作包后仍需本机试运行确认。

## 控制与停止

双臂通过 `/kuavo_arm_traj`、头部通过 `/robot_head_motion_data` 下发。实时双臂默认每关节最多 0.3 rad/s、30 Hz；头部同速，角度限制为 yaw ±30°、pitch ±25°。运行时 URDF 和实测关节构成基准，输入超时、反馈过期、控制权丢失或跟随误差过大都会暂停发布，并在 `info.live.error` 和 PICO 反馈中报告原因。回放限速移向起点，每次下发前复核关节反馈和控制权。停止表示停止发送指令和释放软件租约，不等于物理静止确认。

本卡占用 `arms`、`head`、`lower_body`、`base`。不要同时启动其他运动卡或官方 VR 控制链路。首轮真机使用时，应先小幅移动逐项确认左右臂和头部方向、实际跟随与松握行为。

## 验证

仓库根目录：

```sh
PYTHONPYCACHEPREFIX=/tmp/kuavo-pycache python3 -m unittest discover -s tests -p test_kuavo_teleop.py -q
```

完整 ROS2 DDS 自检需要可用的 Docker/ROS Humble 环境：

```sh
docker build -f tools/kuavo-teleop-preview.Dockerfile -t kuavo-teleop-preview:test .
docker run --rm --network none --read-only --tmpfs /tmp kuavo-teleop-preview:test
```

这些替身测试无法代替 PICO、ROS1 控制器与真机的现场验收。
