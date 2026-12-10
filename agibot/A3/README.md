# A3 Ultra sensor notes

The two wrist D405 camera topics are advertised by the robot's
`hal_depth_camera_node`, but on the inspected A3 Ultra they have no image
samples (four-second best-effort probes returned none). The driver therefore
does not expose wrist camera cards or subscribe to those topics. This is a
robot HAL/firmware issue, not a frontend topic-name issue; restore the entries
in `config.yaml` and `driver.yaml` only after the vendor node produces samples.

The joints card combines arm, hand, neck, waist, and leg feedback. Pelvis IMU
orientation is published as `imu_quat` for root tilt; a lying pose cannot be
represented by joint angles alone.

The remaining camera preview streams are rate-limited before JPEG encoding.
This bounds queue growth and keeps the latest frame available to the dashboard.

## loco_servo 独立联调

在未部署 VOP 和 Navi 时，可以使用 `simulate_navi.py` 发出与 Navi 一致的
`std_msgs/msg/String` JSON。默认只打印一帧，便于检查实际字段：

```bash
python3 agibot/A3/simulate_navi.py
```

在 A3 Driver 能运行的环境中，将 `loco_servo` 的输入设为 `/actucore/navi/cmd`。
从同一 ROS 2 domain 和 DDS 配置下启动发布器：

```bash
python3 agibot/A3/simulate_navi.py --publish
```

脚本按 10 Hz 依次发前进、转向和零速。另一次测试可加 `--silence`，
在前进阶段后停发，检查指令到期后预览归零。每次重跑前重新启动卡片订阅，
因为脚本和 Navi 都从序号 1 开始。若需回显实测卡的完整接口描述，用
`--descriptor` 提供从该卡 `info` 返回的 `control_interface` 对象 JSON。

本分支默认注册预览卡，`info` 可查看 `preview_velocity` 和最新校验结果。
预览的速度变化上限沿用现有行走驱动的加速度配置，按 10 Hz 换算成每条命令的变化量。
500 ms 仅用于预览的观察有效期与超时检查，实际驱动底盘前需要在 A3 上实测消息延迟和停车表现，再确定对应阈值。
本地测试另用模拟 AimDK 发布器验证行走后端和零速输出。
