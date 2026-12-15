# Helios 末端连续伺服

`servo_eef` 订阅 Motus `control/eef`，连续跟踪选定手臂的 TCP 位姿。第一版使用 iNex SDK 1.0.3 的单臂 ServoL，支持左臂或右臂，默认关闭运动入口。现场测试通过 PR 镜像部署后，在服务环境中显式启用 `HELIOS_SERVO_EEF_ENABLED=1`。

## 画布和数据

- 卡片设置选择左右臂，连接上游的 `control/eef`。驱动先读状态，收到有效目标后才申请 iNex 控制权并进入 ServoL。
- `motus.control/1` 的 `mode` 为 `eef_pose`，`dof` 为 7，`values` 的顺序为 `[x,y,z,qx,qy,qz,qw]`。位置用米，姿态用单位四元数，坐标系为 iNex 整机基座 `world`。设备在 HMI 中应已准备好选定臂、静止且处于关节位置档。
- `state/joint` 输出选定臂的七轴角度（弧度）和实测 TCP，以反馈接收时刻为时间戳。驱动从最多 50 Hz 的连续目标中只保留未处理的最新一条。
- 会话内的目标限于启用时实测 TCP 周围 50 mm 和 15°。主动暂停、目标过期、反馈丢失或超出边界时退出跟随。驱动请求停止、核对停稳并退出 ServoL 后才确认停止。暂停后需要 `resume` 和新指令。

离线回归覆盖消息与原生打包、选臂、断流、丢失反馈和停止。SDK 发布、规划器确认及停止语义仍待按 PR 镜像真机验证。
