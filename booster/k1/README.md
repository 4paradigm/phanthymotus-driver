# Booster K1 底盘速度联调

> **预览会限制 Navi 的输出。** 启动时 Navi 读取这张卡的预览限值（`limits_source=preview_policy`）。前后速度上限为 0.5 m/s，横向为 0.3 m/s，偏航角速度上限为 0.75 rad/s。这些数值只用于联调，不能作为实动参数。请把 `cmd` 单独接到预览卡，确认没有实动卡订阅同一话题。换卡前先停止项目并断开预览连线。

`loco_servo` 用于核对 Navi 的接线、速度帧和 K1 的测速反馈。它只读运行，始终显示 `dry_run=true` 和 `physical_output=false`。这张卡没有运动、制动、切模式、起身或解除保护的接口。普通 `loco`、`upper_body` 和 `action` 仍能独立操作机器人，联调时不要触发它们。

## 接线与配置

1. 在驱动的 `config.yaml`（如指定了 `CONFIG_PATH` 则用该文件）检查 `plugins.loco_servo.enabled`。驱动启动时读取，默认开启，旧挂载缺这一项或缺少整个 `plugins.loco` 时也会注册。只读预览不依赖运动插件，缺少运动配置时不会自动开启运动插件。显式将它或 `plugins.loco.enabled` 设为 `false` 会隐藏联调卡。关闭 `plugins.state.enabled` 会停用测速和跌倒订阅，速度预览仍可单独运行。
2. 给 Navi 连入 VOP 的检测结果和深度图或深度摘要。只把 Navi 的第一个输出 `cmd`（`control/velocity`）接到 K1 的“底盘速度联调（只读）”卡，搜索名为 `loco_servo`。此卡只允许一个输入。检查同一话题没有接入能实动的执行器。
3. 如需让 Navi 读取速度，只将 K1 的 `odom` **第二个输出** `state/odom` 接到 Navi 同名输入。核对完整话题 `/<命名空间>/navi/state/odom` 和消息格式 `motus.odom/1`。**第一个旧口 `data/json` 禁止接入 Navi**，即使只接这一条也不行。它的 `/<命名空间>/state/odom` 与新口后缀相同，自动选线时可能被先选中，须在启动前核对。旧口保留原厂位置、朝向、速度和时间戳，供已有接线使用。
4. 启动画布，查看 `loco_servo.info` 的 `topic_in`、`accepted`、`rejected` 和 `reason`。`ready` 只表示已建立订阅。收到符合协议的帧后，`accepted` 才会增加。暂停、停止或断流会使预览值归零，均不向机器人发送停车请求。

## 如何核对读数

- 旧口 `data/json` 按原顺序保留位置、朝向、线速度和角速度数组的长度与有效数值。整组缺失时输出空数组，单项缺失、非数值或非有限值在原位置输出 `null`。新口 `state/odom` 分别校验两组速度，只接受三分量数组。例如线速度只有两项时，旧口保留这两项，新口的 `vx`、`vy` 均为 `null`，合格的偏航速度仍可读取。
- `preview` 按 `[vx, vy, vz, wx, wy, wz]` 排列。K1 的平面分量为向前、向左和逆时针，线速度单位 m/s，角速度单位 rad/s。限步和限幅来自联调策略，不能当作真机限速、死区或制动能力。
- `feedback` 仅读取同一个 BoosterRobot 的原有推送缓存。分轴查看 `vx`、`vy`、`wz`、`axis_status` 和 `units`。缺失、无效分别标记 `missing`、`invalid`。未确认的值为 `null`。`raw` 仅用于追查原始读数，不用于判断停稳。
- `sample_age_ms` 为距里程计采样的毫秒数，`received_age_ms` 为距本地收到推送的毫秒数。只接受子坐标系为 `base_link` 或 `base_footprint` 的机身速度。父子坐标系同名时标记 `frame_conflict`，原口保留原值，新口三轴均为 `null`。无法确认坐标系、无效时间戳、重复帧、同刻冲突、倒序和超过 500 ms 的样本分别显示 `unverified_frame`、`invalid_stamp`、`duplicate`、`conflict`、`out_of_order`、`stale`。其中 500 ms 沿用 Navi 通用观测窗口。接收时超前的时间戳不会因等待转发而变为有效。
- 第二路每 100 ms 取一次新样本，按 `motus.odom/1` 发布，有效样本保留原始采样时刻，`vendor.stamp_source=robot`，`stamp_skew_ms` 表示本地收到时刻减去原厂时刻。未更新时不重发。过期或无效的采样时间不能用接收时刻替换，速度保持未知。10 Hz 是转发频率，原厂测量延迟尚未实测。`feedback.fall_down` 区分正常、跌倒中、已倒地、起身中和未知。除正常及已倒地外，`fallen` 均为 `null`。这里只能核对跌倒消息的接收时效。
- 模拟检查时先确认新帧可以改变预览，随后核对某一轴归零、全零、暂停恢复及断流。驱动启动时未连上 SDK 会显示 `disconnected`，禁用状态卡时显示 `state_disabled`。传感器缺失时，预览值不会填入实测速度。

## 已知边界

当前未确认急停状态、跨端控制权、行走姿态下的车身边界和停止距离。未声明 `footprint`，Navi 的回退宽度不能用于判定 K1 的实际通行空间。原有 `loco.stop` 的 `idle` 回执也不能证明已发零速或停稳。未在真机、Booster Studio 或目标镜像上验证。

字段依据见 [BoosterOS 1.1.1](https://pypi.org/project/boosteros/1.1.1/)、[OdomState 数据定义](https://docs.booster.tech/docs/developer-guide/booster-os-python-sdk/common-data-types/sensor-and-state-data/odom-state/) 和 [运动控制接口](https://docs.booster.tech/docs/developer-guide/cpp/rpc/motion/)。仓库根目录可用 `python -m pytest -q booster/k1/tests/test_k1_navi.py` 执行模拟测试。
