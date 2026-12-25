# RGB-D 流式观测与视觉反馈接口

当前入口接受外部传入的带采集时间的压缩帧，VOP 结果必须带原始 RGB 的 `image_stamp`。
支持离线逐帧回放，未来 ROS 订阅适配器可沿用相同输入契约。当前未建立自动 ROS 订阅或周期调度。

| action | 参数 | 行为 |
|---|---|---|
| stream_frame | frame | 写入一张历史帧 |
| stream_observe | vop, provenance, profile, target_label, place_id, 可选 target_id | 按源帧时间关联并生成定位预览 |
| stream_status | 无 | 查询缓存数量与最近有效反馈 |
| stream_reset | 无 | 清空历史和反馈 |

`frame` 包含 `stream`（`chest_front_d457_rgb` 或 `chest_front_d457_depth`）、`captured_at_s`（Unix 秒，与 VOP 同一时钟域）、`data_base64`（RGB JPEG 或 A3 640×480 uint16 小端 zlib 深度）。
`provenance` 提供 `clock_domain: unix`、`rectified: true`、`vop_camera_id`、`depth_registered_to` 和 `calibration_id`，与实际对应的配准标定一致。调用方承担这些声明的真实性，缓存匹配不能证明几何配准。
`profile` 沿用 preview 的几何配置。VOP `timestamp` 和 `latency_ms` 不用于帧匹配。

RGB 必须匹配相同源时间戳，深度选取时间最接近的帧，最大时间差 30 ms。等距深度候选拒绝。
默认最大观测年龄 1.5 秒，每路最多 64 帧和 16 MiB 压缩数据；旧帧淘汰，重复或倒序检测拒绝。
匹配失败清除最近有效反馈，延迟结果可在对应帧到齐后重试。`target_id` 仅限当前检测结果。

反馈为 `a3.visual_feedback/1`，提供 `image_stamp`、`depth_stamp`、`rgb_depth_skew_ms`、`observation_age_ms`、目标检测结果及基座坐标预览。
后续视觉伺服可消费该记录，并补充同一采集时刻的关节姿态、末端位姿、误差和控制器。当前反馈没有控制权，`motion_ready=false`，`hardware_commands_sent=0`。

离线测试使用虚拟 Unix 时钟，覆盖迟到 VOP 结果、无配对帧、目标丢失、缓存容量、过期、停止及大数值 Unix 时间戳。真机下一步需在卡片内部或外部适配器接入带 header 的图像消息和 VOP 输出，确认相机时钟、实际 RGB-D 配准和可持续处理频率。500 ms 是待测试的刷新周期。
