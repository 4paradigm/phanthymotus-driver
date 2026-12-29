TRON2 真机腕尺与视觉闭环 v1.3.0

只在现场负责人已授权、急停可达、人员离开双臂运动范围、环境与手眼标定已复核时操作。先用 `eef__info()` 核对构型、就绪、双臂实测姿态、开口和净空。**未明确安全观察姿态、桌面下限或台檐边界时，只观察，不动臂。** 不沿用仿真姿态、物体坐标或历史距离。

## 看全图，随后只量目标表面

1. 先确认所选腕 RGB 卡（`camera_left` 或 `camera_right`）正在使用只读桥的同步流。静止后 `vision_capture__capture_photo(cameras=["head","left_wrist"])`，右臂则换 `right_wrist`。一次仅选一腕；`all`、HTTP 降级图、无标定、运动或沉降中、时差超过 50 ms、帧龄超过 0.5 s 时不提供腕尺。照片成功不代表量测成功。
2. 无 `bbox` 时，把 `wrist_ruler.patches` 的 `uv_px` 与**原图**可见区域逐一匹配，不按顺序猜物体。最多十个无标签面片；`span_mm` 是 TCP 局部可见范围，中心不一定是抓点或按键。`world_z_aligned=true` 表示用实测姿态把分层和高度噪声对齐到基座 +Z；否则只沿 TCP +Z，倾斜时可能漏面或误判。
3. 单腕 `vision_capture__capture_photo(camera="left_wrist", bbox=[l,t,r,b])`：从原图取左、上、右、下，分别除以原图宽、高、宽、高，范围 0–1，宽高至少各 0.02。仅框同一表面，避开边缘、遮挡、反光；裁图原点见 `images[0].crop_pixels`。每拍都是新帧，移动后重选框。
4. 仅在 `wrist_ruler.roi.reliable=true` 且画面匹配时参考中值。至少 15 点、相对预计深度采样数的 `valid_ratio` 至少 0.30、高度 `std_mm` 至多 3。遇 `insufficient_depth`、`high_depth_noise`、缺尺或前后读数矛盾，保持静止重拍或重选框；无法确认就停，不能把空洞、背景或旧值当间隙。可靠性不验证语义、遮挡、时钟或标定精度。

## 每次运动都核对回执

- `xy_m` 和 `gap_m` 是**局部 TCP 米制**，毫米字段只供核对。`gap_m = -local_z_m - tip_offset_mm/1000`，已扣指尖长度；正值在指尖前方，不是垂直净空、更不是可下压行程。`move_by` 使用 `base_Link`（前 +X、左 +Y、上 +Z）；用实测 `axes_in_reference` 变换局部向量。倾斜时局部横移也可能改变基座高度，不能直接把局部读数填入基座增量。
- 串行小步，先检查整个路径及另一臂，再在安全高度对准。`accepted` 只是受理；等 ACP 终态并停稳后复拍。核对 `eef_feedback.action_id` 与本次一致，再看 `status`、`target_reached`、`clipped`、`diagnostic` 和 `actual.eef`、`actual.gripper`。这是最近完成动作的快照，不是这一帧的同步状态。缺失、ID 不符或实测不明则补查 `eef__info()`，不得自动重发。
- 裁剪、拒绝、偏差增大、受阻、反馈不明立即停，保留夹持并请现场人员判断。临近表面禁止横扫或以接触试探，不能以到位回执代替任务结果的视觉确认。末段最多两次精调，偏置每轴最多 8 mm、合计最多 10 mm；下降超过 2 mm 不加负 Z 偏置。这不是力控或碰撞检测。

## 现场配置与悬空定标（维护人员）

- 只读配置目录 `/config/tron2`。`TRON2_WRIST_RULER_CONFIG` 默认指向其中的 `wrist_ruler.json`；缺失禁用，非法记录日志并禁用。`wrist_ruler.example.json` 只示范格式，**数值为合成数据，禁止直接部署**。按 `left_wrist`、`right_wrist` 独立填入实测参数，不镜像。`T_tcp_from_color`、`depth_to_color.translation` 用米，RGB 为五项 `plumb_bob`，深度为已校正 640×480 毫米图；有原始内参时填完整 `native_K` 和原始尺寸，否则用缩放后的 `K`。
- 先在无障碍的静止悬空工位核实手眼外参、夹具和 TCP 定义。让局部 −Z 垂直指向水平基准面，夹爪开度固定，指尖留足安全距离；**不触桌、不试压**。用独立量具在无运动风险时测最下指尖到基准面的垂直净距 `g_mm`。在同一基准面远离指爪处复测可靠 ROI，候选指长 `新 tip_offset_mm = 旧 tip_offset_mm + gap_mm − g_mm`。仅适用于垂直姿态；65 mm 只是未校准默认值。
- 在不同安全悬空高度重复，用独立留出高度复核间隙，分臂记录。读数漂移、与实物尺寸不符或超出 0–120 mm 时停用并复查，不截断凑值。维护窗口更新只读挂载源并重启驱动后只读复核；夹具、开度或安装变化后重新确认。
- `TRON2_WORKSPACE_GUARD_CONFIG` 默认指向 `workspace_guard.json`，按 `left`、`right` 分臂。每臂可配置 `table_z_min_m`（含现场安全余量）与 `tip_offset_m`（保守覆盖实测指长，**米**）这一对，和/或 `overhang_boxes` 数组。每个盒为 `x_min,x_max,y_min,y_max,z_min,z_max` 六个基座米制边界，须按腕壳尺寸和误差向外扩张。沿完整 TCP 线段检查禁区和 `TCP z ≥ table_z_min_m + tip_offset_m`。文件不存在或该臂未配置时无额外保护，非法文件阻止 MoveP。该护栏不覆盖 MoveJ、伺服、整臂连杆或动态障碍，不可据此推断路径安全。
