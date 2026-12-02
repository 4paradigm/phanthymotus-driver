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

## A3 Ultra 桌面视觉抓取 `tabletop_grasp`

给卡片指定 VOP 类别名，例如 `bottle`。每次请求从当前画面选择目标。看到多个同类别目标时，返回 `target_ambiguous`，由使用者进一步确定物体。第一版面向机器人站稳后的单右手演示，目标物体需配置经实机验证的 O10Hand 手势和抓取偏移。

```text
camera_chest_rgb ──┬──→ vop ───────────→ tabletop_grasp 的 VOP 输入
                   └───────────────────→ tabletop_grasp 的 RGB 输入
camera_chest_depth ────────────────────→ tabletop_grasp 的深度输入
```

- `preview(target)` 返回匹配到的检测和 `localization`。装入标定并收到有效深度后，`localization` 会给出 RGB 光学系和 `torso_Link` 坐标系中的三维点，单位为米。
- `grasp(target, confirm_motion=true)` 从当前观察重新计算目标，通过预检后开始执行并返回 `action_id`。通过 ACP 或 `info.last_result` 读取终态。`motion_completed` 表示右臂到达抬升位并短暂停留，`grasp_verified: null` 表示物体是否被持住需现场确认。
- `cancel` 请求结束本卡片的动作。控制流结束后，由 A3 固件接管手臂状态。用轻、软且跌落风险低的物体做首次动作验证，实际停止和持物表现需要上机确认。

### 部署配置

默认配置会显示卡片和二维预览。将 016 的实测值填入完整的驱动配置 `plugins.tabletop_grasp`，也可以通过 `CONFIG_PATH` 指向挂载到容器里的完整 YAML。相机标定与动作配置以独立的 `calibration`、`motion` 两段提供。

| `calibration` 字段 | 数据要求 |
| --- | --- |
| `rgb.size`、`depth.size` | 校正后图像的 `[宽, 高]`。RGB 使用和内参对应的未裁切参考尺寸，等比例缩小后的预览仍使用相同的归一化位置。深度使用实际深度图尺寸。 |
| `rgb.intrinsics`、`depth.intrinsics` | 校正后图像的 `[fx, fy, cx, cy]`，单位为像素。 |
| `depth.scale_m` | 深度编码每计数对应的米数。 |
| `depth_to_rgb`、`rgb_to_torso` | 行优先 3×4 刚体变换 `[R | t]`。分别将深度光学系变到 RGB 光学系、将 RGB 光学系变到 URDF 的 `torso_Link`，平移单位为米。 |

| `motion` 字段 | 数据要求 |
| --- | --- |
| `enabled`、`direct_control_verified` | 实机完成直接控制验收后都设为 `true`，包括确认 MDU 的 `motion_player` 已停止、运控已处于 `MOTION`、通道由本卡片独占，以及急停状态通道每两秒内能收到真实的状态更新。 |
| `allowed_objects` | VOP 类别名到 `[dx, dy, dz]` 的映射，表示从物体可见表面到手掌参考点的 `torso_Link` 系偏移，单位为米。首轮选用已确认深度可靠的不透明物体。 |
| `workspace_torso_min_m`、`workspace_torso_max_m` | 已验收的手掌所能经过的 `[x, y, z]` 边界，单位为米，含起始位置、接近、合拢和抬升。 |
| `table_surface_torso_z_m`、`clearance_torso_z_m` | 当次站立姿势下的桌面 `z`，以及给手掌、手腕和肘部留出实测几何裕量后的最低 `z`，单位为米。 |
| `right_arm_min_rad`、`right_arm_max_rad` | 经过现场验证的右臂 7 轴运行范围，顺序与 `arm_control` 相同，单位为弧度。 |
| `left_arm_rest_rad`、`waist_rest_rad` | 现场验证的左臂 7 轴静止姿势，以及腰部 `[yaw, roll, pitch]` 姿势，单位为弧度。 |
| `palm_orientation_torso_xyzw` | 标定的抓取手掌朝向，单位四元数 `[x, y, z, w]`。 |
| `approach_m`、`lift_m` | 相对抓取位置的垂直接近、抬升距离，范围 `0.02–0.15` 米。 |
| `open_hand`、`close_hand` | 右手 10 个实际通道名到 AimDK 命令值的映射，命令范围 `0–2000`。 |
| `hand_feedback_to_command_scale` | 将本机 O10Hand 位置反馈换算为命令值的实测比例，范围 `(0, 1]`。 |

VOP 的时间信息对应推理时段。卡片用同一相机的深度时间和 RGB 静止窗口做近似配对，适用于机器人、目标和桌面都静止的场景。首次上机先在多个位置移动测试物体，核对 `preview` 的坐标方向和量级，再根据实际手、前臂和周边障碍验收整条运动路径。程序按关节范围、手掌工作范围和手掌/手腕/肘部选定点的离桌高度做检查，实际几何裕量由现场验证。

固件若只在急停状态变化时上报，先用现场支持的实时安全状态通道完成接入，期间使用预览。A3 现有急停卡每秒对缓存的重发属于画布显示更新，抓取只读取实际状态回调的时间。
