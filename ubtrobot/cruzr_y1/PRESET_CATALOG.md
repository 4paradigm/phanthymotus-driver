# Y1 原厂预设动作目录（155项）

2026-12-05 只读检查运控板已安装 avatar/*.xml。目录项不等于通用手势，也未逐项执行；其中153项收录arm_gesture分类下拉（avatar_up/down两个升降预设不提供菜单入口），42项按具体原因标注并拒绝执行，其余111项映射原厂流程但未逐项实机验收。界面不恢复list接口。

- 当前arm_gesture：greetings、avatar_downward、clamp_avatar_ready、avatar_home、clamp_avatar_ready_for_nav、clamp_avatar_ready_short_side、clamp_avatar_ready_long_side。
- avatar_home：XML明确为左右各7关节全零目标、10秒，按用户要求显示“双臂平举”，不是归零标定。
- 长边与短边准备都先双臂关节运动，再调用不同MetaClamp预设；左臂第1关节目标分别-0.3778/-0.6458 rad，第4关节-1.572/-1.853 rad，目标并不相同。
- clamp_avatar_put_ready_long_side/short_side是另两项放箱准备，只有双臂MetaMove固定关节角；ready_carton和ready_for_carton_3rd_level也是明确固定姿态，可优先考虑。
- avatar_up/down实际是升降目标0.8/0.05，不能按文件名当作抬臂/放臂；不要绕过现有lifting的模型限位。
- 仅给出名称推断用途和XML调用类型；MetaClamp/MetaMove具名实现可能带隐藏参数或环境前提，需读底层实现并现场验收后再开放。

每项的原厂动作ID为 `avatar/<文件名>`；下表只列文件名（去.xml），节点列按XML直接读取。

## 升降与组合规划（4项）

| 文件名 | XML节点/直接目标 |
|---|---|
| `avatar_down` | MetaMove:lifter/single=0.05 |
| `avatar_package_planning` | MetaMove, MetaMove:arm/left, MetaMove:arm/right |
| `avatar_up` | MetaMove:lifter/single=0.8 |
| `plan_depalletizing_example` | MetaPlanDepalletizing |

## 双臂姿态与准备动作（16项）

| 文件名 | XML节点/直接目标 |
|---|---|
| `avatar_downward` | MetaMove |
| `avatar_home` | MetaMove:arm/left, MetaMove:arm/right |
| `clamp_avatar_back_to_ready` | MetaClamp, MetaMove:arm/left, MetaMove:arm/right |
| `clamp_avatar_put_ready_long_side` | MetaMove:arm/left, MetaMove:arm/right |
| `clamp_avatar_put_ready_short_side` | MetaMove:arm/left, MetaMove:arm/right |
| `clamp_avatar_ready` | MetaMove:arm/left, MetaMove:arm/right |
| `clamp_avatar_ready_carton` | MetaMove:arm/left, MetaMove:arm/right |
| `clamp_avatar_ready_for_carton_3rd_level` | MetaMove:arm/left, MetaMove:arm/right |
| `clamp_avatar_ready_for_flipped_clamp` | MetaClamp |
| `clamp_avatar_ready_for_nav` | MetaMove |
| `clamp_avatar_ready_for_nav_from_downward` | MetaMove |
| `clamp_avatar_ready_long_side` | MetaMove:arm/left, MetaMove:arm/right, MetaClamp |
| `clamp_avatar_ready_nav_narrow` | MetaMove |
| `clamp_avatar_ready_short_side` | MetaMove:arm/left, MetaMove:arm/right, MetaClamp |
| `greetings` | MetaMove |
| `push_case_forward_ready` | MetaClamp |

## 调试、标定与控制器管理（14项）

| 文件名 | XML节点/直接目标 |
|---|---|
| `avatar_downward_for_torque_sensor_calibration` | MetaMove, MetaMove:arm/left, MetaMove:arm/right |
| `calibration_validation_hqp` | MetaMove:arm/left, MetaMove:arm/right, MetaClamp |
| `calibration_validation_ik` | MetaMove:arm/left, MetaMove:arm/right |
| `clamp_avatar_depalletize_left_wrist_threshold_calibration` | MetaLook, MetaClamp, MetaCommon |
| `clamp_avatar_depalletize_right_wrist_threshold_calibration` | MetaLook, MetaClamp, MetaCommon |
| `grip_left_down_for_shelf_tunning` | MetaLook, MetaCommon, MetaClamp |
| `grip_left_down_for_tunning` | MetaLook, MetaClamp, MetaCommon, MetaMove:dh_gripper/left |
| `grip_right_down_for_shelf_tunning` | MetaLook, MetaCommon, MetaClamp |
| `grip_right_down_for_tunning` | MetaLook, MetaClamp, MetaCommon, MetaMove:dh_gripper/right |
| `move_avatar_joint_limits` | MetaMove:arm/left, MetaMove:arm/right |
| `servo_disable` | MetaCommon |
| `servo_enable` | MetaCommon |
| `start_manipulation_controller` | MetaCommon |
| `stop_manipulation_controller` | MetaCommon |

## 夹箱、搬箱与放箱流程（39项）

| 文件名 | XML节点/直接目标 |
|---|---|
| `clamp_avatar_align_with_carton_downward_left` | MetaLook, MetaClamp |
| `clamp_avatar_align_with_carton_downward_right` | MetaClamp |
| `clamp_avatar_carton_up` | MetaLook, MetaClamp |
| `clamp_avatar_dual_lift_carton` | MetaClamp |
| `clamp_avatar_insert_downward_left` | MetaClamp |
| `clamp_avatar_insert_downward_right` | MetaClamp |
| `clamp_avatar_insert_forward_right` | MetaClamp |
| `clamp_avatar_pitch_carton_clamp` | MetaClamp |
| `clamp_avatar_push_carton_left` | MetaClamp |
| `clamp_avatar_push_carton_right` | MetaClamp |
| `clamp_avatar_retract_left_down_roll` | MetaClamp |
| `clamp_avatar_retract_right_down_roll` | MetaClamp |
| `clamp_avatar_sim` | MetaClamp |
| `clamp_avatar_to_platform` | MetaClamp |
| `clamp_avatar_to_platform_down` | MetaClamp |
| `clamp_avatar_to_platform_forward` | MetaClamp |
| `clamp_avatar_to_shelf` | MetaClamp |
| `clamp_avatar_to_shelf_down` | MetaClamp |
| `clamp_avatar_to_shelf_forward` | MetaClamp |
| `clamp_long_side` | MetaLook, MetaClamp |
| `clamp_short_side` | MetaLook, MetaClamp |
| `lift_case_back` | MetaClamp |
| `lift_case_back_high` | MetaClamp |
| `lift_case_back_low` | MetaClamp |
| `lift_case_back_powerless` | MetaClamp |
| `lift_case_bilateral_long_side_up` | MetaLook, MetaClamp |
| `lift_case_bilateral_short_side_up` | MetaLook, MetaClamp |
| `lift_case_left_long_side_up` | MetaLook, MetaClamp |
| `lift_case_left_short_side_up` | MetaLook, MetaClamp |
| `lift_case_right_long_side_up` | MetaLook, MetaClamp |
| `lift_case_right_short_side_up` | MetaLook, MetaClamp |
| `place_case_on_shelf_by_image` | MetaLook, MetaClamp |
| `push_case_forward` | MetaClamp |
| `put_avatar_carton` | MetaClamp |
| `put_avatar_carton_with_flipped_clamp` | MetaClamp |
| `put_bin_down_with_contact_detection` | MetaClamp |
| `put_case_forward` | MetaClamp |
| `put_case_forward_high` | MetaClamp |
| `put_case_forward_low` | MetaClamp |

## 拆垛与插箱（22项）

| 文件名 | XML节点/直接目标 |
|---|---|
| `clamp_avatar_depalletize_carton1_left_insert_navigation` | MetaLook, MetaClamp, MetaCommon |
| `clamp_avatar_depalletize_carton1_left_insert_navigation_1layer` | MetaLook, MetaClamp, MetaCommon |
| `clamp_avatar_depalletize_carton1_left_insert_navigation_without_wrist_vision` | MetaLook, MetaClamp |
| `clamp_avatar_depalletize_carton1_left_insert_navigation_without_wrist_vision_1layer` | MetaLook, MetaClamp |
| `clamp_avatar_depalletize_carton1_left_press` | MetaLook, MetaClamp |
| `clamp_avatar_depalletize_carton1_right_insert_navigation` | MetaLook, MetaClamp, MetaCommon |
| `clamp_avatar_depalletize_carton1_right_insert_navigation_1layer` | MetaLook, MetaClamp, MetaCommon |
| `clamp_avatar_depalletize_carton1_right_insert_navigation_without_wrist_vision` | MetaLook, MetaClamp |
| `clamp_avatar_depalletize_carton1_right_insert_navigation_without_wrist_vision_1layer` | MetaLook, MetaClamp |
| `clamp_avatar_depalletize_carton1_right_press` | MetaLook, MetaClamp |
| `clamp_avatar_depalletize_carton234_left_insert_navigation` | MetaLook, MetaClamp |
| `clamp_avatar_depalletize_carton234_left_insert_navigation_1layer` | MetaLook, MetaClamp |
| `clamp_avatar_depalletize_carton234_left_press` | MetaLook, MetaClamp |
| `clamp_avatar_depalletize_carton234_right_insert_navigation` | MetaLook, MetaClamp |
| `clamp_avatar_depalletize_carton234_right_insert_navigation_1layer` | MetaLook, MetaClamp |
| `clamp_avatar_depalletize_carton234_right_press` | MetaLook, MetaClamp |
| `clamp_avatar_depalletize_carton_left_dual_lift_navigation` | MetaClamp |
| `clamp_avatar_depalletize_carton_right_dual_lift_navigation` | MetaClamp |
| `clamp_avatar_depalletize_carton_small_left` | MetaLook, MetaClamp |
| `clamp_avatar_depalletize_carton_small_left_flipped` | MetaLook, MetaClamp |
| `clamp_avatar_depalletize_carton_small_right` | MetaLook, MetaClamp |
| `clamp_avatar_depalletize_carton_small_right_flipped` | MetaLook, MetaClamp |

## 末端、视觉与CNC作业（15项）

| 文件名 | XML节点/直接目标 |
|---|---|
| `cnc_left_arm_attract` | MetaLook, MetaClamp, MetaMove:dh_gripper/left |
| `cnc_left_arm_drop` | MetaLook, MetaClamp, MetaMove:dh_gripper/left |
| `cnc_left_arm_drop_action` | MetaLook, MetaClamp, MetaMove:dh_gripper/left |
| `cnc_left_arm_point` | MetaLook, MetaClamp |
| `cnc_left_arm_ready` | MetaLook, MetaClamp |
| `dual_eef_aligned_input_pose` | MetaClamp |
| `dual_eef_aligned_visual_pose` | MetaClamp |
| `dual_eef_motion_collision_stop` | MetaClamp |
| `dual_grippers_control` | MetaMove:dh_gripper/dual |
| `gripper_left_attract` | MetaMove:dh_gripper/left |
| `gripper_left_open` | MetaMove:dh_gripper/left |
| `gripper_right_close` | MetaMove:dh_gripper/right |
| `gripper_right_open` | MetaMove:dh_gripper/right |
| `left_gripper_control` | MetaMove:dh_gripper/left |
| `right_gripper_control` | MetaMove:dh_gripper/right |

## 单臂抓取、释放与货架作业（45项）

| 文件名 | XML节点/直接目标 |
|---|---|
| `grip_left` | MetaLook, MetaClamp, MetaMove:dh_gripper/left |
| `grip_left_arm_ready` | MetaLook, MetaClamp |
| `grip_left_arm_ready_for_shelf` | MetaLook, MetaClamp |
| `grip_left_arm_up` | MetaClamp |
| `grip_left_arm_up_0.05` | MetaClamp |
| `grip_left_close` | MetaMove:dh_gripper/left |
| `grip_left_down` | MetaLook, MetaClamp, MetaCommon |
| `grip_left_down2` | MetaLook, MetaClamp |
| `grip_left_down2_for_shelf` | MetaLook, MetaClamp |
| `grip_left_down_0.01` | MetaClamp |
| `grip_left_down_for_shelf` | MetaLook, MetaCommon, MetaClamp |
| `grip_left_down_json` | MetaClamp |
| `grip_left_open` | MetaMove:dh_gripper/left |
| `grip_left_ready` | MetaLook, MetaClamp |
| `grip_left_ready_for_shelf` | MetaLook, MetaClamp |
| `grip_left_release` | MetaLook, MetaClamp, MetaCommon, MetaMove:dh_gripper/left |
| `grip_left_release_shelf` | MetaLook, MetaClamp, MetaCommon, MetaMove:dh_gripper/left |
| `grip_left_up` | MetaMove:dh_gripper/left, MetaClamp |
| `grip_left_up_0.01` | MetaClamp |
| `grip_left_up_0.05` | MetaClamp |
| `grip_ready` | MetaLook, MetaClamp |
| `grip_ready_for_shelf` | MetaLook, MetaClamp |
| `grip_res_clamp_ready` | MetaLook, MetaClamp, MetaMove:arm/left, MetaMove:arm/right |
| `grip_right` | MetaLook, MetaClamp, MetaMove:dh_gripper/right |
| `grip_right_all` | MetaLook, MetaClamp, MetaMove:dh_gripper/right |
| `grip_right_arm_ready` | MetaLook, MetaClamp |
| `grip_right_arm_ready_for_shelf` | MetaLook, MetaClamp |
| `grip_right_arm_up` | MetaClamp |
| `grip_right_arm_up_0.05` | MetaClamp |
| `grip_right_close` | MetaMove:dh_gripper/right |
| `grip_right_close_0.0072` | MetaMove:dh_gripper/right |
| `grip_right_down` | MetaLook, MetaClamp, MetaCommon |
| `grip_right_down2` | MetaLook, MetaClamp |
| `grip_right_down2_for_shelf` | MetaLook, MetaClamp |
| `grip_right_down_0.01` | MetaClamp |
| `grip_right_down_for_shelf` | MetaLook, MetaCommon, MetaClamp |
| `grip_right_down_json` | MetaClamp |
| `grip_right_open` | MetaMove:dh_gripper/right |
| `grip_right_ready` | MetaLook, MetaClamp |
| `grip_right_ready_for_shelf` | MetaLook, MetaClamp |
| `grip_right_release` | MetaLook, MetaClamp, MetaCommon, MetaMove:dh_gripper/right |
| `grip_right_release_shelf` | MetaLook, MetaClamp, MetaMove:dh_gripper/right |
| `grip_right_up` | MetaMove:dh_gripper/right, MetaClamp |
| `grip_right_up_0.01` | MetaClamp |
| `grip_right_up_0.05` | MetaClamp |
