# TRON2 左腕视觉抓放

`vision_pick_and_drop` 仅用于 DACH 上肢构型、已标定的左腕相机和静止桌面。它根据一次观察中的指定点抓放，不会自己选择物体、判断夹稳或绕过障碍。**观察也是运动**：双臂会移到观察姿态，左爪会打开。对 `observe` 的运动确认也代表操作者已确认双爪空载、周边与路径安全且有现场停止手段。

## 先接通同一左腕的三路数据

把左腕 RGB 同时连到抓放卡和 VOP，再把 VOP 输出和左腕深度连到抓放卡。框架在 `start` 时传入 `input_topics`，按话题而非连线顺序识别：

| 来源 | 话题 | 格式 |
| --- | --- | --- |
| `camera_left_depth` | `/limx_tron2/camera_left_depth` | `image/depth-zlib`，640×480，解压后为小端无符号 16 位毫米值 |
| `camera_left` | `/limx_tron2/camera_left` | `image/jpeg` |
| 左腕 RGB 的 VOP | `/limx_tron2/camera_left/objects` | `data/json` |

右腕深度可以独立查看，不能替代左腕输入。深度卡仅在显式启动时向外部 RUA1 桥发起连接，启动前必须设置 `TRON2_BRIDGE_HOST`，`TRON2_BRIDGE_PORT` 默认 19400。用 `info` 核对 `topic_in`、`inputs.fresh` 和 `inputs.errors`。

每路只能有一个发布端，VOP 必须专用于该左腕视频，不可同时向同一实例发送单图识别请求。VOP 没有源帧编号，时间近邻配对不证明三路硬件同步；场景变化后不要沿用旧坐标。停稳后最多等待 5 秒，跳过首个 VOP 结果。三路数据须小于 1 秒，深度时间和 VOP 估计处理起点各自与 RGB 时间相差不超过 150 毫秒。

## 设备配置

驱动读取 `TRON2_VISION_PICK_AND_DROP_CONFIG` 指向的 JSON 文件，默认 `/config/tron2/vision_pick_and_drop.json`。随附服务将宿主 `/opt/phanthy-motus/data/tron2` 只读挂载到 `/config/tron2`。配置不超过 32 KiB，以下字段全部必填，不能添加其他字段、重复键或照搬别机数值。

| 字段 | 含义 |
| --- | --- |
| `arm`、`accid`、`firmware`、`camera_serial` | 固定为 `left`；另三项分别是 DACH 设备标识、实机固件版本和左腕相机序列号 |
| `accepted_for_robot_motion` | 只有实测确认当前设备的 MoveP 工具中心点（TCP）与标定参考一致、运动范围安全后才可设为布尔值 true |
| `rgb_intrinsics`、`depth_intrinsics` | 各含像素尺寸 `width`、`height`，行主序扁平 9 项 `K`，`distortion_model` 为 `plumb_bob`，`D` 为 5 个零。仅支持符合这些条件的校正图像；不能把未知或非零畸变改写成零 |
| `depth_to_color` | 深度到彩色的变换：`rotation` 为按行嵌套的 3×3 旋转矩阵，`translation` 为 3 项平移（m） |
| `T_tcp_from_color` | 彩色相机到左臂 TCP 的 4×4 齐次矩阵，平移单位 m，方向不可取反 |
| `depth_scale_m` | 每个深度计数对应 0.001 m，深度尺寸固定 640×480；RGB 按实际标定尺寸对齐 |
| `observation_q` | 左臂 7 轴再右臂 7 轴，共 14 个关节角（rad），相机朝下 |
| `table_z_m`、`table_z_min_m` | 桌面与 TCP 安全下限的基座 Z 坐标（m），后者至少比前者高 0.005 m |
| `grasp_offset_m`、`approach_m`、`lift_m` | 从物体顶面到抓取 TCP 的有符号 Z 偏移（−0.08 至 0.20 m），预抓和抬升高度各 0.03 至 0.30 m，叠加偏移后均须高于物顶至少 0.01 m |
| `open_mm`、`close_mm`、`speed`、`force` | 左爪名义开口均为 0–85 mm，张开比闭合多出超过 3 mm；速度、力度各 1–100，不代表实测间距或夹持力 |

`info.configured` 只表示配置校验结果，不保证可以运动。运动还需要新鲜的左腕桥元数据与图像。桥声明的序列号不能替代人工核对实物；桥的两组内参与深度到彩色外参全部为 null 时才使用本机完整标定，部分缺失或有冲突均拒绝。

## 一次观察对应一次搬运

1. `start` 只建立输入订阅。运动前还需配置可信的 HTTPS 完成回调，并释放其他运动卡片的控制权。单独请求 `observe`，等待 ACP 成功，再从本次观察结果选择抓取点。`observe`、`grab_to` 和 `grab_by` 每次都要求布尔值 `confirm_motion: true`；返回 `state=running` 和 `action_id` 只表示受理。
2. 观察从停稳后开始采集时起有效 30 秒，受理搬运即消耗，建议传入返回的 `observation_id`，不匹配即拒绝；省略时使用当前唯一有效观察，不自动重拍。
3. 使用同一张左腕照片的 `start_point_x`、`start_point_y`，中心为 (0, 0)，向右、向下为正，范围均为 [-1, 1]。`grab_to` 用同一坐标系的 `target_point_x`、`target_point_y` 指定落点；`grab_by` 用 `delta_x`、`delta_y` 指定沿图像右、下方向投影到水平桌面的位移（mm），不是像素或基座轴增量。`rotation_deg` 默认 0°，范围 ±180°，俯视顺时针为正。
4. 抓取点表面须高出桌面 1–20 cm。`grab_by` 每轴允许 ±1500 mm，位移和旋转不能全为零。两种动作的异地落点都需可见、深度有效且与桌面高度相差不超过 1 cm；这不保证落点无障碍。
5. 等待搬运 ACP 终态；核实物体已释放、双臂回到观察位后，下一次搬运先重新观察。输入重绑、断流或手臂偏移后不复用旧照片。

离线参数示意（故意缺少运动确认，不能执行，也不是标定值）：

~~~json
{"action":"grab_by","start_point_x":0,"start_point_y":0,"delta_x":20,"delta_y":0,"rotation_deg":0}
~~~

含义是从画面中心沿图像右方向平移 20 mm，不旋转。示例不保证现场该点可抓或目标可达。

## 取消和现场验收

用 `info.last_result` 对照 `action_id`、`status` 和 `callback_delivered`。`motion_blocked` 或 `recovery_required` 为真时须人工处置。

`cancel` 请求取消当前任务，`stop` 停止订阅。两者都不能撤回已经发出的指令，不能当作硬件急停。若超时、回执丢失、未证实停稳或可能持物，先隔离工作区并由现场人员核对实物和控制器状态；疑似持物或故障锁定时不得通过 `observe` 开爪；不要直接重试、开爪、复位或重启清锁。

低位侧抬和 TCP 路径预检不是完整碰撞规划，不能保证厂商控制器的实际轨迹。离线测试不能证明标定正确、全臂避碰或物体抓放成功。真机验收需另行授权，分别核实左右臂与桌面的净空、深度对齐和手眼误差、实物夹持与落点、回位及异常停止。夹爪到位和 ACP 成功都不能代替实物证据。
