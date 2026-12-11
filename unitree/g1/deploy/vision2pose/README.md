# G1 机载视觉示教

测试画布使用原版 Motus Core。测试 G1 Driver 启动自己的机载 RealSense 和 LowState 读取器。识别、人体到机器人的映射、关节执行都在 G1 上运行。电脑用浏览器访问画布。

| 卡片 | 输入 | 输出 |
| --- | --- | --- |
| 3D Pose（`pose_3d`） | `camera_rgb` 的 JPEG | 按人员编号显示的二维骨架，以及所选示教者的 `sensor/pose3d` |
| `vision2pose` | 三维姿态和 `joints` 实测位置、速度 | `sensor/skeleton` 目标预览和 `data/json` 具名关节目标 |
| `pose2control` | 具名关节目标 | `sensor/skeleton` 实测位置、速度，以及 `info` 中的目标和指令 |

**动作范围**包括腰偏航，以及左右肩的俯仰、侧摆、旋转，肘屈伸和腕滚转。映射从 G1 Driver 自带的 URDF 读取 11 轴的关节限位、连杆几何和旋转轴。

## 准备独立测试栈

三张示教卡与机载相机、关节状态共用一个 G1 Driver 镜像和 MCP 服务。3D Pose 在 G1 工具组中作为 processor 展示。在此目录指定本次构建的 G1 镜像和机载 DDS 网卡。使用 PR 构建结果里的实际镜像引用。Core 可以使用 Compose 中的正式镜像，或通过 `CORE_IMAGE` 指定相同接口的原版镜像。

```bash
export G1_IMAGE='<G1 Driver 镜像>'
export G1_INTERFACE='<已核对的机载 DDS 网卡>'
docker compose config --quiet
docker compose pull
```

进入已确认的独占测试窗口后，启动测试栈。Core 使用单独的数据目录，画布监听机载回环地址的 15689 端口。测试组件通过 ROS domain 42 的回环接口 交换图像、骨架和关节目标。

```bash
docker compose up -d
docker compose ps
```

从操作电脑转发画布端口，将 SSH 目标替换为现场已确认的主机，然后打开 `http://127.0.0.1:15689`。

```bash
ssh -N -L 15689:127.0.0.1:15689 <G1主机>
```

## 画布操作

1. 连接 `camera_rgb → 3D Pose → vision2pose → pose2control`。第一条线选 `image/jpeg`，第二条选 `sensor/pose3d`，第三条选 `/g1_teaching_test/vision2pose/joint_targets`。把同一 G1 的 `joints` 接到 `vision2pose` 的第二个输入。执行卡也可接入采用同一消息格式的其他目标源。
2. 开启智能控制。单人入镜时自动锁定；多人时在二维骨架预览查看编号，在 **3D Pose** 的 `select_person` 参数 `track_id` 填入编号并执行。`info` 返回可见编号、选中编号和采集时间。
3. 面向机载相机自然站立，两肩、两肘、腕和髋部入镜。确认 `vision2pose.info` 显示 11 组新鲜的关节反馈，执行 `calibrate`，再执行 `follow`。在映射卡查看目标模型；在 G1 的 `joints` 卡查看实测模型。双掌暂时不可见时可以先标定其余关节，暂停后用 `calibrate_wrists` 补标。
4. 正式接管前保持中立姿态。如果当前正在预览，可直接执行 `follow_targets` 发布目标；核对 `pose2control.info` 中的实测值 `q`、上游目标 `target_q` 和 `target_fresh`。由现场操作者执行 `engage`。执行器从实测位置开始，`commanded_q` 记录最近一次成功下发的指令。
5. `pause` 暂停执行，`engage` 续接；`stop` 渐出并交还控制权。结束测试按[运行边界与恢复](BOUNDARIES.md)收尾。

目标消息为 `std_msgs/String` 内的 JSON。`schema` 为 `motus.vision2pose.joint_targets/1`，`joint_names` 和 `position_rad` 顺序一一对应，角度单位为弧度。`timestamp_s` 使用 Unix 秒；视觉输入另带 `source_capture_time_s`，直接产生目标的发布方可省略。名称见 [joints.py](../../pose2control/joints.py)。
