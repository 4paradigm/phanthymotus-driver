# 3D Pose

`pose_3d` 接收相机的 ROS `CompressedImage`（JPEG）。它向原生 `sensor/pose2d` 预览发送带编号、关键点及骨段连接的骨架，并向 `/<G1命名空间>/vision2pose/observation` 发布选中示教者的三维人体和手掌观测。画面中的人最多三名。

将相机输出接到输入端口并启动。单人时自动选中；多人时在骨架预览读取候选编号，在卡片上用 `select_person(track_id)` 选择。`info` 提供当前编号、候选编号、有效性和原因。重启识别后编号从 1 开始。

G1 ARM64 镜像随包安装 MediaPipe 的 Pose Landmarker Lite 与 Hand Landmarker 模型。采集时间沿用图像头时间戳，支持 ROS 深度为一的实时订阅。开启测试配置的 `plugins.pose_3d.enabled` 后，从 G1 工具组添加 3D Pose。G1 机载示教参见[部署说明](../deploy/vision2pose/README.md)。
