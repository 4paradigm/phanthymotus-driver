# M20 Pro 双雷达运动去畸变

仅 Pro 可选。直接订阅机器人域 /LIDAR/POINTS、/LIDAR/POINTS2、/IMU、/ODOM，
可由 topics.lidar、lidar_rear、imu、odometry 改名。没有运动指令，无需其他卡输出。
镜像通过 apt 安装 NumPy 和 SciPy。默认未启用，不加入 Standard 卡片清单。

## 启用前

1. 确认雷达 send_separately 已开启，前后消息为独立的原始扫描，固件未做运动补偿。
   记录两路 PointCloud2.fields、时间单位、时间原点、frame_id 和传感器到车体的外参。
2. 确认所有时间戳同钟。IMU 必须提供有效的车体姿态四元数，世界坐标轴与 ODOM 一致，
   安装旋转已处理。只有角速度或世界系未对齐时保持关闭。卡片无法自行验证物理标定。
3. 设置 model_variant 为 pro，补齐 config.yaml 的 scan_deskew 块。以下占位符必须替换。
   两路分别标定。xyz 为米，xyzw 为单位四元数，方向均为雷达系到车体系。

~~~yaml
scan_deskew:
  enabled: true
  raw_confirmed: false  # 上述条件全部核实后才改为 true
  world_frame: <ODOM.header.frame_id>
  body_frame: <ODOM.child_frame_id>
  imu_frame: <IMU.header.frame_id>
  front:
    frame: <front.header.frame_id>
    field: <time_field>
    unit: <s|ms|us|ns>
    mode: <absolute|relative>
    xyz: [tx, ty, tz]
    xyzw: [qx, qy, qz, qw]
  rear:
    frame: <rear.header.frame_id>
    field: <time_field>
    unit: <s|ms|us|ns>
    mode: <absolute|relative>
    xyz: [tx, ty, tz]
    xyzw: [qx, qy, qz, qw]
~~~

时间字段支持 INT32、UINT32、FLOAT32、FLOAT64。relative 为相对本帧 header.stamp
的有符号或无符号偏移，absolute 为 ROS 同钟绝对时间，需有足够精度。
单帧最多 50 万点，跨度不超过 150 ms，逐点时间距帧头不超过 200 ms，
回跳超过 25 ms 拒收。双帧结束时差不超过 50 ms。位姿序列需覆盖完整扫描，
相邻样本间隔不超过 100 ms。以上初始阈值待实测，禁止以帧时间替代逐点时间。

## 调用及输出

tools/call 的 name 为 scan_deskew，arguments.action 依次使用 info、start、status、stop。
scan_deskew.status 对应 action=status。单独启用卡片后仍需 start。
缺少较晚位姿时等待，旧帧可被同路新帧替换。无有效配对或不能插值时不发送校正数据。
status 返回 state、coverage、published，成功时附带 reference_s、points、age_s，
拒发时查看 reason。coverage 为参与补偿的有限非零 XYZ 点数除以双帧原始点数。
超过 0.5 s 未更新的成功结果标为 stale。published 表示提交给 Core 桥的次数，
不能证明下游已收到。

取最后一个有效点的时间为参考。平移线性插值，姿态 SLERP，逐点应用
T_world_body(end)^-1 T_world_body(t) T_body_lidar。Core 话题为
/<namespace>/lynx_m20/scan_deskew/cloud，沿用 sensor/pointcloud 的
UInt8MultiArray 格式，小端 uint32(12)、uint32(点数) 后接 float32 XYZ。
参考时刻和车体系名称通过状态查询，二进制包本身不含时间或坐标系。

## 验证

仓库根目录运行 python -X utf8 -m pytest tests/test_lynx_m20_scan_deskew.py -q。
合成转弯墙面比较水平截面正交拟合 RMS，并检查已知平面位置。静止测试核对外参后无漂移。
实机待录制四路 rosbag，检查静止及转弯时相同墙面区域的残差、覆盖率、端到端延迟与丢帧。
另需断开单路及移除时间字段验证拒发。未做真机验证或性能承诺。
