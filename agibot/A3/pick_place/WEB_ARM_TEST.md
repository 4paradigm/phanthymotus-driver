# 网页空手测试与官方控制权交接

## 已核对的官方要求

A3-Ultra v3.2 运动控制文档明确，关节指令前需关闭 motion_player。官方管理器操作为 POST /json/stop_app 或 /json/start_app，body 为 {"app_name":"motion_player"}，地址写作管理器所在主机的 127.0.0.1:50080。此操作是控制权交接，不是在 MDU 部署二开代码。MDU 登录权限、实际管理器所在主机由现场 master 确认，不得按默认 IP 假设即可访问。

https://open.agibot.com/docs/aimdk/a3-ultra/v3_2/dev_guide/07-01-motion_control

该文档要求手臂 JointState 的 position 包含双臂14关节，推荐100Hz且间隔不超过30ms；v3.2基本约束建议持续状态类RPC轮询在0.2Hz及以下。模式MOTION不等于播放器已停止，话题有发布者也不等于正在发帧。

https://open.agibot.com/docs/aimdk/a3-ultra/v3_2/dev_guide/04-second_develop_constraints_overview

## 本轮实现及边界

LiveArmServo 删除外层每step的mc_mode.get_state；底层arm_control.send自带模式RPC检查，因此实际send的尝试间隔使用单调时钟限制到至少5s，失败请求也限频。离线视觉算法仍可5Hz运行。真实5Hz连续控制需要订阅可靠模式状态并配合连续输出接口，当前实现不声称满足。软件停止通过原arm_control.stop完成，失败保留所有权并报告未确认。公共cancel及画布生命周期stop会取消本卡的测试，取消标志在等待本卡锁之前设置，避免在途RPC返回后继续运动。

新增 arm_test_hold/move/status/stop/reset，位于同一 vision_pick_and_drop。它们复用现有arm_control；不创建底层publisher。测试始终发送14关节，左臂保持反馈值，move仅改变一个右臂关节。没有场景避碰或速度闭环，现场空载空间和允许方向由master确认。接收回执不表示实际到位。所有动作默认关闭；当前8c7a7bb不包含本轮修复，需要本人分支新镜像。

## 现场准备

1. 新镜像部署后先保持硬件开关false，检查tools/list包含arm_test_*。
2. master到场、空手、臂展区清空、实体急停可用，明确停发后可能进入阻尼，准备支撑与恢复流程。
3. master按官方应用管理器接口停止motion_player，确认HTTP200且status=success。用已核对的管理器信息恢复start_app。禁止杀死未知的整身策略节点。
4. 检查播放器实际已停止并排除其他写入者，MOTION模式、原始急停消息data存在且无急停报警，最新14关节数据年龄小于200ms。
5. 通过测试部署配置显式设置hardware_execution_enabled=true、arm_test_enabled=true、arm_test_handover_confirmed=true，visual_servo_execution_enabled保持false。最后一个开关是现场人员的确认记录，不是程序自动证明交接。重载后才能开始动作。自动手部或运动卡片不得同时运行。测试期间不要反复手动查询mc_mode，以免增加RPC负载。

## 网页操作（仅供现场监护下执行）

使用独立测试画布，仅保留状态/相机和一张vision_pick_and_drop，熟悉卡片后手动加入。此前的cup场景不参与本轮测试。

1. ACTION=arm_test_status，执行。记录回显，初始应idle。
2. ACTION=arm_test_hold；CONFIRM=SOFT_OBJECT_SUPERVISED；TEST_DURATION_MS=200。执行一次，目标自动取当前关节位置，无需复制历史数值。收到bounded_command_accepted仅表示arm_control接收；观察是否出现跳动，以及窗口结束后的手臂行为。
3. ACTION=arm_test_stop，执行。必须software_stop_confirmed=true才能将软件停止记为通过；physical_stop_confirmed仍为空，由现场观察记录。停止的是本卡已调用的arm_control流，不是物理急停，也不停止厂商播放器。
4. 若需测试窗口内停止，master确认首次行为受控后，arm_test_reset，等待至少5s；arm_test_hold的TEST_DURATION_MS=1000，执行后立即使用arm_test_stop或停止本画布。网页若未能在窗口内送达，只算窗口后stop测试，不算活动流中断测试。观察真实指令话题和手臂，记录时序。
5. 确认保持及停止通过后，arm_test_reset，等待至少5s。ACTION=arm_test_move，TEST_JOINT由master选择允许的右臂关节和方向；DELTA_RAD首次0.005或-0.005；TEST_DURATION_MS=200；CONFIRM相同。无通用安全方向，禁止直接照搬某一关节的正负号。
6. 执行一次并观察，arm_test_status记录target_rad和命令数；独立joint_state核对实际位置与目标，之后arm_test_stop。出现异常直接按实体急停。不要连续点击，RPC_RATE_LIMIT说明请求未发送。
7. reset不能掩盖stop失败，owned未释放时返回STOP_REQUIRED。任务结束关闭硬件开关，由master恢复motion_player并确认控制权交还。

## 离线验证

测试使用fake arm_control，验证14通道、最新反馈、时长和增量范围、至少5s发送间隔、停止失败回执、在途调用取消、默认关闭、真实视觉适配不重复查询mode。离线结果不能确认真实100Hz发送间隔、阻尼表现、软件锁竞争、HTTP管理器部署位置或物理停止。
