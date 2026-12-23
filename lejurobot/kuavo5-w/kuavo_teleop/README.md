# 库瓦索 5-W PICO 遥操与示教

画布连接 `teleop_device → teleop_control`；`kuavo5w_teaching` 是同一驱动的独立卡，不需要接线。首次部署的镜像配置默认为 `mode: preview`，只接收输入和显示预览，不准备机器人控制或发布手臂指令。真机运行需显式设置 `plugins.teleop_control.enabled: true` 和 `mode: live`；旧持久配置不会因升级自动启用新运动卡。默认先松握、长按 X+A 一秒建立实测基准，松开按钮后再双握跟随；松开任一握把暂停下发。录制在遥操卡完成，示教卡使用共用网页工作台，支持设备检查、录制、试运行、保存技能、预览和运行。

## 现场使用

机器人应稳定站立，关节反馈和运行时 URDF 可用，急停在手，官方 VR 控制已退出。显式启用 live 并启动画布后，`teleop_control` 才会准备 BaseArm 控制并保持当前实测手臂位置。PICO 头显连接后，松握并长按 X+A 一秒，松开按钮后双握开始跟随。`teleop_control.info` 的 `mode` 应是 `live`；双握后 `preview_engaged: true`，`live.published` 持续增长，`live.measured` 有左右两条关节链。PICO 的当前姿态取自机器人实测关节反馈，不取 IK 目标。

`live.require_chord` 缺省为 `true`，必须是 YAML 布尔值。已有持久配置若显式设为 `false`，仍使用旧版直接双握建立基准的操作方式；这项选择不会由升级自动写入。

若设备上已有持久化的 `/config/config.yaml`，它会覆盖镜像默认配置。缺少 `teleop_control` 时遥操和默认示教卡均不加载；显式启用遥操但未写 `mode: live` 时仅提供纯预览，回放也会拒绝。现场确认后在持久配置中启用并重启驱动。

即使单独启用了 `kuavo5w_teaching`（包括旧配置名 `plugins.teaching`），试运行、运行技能及其预览也必须依赖已加载、明确配置为 `mode: live` 且执行器可用的 `teleop_control`；缺失依赖会在预览前拒绝，`info.dependency_error` 会说明原因。文件检查与导出仍可使用，示教卡不会自行创建运动执行器。

`kuavo5w_teaching` 选择「录制技能」打开与 G1 相同的工作台。先检查设备，按页面步骤录制并试运行，现场确认效果后保存。技能资产绑定录制文件和运行时模型摘要；每次运行需先预览，使用本次返回的 `preview_id`。导入动作包后仍需本机试运行确认。

画布先启动 `teleop_control`，再调用 `record_start` 开始录制；这个动作不负责接通运动，在 PICO 上双握后双臂才跟随。若画布未启动，`record_start` 会返回明确错误，避免生成空录制。录制文件保留头部实测值作为旧格式字段，回放只执行双臂关节。

`teleop_control.start_difference` 传录制文件的 `filename`，只读返回当前双臂关节减去录制首帧关节的 14 个弧度差及最大绝对差；它不会移动机器人。`teleop_control.play` 返回的 `action_id` 可传给 `action_status` 查看该次回放是否仍在运行、已完成或出错；此接口只保留最近一次回放，不查询示教卡的试运行。示教卡试运行结果看 `kuavo5w_teaching.info` 的 `draft.trial`。

`teleop_control.play` 会接管双臂、移动到录制起点并回放整段动作。现场确认本次移动路径与回放空间畅通，并同意接管双臂后，在卡面勾选「确认本次双臂接管与回放」。直接调用 MCP 时须传 `{"action":"play","filename":"<录制文件名>.jsonl","speed_scale":1,"confirm":true}`。未传确认、传 false、数字或字符串都会在准备控制器和启动回放前拒绝。确认只适用于本次调用。示教卡继续使用自己的预览凭证与确认流程。

控制准备由画布的 `start` 完成，标定通过 PICO 的 X+A 操作完成；遥操卡只提供卡面声明的动作。

`teleop_control` 选择 `play` 后，卡面可设置 `speed_scale`（回放倍速），范围 `0.5～2`，默认 `1`：`0.5` 表示半速、`2` 表示两倍时间轴速度。`kuavo5w_teaching` 的 `preview` 和「运行技能」使用同名参数；预览会把本次倍率放入 `execution_arguments`，正式执行须使用相同倍率，修改后需重新预览。示例：先预览 `{"asset_id":"<ID>","speed_scale":0.5}`，再按返回的 `execution_arguments` 确认并运行。倍率仅用于本次录制回放；移向起点保持原限速，实时 PICO 遥操和工作台试运行保持原设置。

回放仍限制每次下发的关节变化量和跟随误差，实际动作速度可能达不到请求倍率。`play` 返回值和状态的 `speed_scale` 表示本次请求的时间轴倍率。慢速会延长动作时间，完成等待上限为 1500 秒；超过回放时间预算的录制会在运动前拒绝，需选择更快倍率或更短录制。

保存技能返回的 `asset_id` 与该草稿的 `id` 相同，也是技能定义中 `taught-<asset_id>` 的后缀；保存成功页会显示可选中复制的 ASSET_ID。预览、运行和导出可传 32 位 ID，或直接传对应的 `<asset_id>.json` 文件名，但不接受目录路径。导出时调用 `kuavo5w_teaching.export` 并传 `asset_id`，返回动作包的设备路径；导入时在 `kuavo5w_teaching.import` 选择 `.motus-skill` 文件，上传后会生成待本机试运行的草稿，不会直接执行或启用。标准部署的持久目录为 `/opt/phanthy-motus/data/kuavo5w/`：录制在 `teleop_recordings/`，技能资产在 `skills/<asset_id>.json`，导出包在 `skills/exports/<asset_id>.motus-skill`，导入草稿在 `skills/drafts/`。上传原件暂存在驱动容器的 `/work/uploads/`；若设置了 `KUAVO_DATA_DIR` 或自定义 `recording_dir`，以相应配置和 `export.path` 返回值为准。

## 控制与停止

仅双臂通过 `/kuavo_arm_traj` 下发，头部不受本卡控制，也不会因头部当前角度超出遥操范围而拒绝双臂运动。实时双臂默认每关节最多 0.3 rad/s、30 Hz。运行时 URDF 和实测关节构成基准，输入超时、反馈过期、控制权丢失或双臂跟随误差过大都会暂停发布，并在 `info.live.error` 和 PICO 反馈中报告原因。回放限速移向起点，每次下发前复核双臂反馈和控制权。停止表示停止发送指令和释放软件租约，不等于物理静止确认。

遥操故障会锁定运动输出并释放本卡租约；输入或反馈恢复后，持续双握不会自动恢复运动。先处置错误，松开双手握把，确认 `info.live.resume_ready: true` 后再重新双握；PICO 同时显示恢复提示。只有新鲜且跟踪有效的双手松握输入才会确认暂停，单手松握、输入超时或跟踪丢失均不能解除故障锁定。重新接管从当前实测关节限速起步，仍须通过控制状态与未确认写入检查。正常操作时松任一握把暂停的行为保留。

两张卡都会检查当前回放状态；另一张卡回放期间不能开始新的回放、录制或准备控制。回放发布异常会锁存 `motion_blocked` 和 `motion_send_uncertain`，仅松握不能清除发送不确定性，须先核实并处置控制器状态。示教预览、解析、摘要和执行使用同一份已校验的录制字节快照，文件被更换时不能把未经本次校验的内容送入回放。

实时 IK 在计算预算内未收敛时保留 `converged: false` 和真实残差；部分目标仅允许请求位置残差不超过 `0.08 m`、方向残差不超过 `0.5 rad`，且残差必须是有限非负数，超出后锁定暂停。这些是软件接受范围，仍须同时满足实测模型限位、限速与跟随误差检查。实测骨架的新鲜度使用传感器层换算后的主机单调采集时间，并向头显传递真实反馈年龄，不与机器人原始 `sensor_time` 混用。

回放和示教试运行会在运动前检查整条录制是否处于当前机器人核验的双臂限位内。录制保留六位小数造成的最多 `1e-6 rad` 偏差会贴回限位；更大的越界会在启动前报出录制帧号与关节号，须重新录制，不会先执行半条动作再停下。

本卡占用 `arms`、`lower_body`、`base`。不要同时启动其他运动卡或官方 VR 控制链路。首轮真机使用时，应先小幅移动逐项确认左右臂方向、实际跟随与松握行为。

关闭 transport 超时时，当前绑定会被清除，`info.cleanup_pending` 标为 true。后续 `stop` 或 `start` 会重试回收；旧线程确认退出前不会创建第二个 ROS transport。单张遥操或示教卡关闭失败不会中断整个驱动其余组件的清理。

## 验证

仓库根目录：

```sh
PYTHONPYCACHEPREFIX=/tmp/kuavo-pycache python3 -m unittest discover -s tests -p test_kuavo_teleop.py -q
```

完整 ROS2 DDS 自检用 [`tests/validate_teleop_ros.py`](../tests/validate_teleop_ros.py)，照 G1 的
[ROS 生命周期验证](../../../unitree/g1/motion/README.md#ros-生命周期验证)同一套做法：**不另建镜像**，把本仓库只读挂进
已有的 Kuavo Driver 镜像，隔离网络、只读根文件系统、不映射设备。在 Linux 测试机的仓库根目录执行，
`KUAVO_TEST_IMAGE` 指向已构建的驱动镜像：

```sh
docker run --rm --network none --read-only --tmpfs /tmp \
  -v "$PWD:/src:ro" -w /src \
  --mount type=bind,src=/opt/phanthy-motus/dds-local.xml,dst=/opt/phanthy-motus/dds-local.xml,readonly \
  -e KUAVO_TELEOP_ISOLATED_TEST=1 -e PYTHONDONTWRITEBYTECODE=1 \
  -e PYTHONPATH=/src:/src/lejurobot/kuavo5-w -e ROS_LOG_DIR=/tmp/ros-log \
  --entrypoint /bin/bash "$KUAVO_TEST_IMAGE" -lc \
  'source /opt/ros/humble/setup.bash && python3 lejurobot/kuavo5-w/tests/validate_teleop_ros.py'
```

脚本读的是挂进来的源码，所以 `kuavo_teleop.offline`、`kuavo_teleop.preview` 和 PICO 的反馈契约都在；
镜像只提供 ROS Humble。环境变量只表示操作者已选择隔离环境，脚本自己还会检查除 `lo` 外没有 UP 的网卡。
驱动市场发布和现场部署使用 `lejurobot/kuavo5-w/Dockerfile`，其中只复制运行卡片所需的模块。
`offline.py`（不接 ROS 的离线演示）和 `preview.py`（独立 ROS 预览进程）只服务于上面的开发自检，不进驱动镜像，`tests/test_main.py` 守着这一点。

这些替身测试无法代替 PICO、ROS1 控制器与真机的现场验收。
