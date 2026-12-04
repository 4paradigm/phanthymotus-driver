# A3 PICO 无运动预览镜像

## 范围

`teleop_control` 当前只接收 PICO 输入、订阅双臂/腰部反馈并计算 IK。机器人域子进程不创建发布器，不切换运控模式，不启动或停止 motion_player。输出参考只记录到内存，头显反馈明确为 preview/hold。

本版本没有 A3 骨架绘制、真实双臂控制或示教录制回放。已有 A3 其他卡片保持原行为，因此请仅手动连接本次测试需要的卡片。

## 镜像依赖和构建自检

`requirements-teleop.txt` 固定数值依赖。基线为 Linux ARM64、CPython 3.10、NumPy 2.2.6、Pinocchio 3.4.0，使用标准 CLIK，不需要 CasADi。已核实依赖的 CPython 3.10 Linux ARM64 wheel 元数据；实际安装、动态库和 ROS 兼容性以构建结果为准。cmeel-boost 在 Python 3.10 上要求 NumPy >=2.2，因此不照搬 Mac Python 3.9 的 NumPy 2.0.2 环境。

Dockerfile 只接受二进制 wheel，运行 `pip check` 和 `teleop_selfcheck --image`。自检执行 ROS 消息导入/序列化、模型摘要、FK、真实数值子进程 IK 和进程回收；不会初始化 ROS 节点或连接机器人。基础镜像 Python 版本不匹配、NumPy ABI 或数值依赖错误时应中止构建。

若基镜像已有依赖与 NumPy 2 冲突，不跳过 pip check，也不忽略 ABI 错误。应在构建环境复核后调整兼容方案。当前使用的 `ros-base:latest` 仍是浮动引用，验收时记录实际镜像 ID/digest。

## 本地不联网自检

在已配置好的 Mac 仓库根目录：

```bash
/usr/bin/arch -x86_64 .venv/bin/python -m agibot.A3.teleop_selfcheck
/usr/bin/arch -x86_64 .venv/bin/python -m unittest discover -s agibot/A3/tests -p 'test_teleop_*.py' -v
```

Mac 不加 `--image`。Linux ARM64 镜像离线检查可运行：

```bash
docker run --rm --network none --entrypoint /bin/bash <本项目镜像> -lc \
  'source /opt/ros/humble/setup.bash && source /tmp/a3_ws/install/setup.bash && python3 -m agibot.A3.teleop_selfcheck --image'
```

这是无宿主挂载、无机器人设备映射的数值检查，不使用镜像默认 CMD。默认 CMD 包含既有 A3 相机 relay 等启动行为，不能拿它当离线自检。

## PR 镜像流程

1. 本地测试通过后，明确授权提交、推送当前分支并创建 PR。
2. 按 landing 流程评论 `/request_bot_review`，等待构建和评审结果。
3. 保存镜像标签、源提交、构建自检输出。构建失败时先修复，不直接部署。
4. 与同事约定测试窗口，记录当时部署片段和镜像，确认恢复方式。
5. 按机器人负责人确认的步骤部署 bot 给出的镜像，不并行更换同一容器。

仓库 `build.sh` 在有 registry 配置时会推送镜像；不要把它误认为纯本地无副作用命令。本说明不提供未经验证的手工构建上下文，沿用仓库支持 common extras 的镜像构建流程。

## 首次现场只读验证

部署位置为 ADU，不在 MDU 上安装或运行开发服务。不在机器人宿主机安装数值包或修改 ROS 域、系统配置。

1. 确认镜像及 Core 在线，查看 `teleop_control` 的 info，必须为 `mode=preview`、`output_active=false`。
2. 由操作者手动连接 `teleop_device` 输出与 `teleop_control` 输入。PICO 配对沿用 `pico/4ultra/README.md`。
3. 启动项目，预览桥在独立进程中访问域 42 和官方域 232。首次确认真实关节名、源时间戳、QoS、臂/腰频率及模型手部配置，不假定现场一定符合当前严格校验。
4. 在握把松开状态长按 X+A；成功后松键，双握进行计算预览。机器人不得因为此卡运动。头显目前只显示预览状态，骨架字段为不可用。
5. 松开任一握把、Y+B、停止项目、断开 PICO，检查预览暂停、旧结果不恢复和子进程退出。数值进程故障后显式 prepare；若桥接故障，先查明原因，再停止并重启卡片。
6. 输入队列满、源时间戳缺失、未知关节别名等错误应保留日志，不补零或刷新旧时间掩盖。

本版本不读取真实 MOTION/急停来授权输出。反馈中的模拟条件仅服务内存执行器，不能据此开始真机运动。真实 TCP、控制源退出/恢复、反馈时效、实际停止和急停监测仍是后续硬件输出的前置验证。

## 记录和恢复

记录源提交、镜像、平台/Python/依赖版本、自检结果、卡片 info、关键错误日志、输入和反馈序号/年龄、停止后进程结果。共享测试结束后，按预先确认的方式恢复原部署，并由当班调试人员确认。

不要清除技能、配对凭据、证书或数据卷；不要将带凭据的 inspect 输出、配对信息或登录密码提交到仓库。
