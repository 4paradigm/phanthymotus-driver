# Adam Pro Standing 双轴跟随增量包

适用于当前两台设备的 Standing 安装。Jetson 基础镜像为 release.261225.75fa120，NUC 基线为 2d330d78 加接收者发现修复。**本包含真机运动路径。** 已完成离线验证，双轴方向、连续跟踪、扩大范围和异常断流后的厂商行为未在真机验收。

## 一次安装或回滚

先结束其他任务，确认画布和执行器已停、遥操已退出，现场无自动流程会重新启动。保留现有 SSH 主机记录和证书。在 Mac 解压后进入含 install.sh 的目录。选择一个档位即可，不用依次安装。

| Mac 命令 | 效果 | Yaw | Pitch | 速度与加速度上限 |
|---|---|---|---|---|
| `bash install.sh check` | 暂存程序、核对基线和空闲状态，不切换程序 | — | — | — |
| `bash install.sh legacy` | 新版诊断，旧运动范围 | 从起点到 +5° | 保持初值 | 4.6875°/s、7.217°/s² |
| `bash install.sh dual_small` | 双轴首次受控验证 | 相对 ±5° | 相对 ±5° | 4.6875°/s、7.217°/s² |
| `bash install.sh dual` | 完整档，待小范围真机验证后使用 | 绝对 ±55° | 绝对 ±45° | 12°/s、45°/s² |
| `bash install.sh rollback` | 恢复今天的原 Standing 镜像挂载和修过发现逻辑的 NUC 程序 | 从起点到 +5° | 保持初值 | 原始参数 |

脚本通过 .126 跳到 .127，可能分别提示登录。仅更新两端 ~/adam-standing-canvas。Jetson 沿用原镜像、证书、主机网络和 Domain 42，以只读挂载替换两个模块。NUC 程序在本机 Domain 0 使用 CycloneDDS，保留 ROS_LOCALHOST_ONLY=1 和原 TLS。已有服务空闲时才切换，未运行时启动独立伴随程序。不会启动画布或开启遥操。机器重启后可重新运行相同的档位命令。不要另起第二个 NUC 实例。

原件在 NUC 的 ~/adam-standing-canvas/dual-follow/original。安装过程中若出现两端版本不一致，保持画布关闭，执行 rollback。不要运行旧的 deploy.sh rollback，它会退回更早的非 Standing 容器。若 Mac 脚本无法完成，可在两端分别执行以下命令。仍须满足已退出遥操、画布停止的条件。

- NUC 执行 `python3 -B ~/adam-standing-canvas/dual-follow/update.py rollback`。
- Jetson 执行 `bash ~/adam-standing-canvas/dual-follow/jetson.sh rollback`。

安装会检查镜像 ID、Compose 校验值、程序摘要和 NUC 进程。基线不符时先核对部署版本。启动日志只证明进程已启动。NUC 程序的自定义参数为 `--profile dual --yaw-range MIN MAX --pitch-range MIN MAX --speed-deg-s V --accel-deg-s2 A`，适用于独立启动，范围用绝对角度。增量脚本固定使用上表档位，不叠加命令。

## 画布操作

1. 现场按厂商流程确认 Traditional MPC Stand、可靠防跌防转保护、双手空置、周围净空和急停监护。厂商进入遥操接收本身就会摆臂，可能张手。所有人留在活动范围外。仅接 Adam camera_head → VOP → Navi，Navi 的 head_cmd 只接 Adam head_servo。后端为 standing_mpc，不接底盘或其他执行器。
2. 启动智能控制。每次重启后在当前 Navi 实例重新执行一次 rotate_to，target 用 list_visible_objects 的当前键，例 person#azure，actuator=head，continuous=true，search=false。核对目标实际存在、头部输出有更新。不要依赖重启前的卡片内容。接入前的帧只计入 ignored。
3. 在 tracking_status 确认 waiting_retarget 后，现场人员按厂商方式开启接收。等待 settling → ready，查看姿态和 range_deg、pitch_enabled、yaw_enabled。现场人员确认后在卡片执行一次 follow。只接收进入 tracking 后的新帧。无需终端逐次确认。
4. 先用小范围单方向目标，分别验证左右、上下，再测试同时偏移、居中、反向、目标丢失和恢复。检查两轴方向、跟踪是否收敛、双臂和腰腿是否稳定。首次 Pitch 验证特别留意方向，反向发散、异常抖动、姿态失稳时按现场应急流程中止。不要靠故意断开机器人通信验证停机。
5. pause 保持参考，resume 只处理新输入。end_follow 停发，查看 finished、outcome、publishing。随后 Navi 执行 stop_navigation，现场按厂商流程退出遥操，确认 retarget end、Stand 和站姿，再停止画布。不会自动回中。停发或 vendor_event=end 均不能单独证明实际交权。重新接入需启动新会话。
6. 验收依次核对新鲜非零输入、target_deg 变化、mpc_deg 同向变化、actual_deg 同向跟随。普通静差允许存在。要求居中后无持续抖动，丢失或暂停后参考保持，其他 17 项参考不变、无额外身体异常、无故障、退出可核实。未通过前不扩大范围。

## 没动时看什么

| tracking_status | 如何判断 |
|---|---|
| phase、requested、fault、ownership | ready 尚未跟随。tracking 为发布阶段。finished 查看 standing.outcome 与 vendor_event |
| navi.since_resume | 本次进入跟随或恢复后的计数。received 为零先查连线，accepted 有值而 nonzero 为零先查 Navi 当前任务、居中或丢失 |
| navi.last_received、last_accepted、last_rejected、rejections | 看驱动本机的 age_ms、obs_age_ms、ttl_ms、seq、wy、wz。未来时间容忍 50 ms。画布浏览器显示不参与校验 |
| standing.navi_seq、input_seq、link_rate_rad_s、lease_ms、hold | 前两个分别是上游与跨机序号。no_lease、expired、zero、pause、alignment 分别表示无有效期、过期、零速、暂停、首帧对齐 |
| limited、range_deg、standing.output_deg_s | disabled、speed、range、lead 分别表示轴关闭、速度上限、边界减速或限位、反馈提前量限制 |
| writes、standing.nonzero_ticks | 成功调用 SPPRO 发布和 NUC 生效非零采样的次数。不能证明编码器已运动 |

日志按会话归档。NUC 保留 ~/adam-standing-logs/standing-*.jsonl，Jetson 容器日志中查 standing_head_cmd。建议在更新或回滚容器之前执行以下命令，保留两端同一时段。

```bash
ssh pnd-humanoid@10.10.20.126 'docker logs -t embodied-pndbotics-adam 2>&1' > jetson-standing.log
scp -J pnd-humanoid@10.10.20.126 'pnd-humanoid@10.10.20.127:adam-standing-logs/standing-*.jsonl' ./
```

仅发送 19 项上身位置。高度、手指、双腿均不由该接口指定。图像采集时间仍未端到端验证，300 ms 从 Navi 收到检测起算。现场闭环需单独验收，建议固定目标先验证，保持现场保护。
