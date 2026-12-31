# Y1 真机验收与最小有效速度离线标定

`calibrate_loco.py` 只处理本地记录，不启动 ROS、不连接底盘、不写卡片配置。输出是受测工况下的候选值，需要结合现场运动复核。里程计可能包含轮滑或漂移，单看回执也无法证明车辆移动。

## 真机验收记录（待测）

每台车、每个镜像和工况各复制一份。未测项保留「待测」，异常或缺失项附原因，不用空跑或模拟值补齐。将以下记录和去除敏感信息的证据链接一同附到 PR。

- **现场**　日期与时区 ____，设备编号 ____，固件 ____，驱动提交与镜像标签 ____，Navi 版本 ____，操作及监护人员 ____，场地、地面、载荷与双臂姿态 ____。
- **准入**　按[原厂检查流程](https://ihdev.ubtrobot.com/zh-cn/get-started/before-you-begin/)完成授权、隔离、急停测试和空载低速准备。记录现场允许的平移、角速度和停车距离上限 ____。分别核对伺服与相对移动的实际限速，不能只看档位名。先空跑核对接线，实控每次恢复前单独确认。急停、故障、控制权或停车状态不明时中止，不绕过保护。
- **采集**　输入及里程计话题 ____，实际采样频率 ____ Hz，时钟同步方式与偏差 ____ ms，配置与 `control_interface` 快照 ____。保存带时间的原始速度流、`info`、独立 `loco_state` 里程计、厂商回执及现场位移记录。暂停后仍需独立观测停车。每次恢复单独编号，同一轮按 `source`、`seq` 关联指令和回执，里程计按时间对齐。未对时只比较同一主机收发时间。

| 项目 | 每轮填写，注明原始记录文件及时间段 |
|---|---|
| 启动与恢复 | 记录 `dry_run`、`auto_arm_on_start`、`armed` 和 `awaiting_confirmation` ____。实控默认等待确认，启用自动切换后应在启动时完成准入。核对 `mode_transition`、`receiver.state` 和 `loco_state` 回报的实际模式 ____。分别记录取消导航停稳和底盘暂停后执行 `resume` 的结果 ____。 |
| 三轴跟踪 | 前后、左右、原地双向转动及固定平移下的双向转弯各记一行。轮次 ____，`last_command.requested` → `last_command.limited` → `last_drive.values` 与 `last_drive.accepted` → `measured` ____。取六轴的 0、1、5 位对应 vx、vy、wz（m/s、m/s、rad/s），记起步延迟、稳态偏差、方向和现场位移 ____。 |
| 最小有效速度 | 静止噪声 ____，正反两向的无响应档、稳定档和重复次数 ____。按下文生成四项候选值 ____，记录回填后跨越最低档时有无停顿或突跳 ____。 |
| 运动中停车 | 从已确认运动的状态分别记录零速、暂停和上游停止发帧。触发时刻 ____，末次 Drive ____，`stop_reason` ____，Stop 回执与 `moving=false` 时刻 ____，`stop_confirmed` ____，现场停稳时刻、耗时和滑行距离 ____。核对停后没有旧速度重放。 |
| 自动交接 | 伺服运动中经现场确认发起一次 `base_drive.move_relative`，记录目标 x/y（m）、yaw（度）、档位和 `action_id` ____。核对 `handover:base_drive.move_relative`、确认停稳、`owner` 转移、读取新原点及接管首帧的先后顺序 ____。实测位移与终态 ____，动作结束后伺服应保持暂停。 |
| 运行中调参 | 收紧时的清队列、停车结果与首个新序号 ____，放宽时暂停与重新确认 ____，Navi 重启前后的配置 ____。 |
| 车身外缘 | 记录测量姿态与来源 ____，中心线至左、右最外缘 ____ / ____ m，半宽取较大值 ____ m，旋转中心至最远外缘 ____ m。核对 Navi 重新协商的尺寸及来源 ____。未测不标为实测。 |

### 时效与看门狗依据

按同一工况分别填写各项的**当前设置、样本数、P50/P95/P99/最大值（ms）、异常次数、取值理由和证据**。无独立证据时标明未验证。配置上限与实际触发停车的时限须分开记录。

在恢复或重新启动前保存 [`info.latency_stats`](README.md#用-info-定位速度问题)、`info.stop_stats`、`info.receiver` 和本轮参数。每项延迟指标最多保留 512 个样本，重复查询的窗口可能重叠，不要累加样本数或平均分位数。记录校验间隔 `validated_interval_ms`、连续运动段内的请求间隔 `drive_interval_ms` 和调用耗时 `rpc_ms`。独立核对断流、硬件超时和实际停稳时间。

| 项目 | 采样依据 | 记录 |
|---|---|---|
| 指令 TTL | 上游逐帧 `ttl_ms` 与接收上限，`last_command.receive_age_ms`、`wait_ms` 和剩余有效期 `remaining_ms` | 待测 |
| 里程计反馈 | 记录镜像与提交号、板卡对时证据、`loco_state.info.odom_clock`、里程计话题、Navi 对应决策与 `base_servo.info.measured`。按 `source_stamp_ns` 对齐，核对选时、反馈延迟、缺失和恢复情况。记录时钟基准建立前被拒绝的样本。 | 待测 |
| 观测有效期 | `obs_stamp_ms` 到处理时的 `observation_age_ms`、`max_obs_age_ms`，核对源时钟及 `measured.clock_verified` | 待测 |
| 软件看门狗 | `control_interface.rate.watchdog_ms`、有效新指令间隔、断流后停车耗时和 `last_command.expiry_basis`。若 TTL 或观测先到期，单独标注 | 待测 |
| 硬件看门狗 | 配置 `hardware_watchdog_ms`、实际下发 `last_drive.watchdog_ms`、厂商记录的 `watchdog_timeout`（ns 转 ms）、相邻 Drive 间隔及 `last_drive.rpc_ms`。区分 `refresh` 与新帧，核对同帧 `expires_wall_ms` 未被延长。主动 Stop 不能证明独立硬件超时生效 | 待测 |

对照实际通信抖动、厂商约束和现场允许的停车距离，记录保留或调整各时限的理由与复测结论 ____。不为验证超时而禁用停车机制。

## 输入

在同一台 Y1、同一载荷和场地条件下，整理已授权试验保存的 `base_servo` 原始 `info` 返回值。使用解包后的完整对象，保留时间戳、单位和状态。记录按时间排序，保持同一里程计话题和同一组限速。

当前实控记录应为 `owner=cruzr_servo`。标定工具也接受原独立卡的历史记录（`owner=cruzr_loco_servo`）。每份输入的静止基线和全部试验段必须来自同一控制方。新旧记录分开分析，保留原始 `owner`。

| JSON 字段 | 数据 |
|---|---|
| `stationary` | 一段确认停稳时的快照数组，实控会话已准入，输出全零，尚无 Drive 或停车已确认。用于估计三个轴的噪声。 |
| `trials` | 片段数组，每段是一组同一档位、同一方向、连续稳定的快照。只保留限幅后速度恒定的区间。一次独立试验算一段。 |

例如，已有 `quiet.json` 和按时间编号的 `trial-001.json` 等文件，每个文件内容均为一段快照数组。进入驱动目录后可这样合并并分析。

```bash
python3 - <<'PY'
from pathlib import Path
import json
def read(path):
    return json.loads(path.read_text(encoding="utf-8"))
capture = {"stationary": read(Path("quiet.json")),
           "trials": [read(p) for p in sorted(Path(".").glob("trial-*.json"))]}
Path("capture.json").write_text(json.dumps(capture), encoding="utf-8")
PY
python3 calibrate_loco.py capture.json
```

每段需包含足够多的独立速度指令及里程计样本。先剔除重复查询同一条反馈或同一序号保活的快照。试验片段开头 500 ms 仅用于稳定，之后至少 5 个独立样本且跨度至少 400 ms。静止片段直接统计，至少 5 个独立样本且跨度至少 400 ms。每段相邻反馈、相邻回执的间隔均不得超过 250 ms。

## 如何核对输出

| 候选字段 | 分组依据 | 单位 |
|---|---|---|
| `min_vx` | 纯前进和后退 | m/s |
| `min_vy` | 纯左右横移 | m/s |
| `min_wz` | 原地左转和右转 | rad/s |
| `min_wz_moving` | 沿同一轴以相同速度稳定移动时左转和右转，平移量见 `moving_vx_vy` | rad/s |

- 只使用当前控制方获得成功回执的 `last_drive.values`，与驱动输出、有效期和对应指令序号核对。使用 `measured` 作为实际响应。用本机收到回执和反馈的时间匹配同一稳态窗口，差值不超过 150 ms。若 `clock_verified=false`，工具会标明源端未对时，不能据此推断传感器延迟。仍检查源时间顺序和反馈新鲜度。
- `measured.stamp_source=robot` 时校验 `stamp_ms == source_stamp_ns // 1000000`。若为 `received` 且里程计话题的 `vendor.timing.clock_mapping.method=ros_relative_delay`，校验 `stamp_ms == (source_stamp_ns + offset_ns) // 1000000 == (reader_receipt_ns - extra_delay_ns) // 1000000` 并记录参照流。
- 统计 `received_ms - stamp_ms` 及反馈缺失次数，确认超过 500 ms 的帧不会继续作为有效反馈。记录 `clock_verified`。缺少独立校时证据时，将共有的传输时延和采集绝对时间误差标为未知。核对 Navi 对相同样本的接收和决策，不能用回放结果代替该镜像的实机记录。
- 三轴分别以静止时绝对速度峰值的 3 倍作为噪声门槛。每个受测档位都要高于该门槛。反馈全在门槛内记为无响应。稳定响应要求每个样本都超过门槛，与指令同向，实测与指令的比值在 0.5 至 1.5 之间，极差不超过 0.4。未指令轴偏移不得超过该轴噪声门槛和速度上限 1% 中的较大值。以上为工具的数据筛选规则，不代表厂家规格。
- 每个方向和速度至少有两段独立、结论一致的试验。每个方向都要有较低的无响应档和较高的稳定档。若更高档反而无响应、反馈反向、缺轴、超限或数据不足，整次分析失败，不生成部分配置。
- `evidence` 按有符号指令列出速度档、试验段数和响应结论。Navi 每个轴只接受一个绝对值，`candidates` 取正反方向都验证稳定的最低共同档。它受已测档位的间距限制。核对正反两向结果、静止噪声及现场运动后，再考虑将四项值录入卡片。未验证时保持 0。不要用模拟记录设置实车阈值。

测试中的构造样本仅用于离线回归。在驱动仓库根目录运行 `python3 -m pytest -q ubtrobot/cruzr_y1/tests/test_calibrate_loco.py` 即可核对输入输出契约。
