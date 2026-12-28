# `loco_servo` 真机验收（a3-016）

目的：证明 navi 的速度流能通过 `loco_servo` 让 A3 行走、停车、让出底盘，并把量到的参数写回卡片。
单元测试只对着模拟的 MDU 和模拟发布器跑过，下面每一步都是第一次在真机上验证对应的行为。

## 准备

- **镜像**：用本分支构建并部署到 a3-016，记下镜像标识。
- **场地**：机器人四周留出至少 2 m，地面干燥平整；全程一人守在急停旁。
- **档位**：验收期间保持 `speed_preset: slow`（前进上限 0.15 m/s）。
- **工具**：`docker exec -it embodied-agibot-a3 bash`，下面的命令都在这个容器里执行。
  脚本是镜像里的 `/work/agibot/A3/simulate_navi.py`，它按 navi 的真实报文格式发指令，
  并在结束时打印一张汇总（记作“汇总”）。
- **安全开关**：只有同时给出 `--live --confirm-live`，脚本才会让机器人真的走；否则一律空跑。

每轮结束后用 `--call loco_servo '{"action":"info"}'` 查看卡片状态。两个数值约定：
`counts.received` 是收到的指令数，`counts.accepted` 是通过校验并执行的指令数。

## 0 静态检查（机器人站立，不发速度）

| 检查 | 命令 | 通过标准 |
| --- | --- | --- |
| 卡片已登记且默认空跑 | `python3 /work/agibot/A3/simulate_navi.py --call loco_servo '{"action":"info"}'` | `state` 为 `idle`，`dry_run` 为 `true` |
| 运动状态是 MOTION | `python3 /work/agibot/A3/simulate_navi.py --call mc_mode '{"action":"get_state"}'` | `current` 为 `MOTION` |
| 里程计声明带 `timing` | `python3 /work/agibot/A3/simulate_navi.py --call odom '{"action":"info"}'` | `state` 为 `running`；`odom_interface.timing` 为 `{"stamp_source": "received"}` |
| 里程计在更新 | 隔 5 s 再执行一次上一条命令 | `samples` 在增加，`last_sample_ago_ms` 小于 200 |

`odom` 返回 `unavailable` 时先看它的 `reason`：里程计话题没到，后面的第 7 步无法进行，但第 1 到 6 步不受影响。

## 1 空跑：卡片能收到并接受 navi 格式的指令（机器人不动）

```bash
python3 /work/agibot/A3/simulate_navi.py --publish --stop-at-end
```

脚本会先重启卡片（保持空跑），再发前进 0.15 m/s 2 s、原地转 0.2 rad/s 2 s、零速 1 s。

通过标准：

- 机器人没有任何动作。
- 汇总里 `dry_run` 为 `true`，`publisher_seen` 为 `false`，`counts.rejected` 为 0。
- `counts.received` 约为 50，`counts.accepted` 等于 `received` 或比它少 1（紧跟启动的那一条会被当作过期指令丢弃）。
- `peaks` 约为 `[0.15, 0, 0, 0, 0, 0.2]`。

`verdicts` 里出现 `REJECTED` 或 `DROPPED` 时，把汇总里的原因记下来。

## 2 实况：前进与停车（第一次真正行走）

```bash
python3 /work/agibot/A3/simulate_navi.py --publish --live --confirm-live --profile forward --stop-at-end
```

机器人以 0.15 m/s 前进 2 s（约 0.3 m），然后减速停下。

通过标准：

- 起步平稳，2 s 后自动停稳，没有踉跄或多余步数。
- 汇总里 `dry_run` 为 `false`，`publisher_seen` 为 `true`，`faults` 为空，`peaks[0]` 约为 0.15。
- 汇总里 `output` 全为 0；随后的 `info` 中 `dispatch.publisher_running` 为 `false`，`dispatch.stream_fault` 为空。

记录两项实测值：从发出零速到完全停稳用了多久；停稳过程中机器人又往前走了多远。

## 3 实况：侧移、原地转、弧线

依次执行下面三条，每条之间确认机器人已停稳：

```bash
python3 /work/agibot/A3/simulate_navi.py --publish --live --confirm-live --profile strafe --stop-at-end
python3 /work/agibot/A3/simulate_navi.py --publish --live --confirm-live --profile turn --stop-at-end
python3 /work/agibot/A3/simulate_navi.py --publish --live --confirm-live --profile arc --stop-at-end
```

通过标准：除第 2 步的各项外，还要确认方向正确。

| 阶段 | 指令 | 机器人应当 |
| --- | --- | --- |
| `strafe` | `vy` 为 +0.10 m/s | 向左平移 |
| `turn` | `wz` 为 +0.20 rad/s | 原地向左转 |
| `arc` | `vx` 0.15 m/s，`wz` 0.20 rad/s | 向左走弧线 |

方向相反就停下来，把现象告诉我；这多半是坐标系约定的问题，不要靠改指令的正负号来绕过。

## 4 断流停车

```bash
python3 /work/agibot/A3/simulate_navi.py --publish --live --confirm-live --silence --stop-at-end
```

脚本发 2 s 前进指令后直接停止发送，不补发零速。

通过标准：

- 机器人自动停稳。设计值是 500 ms 看门狗触发，再加减速时间。
- 卡片保持 `running`，汇总里 `faults` 为空，`output` 全为 0。

## 5 底盘互斥

先让卡片进入实况运行（不带 `--stop-at-end`，脚本结束后卡片仍在运行并占着底盘；
机器人走 2 s 后会因指令结束而自动停下）：

```bash
python3 /work/agibot/A3/simulate_navi.py --publish --live --confirm-live --profile forward
```

然后在另一个容器终端依次执行。这些检查不要求机器人正在走动：

| 操作 | 命令 | 通过标准 |
| --- | --- | --- |
| 速度流占用底盘时，`loco.move` 被拒 | `python3 /work/agibot/A3/simulate_navi.py --call loco '{"action":"move","vx":0.1,"duration":1}'` | `code` 为 `BUSY`，原因提到 `loco_servo` |
| 暂停速度流 | `python3 /work/agibot/A3/simulate_navi.py --call loco_servo '{"action":"pause"}'` | `state` 为 `paused` |
| 暂停后 `loco.move` 可以接管 | 再执行一次 `loco.move` | `state` 为 `accepted`，机器人走 1 s 后停下 |
| `loco` 未停稳时不能恢复 | 紧接着执行 `python3 /work/agibot/A3/simulate_navi.py --call loco_servo '{"action":"resume"}'` | `state` 为 `error`，原因含“尚未停稳” |
| 停稳后可以恢复 | 等 `loco` 停稳后再执行一次 `resume` | `state` 为 `running` |

再做一次姿态切换：卡片处于运行状态时（先执行一次 `--call loco_servo '{"action":"resume"}'`
确认 `state` 为 `running`），执行 `--call mc_mode '{"action":"lie_down"}'`。

通过标准：机器人躺下；`loco_servo` 的 `state` 为 `paused`，`paused_reason` 以 `mc_mode` 开头。
站起（`mc_mode` 的 `stand`）之后卡片仍是暂停状态，需要执行 `resume` 才会继续接收指令。
测试完执行 `--call loco_servo '{"action":"stop"}'`。

## 6 故障保护

让机器人在卡片运行期间离开 MOTION 状态：先按第 5 步让卡片进入 `running`，再用遥控或 App 触发一次躺下。

通过标准：机器人停止；`loco_servo` 的 `state` 为 `paused`，`paused_reason` 含 `LEFT_MOTION`，
`dispatch.stream_fault` 的 `code` 为 `LEFT_MOTION`。站起并回到 MOTION 后执行 `resume`，卡片回到 `running`。

## 7 接入真实 navi（画布）

在画布上把 `odom` 的输出接到 navi，把 navi 的 `control/velocity` 输出接到 `loco_servo`。

1. 保持空跑，给一个 3 m 外的目标。通过标准：`info` 的 `counts.accepted` 在增加，机器人不动。
   navi 可能报告机器人被卡住，因为空跑不会产生位移，这是预期现象。
2. 关闭空跑，给同一个目标。通过标准：机器人走到目标附近并停下；到达后 `info` 的 `output` 全为 0。

记录：是否到达、偏差大约多少、到达后是否停稳、navi 是否仍报告里程计相关的降级。

## 8 收尾设计：量三个数

这三个量目前都是占位值，量到以后写回 `config.yaml` 的 `plugins.loco_servo`。

| 要量的量 | 怎么量 | 写到哪里 |
| --- | --- | --- |
| 机身半宽 | 手臂自然下垂，用卷尺量整机最宽处，取一半 | `footprint: {half_width: 值, source: measured}` |
| 最小稳定前进速度 | 依次执行 `--profile creep --vx 0.05`、`--vx 0.08`、`--vx 0.10`（均加 `--live --confirm-live --stop-at-end`），找出能让机器人稳定走起来的最小值 | `min_vx` |
| 最小稳定转向角速度 | 依次执行 `--profile turn --wz 0.05`、`--wz 0.10`、`--wz 0.15`（同样加 `--live --confirm-live --stop-at-end`），找出能让机器人可靠转起来的最小值 | `min_wz` |

`min_vx` 和 `min_wz` 只是向 navi 声明规划时的下限，卡片不会因此抬高指令速度。

## 记录

| 日期 · 设备 | 镜像 | 步骤 | 结果 | 实测值 |
| --- | --- | --- | --- | --- |
|  |  | 0 到 7 |  |  |
