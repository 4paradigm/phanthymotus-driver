# Generic Simulator — 虚拟具身卡片 bundle

一组**虚拟 plugin 卡片**，在 Agent Core 画布上与真驱动卡片同等使用：拖到画布上、
连到 `decision_core`、看渲染、被 LLM 调用。用来在**没有硬件**的情况下跑通并断言
agent + VLA 回路。

它不是传统意义的物理仿真器。见下面「这个后端不做什么」。

| | |
|---|---|
| 端口 | 15711（15712–15714 预留给其他 simulator 变体） |
| 镜像 | `simulator-generic` |
| 构建 | `./build.sh simulator/generic` |
| 测试 | `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest tests/test_sim_*.py -q` |

## 为什么它能冒充驱动

驱动就是一个 MCP HTTP 服务器 + 每 30 秒往 `/api/mcp` 注册一次。agent-core 的
`ros2_bridge.py` 和 `topic_subscriber.py` 是**纯订阅方**，分辨不出仿真与真机 ——
所以这个 bundle **不需要改 agent-core 一行**。

## 卡片

**Sensor**：`odom` `imu` `laser_scan` `battery` `spatial_map`
**Actuator**：`loco` `loco_servo` `controlled_spatial` `switch_mode` `arm` `led` `tts` `sim_scenario`
**Resource**：`model`（URDF）`sim_report`（事件、播报记录、ACP 上报 —— 事实，不含判定）

所有传感器都从**同一份世界状态**派生（`sensors.py` 是纯函数），不是各自造随机数 ——
激光雷达与里程计不会互相矛盾，这是仿真值得信的前提。

**导航卡对标 `controlled_spatial` 而不是 `nav`。** 真驱动
`x-humanoid/tianyi2.0/controlled_spatial.py` 里自己写着「this tool superseded `nav`
for actual navigation」—— `nav` 是留下的旧卡。跟着 `controlled_spatial` 过来的是导览
真正需要的那套词汇：**tag（打点）就是航点**（场景里的 POI 载入时变成 tag，`tag_place`
还能跑着的时候就地新增）、**虚拟墙是 artifact**（加一道墙 → 栅格改变 → `laser_scan`
立刻反映，障碍物因此有诚实来源，不必另造一张凭空的障碍卡）、**`stop_nav` 是打断的落点**。
受保护操作要密码，`configSchema` 与真卡一致，仿真照样强制校验 —— 一个不检查密码的仿真，
会让人以为真机上也不用给。

**没有 `speaker` 卡。** 它曾经存在，是两样东西缝在一起：顶着**流消费端**的名字、干着
**播放器**的活，还没有 `topic_in`，于是画布上谁也接不进来。两种形状都真实存在且不是
同一张卡 —— 全仓 6 个真 `speaker`（g1/go2/r1/t800/bumi/q5）都声明
`topic_in: audio/pcm-16k`；tianyi 的 `voice_play` 是另一种：按调用播 file/url/text，
没有 `topic_in` 因为它不消费流。`tts` 已覆盖导览所需的全部（ACP 完成、打断、播报时序
断言），所以这里一张嘴一张卡。

**`imu` 只报这个世界真有的量。** 之前它填了 roll/pitch=0、角速度 x/y=0 和一个常数重力
z —— 那些不是测量值，是把断言打扮成传感器数据，正是这套东西在别处要抓的毛病。世界是
平面的，没有 z 动力学，所以只报 `yaw` / `angular_velocity_z` / `linear_acceleration_x`，
并带一个 `planar: true` 让消费者分得清「按设计没有」和「传感器掉线了」。天轶的 IMU 卡
也是同样的取舍：只转发物理上真有的字段，不合成朝向。

其余刻意的选择：

- **locomotion 卡叫 `loco`，语音卡叫 `tts`**，动作分别是 `stop_move` / `interrupt`。
  `llm.py` 的打断兜底恰好找这两个名字。详见 `cards_motion.py` 顶部与
  `tests/test_sim_interrupt_naming.py`。
- **`model` 和 `sim_report` 是 `resource` 类型**。`_needs_barrier` 豁免
  `sensor`/`resource`，所以能在一段 90 秒导航 pending 期间读进度；写成 actuator
  则每次状态查询都排队在导览后面。
- **`sim_scenario` 的动作是 `run`/`abort`，不是 `start`/`stop`** —— 后者是框架发给
  每张卡的生命周期动词，会被基类先拦截，而且 agent-core 启动项目时就会自动开跑一趟导览。
- **`x-completion` / `x-resource` / `x-hooks` 写在 `inputSchema` 里面**。agent-core
  只从那里读；放在工具字典顶层会静默失效，任何日志都不报错。

## 用 Navi 驱动虚拟底盘

`loco_servo` 接收 Navi 连续速度流，适合用仿真地图检查跟随、转向和断流停车。
只写本地 `LocalBackend`。保留 `loco` 的手动速度控制和 `controlled_spatial` 的航点导航。

1. 先用 `sim_scenario.load` 加载目标场景。默认是北京展厅，也可选 `exhibition_tour`。
   在画布搜索 Generic Simulator 的 `loco_servo`。随包配置与缺少此项的旧挂载默认注册，
   `config.yaml` 中的 `plugins.loco_servo.enabled: false` 会隐藏该卡。
   纯机械臂 `embodiment.kind: arm` 不注册依赖底盘的 `loco`、`loco_servo`、
   `controlled_spatial` 和 `switch_mode`。修改文件后重启仿真驱动。
2. 把目标检测结果和深度图或深度摘要接入 Navi。把 Navi 第一个输出
   `control/velocity` 单独接到本卡，默认话题为 `/actucore/navi/cmd`。
   不接头部控制口。仿真包本身不生成视觉检测或深度。使用模拟观测时，让距离随仿真位姿更新。
   现有 `odom` 是 `data/json` 供读数核对，不能直接接 Navi 的 `state/odom`。
   仿真半径来自场景配置，按 `footprint.source=estimate` 声明，Navi 会提示该尺寸是估计值。
3. 先保留本卡配置中的「空跑模式」并启动项目。Core 先查询底盘限值，再启动 Navi 和本卡。
   调用 Navi 的 `rotate_to`，观察 `loco_servo.info` 的 `topic_in`、`dry_run` 和 `last`。
   收到有效帧会出现 `applied` 或 `clamped`，空跑时 `submitted_to_world` 为假，虚拟底盘静止。
   若场景缺少有效的底盘半径、限速或加速度，`info` 仍返回当前状态和原因，启动时拒绝订阅。
   同一实例在同一话题重复启动会沿用现有订阅和状态，不会恢复暂停、重置序号或延长指令有效期。
   实例、接线或空跑模式冲突时，重复启动报错，旧订阅保持不变。需要变更时先停止再配置。
   `config.dry_run` 只接受布尔值。无效配置报错，运行中的订阅、空跑或暂停状态和指令有效期保持不变。
   启动前遇到无效配置会撤销之前关闭空跑的许可。要让底盘停车，请使用暂停、停止或明确开启空跑。
4. 停止项目，确认手动速度已归零、航点或姿态任务已结束、底盘停稳。关闭本卡的「空跑模式」，
   保存并启动项目。Core 会在启动前回放同一实例的 `config`。仅修改配置不会自动开始运动。
   若配置后、启动前收到暂停，中断回执会提示本次关闭空跑的配置已作废。再次启动前须重新配置。
   用 Navi 的 `navigate_to` 指定模拟检测到的目标。按顺序核对 `action_id`、
   `submitted_to_world`、`odom.read` 的位姿与速度、同编号完成回调和最终停稳。
   卡片接收单路 `motus.control/1` 底盘速度流，只执行前后速度
   `vx`（m/s）和偏航角速度 `wz`（rad/s）。其余四轴必须为零。
   同一话题上，Navi 与其他合规策略由公共 `ControlSink` 按来源、优先级和各自的序号仲裁。
   合规的低优先级帧只丢弃，不打断或延长当前指令。原始速度硬限先于优先级仲裁，
   即使是低优先级来源，超限也会撤销当前目标。可在 `info` 核对 `last.source` 和 `sink.holder`。
   头部话题、头部来源和非底盘控制分组均拒绝。帧和回显声明的坐标系、单位、模式或轴序
   必须与本卡的 `base_link` 速度声明一致。
   `units` 可只声明速度单位。已声明的各项须匹配，空声明、未知单位键或单位冲突都会被拒绝。
5. 暂停 Navi 以检查断流。每次仿真积分前检查命令有效期、观测年龄上限 500 ms 和
   300 ms 看门狗，先到期者生效。迟到或重复帧只丢弃，既不打断也不延长已有的有效指令。
   `control_interface.rate.source=simulation_defaults` 表示这些时限采用仿真默认值，未实测硬件时延。
   已通过仲裁的帧若在等待仿真锁时过期，底盘撤销目标并减速停车，`last` 显示 `dropped`。
   后续新鲜帧从零目标重新限步，原序号不能重放。控制权丢失或后端故障仍须先停止并排除原因。
   超限、格式错误或来源不符会撤销当前目标。显式零速按轴立即撤掉对应目标，底盘实际速度按场景加速度
   减到零。用 `odom.read.twist` 确认停稳。直接暂停本卡也会停车，恢复后只接收新指令。
   重新开启空跑会立即撤销伺服。重复设置当前正常或站立模式不会打断伺服。
   手动移动、`stop_move`、航点或实际姿态切换、场景重置、
   碰撞和仿真步进故障都会使原伺服失去控制权，旧帧不能抢回。排除原因并停稳后重新启动项目。
   若 ROS 节点拆除失败，卡片先撤销运动目标并报错。重试停止只会处理尚未完成的清理步骤，
   确认空闲后方可重新配置和启动。
   `sim_report` 只保留最近 32 条伺服启停事件，不逐帧记录，也不挤掉场景到达和注入事件。

独立运行接收、拒绝与抢占测试用
`PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest tests/test_sim_loco_servo.py -q`。
纯仿真结果不代表硬件反馈、制动或避障性能。

## 跑一趟导览

画布上：加载场景 → `run` → 看 `spatial_map`、`sim_scenario` 的状态面板、活动流与
`performance.js` 的分步耗时；跑完 `sim_report` 给判定与得分。

命令行：

```bash
curl -s localhost:15711/mcp -H 'Content-Type: application/json' \
  -d '{"jsonrpc":"2.0","id":1,"method":"tools/call",
       "params":{"name":"sim_scenario","arguments":{"action":"load","scenario":"exhibition_tour"}}}'
curl -s localhost:15711/mcp -H 'Content-Type: application/json' \
  -d '{"jsonrpc":"2.0","id":2,"method":"tools/call",
       "params":{"name":"sim_scenario","arguments":{"action":"run"}}}'
# 跑着的时候随时可以查（sim_report 是 resource，不受 barrier 阻塞）
curl -s localhost:15711/mcp -H 'Content-Type: application/json' \
  -d '{"jsonrpc":"2.0","id":3,"method":"tools/call","params":{"name":"sim_report","arguments":{}}}'
```

## 场景

`scenarios/*.yaml` 描述的是**世界**：地图、出生点、航点、脚本化插话。它不是测试用例 ——
用例是 agent-core 那边带 `test` 段的解决方案包体，跑动与判定都在那里
（`benchmark_case.py` / `benchmark_runner.py`）。

**判定不在这个仓里。** 原先 `assertions.py` 住在这儿，等于裁判住在被测系统内部：一条
坏掉的 ACP 路径会把自己判成绿的。现在**驱动产出事实，agent-core 做裁判**。
`tools/record_facts.py` 把一趟重放录成事实流，作为 agent-core 判定测试的夹具 —— 两个
仓之间不抽共享包，照 `motus.vla/1` 的所有权模型办：规格是文档，两侧各跑各的契约测试。

新增场景不用重建镜像 —— 丢进 `/opt/phanthy-motus/data/sim/scenarios`（已 bind-mount），
刷新画布，卡片配置里的下拉框就有了（`configSchema` 在调用时扫描目录生成）。

打断事件优先用 `after_arrival` + `delay`，不要用绝对的 `at:` —— 真机上 LLM 往返
3–48 秒，绝对偏移在假时钟下落在某一段中间，在真机上可能已经过了两个航点。

## 这个后端不做什么

**没有路径规划。** `LocalBackend` 直线驱向目标；真机的 Slamtec 底盘会规划。所以两个
航点之间横着一堵墙，那一段会撞停 —— 而失败原因与被测的编排无关。
`Scenario.validate()` 在 load 时把所有「直线不通」的航点对报出来，别等跑一遍才发现。

**没有动力学、没有接触、没有渲染。** 要回答的是「这条链路对不对」，不是「这个策略行不行」。
后者需要物理后端，接口（`WorldBackend`）第一天就留好了：`reset/apply/step/state/sense`，
`config.yaml` 里 `world.backend` 一个键切换，卡片不知道自己在跟谁说话。计划是
Stage 1 只把碰撞/FK 换成真的（仍在机器人上），Stage 2 整个后端搬去
`phanthymotus-cloud` 做流式远端。

**吞吐层测不了感知。** `perception/` 只有 `Dockerfile.jetson`，TensorRT engine 由镜像
的 JetPack 版本决定，x86 上没有等价物。

## 目录

```
world.py        VirtualWorld：导航任务、语音、事件日志，一把 RLock
backend/        WorldBackend 接口 + LocalBackend（独轮车积分 + 栅格射线）
clock.py        注入时钟（RealClock / FakeClock）
geometry.py     Pose、OccupancyGrid
sensors.py      从世界状态派生传感器读数的纯函数
card_base.py    卡片基类：生命周期、发布器、权威 info；以及格式→渲染器对照表
cards_*.py      各卡片
loco_servo.py   Navi 速度流订阅、校验和仿真控制
scenario.py     场景定义与发现
tools/          STCM 地图导入、事实流录制
acp.py          /api/acp/complete 回调
plugins.py      build_plugins：构造一个世界，注入每张卡
```

`world.py` 的并发规则逐条对应 `perception/README.md` §「Plugin Concurrency」——
`dispatch()` 跑在 `ThreadingHTTPServer` 线程上，而 tick 线程改同一份状态。改这个文件前
先读它的模块 docstring。
