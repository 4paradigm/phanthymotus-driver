# 天轶 2.0 Pro 竖直面实体按钮按压卡

`press_button` 是固定站位、右手食指操作一个已标定按钮的实验性执行卡。使用者可以说“帮我按一下上行键”。当名字不明确时，先通过 `info` 查看按钮名，再请用户选定。执行前由现场操作员确认站位、按钮、净空和急停。没有标定时请停止，不要尝试猜测点位。

本卡不找电梯、不导航、不识别面板。按压力来自腕部传感器，无法证明指尖准确落在目标上，也不能确认电梯响应。只有在观察到相应指示灯或独立开关反馈后，才能对外确认按钮已触发。

## 本地验证

在驱动仓库根目录执行。第一条只运行 Python 状态机，后三种演练分别覆盖按空、超限和传感器断流。

```bash
python3 x-humanoid/tianyi2.0/press_demo.py
python3 x-humanoid/tianyi2.0/press_demo.py --scenario miss
python3 x-humanoid/tianyi2.0/press_demo.py --scenario overload
python3 x-humanoid/tianyi2.0/press_demo.py --scenario stale
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q tests/test_tianyi_press_button.py
```

具备 ROS 2 Humble、仓库 bodyctrl_msgs 和标准消息环境后，可在隔离开发机运行
`python3 tests/tianyi_press_loopback.py`。使用 loopback、独立域和随机测试话题前缀，模拟关节、手指、腕力和底盘，检验 ROS 消息收发。不连接真实设备。禁止在机器人上运行测试夹具。

安装天轶驱动的 Python 导入依赖（含 audio_msgs）后，在开发机运行
`python3 x-humanoid/tianyi2.0/press_demo.py --serve` 即可把模拟卡注册到本地 HTTP Agent Core。它只监听 127.0.0.1:15789，名称为 **Tianyi Press Demo (offline)**。从本机画布手动拖出 `press_button`，在卡片面板选择 `press`，点位选 `demo_panel`，勾选 `confirm_motion` 后执行。随后点 `info` 查看 `last_result`。演练返回 `simulated: true`。模拟模块不会打包进真机镜像。

## 调用与结果

| 动作 | 所需参数 | 用途 |
| --- | --- | --- |
| info | 无 | 查看点位、是否允许运动、预备位、任务号和上一次结果 |
| prepare | target、confirm_motion | 从标定起点伸指，沿接近路径到按钮前，检查空载基线 |
| press | target、confirm_motion | 一次完成伸指、接近、按压、回撤，或接续同一目标的 prepare |
| reset | target、confirm_motion | 从已确认的预备位原路收回。不可用来自动解除故障 |
| cancel | 无 | 请求中断进行中的任务，不代表物理制动已完成 |

```json
{"action":"press","target":"demo_panel","confirm_motion":true}
```

运动调用异步返回 `action_id`，最终通过 ACP 报告。收到 `moving` 仅表示任务已受理。单次动作由机载进程执行，外网掉线不需要云端逐步续发。断线后先查 `info` 比对任务号，禁止自动重试。最近一次结果仅保留在进程内，重启后必须现场核对。

- `contact_detected=true` 表示检测到持续的法向受力，`retracted=true` 表示已回到标定起点并张手。始终返回 `trigger_verified=false`。
- `no_contact` 表示达到标定行程仍未检测到接触，正常情况下已撤回。先查站位和标定。
- 力异常、反馈过期、急停、底盘移动或取消时停止继续推进。运动中故障仅在控制链路和关节反馈允许时尝试保持当前位置，禁止盲目回撤。`hold_sent` 仅表示发送了保持目标。可能仍有残余压力。若故障锁定，由现场人员接管、卸载并安全复位，复查后重启驱动。
- 该软件没有独立硬件限力或安全制动能力。通信中断、进程退出时控制器可能保持上一个目标。必须有独立急停与现场监护。

## 现场标定与集成

默认 `enabled: true` 只展示卡片，`allow_motion: false` 和空的 `targets` 阻止真实动作。画布参数不能开启真机模式。此版本仅面向单独调试，需保留 `loco_state`，并在专用调试配置中禁用 `press_button.CONFLICTS` 列出的竞争插件，防止双写。不要在共享环境直接切换配置。确认没有外部控制进程，固定底盘、躯干和面板。站位由人确认，底盘速度为零不能证明位置正确。

将现场审核过的参数填入 `plugins.press_button.targets.<按钮名>`。模板故意留空。不要复制模拟值。

```yaml
commissioned: false
approach_deg: []   # 起始位、途经点、无接触预备位
stroke_deg: []     # 从预备位向面板推进的有限关节点，不含预备位
normal: []         # 右腕传感器坐标系内的单位反力向量
unloaded_n: []     # 预备位保持指向手型时三轴空载力，N
contact_n: null    # 预期按压力阈值，N
limit_n: null      # 相对基线的三轴合力限制，N
absolute_n: null   # 含自重的原始合力限制，N
torque_nm: null    # 原始合力矩限制，Nm
settle_deg: null   # 关节到位误差，度
```

每个点含 7 个右臂角度，顺序与 arm 一致。接近段 2–60 点，单段最大关节变化不超过 8°。按压段 1–20 点，每步不超过 0.5°，各步最大关节变化之和不超过 4°。每步变化须大于两倍到位误差。软件角度上限不能替代指尖毫米行程和碰撞空间的逐点检查。必须实测指尖轨迹、接触方向、按钮行程、腕力延迟、超调和极限值。严禁根据可视化模型直接生成真机动作。使用原驱动相同位置指令编码，速度字段取 0.2。厂商消息注释与卡片文档的单位标注不同，现场须核验速度响应。

先在无人干涉的软质测试夹具上验证停机和短行程，再进行获准的实体按钮测试。只有现场确认标定完成且各项保护可用后才能设为 `commissioned: true` 并启用运动。完整流程不依赖公网，但依赖机载控制器、本体 DDS、底盘内部网络与本地 Agent Core。未提供断网后新发指令、遥控触发或恢复任务的功能。

## Master 验收记录

记录版本、站位标记、配置版本、目标、动作号、接触峰值、撤回结果、外部触发证据和现场监护人。以下实机项目尚待验证。

- [ ] 右手手型正确，左臂不动。关节、腕力、电源和底盘状态新鲜。
- [ ] 在测试夹具上确认按空能撤回，取消、受力异常和数据中断不再向前。核实实体急停独立有效。
- [ ] 在批准使用的电梯外呼键或门禁出门按钮上完成一次按压，现场核实对应灯或开关响应，手臂与面板脱离并收回。
- [ ] 在隔离夹具上验证断开外网后本地动作和查询结果，确认重连不重复执行。不要在接触状态下拔本体控制网线。
- [ ] 请 Master 预验收，记录测试环境及每次结果。模拟结果不可代替真机验收。
