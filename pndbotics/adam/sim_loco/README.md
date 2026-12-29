# Adam Pro 的 MuJoCo 停车验收

这套实验用当前检出的 Adam `loco` 卡片控制本机的 MuJoCo 模型。停车标准为**从定时期限或主动发起停止请求的时刻起，3 秒内骨盆在地面的最大平移不超过 5 cm**。模仿固件接口的 gRPC 服务只监听本机回环地址。现场固件的收步控制器和实际停车距离需要单独验证。

## 运行

在仓库根目录使用 Ubuntu 的 Python 3.10–3.12 环境。首次准备需访问 GitHub 和 PyPI。模型和策略放在 `~/.cache/pndbotics/adam-pro-loco`。可以用 `ADAM_LOCO_ASSETS` 指定另一个缓存目录。

```bash
cd pndbotics/adam/sim_loco
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python prepare.py
python lab.py check --json results.json
python test_braking.py
```

`check` 逐项打印测量值（米），并在任一运动或卡片契约检查失败时返回退出码 1。`python lab.py check --baseline --json baseline.json` 使用上一版的速度策略收步，在相同判据下重跑。相同的七项用例覆盖前进、后退、左右横移、左右转和行进中主动停止。主动停止发生在原定 3 秒动作的第 1 秒，其他移动持续 2 秒。`test_braking.py` 还覆盖刚刚越过 5 cm 后回到起点、停车早晚一个策略周期、同一机器人连续移动和停车。

有桌面时用 `python lab.py serve --viewer`，也可以用 `python lab.py serve` 查看终端位姿。在另一终端激活相同环境后执行以下命令。

```bash
python lab.py list
python lab.py move --vy 0.4 --duration 2
python lab.py stop
```

如需从同机测试画布调用，用 `python lab.py serve --viewer --canvas` 向共用主机网络的测试 Agent Core 注册。默认的本机 MCP 端口为 `18722`。

## 控制与计量

- 行走使用 PNDbotics 固定版本的 Adam Pro 模型及 Pro 配置引用的 ONNX 速度策略。速度、时长、运动时的位置和转角判据均沿用原实验。
- 收到零速度时，用仿真质心速度和脚底位置估计捕获点。捕获点接近支撑区域边缘或有脚在空中时，规划一次恢复落脚。每 5 ms 求解一次带接触力、摩擦和关节力矩约束的逆动力学问题。控制器给执行器下发关节力矩，MuJoCo 自行积分浮动基座和足底接触。下一条移动指令从当前关节状态恢复步态。
- 核对实际 MCP 请求、gRPC 速度应答和动作回调后，按记录的指令起止时间在物理时钟回放。每 1 ms 取一个骨盆位置，按从停车起点到各样本的平面欧氏距离取最大值，再与 0.050 m 比较。主动停止包含本机 HTTP 和 gRPC 的传递时间。报告另列停车后的转角、末段速度、全程姿态和指令期间的移动量。
- 该控制器读取仿真状态真值。本机 gRPC 服务、实验依赖和关节力矩控制代码只用于仿真。真机联调应先确认相应固件支持速度接口，再用现场位姿测量复核停车距离。[厂商 RL 接口](https://wiki.pndbotics.com/robot/grpc_interface_rl/)

模型与策略的固定提交在 `prepare.py` 中。[Adam Pro 场景](https://github.com/pndbotics/pnd_mujoco/tree/84873eb3c4afd584d468864ba41527a1c14fb688/pnd_robots/adam_pro) · [Pro 步态配置](https://github.com/pndbotics/pnd_rl_mjlab/blob/640b33a2654385cc723b826321b654c0e0af0140/deploy/deploy_real/configs/adam_pro_velocity_flat.yaml)
