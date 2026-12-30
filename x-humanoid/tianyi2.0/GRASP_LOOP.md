# 天轶 2.0：IK 抵近 + 大模型选手型 + 灵巧手执行与复查

这份流程把“空间运动”和“抓握决策/执行”分开：

- **臂侧**：`armnavi` 通过 `ik`、`arm_servo` 完成抵近、精细推进、抬升/撤退；驱动不在本地重新做 IK。
- **决策侧**：多模态大模型在抵近完成后，结合臂载相机画面、深度/点云、物体可见结构（薄边、把手、可包覆侧壁、可托底面、重心/遮挡等）选择 `power / pinch / wide / support` 与力度档位，并写下简短 `rationale`。
- **手侧**：`eef_grasp` 只执行被选定的方案：`plan_grasp` 只读比较 → `prepare_grasp` 提交并预塑形 → `grasp` 分阶段闭合并返回反馈 → `check_grasp` 在抬升前/后只读复查 → `release` 显式释放。

`auto` 的宽度映射只是无 LLM 场景的回退建议，**不限制**大模型的选择；例如宽 6.5 cm 的杯沿可以选择 `pinch`，而不是被自动改成 `power`。

## 在 PhanthyMotus 里的挂载位置

这不是新增的独立服务，而是挂在原有的 `eef_grasp` 驱动卡上：

1. **驱动发现与启动**：`driver.yaml` 已声明 `tianyi2-driver`、`mcp_url` (`:15707/mcp`) 及 `eef_grasp` / `arm_servo` 卡。`main.py` 的 `TianyiDeviceBundle` 根据 `config.yaml` 的 `plugins.eef_grasp` 构造 `TianyiEefGraspPlugin`，并把它加入 `_plugins`；容器里的 `main.py` 用 `_start_registration()` 把 MCP URL 注册到 Agent Core `/api/mcp`，每 30 s 心跳。
2. **工具暴露**：Agent Core 连上 MCP 后调用 `tools/list`，取到 `_bundle.get_all_tools()` 中各插件的 `get_tool()`。`eef_grasp` 的 `inputSchema.x-action-params` 会被 Agent Core 拆成独立 LLM 函数（形如 `mcp__{mcp_id}__eef_grasp__plan_grasp` / `__prepare_grasp` / `__grasp` / `__check_grasp` / `__release`）；`plan_grasp` 与 `check_grasp` 标了 `readOnly: true`。这些函数经 MCP `tools/call` 回到 `main.py` 的 `_bundle.dispatch("eef_grasp", args)`，实际执行 [eef_grasp.py](eef_grasp.py) 的 `dispatch()`。
3. **画布/控制面**：PhanthyMotus Agent Core 侧的 ActuCore `armnavi` 与 `ik` 是另外两张进程内卡片（对应 `phanthymotus#546`）。画布连线：
   - `vop` 检测、`camera_depth` / 深度图、`camera_head` → `armnavi`；
   - `armnavi` 的 `control/eef` → `ik` 的 `control/eef`；`ik` 的 `state/eef` → `armnavi` 的 `state/eef`（闭环跟踪）；
   - `joints` 的 `sensor/skeleton` → `ik`；`arm_servo` 的 `urdf_topic` 让 `ik` 拉取 URDF；`ik` 的 `control/joint` → `arm_servo` 的 `control/joint`；
   - 一键 `pick` 场景才需要把 `armnavi` 的 `control/grasp` ↔ `eef_grasp` 的 `control/grasp`/`state/grasp` 互连；本文件的大模型分步流程由 Agent 直接通过 MCP 调用 `eef_grasp`，结果直接由工具返回值带出。
4. **跨域执行**：`arm_servo` 在 domain 42 订阅 `control/joint`，经 `ControlSink` 后在 domain 0 发布 `/arm/cmd_pos`；`eef_grasp` 在 domain 0 收发 Inspire 手 `/inspire_hand/ctrl/*` 与 `/inspire_hand/state/*`。domain 42 的 `/arm_servo/urdf`、`/eef_grasp/state` 等通过 `bridge_integration`/`socket_bridge` 与 Agent Core 互通。
5. **要让 LLM 真的按这个流程走**：需要在 PhanthyMotus 的项目提示词/技能中明确要求使用上述分步工具与 `confirmed_held` 分支，不要调用会提前固定手型的 `armnavi.pick`；并部署包含 ActuCore `armnavi`/`ik` 的 PhanthyMotus 版本。驱动改动在工作区，需重建/重启 `tianyi2` 驱动容器后，新工具才会出现在 Agent Core 的工具列表里。

## 与上游 armnavi 的关系

对应 upstream ActuCore `armnavi`（`phanthymotus#546`）：

- 它现有的 `pick` 是“一键闭环”：在调用开始时就接收固定 `grasp_type`，抵近完成后自动继续准备/推进/抓取/抬升，期间不会再询问大模型。
- 需要“大模型在抵近后介入”时，**不要用一次性 `pick` 包办全程**，而要用它已经提供的分步动作：
  `approach`（异步，完成后 ACP 返回 `handoff`）→（大模型决策）→ `eef_grasp.prepare_grasp` → `armnavi.align_and_insert` → `eef_grasp.grasp` →（成功后）`armnavi.retreat` → `eef_grasp.check_grasp`。
- `arm_servo` 默认 `dry_run: true`；实机启用前必须先完成速度/限位/相机/手型标定以及下列安全门禁验证。

## 工具调用顺序（Agent / LLM 侧）

1. **抵近（IK）**
   ```json
   {"tool":"armnavi","action":"approach","target":"bottle","arm":"auto"}
   ```
   等异步任务完成，取得 `handoff`（含 `target_position_base`、`tcp_pose_base`、`approach_dir_base`、`target_extent_m`、`arm` 等）。失败/取消则不要进入抓取。

2. **只读获取候选方案（不驱动手指）**
   ```json
   {"tool":"eef_grasp","action":"plan_grasp","side":"auto","handoff":<handoff>,"force_level":"gentle"}
   ```
   返回 `motus.grasp_plan/1`：四个候选的适用结构/注意事项、预塑形角、闭合角、推进参数。`auto_selected` 只是按宽度的回退建议。

3. **大模型判断并提交方案**
   
   观察相机画面/深度及物体结构，从候选中明确选出 `grasp_type` 与 `force_level`，并简述依据；调用：
   ```json
   {"tool":"eef_grasp","action":"prepare_grasp","side":"auto","handoff":<handoff>,
    "grasp_type":"pinch","force_level":"gentle","rationale":"杯沿薄且被杯身遮挡，两指捏取并轻柔闭合"}
   ```
   返回 `plan_id`、`preshape_angles` 与 `align_and_insert`。此刻手指已实际预塑形；`plan_id` 绑定本次手型、力度与 handoff 目标。若当前持物，`prepare_grasp` 会拒绝，避免张开正在夹持的手。

4. **IK 精细推进**
   以 `armnavi.align_and_insert` 执行上一步返回的推进参数（`arm` / `insert_depth_m` / `offset_tcp` / `rot_tcp`，以及需要时的 `refine_visual`）。该动作仍由 `armnavi → ik → arm_servo` 完成，不经过灵巧手指令。失败时先按上游安全流程后退/停止，不要继续闭合。

5. **执行抓握**
   ```json
   {"tool":"eef_grasp","action":"grasp","side":"auto","handoff":<handoff>,"wait_s":0.5}
   ```
   已提交方案时，`grasp_type`/`force_level` 可省略或传相同值：驱动会复用 `prepare_grasp` 已物理执行的方案；传不同手型/力度或不同 handoff 会返回 `grasp_plan_mismatch`，必须重新 `prepare_grasp`，不会把未预塑形的手型直接闭合。
   
   结果判断（供 LLM/编排代码分支）：
   - `confirmed_held == true` 且 `outcome == "held"`：可进入抬升；
   - `held == false` / `outcome == "empty"`：空抓，禁止直接抬升，按上层策略重试/调整；
   - `held == null` / `outcome in {"uncertain","no_feedback"}`：**未确认**，`confirmed_held == false`；驱动会保守保持 `hand_locked`，但调用方不得当成成功。

6. **仅在确认抓牢后抬升，并复查**
   ```json
   {"tool":"armnavi","action":"retreat","direction":"up"}
   ```
   抬升完成后再次只读检查：
   ```json
   {"tool":"eef_grasp","action":"check_grasp","side":"auto","handoff":<handoff>}
   ```
   如果最终 `confirmed_held != true`，说明途中滑脱或无法判定：不要声称搬运成功；按安全策略原地保持/重新放置/重试，避免在未确认时执行高速或大幅动作。

7. **释放**
   ```json
   {"tool":"eef_grasp","action":"release","side":"auto"}
   ```
   两段式先松四指再复位拇指，成功发布后清除该侧持物锁与已提交方案。

## 推荐的 Agent 提示词约束

- 抵近成功后先看结构再决定手型；不要只按宽度选 `auto`。给出所选 `grasp_type`、`force_level` 和 1–2 句可见结构依据。
- `pinch` 优先薄/小/局部可捏且轻的物体；`power` 优先有可包覆侧壁的瓶杯盒；`wide` 用于更宽但仍可被 Inspire 手包覆的物体；`support` 需要可承托的底部/侧面，不可把球形/易滚物当作托举成功。
- 必须按工具结果 `confirmed_held/outcome` 分支；`no_feedback/uncertain` 不是成功，不能自动抬升。
- 不要在一次任务中跳过 `prepare_grasp` 直接 `grasp`，也不要在持物时调用 `prepare_grasp` 或让 `hand/arm_gesture/servo` 抢手。

## 安全与限制

- `plan_grasp`、`check_grasp` 是只读动作，不发布手指命令；`prepare_grasp` 才会驱动预塑形，`grasp/hold` 闭合，`release` 张开。
- `eef_grasp` 现在用单 FIFO worker 串行执行 `control/grasp`，对每个 `req_id` 缓存完成 ack，重复在飞/已完成请求不会重复驱动硬件。
- `grasp` 的力度仍是闭合角偏置 + 反馈分类（估算系数），不是力控/触觉伺服；`confirmed_held` 只是基于现有位置/力矩阈值的确认，需在真机小物体上标定后再用于实际抓取。
- `arm_servo` 的重入基线、逐电机反馈新鲜度、看门狗保持后的 rebase，以及 `servo` 对离散 `arm/arm_gesture` 的互斥均已在驱动侧补强；仍沿用 `dry_run: true` 作为默认安全门槛。
