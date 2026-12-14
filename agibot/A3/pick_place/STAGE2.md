> 版本更新：第三阶段已统一到合并O10模型（63坐标、51独立、12 mimic），关节输入与录制流程见 [STAGE3.md](STAGE3.md)。本文保留第二阶段开发与测试背景，旧基础URDF占位通道不再是默认模型。

# 第二阶段：A3 相机输入适配、IK 与碰撞离线检查

本阶段实现实际 A3 数据格式和真实 URDF 的离线算法，不连接机器人。`execute` 继续固定拒绝；所有检查结果的 `motion_ready` 都为 false。

## 1. 复用新版相机模块

`inputs.CachedInputs` 接收现有 A3Nodes 上下文，复用 `LatestFrameCache` 的 register/get、新鲜度与不可变字节帧，以及 `cameras.py` 的相机身份、JPEG尺寸、640×480深度契约和 motus.camera/1 声明。不创建 ROS 节点、DDS订阅、独立相机驱动，也不代替操作者启动 ext_camera。

流程：现有 ext_camera 生产帧 → 原缓存 → 配对读取 RGB/深度 → 验证录制来源 → 适配 VOP 的 name/confidence/bbox/image_stamp → 将检测框按已配准视图缩放到深度分辨率 → 复用第一阶段 preview。

缓存只提供接收年龄，不能证明采集同步。`preview_cached` 另外接收记录元数据，字段见 provenance.template.json：原始 RGB/深度字节 SHA-256、相机身份、采集时间、时钟域、配准视图与标定版本。VOP 需开启 publish_bbox；不把中心点当物体区域。两个流必须属于同一物理相机，深度须已配准到对应 RGB 视图。

当前以缓存年龄≤0.5秒、采集时间差≤30毫秒作为离线检查阈值；这些不是已验证的现场时序指标。默认声明中的规格 FOV 不等于实测内参，profile.K 必须明确对应640×480且经过校正的深度像素坐标。

**能力限制：**原相机缓存未保留完整原生采集时间，VOP也未原生发布上述全部来源字段。本阶段支持带元数据的离线样本适配，不声称无需改造即可直接实时插线使用。后续需在采集链保留时间和帧关联；缺少这些信息时明确拒绝，不根据到达时间编造同步。

离线回放历史样本时，可显式向 CachedInputs/插件注入记录时间的 clock；保留原采集时间，不把旧数据改成当前时间来假装新帧。自动化测试使用真实缓存类、真实JPEG编码、A3压缩深度和VOP字段，数据内容是合成样本，不是机器人实录。

## 2. A3 URDF 与 IK

`model.A3Model` 读取仓内 resource/a3_ultra.urdf，校验单根和关节类型，按 URDF origin/axis 与具名关节计算 FK。本版本根为 pelvis_link；每臂七个活动关节，目标末端为 left/right_hand_palm_Link。

要求完整具名关节快照，不将腰、腿和另一只手默认置零。测试使用明确标注的合成配置；真实 O10 原始张合等级不是弧度，不能未经映射直接传给 URDF 模型。本阶段尚未实现该硬件反馈映射。

两种显式后端：

- `numpy_reference`：使用实际 A3 URDF 的雅可比阻尼最小二乘参考求解；限制关节步长与迭代次数，检查位置/姿态残差和关节限位。Windows 上实际执行了非零目标 FK→IK 回环和不可达目标测试。
- `common`：复用 common.control.kinematics.ArmChain，固定实际 A3 关节链，并传入非操作关节状态。缺少 Pinocchio 时返回后端不可用，不静默转用参考求解器。

当前 Windows 安装最新 pin 的 cmeel-assimp 无匹配发行包；尝试旧版本会构建一组原生依赖，已停止该安装并撤销未成功安装的 dev 项。因此公共后端保留可调用适配与依赖失败测试，未宣称已在本机真实运行 Pinocchio。A3与IK是否可行的结论依据模型和接口，不以环境安装失败否定。

参考求解器属于离线数值验证，不等同于公共后端或控制器真机性能。tool位置和姿态必须描述同一URDF掌心末端；root_frame、tip_link须显式匹配。当前不自动推断工具偏移或转换任意外部基座。

## 3. 碰撞检查范围

`collision.ProxyCollision` 接收明确配置的 link局部球心/半径、自碰撞检查对、桌面平面、障碍AABB和裕量。先用完整关节状态计算每个代理的世界位置，再检查球对球、球对桌面与球对障碍。

路径检查沿关节插值采样，默认最大步长0.03rad，上限0.05rad，包含起点和终点；测试覆盖端点均无碰撞而中间碰撞。不把只有终点检查称作路径检查。

**检查只覆盖配置的代理和检查对。**URDF碰撞形状是mesh，当前没有加载这些mesh或验证代理包络。空self_pairs表示没有检查自碰撞对，不代表自碰撞已验证。手指接触、持物物体碰撞、未列入的身体部件、连续碰撞和真实环境变化不在本阶段保证内。

结果明确输出 sampled_sphere_proxies、proxy_links、self_pairs_checked、mesh_checked=false、continuous_collision_checked=false。即使 checks_passed=true，也不是全机器人无碰撞或真机执行许可。

## 4. 卡片接口

原有 preview/simulate/status/cancel 保持。新增：

| action | 输入 | 输出 |
|---|---|---|
| preview_cached | vop、provenance、profile、target_id、place_id | 原缓存生成的候选、camera_info、观察与计划ID |
| check_motion | plan_id、joint_state、scene、side、root_frame、tip_link；可选backend | 六阶段IK残差、采样代理碰撞与失败阶段 |

check_motion 串联 approach、grasp、lift、transfer、place、retreat；一个阶段不可达或碰撞即停止检查后续阶段。结果不改变硬件关闭状态，也不替代手型或接触控制。

## 5. 离线验证

正式仓根目录运行：

```powershell
$env:UV_CACHE_DIR = 'E:\projects\A3_WS\.uv-cache'
$env:PYTHONUTF8 = '1'
uv run --offline --frozen --project .. python -m unittest discover -s agibot/A3/tests -p 'test_pick_place*.py' -v
```

34项抓取专项测试通过：原16项加本阶段18项。另跑新版相机8项通过，工具清单/启停生命周期30项中26项通过、4项因可选依赖跳过。测试覆盖格式、来源、配对时差、错误目标、真实URDF正逆解、腰部构型、限位、不可达、平面/障碍/自碰撞代理、路径中间碰撞和六阶段检查。

上阶段完整286项A3回归存在基线也能复现或计时相关的未关闭问题，记录在 VALIDATION.md。本轮针对修改范围回归，不宣称全套已通过或先前问题已修复。

## 6. 下一阶段与现场验收

下一步需要补齐原生帧关联与录制工具、真实关节单位映射、标定与代理包络、真实执行器、手指配置及物理结果证据。master现场确认前不启用真实执行。将确认过的mesh/包络或更完整碰撞模型接入后，再验证覆盖与规划策略。

现场依次核验录制输入和已知空间点、空手低速路径与停止、抓起保持、放置释放、故障/遮挡及取消。保存固件、手型、源码commit、镜像digest、标定与模型版本、物品规格和对应证据。软件检查通过、代理无碰撞和物理成功分别记录。
