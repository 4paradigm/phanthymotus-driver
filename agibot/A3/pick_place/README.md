# A3 vision_pick_and_drop：检查、回放与受监督执行

卡片先用录制样本完成 RGB-D 定位、IK、代理碰撞和轨迹检查；默认只允许离线回放。
显式打开第二道配置锁后，右臂执行入口会编排现有 `mc_mode`、`arm_control`、
`hand_control` 卡片，并读取现有关节反馈。它不新增 ROS/DDS 发布器，也不修改这些依赖卡片。

## 当前能力

`preview`、`preview_cached` 和 `offline/prepare` 支持 `target_label`：传入 VOP 标准类别名，
唯一匹配时自动选择；无目标返回 `TARGET_NOT_FOUND`，多目标返回 `TARGET_AMBIGUOUS` 和候选。
调用方可附带 `target_id` 消歧；中文同义词、位置描述和用户追问由 Skill 处理。
离线 prepare 继续使用样本中已保存的同帧 VOP 数据，不会自动调用实时 VOP。

- `inspect`：启动批次、离线模式与能力边界。
- `preview`：校验带时间和版本的回放观察、深度数据和配置，返回基座坐标点与笛卡尔候选。
- `simulate`：明确请求后模拟各阶段；支持重复请求幂等、取消、失败阻断及模拟持物状态。
- `preview_cached`：读取新版 A3 缓存与 VOP 格式，使用离线采集来源元数据，不启动相机。
- `check_motion`：对当前候选做实际 URDF 的离线 IK 与采样代理碰撞检查，仍不可执行。
- `status`、`cancel`、`reset_simulation`：查询或管理模拟任务，不控制机器人。
- `execute`：仅接受已经 `offline/prepare(side=right)` 复核的同一 `trajectory_id`；
  还要求现场确认词、MOTION 就绪、实时右臂反馈和本机实测 O10Hand 开/软闭参数。
  默认 `hardware_execution_enabled=false`，因此部署离线卡片不会自动解锁动作。

输入支持 JSON 回放与既有 LatestFrameCache 两种路径；后者复用 cameras.py 的相机身份、JPEG尺寸、深度契约和声明，但不自动订阅或启动 ext_camera/VOP。采集时间和像素配准仍需记录元数据，不把接收时间或手填 registered=true 当成现场配准证据。

## 离线运行

从正式仓根目录执行，解释器使用 A3_WS 的 UV 环境：

```powershell
$env:UV_CACHE_DIR = 'E:\projects\A3_WS\.uv-cache'
uv run --offline --frozen --project E:/projects/A3_WS python -m agibot.A3.pick_place.demo
uv run --offline --frozen --project E:/projects/A3_WS python -m unittest discover -s agibot/A3/tests -p test_pick_place.py -v
```

demo 使用 3×3 合成深度与虚构工位，只用于算法和生命周期测试。输出始终为 offline 级别，最终 `simulation_completed` 不等于抓取成功。模拟证据来自时间替身，不来自相机或执行器。

观察格式参见 demo.fixture：深度为 zlib 压缩的小端 uint16/base64，配套分辨率、深度比例、已校正内参与相机到基座变换。检测框使用该深度分辨率下的整数像素边界。观察最长五秒，超期拒绝；这只是回放约束，不是已验证的现场时序指标。

preview 不解 IK、不检查机器人路径碰撞、不生成手指关节目标。`motion_ready=false` 与 `unchecked` 明确列出缺口。几何函数迁入自准备工程 src/a3_grasp_prep/geometry.py，四元数校验复用 common.control.rotation，卡片 schema/dispatch 复用 common.vendor_runtime；没有复制 RealMan 的安装坐标或夹爪协议。

## 卡片集成

config.yaml 的 `plugins.vision_pick_and_drop.enabled` 默认 false，真机执行开关也独立保持 false。
构建目录含 pick_place 包；不需要新端口或第二个 ROS 客户端。A3 bundle 只把已经创建的
`mc_mode`、`arm_control`、`hand_control` 实例注入本卡，依赖卡代码保持不变。

启用后可通过原 A3 tools/list 发现卡片；其动作是当前 A3 草案，尚未与其他型号的 grab_to/grab_by API 兼容。离线 simulate 不发物理 ACP 完成事件。execute 的完成只表示命令序列和关节跟踪完成，当前没有视觉闭环，不能据此宣称物体已抓住。

## 当前真机边界与后续工作

1. 本阶段仅右臂、固定工位、软轻物体和现场监护；开/软闭手型必须从目标 A3 实测，代码不猜数值。
2. 轨迹逐帧离线检查后按固定步长交给现有 arm_control；这仍是代理碰撞检查，不是在线避障。
3. cancel 只阻止后续卡片调用；正在执行的有界发送最多持续配置的保持窗口。物理急停是最终安全措施。
4. 关节反馈只能确认手臂跟踪，不能确认物体存在、滑落或放置成功。视觉复核闭环是下一阶段，不在本轮冒充完成。

执行结构、配置和分级验收见 [HARDWARE_COMPOSITION.md](HARDWARE_COMPOSITION.md)。

## 现场验收清单（本轮不执行）

与对应 A3 master 记录固件、手型、源码提交、镜像 digest、标定和物品规格。依次验收输入预检、空手低速运动与停止、单物品取放、变位置抓取和完整循环；取消覆盖接近、闭合、抬升、转移及释放前。

真机成功需目标抬起并保持、放入目标区且手退开后物品与手分离。遮挡返回不确定；持物故障不得自动张手、卸力或释放控制资源。现场保留物理急停；Started、tools/list、published 都不是物理完成证据。

提交按用户流程：用户 commit/push → 测试 PR → 用户评论 /request_bot_review → 使用真实 bot 镜像部署 → master 共同验收 → 老师验证后合入。此目录不包含自动 SSH、推送、PR、评论或部署脚本。

## 第二阶段开发

缓存输入、A3 URDF IK 与代理碰撞检查详见 [STAGE2.md](STAGE2.md)。公共 ArmChain 路径保留，但当前 Windows 实测采用显式 numpy_reference；两者不静默切换。

## 第三阶段：录制与关节状态

离线文件录制/回放、缓存录制钩子、原始JointState单位转换及合并O10模型见 [STAGE3.md](STAGE3.md)。当前默认模型含63坐标（51独立+12 mimic），替代旧手部占位模型。映射来自仓库配置，尚未现场标定；execute 默认关闭。

## 第四阶段：经检查的轨迹模拟

样本、IK、代理碰撞与带时间关节执行器已在离线管线串联，见 [STAGE4.md](STAGE4.md)。新入口是 pipeline CLI/库；旧 simulate 仍是兼容的阶段计时演示。真实 execute 仅通过配置门控开放，并复用现有卡片；尚未完成物理抓取验收。

## 推荐离线入口与现场准备

统一入口见 [OFFLINE_ENTRY.md](OFFLINE_ENTRY.md)；现场待确认项见 [MASTER_CHECKLIST.md](MASTER_CHECKLIST.md)，原始数据交付见 [CAPTURE_TEMPLATE.md](CAPTURE_TEMPLATE.md)。旧simulate为兼容演示，新检查链统一走offline操作。

## 固定桌面与低位起手

离线场景可以选有限桌板：在 pelvis_link 坐标系下给出桌板的 `table_box.min_m`、`table_box.max_m`，
以及掌心相对桌板顶面的正净空 `table_clearance_m`。约定基座 +X 朝向桌面，桌板近沿位于盒体的最小 X。
此配置替代旧的 `table_plane`。桌腿、柜体和书等物体仍使用 `boxes` 配置；需要在
`spheres` 里为手指、手腕和前臂提供覆盖，在 `margin_m` 里给出工位误差裕量。

有限桌板场景从记录的掌心起点生成 `table_entry`，保持起始腕姿态在桌沿外抬高手部。
该段逐点检查配置的碰撞球是否越过近沿。随后才规划接近目标；放置后追加
`table_exit` 返回高位，留在桌沿外。公开的 approach/retreat 阶段名称保持兼容，
轨迹的 `waypoint` 字段区分新增路径段。任一段不可达或碰撞时拒绝生成轨迹。
桌沿来源可以是已核验的固定工位或 D457 估计，当前卡片从场景配置读取桌板参数。

## 容器依赖与卡片启停

容器里的 Python 用 NumPy 计算离线 IK、碰撞和轨迹。A3 的 requirements.txt 声明了 NumPy 1.x 范围，避免强制升级到 NumPy 2。现有 pip 安装层会复用同一解释器能看到且满足范围的版本。宿主 Jazzy relay 里的 NumPy 不满足容器内的依赖。基础镜像缺少兼容版本时，构建会安装 NumPy，镜像体积随安装内容增加。

MCP start 返回 ready，stop 取消当前离线会话并返回 idle。需检查取消结果时使用对应的 status。再次 start 会建立新的会话批次，旧计划需要重新准备。
