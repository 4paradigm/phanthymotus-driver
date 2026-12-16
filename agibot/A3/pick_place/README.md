# A3 vision_pick_and_drop：离线预开发

当前实现可以验证回放输入、三维几何候选、卡片契约和模拟状态机。**没有 A3 实时执行适配，不是可执行抓取轨迹，不产生关节指令。**

## 当前能力

- `inspect`：启动批次、离线模式与能力边界。
- `preview`：校验带时间和版本的回放观察、深度数据和配置，返回基座坐标点与笛卡尔候选。
- `simulate`：明确请求后模拟各阶段；支持重复请求幂等、取消、失败阻断及模拟持物状态。
- `preview_cached`：读取新版 A3 缓存与 VOP 格式，使用离线采集来源元数据，不启动相机。
- `check_motion`：对当前候选做实际 URDF 的离线 IK 与采样代理碰撞检查，仍不可执行。
- `status`、`cancel`、`reset_simulation`：查询或管理模拟任务，不控制机器人。
- `execute`：固定返回 `HARDWARE_EXECUTION_UNAVAILABLE`，修改配置也不能开启硬件。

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

config.yaml 新增 `plugins.vision_pick_and_drop.enabled: false`。只在后续部署阶段按需启用该**离线**卡片，构建目录含 pick_place 包；不需要新端口或第二个 ROS 客户端。

启用后可通过原 A3 tools/list 发现卡片；其动作是当前 A3 草案，尚未与其他型号的 grab_to/grab_by API 兼容。simulate 只返回任务供 status 轮询，不发物理 ACP 完成事件，不交给 Agent 当作真实取放。默认关闭时不改变旧卡片清单。

## 后续硬件适配必须完成

1. 连接 ext_camera/VOP/反馈时保留实际来源、时间、分辨率、配准和标定版本，不依赖用户手填几何声明。
2. 复用 common/control/kinematics.py 的 ArmChain，适配 A3 运动链并检查残差；加入路径和自碰撞检查、手型配置。
3. 将现有后台固定目标发送改为单一可取消执行器，实际占用与直控卡共享资源；取消轨迹与持续保持分离。
4. 用真实反馈确认抓起、保持和手物分离，分别定义未知、失败与物理成功。模拟器不能直接换成发布器后宣称完成此阶段。

## 现场验收清单（本轮不执行）

与对应 A3 master 记录固件、手型、源码提交、镜像 digest、标定和物品规格。依次验收输入预检、空手低速运动与停止、单物品取放、变位置抓取和完整循环；取消覆盖接近、闭合、抬升、转移及释放前。

真机成功需目标抬起并保持、放入目标区且手退开后物品与手分离。遮挡返回不确定；持物故障不得自动张手、卸力或释放控制资源。现场保留物理急停；Started、tools/list、published 都不是物理完成证据。

提交按用户流程：用户 commit/push → 测试 PR → 用户评论 /request_bot_review → 使用真实 bot 镜像部署 → master 共同验收 → 老师验证后合入。此目录不包含自动 SSH、推送、PR、评论或部署脚本。

## 第二阶段开发

缓存输入、A3 URDF IK 与代理碰撞检查详见 [STAGE2.md](STAGE2.md)。公共 ArmChain 路径保留，但当前 Windows 实测采用显式 numpy_reference；两者不静默切换。

## 第三阶段：录制与关节状态

离线文件录制/回放、缓存录制钩子、原始JointState单位转换及合并O10模型见 [STAGE3.md](STAGE3.md)。当前默认模型含63坐标（51独立+12 mimic），替代旧手部占位模型。映射来自仓库配置，尚未现场标定；execute仍固定关闭。

## 第四阶段：经检查的轨迹模拟

样本、IK、代理碰撞与带时间关节执行器已在离线管线串联，见 [STAGE4.md](STAGE4.md)。新入口是 pipeline CLI/库；旧 simulate 仍是兼容的阶段计时演示。真实 execute 未开放，现有真实发布器及硬件仲裁尚未改造。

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
