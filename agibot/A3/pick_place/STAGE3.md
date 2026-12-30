# 第三阶段：离线样本录制/回放与真实状态格式适配

状态：纯离线开发。没有连接机器人、启动ROS订阅或发送关节命令，真实 execute 仍固定拒绝。

## 1. 本次解决的问题

- 将 device.py 已有 O10 映射表和模型合并逻辑抽到纯模块 joint_model.py，原画布接口仍保留，不再在抓取包维护另一套手部规则。
- A3Model 默认使用与画布相同的“基础URDF + O10手部URDF”合并模型。基础文件里的旧hand_channel占位关节不再被默认当成真实手指。
- 当前合并模型包含63个关节坐标：51个独立状态，12个mimic推导值。63不等于63个独立驱动器。缺少腰、腿或另一只手状态时不默认填零。
- 新增原始JointState分组转换、样本打包、文件校验、虚拟时间回放和可选离线IK/代理碰撞检查。

## 2. 录制工具的含义与边界

本轮“录制”是保存已有输入文件，或通过 record_cached() 保存既有帧缓存与调用方提供的原始关节分组。工具不自己连机器人、不启动相机、不订阅VOP或状态话题。

当前缓存没有完整原生采集时序，原始关节缓存也不能独立证明五组状态同时采集。因此仍需要录制侧提供来源、单位、时间及标定信息，不把调用工具的当前时间替代采集时间。未来获准现场接入时再接真实采集器，本轮不声称已完成在线采集。

## 3. 样本格式

每个样本是一个目录，至少包含：

| 文件 | 内容 |
|---|---|
| rgb.jpg | 原RGB JPEG字节 |
| depth.zlib | 原A3深度契约字节：640×480、小端uint16、zlib |
| vop.json | 原VOP结果，需image_stamp、name/confidence/bbox |
| provenance.json | 相机身份、RGB/深度采集时间、配准/校正声明、字节SHA、标定版本 |
| profile.json | 对应分辨率的K、明确深度尺度、变换及物品/工位配置 |
| joints.json | 五组原始JointState消息及单位/时间元数据 |
| scene.json（可选） | 离线代理碰撞场景 |
| manifest.json（工具生成） | 文件长度、SHA、模型与映射代码指纹、来源标记 |

manifest 中 synthetic 明确表示合成数据；recorded_unverified 只表示用户提供的记录，不能证明来自真机。哈希用于完整性和版本一致性，不是来源真实性证明。

录制保留原始数据，不覆盖已有样本；只读入声明的文件，不把整个目录、账号文件或缓存递归打包。语义错误的输入也可被记录以保留故障证据，manifest会标记 semantic_validation=not_run；录制成功不等于数据已通过回放或模型检查。

## 4. 关节输入格式与单位

```json
{
  "schema": "a3.joints/1",
  "clock_domain": "unix",
  "groups": {
    "arm": {
      "unit": "rad",
      "captured_at_s": 100.0,
      "message": {"name": ["left_shoulder_pitch_joint"], "position": [0.0]}
    }
  }
}
```

此例只展示单组结构，不能直接通过完整性检查。实际需提供 arm、neck、waist、leg、hand 五组及全部独立关节。采集时间必须来自明确Unix时钟；当前离线校验要求各组时间差≤50毫秒，距离回放时刻≤0.5秒，这些不是已验证的现场指标。

| 输入 | 转换规则 |
|---|---|
| 身体/具名手部rad | 保持弧度，检查合并URDF限位 |
| deg | 明确声明后乘π/180，不能根据数值大小猜单位 |
| O10 count_4096 | 复用仓库每关节端点和反向表，将0..4096换算成对应URDF弧度 |
| velocity | 非空时必须同时声明rad/s、deg/s或count/s，按同一尺度与方向转换 |
| mimic | 只按合并URDF的source/multiplier/offset推导，拒绝独立篡改 |
| effort、其他字段 | 保留在原样本中，不将其解释为已验证力矩或触觉值 |

具名关节优先。支持仓库已有的O10厂商别名和left/right_hand_joint_0..9；hand_joint_0..19必须明确layout=left10_right10。身体通用索引名须显式提供aliases映射，不按顺序猜测。重复映射、越界编码、缺值、未知单位和不支持的手型会拒绝，而不是补零或夹紧。

如果position数组比name长，必须显式声明trailing_positions=unparsed_nonjoint；转换只消费具名值，尾部原字节/数字保留在样本里，不将其当手指角度，也不宣称已解析压力阵列。输出会报告忽略的数量。

**重要限制：**O10方向、端点与耦合规则来自当前仓库用于骨架显示的配置，尚未完成现场标定。输出始终包含 hardware_mapping_verified=false，不能直接用来证明抓力或真实手型准确。AgiHand不能套用O10规则。

## 5. 命令行使用

从正式仓根目录运行，仍使用A3_WS的UV环境：

```powershell
cd E:\projects\A3_WS\phanthymotus-driver-devel
$env:UV_CACHE_DIR = 'E:\projects\A3_WS\.uv-cache'
$env:PYTHONUTF8 = '1'

# 创建新的合成样本；目标目录不能已存在
uv run --offline --frozen --project .. python -m agibot.A3.pick_place.samples make-demo --output ..\reports\samples\my-demo

# 回放，保持原采集时间，使用显式虚拟回放时钟
uv run --offline --frozen --project .. python -m agibot.A3.pick_place.samples replay ..\reports\samples\my-demo

# 将已有的六类原始文件打成新样本，不触发任何采集连接
uv run --offline --frozen --project .. python -m agibot.A3.pick_place.samples record --source ..\reports\raw-case --output ..\reports\samples\case-001

# 可选离线IK与代理碰撞检查：需scene.json和明确的profile根/末端坐标
uv run --offline --frozen --project .. python -m agibot.A3.pick_place.samples replay ..\reports\samples\case-001 --check-motion --side right
```

退出码：0表示回放适配完成，不能代表物理取放成功；1表示格式、哈希、版本、单位或输入错误；2表示离线IK/碰撞检查拒绝。结果中的motion_ready仍为false。

回放不改写原采集时间，不把历史样本称为当前新鲜帧。当前模型或映射代码指纹变化时默认拒绝继续解释旧样本，先保留旧样本检查差异；如要用新版重新处理，应从原始文件另录一个新样本，不覆盖旧证据。

## 6. 卡片与模型接入

新增 normalize_joints 动作接收 joint_snapshot，输出合并URDF弧度、可用速度、mimic数量和映射来源。其joint_state可用于现有check_motion，卡片仍不拥有真实执行能力。

基础raw URDF在显式urdf参数下仍可用于比较，但默认模型改为合并O10；旧的51项hand_channel占位字典不能直接作为新模型完整状态。公共ArmChain后端会使用相同合并XML构建模型，避免公共IK与参考FK手部结构不同；本机仍未完成Pinocchio真实后端验证。

Dockerfile新增joint_model.py打包路径，原device.py对外常量与_a3_urdf_root接口保留，既有画布和测试可继续使用。

## 7. 测试与现场调试

```powershell
uv run --offline --frozen --project .. python -m unittest discover -s agibot/A3/tests -p 'test_pick_place*.py' -v
```

本阶段新增22项，抓取专项累计56项通过；原有模型/骨架显示、工具清单和启停回归52项中48项通过、4项跳过。覆盖正反向编码端点、角度与速度单位、别名、缺组、重复映射、尾部数据隔离、mimic一致性、真实文件录制/回放CLI、文件篡改、模型版本变更与检查拒绝退出码。

后续现场需由master确认：手型/固件、每组名称与单位、原生时钟域、O10通道方向及端点、mimic近似是否足够、相机配准与标定。先录静止样本对照遥控/App/官方反馈和画布，再离线检查误差；不能仅凭模型显示正确就开放关节执行。压力、力矩、持物与全mesh碰撞仍未验证。

验收记录继续区分离线软件通过、SDK接受、状态反馈和现场物理结果。当前没有机器人录制证据，不将合成样本写成真机验收。Git由用户自行提交。
