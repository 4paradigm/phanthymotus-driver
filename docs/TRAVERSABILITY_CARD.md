# 可通行区域与负障碍检测（traversability）

实现与验收说明 · 2026-12-02 · 上游基线 `88933ab5` · 本地分支 `feat/common-traversability`

## 1. 层归属

perception 通用层。卡片消费标准深度流、同源标定与采集时刻的参考坐标，统一输出地形几何。本轮仅面向 AS2W，机型层负责提供输入和在 `main.py`、`config.yaml`、`driver.yaml` 注册。

## 2. 新增功能声明

独立订阅深度和相机信息、解码、拟合地面、判断坑洞／落差／悬空边缘／台阶并估计坡度。新增单工具 `traversability` 与 `/{ns}/traversability/last`。卸除 height、obstacle_monitor、region_presence、traffic_light、image_quality、navi 或 controlled_spatial 后，只要底层深度、标定和必要参考仍在，卡仍可工作。禁止调用其他卡的 MCP 工具或导入其功能模块。相机声明由驱动注册时注入或从同源元数据订阅获得。

## 3. 能力边界

v1 输出参考地面高程、坡度及四类地形事件，`traversable: []` 表示此版本没有生成区域。v2 把地面点投影到前方 0–4 m、0.1 m 分辨率的局部高程网格，标记 free／occupied／unknown，仅在连续 free 区域内生成简化凸多边形，避免跨越 unknown 或危险格。地形证据仅覆盖相机可观测范围。卡片不做正障碍分类或告警、路径规划、语义目标与区域在场、定位与建图，也不发运动指令。

## 4. 添加背景

平地上摆放的物体、画面里出现的人、地面突然下沉是三种不同的观测。机器人在坑沿和台阶前需要可定位的地形事件，供上层决策使用。现有正障碍卡和语义卡各自提供其他维度，已有目标测高工作提供了地面拟合参考。

| 相邻能力 | 查到的能力 | 本卡职责 |
| --- | --- | --- |
| [#542 obstacle_monitor](https://github.com/4paradigm/phanthymotus-driver/pull/542/files)，open | AS2W LiDAR 点云转扇区距离和近障碍状态 | 深度参考面及负障碍 |
| [#458 height](https://github.com/4paradigm/phanthymotus-driver/pull/458/files)，closed | `height_math.py` 解码并拟合地面，利用目标像素求目标离地高度 | 独立拟合地面并输出地形事件。该文件只作阅读参考 |
| [#511 region_presence](https://github.com/4paradigm/phanthymotus-driver/pull/511/files)，open | 目标匹配、数量、停留和取景引导 | 纯地形几何 |
| 导航／建图 | `unitree/as2w/controlled_spatial.py` 与 `slam_mapping.py` 涉及运动、地图及定位。相机声明接入见 [#345](https://github.com/4paradigm/phanthymotus-driver/pull/345) | 当前帧近场地形，无路线或全局地图 |

## 查重记录

2026-12-02 检查主仓 [PR 列表](https://github.com/4paradigm/phanthymotus-driver/pulls)、GitHub 全状态搜索、更新后的 `origin/main`、本地 Git 历史、`PM/prompts/G1-traversability-prompt.md` 和 `PM/idea-提交模板.md` 的 G1 条目。检索词包括 traversability、negative obstacle、terrain、cliff、ground plane、region_presence、traffic_light、depth-zlib、camera_info 和 controlled_spatial。全状态搜索覆盖 open、closed 和 merged。traversability、negative obstacle 和 cliff 查询未命中，索引范围不能证明不存在。部分查询遇到 API EOF。具体复用结论如下。

- **直接复用** · [已合并 #419](https://github.com/4paradigm/phanthymotus-driver/pull/419) 的深度传输契约，核对本地提交 `a4bf3b01` 和 `unitree/g1/device.py` 的编码。G1 编码用于核对通用契约。AS2W 可沿用 ROS 和 `COPY common/ /work/common/`，并显式安装 NumPy 与 TF2 Python 依赖。
- **适配复用** · `common/lifecycle.py` 的启停约定、`common/ros2_json_bridge.py` 的 JSON 消息形态及 `common/camera_info.py` 的 `motus.camera/1` 声明约定。任务提供的 `traffic_light` 包结构和 `payload_mass` action 风格作为接口基准，当前上游基线未找到这两个实现，逐项同构待核实。
- **相关 PR** · [#499](https://github.com/4paradigm/phanthymotus-driver/pull/499/files) 的 G1 RGB-D 与采集时刻机体外参、[#652](https://github.com/4paradigm/phanthymotus-driver/pull/652/files) 的深度源选择与标定都经代码核对，能提供输入能力。[#539](https://github.com/4paradigm/phanthymotus-driver/pull/539/files) 的代码用深度与标定给语义证据定位。[已合并 #10](https://github.com/4paradigm/phanthymotus-driver/pull/10/files) 提供 Go2 LiDAR 点云。这些能力与本卡共享传感器或几何步骤，均不作为本卡的运行依赖。
- **确需新增** · 本卡解码与拟合的独立实现、四类地形判据、跟踪确认、接口和测试。已有 G1 方案条目直接作为设计背景，本轮交付以本稿的单工具、命名空间和 v1／v2 划分为准。
- **待核实** · traffic_light 的真实源码、部分搜索结果及未取得的相关 PR diff、AS2W 现场可用的独立深度源、标定和采集时刻重力／外参。[飞书入职文档](https://jcnop3l9g2nw.feishu.cn/wiki/PtmbwUd60iqdokkvyp1cEJpdncd) 当前未读取到正文。

2026-12-02 补查 AS2W 目标变更。以同一 `88933ab5` 基线检查了 `unitree/as2w/multimedia.py`、`camera_specs.py`、`config.yaml` 及 Git 历史，并在上游 PR 列表按全部状态查询 AS2W depth、AS2W camera、AS2W traversability。开放的 [#373](https://github.com/4paradigm/phanthymotus-driver/pull/373/files) 代码与测试仍声明 JPEG。在 [#361](https://github.com/4paradigm/phanthymotus-driver/pull/361/files) 的按文件名过滤中未取得相机代码，能力待核实。已合并的 [#525](https://github.com/4paradigm/phanthymotus-driver/pull/525/files) 实现天怡腕部 RGB-D，证实通用深度格式的另一实现。上述证据支持适配复用 AS2W 驱动打包与注册入口，原样沿用本卡通用算法。AS2W traversability 查询未命中。AS2W 的兼容深度发布者及真机标定仍待确认。

## 输入与坐标

1. 深度订阅默认 `/{ns}/camera/depth`，`BEST_EFFORT`、`KEEP_LAST`、队列深度 1。同源 `camera_info` 订阅也用 `BEST_EFFORT`，首选由驱动声明明确绑定的话题，默认候选为 `/{ns}/camera/depth/camera_info`。ROS 消息为 `CompressedImage`，流格式为 `image/depth-zlib`，兼容的 ROS 消息格式串为 `16UC1; compressedDepth zlib`。仅接受单个完整的 zlib 数据流，将最大解压输出限制为 614,401 字节用于检测超限。要求恰为 614,400 字节，无尾随数据、无截断。按 `<u2` 解码为 480×640，除以 1000 转米。保留 raw==0 的无回波掩码，和超量程掩码分开。
2. 按深度 topic、来源和帧匹配 640×480 的相机声明或 CameraInfo。优先读已整流深度的有效 K（CameraInfo 明确给出整流投影时用对应投影内参）。仅有同尺寸水平和垂直 FOV 时，分别用 `fx=(width/2)/tan(hfov/2)`、`fy=(height/2)/tan(vfov/2)`。声明明确为居中且整流的针孔图才用像素中心 `((width-1)/2,(height-1)/2)`，已有经声明的主点优先。不得由一个 FOV 推另一个，也不得借用 RGB 标定或默认为已整流。无可用内参返回 `no_intrinsics`。
3. 从 `r=((u-cx)/fx,(v-cy)/fy,1)` 和轴向深度 D 得光学点 `D*r`。按采集 stamp 取 TF 到 `base_link`，并用同时刻有效重力方向约束平面。已校验的静态安装与明确的水平机体参考可提供重力方向。TF 缺失时，用已知光学轴约定 `(Z,-X,-Y)` 归一到相机自身原点和轴的 `camera_link`，在 status 标记 `extrinsics_missing=true`。该降级仍需可信的相机系重力参考。无重力参考返回 `no_ground_reference`，不以拟合面反推重力来通过自身约束。
4. 输出系 +X 向前、+Y 向左、+Z 向上。方位 `atan2(y,x)`，斜距 `norm(p)`，角度为度。平面 `n·p+d=0`，法向朝上。高程为地面平面在输出系 Z 轴上的交点 `-d/n_z`，相机降级时参考原点为相机。计算 `a=-n_x/n_z, b=-n_y/n_z`，`pitch=atan(a)`、`roll=atan(b)`，分别表示前向、左向上升为正。最大坡度 `atan(hypot(a,b))`，方位指向最陡上坡，水平时为 0°。坡度按所报输出系计算，降级时是相机系相对量。

## 算法判定式与伪代码

拟合采用限额 RANSAC 后对内点做一次最小二乘精化。保留空间均匀采样以免狭小条带支撑平面。模型比较按内点数、RMS、固定采样顺序决胜。下面新增的算法常量为评审值，合成测试需要覆盖临界值。

```text
D, no_return, out_of_range ← decode(payload)
检查内参，取得输出坐标变换与参考重力
valid ← 非零且 D ≤ max_range_m
P ← 反投影 valid 点并变换至输出系
S ← 图像底部 160 行中的有效点，以 2 像素网格采样
若 |S| < min_ground_points 则先按 reason 表判 too_far，否则无地面参考
最多 64 次 RANSAC，候选由三个非共线点确定
    只保留法向和重力反向夹角 ≤ 15° 的候选
    内点为绝对正交残差 ≤ 0.04 m 的采样点
对最高支持候选的内点精化，重新计算残差、内点率和角度
若精化后内点率 < 0.6 或 RMS > 0.03 m 或角度超限，则 no_ground_reference
令 E(u,v) 为同一像素射线与参考平面的预计轴向深度
仅在 E 有正向交点且 E ≤ max_range_m 的 ROI 观测地面证据
分类顺序 step → drop → pit → edge，同一断面证据只归一类
```

对近处至远处进行扫描，以 `D-E` 表示轴向残差。宽度使用边界像素在预测参考面上的横向跨度（沿断面切向投影），位置取近端边界的中点，pit 取临近可见地面的前沿。所有候选都须有邻近有效参考地面。连续证据至少 3 个相邻像素，地面邻域要求 `|D−E|≤0.04 m` 且相邻残差差 `≤0.03 m`。

| 类型 | 判定式 |
| --- | --- |
| `step` | 在参考面之外拟合第二片连续、可见的下层地面。两面法向夹角 ≤5°，第二面 RMS ≤0.03 m，支持点至少 100 个（同一采样密度）。边界两侧相邻且层间的带符号铅垂高差 `H=Z_near−Z_far` 在 0.05–0.30 m（含端点）。同断面也满足 drop 时优先 step。v1 处理下台阶 |
| `drop` | 纵向同一列取紧邻的近地面行和远侧有效回波行。近侧 `abs(Dnear−Enear)≤0.04 m`，远侧 `(Dfar−Efar)−(Dnear−Enear)≥0.15 m`，且远点位于参考面下方。横向合并相邻触发行。高差是垂直分量，从远点到同水平位置参考面的距离测得 |
| `pit` | 在参考面内部找连续零回波带，预测横向宽度 ≥0.08 m，两侧邻域满足地面连续性且远侧能重新观测到参考面。超量程值与出画面区域均不算零回波证据。仅从缺测推定坑洞候选 |
| `edge` | 多列共同出现一条连续近地面终止线，其后沿预测深度增大的射线连续零回波（至少 3 行），无可信的远端参考面闭合，横向宽度 ≥0.10 m。用 E 约束几何范围，零回波本身不提供更远的实测深度。视场边界截断和超量程无证据时归 unknown |

记录 `height_delta_m` 为近面减远面，pit／edge 缺测时为 `null`。置信度取地面内点率乘以区域内满足该类判定的有效证据比例，截到 [0,1]。无深度支持的 pit／edge 上限 0.7，分值代表几何证据强度。并列候选按 kind、方位和距离排序。对凸多边形为空的 v1，调用方不得把空列表用作允许通行的依据。

## 工具、状态与时序

在 Agent Core 中按可调用工具类型 `actuator` 注册，便于将四个 action 展开为独立调用。画布生命周期的 `start` 确认返回 `state: ready`，`stop` 返回 `state: idle`。卡片行为限于采集、检测与发布结果。

| action | 入参 | 回包与行为 |
| --- | --- | --- |
| `scan` | 仅 action | 同步处理最新的一帧，返回结果对象，可在 watch 活动期间调用且不推进确认计数 |
| `watch` | action、可选正整数 `interval_ms`（默认 500） | 返回 watch 控制回包并按间隔发布结果至 `/{ns}/traversability/last`，格式 `data/json`。重复调用更新间隔，仅保留一个任务 |
| `stop` | 仅 action | 幂等停 watch、清理跟踪并撤销待发结果。卡仍运行时可 scan。响应另带框架 watch 停止确认 `state: "idle"` |
| `status` | 仅 action | 读有效配置、运行状态、监视状态、健康、外参缺失和最近一次处理摘要。即使卡停运仍可返回状态 |

拒绝未知 action、额外字段或非法 interval，走工具协议参数错误。卡运行与 watch 活动分别记录。采用快照和单调时钟计算接收年龄，草案默认 1.5 s 上限。结果 `stamp` 为深度 header 的采集时间（秒）。失败回包只含 `ok:false`、`reason`，没有测量值，也不重发上一帧的几何。

watch 每周期最多处理一个新采集帧。用采集 stamp 和本地接收序号去重，拒绝已处理的重复或倒序采集时间。只对同输出系、同类且方位／斜距平面上的近似距离 ≤0.20 m 的候选做一对一最近邻匹配。连续 3 个成功处理的新帧匹配才发布，已确认事件连续漏检 5 个成功新帧才撤销，中间携带最近一次观测的事件数值。坏帧或过期发布失败结果并清空跟踪，禁止把断流计为消失帧。输出系、标定或来源改变时清空状态。停用／停止后通过生命周期代次取消旧任务发布。重复帧不推进计数。

### reason code

按下表顺序检查，给出第一个可确定的失败。

| reason | 触发条件 |
| --- | --- |
| `not_running` | 卡未启用、节点未启动或已销毁时调用 scan／watch |
| `no_depth` | 卡已运行且尚无任何深度帧 |
| `stale_stream` | 最近一帧的接收年龄超过时限 |
| `bad_depth_format` | 格式、zlib 数据、尺寸或数据流完整性验证失败 |
| `no_intrinsics` | 缺少与该深度源匹配的有效内参 |
| `too_far` | 下 1/3 的有效非零样本原本足够，量程剔除后低于最小拟合点数，且该区全部非零样本均超量程 |
| `no_ground_reference` | 无可信重力、有效点不足、所有 RANSAC 候选退化、拟合未通过角度／内点率／RMS 门限。几何拟合失败的验收用此码 |
| `degenerate_plane` | 已通过拟合门限，但转换后的平面不可用于输出，如 `abs(n_z)<1e-6` 无可报告的 Z 轴交点。无测量值 |

v1 暂不开放栅格分辨率配置。配置默认值见同一工作区的 `common/traversability/schemas.py`。后续 `config.yaml` 和 `configSchema` 应逐项一致。配置 `depth_topic` 默认模板在注册时按 namespace 展开。物理阈值均为有限正值，内点率在 (0,1]，步高最小值不得超过最大值，采样点数和帧数须为正整数。

## Mock 验收

`geometry.py` 零 ROS 依赖。用射线与已知几何求交生成 640×480 深度，平地、0.30 m 宽坑、0.25 m 落差、悬空边缘、0.12 m 下台阶各至少 10 帧。落差场景只给有限的下层回波以区分完整下台阶。用不同事件方位／距离、传感噪声和零值覆盖，不把同一静帧复制成 10 帧。

- 基准平地无事件。四个带标注基准帧分别命中对应类，距离相对误差 <20%，非零方位角相对误差 <20%，正前方改用绝对误差 <2°。扩展样本按场景计算四类各 ≥90% 召回、平地误报帧 ≤10%。
- 地面拟合失败用例 100% 为 `no_ground_reference`，回包无测量值。另测错误尺寸、缺内参、正回波超量程及已通过拟合但输出退化的不同错误码。
- 单帧 CPU 目标 ≤30 ms。固定随机种子和 CPU 环境，预热 20 帧后，记录每场景至少 100 次、包含解码至结果组装的最大值、p50、p95、CPU／Python／NumPy 版本。以实测最大值判断 ≤30 ms。
- 本地 fake ROS 测 BEST_EFFORT、生命周期、失败原因、重复帧、3 帧发布／5 帧撤销，独立性和打包测试测 AS2W 的 `main.py` 注册、config／driver 一致、默认关闭。

合成测试实测：每类 10 帧，平地 0 帧误报，四类各 10 帧命中且满足位置误差要求。Intel i7-14650HX、Python 3.13.5、NumPy 2.1.3 上，五类各预热 20 帧、计时 100 帧，单帧最大 24.10 ms。数据由合成场景生成。

## AS2W 部署输入

使用现有 `unitree/as2w` 驱动镜像。构建上下文已有 `common/`，增补 `python3-numpy` 和 ROS Humble `tf2_ros_py` 依赖。默认 `plugins.traversability.enabled: false`。启用前确认以下输入：

- `depth_topic` 指向实际的 640×480 压缩深度流。卡订阅其 `/camera_info` 子话题，或按相机声明中绑定的 `camera_info_topic` 读取，按深度光学 frame 和时间匹配内参。也可通过 AS2W 配置顶层的 `traversability_camera_info` 列表注入标定声明。每条采用 `motus.camera/1`，包括 `id`、`topic`、`format: image/depth-zlib`、`width`、`height`、`distortion_model: pinhole` 和非 `unknown` 的 `source`，并用 `frame_id` 与 `rectified: true` 约束采集帧。标定可用同源 K，或提供双轴半视场角 `half_fov_rad`、`half_fov_v_rad` 及 `cx`／`cy`。经过验证的居中投影可显式标为 `centered: true`。
- `gravity_frame` 留空时不假定重力方向。部署方设置一个经独立确认 +Z 与重力反向的 TF frame，确保 TF 能按深度采集时间关联到光学系或 `base_link`。仅在能保证机体参考水平的固定工况中，可显式指定 `base_link`。按采集时间缺失或未校准时会拒绝报告。
- AS2W 基线的 `CameraPlugin` 经 Unitree videohub 发布 `/{ns}/camera/front` 的 1920×1080 JPEG。现有 `plugins.camera.camera_info` 描述该 RGB 镜头，独立深度源与对应标定需由部署方接入。只启用本卡而没有深度发布者时，`scan` 返回 `no_depth`。

## 真机验收

尚未部署、尚未真机验收。真机检查命名空间、实际 QoS、同源 640×480 内参、坐标变换和重力对齐，记录地面及四类场景的原始帧、测量真值、延迟和退化行为。v1 依赖视场与测量距离，无法覆盖脚底盲区。已知限制包括远距离深度稀疏、透明／镜面、强光、地面反光，单帧零回波可由材质导致。需要验证误报并记录可观测范围。

## 共享源码和镜像影响

`common/traversability/` 是新卡的完整实现。包标记 `__init__.py` 确立模块边界，`geometry.py` 提供可离线验证的几何计算，`processor.py` 处理标定和事件跟踪，`schemas.py` 定义配置与输出契约，`_ros_lifecycle.py` 封装 ROS 订阅及采集时刻 TF，`plugin.py` 负责工具分发与发布。其他驱动复制共享目录时会带上这些源码，目前仅 AS2W 在启用该卡时导入它们。NumPy 和 TF2 的安装范围是 AS2W 镜像。

AS2W 的依赖安装层记录安装前的软件包状态，以及同一层安装和清理前后的非压缩文件系统占用变化。该状态取自 AS2W 安装这些依赖之前的运行阶段，包含基础镜像和先前构建层。依赖层增量与仓库中的压缩镜像大小是不同指标。根据 [b467489 的构建结果](https://github.com/4paradigm/phanthymotus-driver/pull/658#issuecomment-7460844464)对应的 ARM64 镜像 manifest 和构建历史，新增依赖层为 **222,122 字节压缩体积**。目标镜像的压缩层合计 **377,534,417 字节**，比 [AS2W #542 镜像](https://github.com/4paradigm/phanthymotus-driver/pull/542#issuecomment-6906804512)的 377,218,028 字节多 **316,389 字节**。两者来自不同 PR，整镜像差值也包含其他层变化。非压缩文件系统增量及安装前包状态仍需构建后台完整日志确认。

## 交付状态

[实现 PR #658](https://github.com/4paradigm/phanthymotus-driver/pull/658) 的提交 `b467489` 已通过线上构建。对应镜像为 `bj-warehouse.tencentcloudcr.com/phanthy-motus/drivers/unitree/as2w:release.261206.a496853`。部署指引见构建结果。镜像 manifest digest 为 `sha256:87021e5f81c119938337d3d7669114af5c3926afca51c1bf555bf08b6eb0eefc`。后续生命周期和配置修订的线上构建与真机验收仍待完成。
