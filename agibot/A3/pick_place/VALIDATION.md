# A3 抓取卡片离线预开发验证记录

基线：4eeaf8136e4432b7d49dd84f42343b71b45a0546；分支 feat/a3-pick-place。当前改动未提交，不将基线 SHA 当作已测试改动的提交号。

## 已实现

- 独立 pick_place 包，复用准备工程几何、common 四元数/schema、A3 节点上下文与既有测试替身。
- 回放 RGB-D 校验、深度采样、基座坐标转换与笛卡尔候选预览；明确 motion_ready=false。
- 显式模拟、状态、取消、请求幂等、启动批次和计划过期检查、失败阻断、模拟持物状态保留。
- 原驱动条件注册、默认禁用、driver.yaml 与 Dockerfile 打包路径。
- execute 默认拒绝硬件。新增的受监督入口只编排 bundle 中已有 mc_mode、arm_control、
  hand_control，并读取关节缓存；没有新增发布器，也不把关节跟踪当成物理抓取成功。

## 验证结果

新增 test_pick_place.py：16 项通过。覆盖几何已知点、输入格式/新鲜度/配准声明、重复目标、工作区、过期计划、失败/取消、幂等、schema、A3条件注册及打包。
离线 demo：simulation_completed，hardware_commands_sent=0，证据均标记 simulation_surrogate。

既有 test_device.py：286 项运行，最终 1 failure、2 errors、7 skipped，未全绿。两个 error 是 Windows SQLite 文件占用和缺少匹配 TTS 状态事件；原始基线同环境也复现。完整运行出现的转角模拟计时失败，在修改版与原始基线分别单独执行时均通过，疑似跨测试/计时干扰，未确认根因。原始基线另出现 relay heartbeat 和地图 cloud_sources 断言失败；不能因此宣称所有回归已通过。

本次修复了新卡片引入的注册清单、共享 nodes 上下文及 start 返回 state 的兼容问题，未修改旧地图、语音或行走逻辑来规避失败。

回归日志保存在 A3_WS/reports/，不建议将运行日志、旧基线副本或本机环境提交到 PR。离线卡片的 schema 快照见同目录 a3-grasp-card.schema.json。

## 环境和范围

本地测试使用 A3_WS 的 UV 环境，Pillow、NumPy 和 PyYAML 通过准备工程的 uv.lock 管理。A3 驱动镜像的 requirements.txt 声明了 NumPy 1.x 依赖，供离线 IK、碰撞和轨迹计算使用。基础镜像缺少满足约束的版本时，构建会安装 NumPy。离线测试使用 ROS 和传输替身。

已实现右臂受监督编排的离线单元测试，但尚未完成目标 A3 的 O10 手型标定、空手低速验收、
软轻物体抓取或视觉物理成功证据。当前不是完整真机抓取交付；后续需按 README 分级验收，
并由 master 与现场监督人员共同确认。

未创建提交、推送、PR、评论、镜像或机器人连接。

## 后续第四阶段

新增轨迹执行器的23项专项测试通过，抓取专项累计79项通过；经检查模拟路径及边界见 [STAGE4.md](STAGE4.md)。本文件上方原完整回归问题保留，未被本轮宣称修复。
