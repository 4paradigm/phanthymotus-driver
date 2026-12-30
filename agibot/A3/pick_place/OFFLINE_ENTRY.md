# 卡片统一离线入口

推荐使用卡片 `vision_pick_and_drop` 的 `action=offline`，复用现有样本、IK、代理碰撞与统一执行器。旧simulate仅保留阶段计时兼容，不作为经检查轨迹的验收入口。

## 配置

`plugins.vision_pick_and_drop.enabled`仍默认false。`sample_root`由操作者在配置中指定，仅允许读取该目录下简单名称的样本，不接受客户端传入任意绝对路径。

例如本地准备环境可使用 `E:/projects/A3_WS/reports/samples`，已有 `stage4-demo` 是合成样本。当前不启动真实A3 main.py或部署容器，仅通过测试或直接实例化插件验证。

## 操作顺序

| action | operation | 参数/结果 |
|---|---|---|
| offline | prepare | sample_id；side 可选 left 或 right，省略时用右臂。校验录制样本、IK、碰撞及时间轨迹 |
| offline | step | ticks=1..100；显式推进虚拟时间；首次step开始模拟 |
| offline | status | 返回任务、选用手臂、控制及持物状态和轨迹索引 |
| offline | cancel | 取消轨迹推进，有新鲜回环反馈时进入模拟保持 |
| offline | reset | 任务非运行状态时清理模拟对象；不发送张手指令 |

```python
from agibot.A3.pick_place import PickPlacePlugin

card = PickPlacePlugin({"sample_root": "E:/projects/A3_WS/reports/samples"})
print(card.dispatch("offline", {"operation": "prepare", "sample_id": "stage4-demo"}))
print(card.dispatch("offline", {"operation": "step", "ticks": 20}))
print(card.dispatch("offline", {"operation": "cancel"}))
print(card.dispatch("offline", {"operation": "status"}))
```

选左臂时在 prepare 中传入 `"side": "left"`。样本的 `profile.tip_link` 和碰撞配置须与所选手臂对应。
本地可以用 `python -m agibot.A3.pick_place.pipeline make-demo --side left --output <新样本目录>` 生成左臂合成样本。

普通status/cancel仍属于旧兼容路径，统一流程使用上表的offline操作。准备状态可以替换；正在运行或保留模拟保持时不能另起任务，旧模拟与新流程互斥。完成后重复step不会重启同一轨迹；运行中reset会拒绝。

step没有后台实时定时器，保持只在虚拟tick中演示。physical_stop_confirmed始终null，motion_ready始终false。
离线 prepare 不会自动开放硬件；execute 另受 `hardware_execution_enabled`、右臂限制、现场确认词、
现有卡片依赖、MOTION 状态、实测手型和起点关节误差共同门控。详见
[HARDWARE_COMPOSITION.md](HARDWARE_COMPOSITION.md)。

入口专项测试见 tests/test_pick_place_entry.py。本轮只运行新增入口6项和原相关16项回归，不重复全量测试；两组均通过。物理反馈、手指轨迹、真实制动与实际控制仲裁仍待现场确认与实现。
