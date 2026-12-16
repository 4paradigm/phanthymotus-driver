# Elite Robots ArmCafe 驱动

千臂智能咖啡机（ArmCafe 云端 REST API）驱动，提供在线/忙碌状态监测、常驻饮品菜单发布、单/多杯下单制作（支持实时菜单下拉与艺术拉花上传）以及完整云端运维控制。

## 架构与配置

- **云端 REST 通道**：通过 HTTPS 访问 `https://coffee.qarmbot.cn/api`，支持登录缓存 Token、MD5 签名（`/order/place/create` 按文档不带 `sign`）、单台设备自动发现、菜单/设备查询、单杯与多杯合并下单以及异步轮询 `otdUUID` 至 `SUCCESS` 并通过 ACP 回调通知 Agent Core。
- **统一鉴权与 fail-closed 启动**：仅在 `coffee_state` 上声明共享 `configSchema`（`account`/`password` 必填，`wxmini_admin_token` 与 `price_password` 可选），避免四张卡片在前端出现各自独立的配置表单；填写一次后，`coffee_state`、`coffee_menu`、`coffee_maker` 与 `coffee_ops` 共用同一个后端 `CoffeeApiClient` 实例。驱动重启后四张卡片默认保持 `idle`，需先启动/配置 `coffee_state` 再启动其余卡片，任一卡片 `start` 均会强制校验登录态。
- **运维侧价格覆盖与密码保护**：`coffee_maker.make` 不接受调用方传入单价，默认自动采用实时菜单价格；如需临时覆盖饮品单价，需先在 `coffee_state` 中配置 `price_password`（或通过环境变量 `ARMCAFE_PRICE_PASSWORD` 注入，无默认密码、未配置时 fail-closed 拒绝改价），再由运维人员通过 `coffee_ops` 的 `set_price` / `clear_price` 校验密码后管理，并可通过 `prices_list` 查询当前生效的覆盖列表。
- **实时菜单下拉与艺术拉花**：`coffee_menu` 后台轮询或 `coffee_maker.menu` 刷新缓存后，`coffee_maker.make`（及 `coffee_ops.try_make`）的 Schema 自动根据内存缓存生成 `oneOf` 实时下拉菜单（`get_tools()` 零网络 I/O）。下单与试做支持直接传入 `flower` URL，或传入本地 `print_image_path` / `print_image_base64`（JPEG/PNG，`< 2MB`）自动上传至云端换取 URL。
- **全量云端运维 (`coffee_ops`)**：覆盖 `coffee.qarmbot.cn` 管理后台常用运维能力——设备启停运营/上下电/机械臂复位/故障恢复/多类清洗消毒/归零/单元门控（强制关门需 `confirm_force_close=true`）/迎宾配置/后台试做、物料查询/余量更新/初始化/增删、订单分页查询/杯次控制/备注/退款，以及拉花打印图库上传/查询/批量入库/启停/复制/删除。
- **制作互斥与 ACP 异步完成**：`coffee_maker.make` 与 `coffee_ops.try_make` 共用同一在途互斥锁并均声明 `x-completion`（`timeout = order_timeout_s + 30`，单次调用 `order_timeout_s` 不超过驱动配置上限），避免并发制作/运维冲突；停用卡片不会中断云端已提交任务的进度跟踪。

## 卡片列表（共 4 张）

| 卡片 | 类型 | 职责 |
| --- | --- | --- |
| `coffee_state` | sensor | 定期轮询 `/order/place/isBusy` 并发布在线/忙碌状态与当前订单摘要（全局账密配置入口） |
| `coffee_menu` | sensor | 常驻饮品菜单传感器，定期拉取 `/armbot/armCafe/makeConfig/queryList` 并发布在售饮品列表 |
| `coffee_maker` | actuator | 设备查询、菜单实时查询、单/多杯合并下单制作（支持实时菜单 `oneOf` 下拉与艺术拉花上传，ACP 异步完成）与订单/单杯进度查询 |
| `coffee_ops` | actuator | 全量云端运维控制：设备状态/启停/清洗/门控/迎宾/试做、物料余量管理、订单运维与退款、拉花打印图库管理、密码保护单价覆盖 |

## 镜像构建

`Dockerfile` 基于 `${ROS_BASE_IMAGE}` 单阶段构建，优先复用基础镜像自带的 PyYAML，仅拷贝 `common/` 与咖啡机驱动代码，无额外编译依赖。

## 运行单元测试

```bash
python3 -m pytest tests/test_elite_armcafe_driver.py tests/test_deploy_restart_policy.py -v
python3 -m pytest tests/test_dockerfile_copies.py -k elite_robots -v
python3 scripts/check_service_yml.py elite_robots/armcafe
```
