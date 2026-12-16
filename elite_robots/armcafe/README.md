# Elite Robots ArmCafe 驱动

千臂智能咖啡机（ArmCafe 云端 REST API）驱动，提供在线/忙碌状态监测、常驻饮品菜单发布与单/多杯下单制作控制。

## 架构与配置

- **云端 REST 通道**：通过 HTTPS 访问 `https://coffee.qarmbot.cn/api`，支持登录缓存 Token、MD5 签名（`/order/place/create` 按文档不带 `sign`）、单台设备自动发现、菜单/设备查询、单杯与多杯合并下单以及异步轮询 `otdUUID` 至 `SUCCESS` 并通过 ACP 回调通知 Agent Core。
- **统一鉴权入口**：仅在 `coffee_state` 上声明共享 `configSchema`（`account`/`password` 必填），避免三张卡片在前端出现各自独立的配置表单；填写一次后，`coffee_state`、`coffee_menu` 与 `coffee_maker` 共用同一个后端 `CoffeeApiClient` 实例。未填写账密时保持 `idle`，任一卡片 `start` 均会强制校验登录态。
- **单单互斥**：同一时刻仅允许一笔制作订单在途，避免并发 `make` 覆盖订单追踪状态；停用 `coffee_maker` 卡片不会中断云端已提交订单的进度跟踪。

## 卡片列表（共 3 张）

| 卡片 | 类型 | 职责 |
| --- | --- | --- |
| `coffee_state` | sensor | 定期轮询 `/order/place/isBusy` 并发布在线/忙碌状态与当前订单摘要（全局账密配置入口） |
| `coffee_menu` | sensor | 常驻饮品菜单传感器，定期拉取 `/armbot/armCafe/makeConfig/queryList` 并发布在售饮品列表 |
| `coffee_maker` | actuator | 设备查询、菜单实时查询、单/多杯合并下单制作（ACP 异步完成）与订单/单杯进度查询 |

## 镜像构建

`Dockerfile` 基于 `${ROS_BASE_IMAGE}` 单阶段构建，优先复用基础镜像自带的 PyYAML，仅拷贝 `common/` 与咖啡机驱动代码，无额外编译依赖。

## 运行单元测试

```bash
python3 -m pytest tests/test_elite_armcafe_driver.py tests/test_deploy_restart_policy.py -v
python3 -m pytest tests/test_dockerfile_copies.py -k elite_robots -v
python3 scripts/check_service_yml.py elite_robots/armcafe
```
