# Elite Robots ArmCafe 驱动

千臂智能咖啡机（ArmCafe 云端 REST API）驱动，提供在线/忙碌状态监测、常驻饮品菜单发布、单/多杯下单制作（支持实时菜单提示与艺术拉花上传）以及完整云端运维控制。

## 架构与模块

- `coffee_client.py`：线程安全的云端 REST 客户端，负责登录缓存 Token、MD5 签名（`/order/place/create` 按文档不带 `sign`）、单台设备自动发现、多格式菜单/设备查询、拉花图上传（含路径白名单校验）及管理后台全量运维接口。
- `coffee_schemas.py`：4 张卡片的 Schema 定义与实时菜单提示构造（`coffee_state` / `coffee_menu` / `coffee_maker` / `coffee_ops`）。
- `coffee_ops.py`：`coffee_ops` 运维动作分发、高危运维口令校验（`ops_password`）与硬件动作原子互斥门控。
- `coffee_plugin.py`：插件生命周期、状态/菜单后台轮询与 ROS2 发布、在途订单/硬件动作原子互斥锁、`make`/`try_make` 异步轮询（容忍瞬时云端异常直至超时）与 ACP 完成上报。

## 核心配置与安全机制

- **统一鉴权与 fail-closed 启动**：仅在 `coffee_state` 上声明共享 `configSchema`（`account`/`password` 可由表单或宿主机环境变量 `ARMCAFE_ACCOUNT`/`ARMCAFE_PASSWORD` 提供，不放入 JSON Schema `required` 以避免阻塞纯环境变量部署；`corp_uuid`、`wxmini_admin_token`、`equipment_id`、`lang`、`price_overrides_json`、`ops_password` 均为可选），避免 4 张卡片在前端出现各自独立的配置表单；填写一次后 4 张卡片共用同一个 `CoffeeApiClient` 实例。空白字符串表单重放（`""` 或 `equipment_id=0`）不会误清空已通过环境变量或先前配置生效的凭据、口令与单价覆盖规则。驱动重启后 4 张卡片默认保持 `idle`，任一卡片 `start` 均会强制校验登录态。
- **`base_url` 仅环境变量注入且强制 HTTPS**：云端 API 根地址不暴露在 `configSchema`、`config.yaml` 或运行时 `config`/`start` 参数中，仅允许通过宿主机环境变量 `ARMCAFE_API_BASE_URL` 覆盖（默认 `https://coffee.qarmbot.cn/api`），且必须以 `https://` 开头；避免画布配置被改写到任意地址或明文 HTTP 导致凭据外泄。
- **仅画布/运维配置单价覆盖（涉及营收）**：`coffee_maker.make` 不接受调用方传入单价，且 `coffee_ops` 不再暴露可由 LLM 调用的改价动作（无 `price_password` / `set_price` / `clear_price`）；单价覆盖仅通过 `coffee_state` 的 `configSchema` 字段 `price_overrides_json`（标记 `x-sensitive: true`，避免随方案打包带出到其他站点）或宿主机环境变量 `ARMCAFE_PRICE_OVERRIDES_JSON` 配置，格式为 `{"饮品名称或makeConfigId": 非负有限单价}`（最多两位小数，拒绝小于 `0.01` 的非零小数以免静默四舍五入为免费下单），设为 `"{}"` 清空覆盖、留空 `""` 保持当前配置不变。**注意**：该配置直接修改发往云端的 `price`/`totalPrice`（若云端信任客户端金额，设置如 `0.01` 将按该价格计费），属于营收敏感项，请谨慎配置。若云端菜单未返回有效单价且未配置单价覆盖，下单将 fail-closed 拒绝而不会默认按 `0.0` 下单；`ops_password` 与 `price_overrides_json` 仅允许通过 `config` 写入，禁止在 `start` 中传入。`coffee_ops.prices_list` 仅提供只读查询。
- **实时菜单下拉提示与艺术拉花上传安全**：`coffee_menu` 后台轮询或 `coffee_maker.menu` 刷新缓存后，`coffee_maker.make` 与 `coffee_ops.try_make` 的 Schema 自动根据内存缓存生成 `examples` 与 `anyOf: [{"oneOf": ...}, {"type": ...}]`（`get_tools()` 零网络 I/O），既给前端/LLM 提供实时菜单选项提示，也不拒绝刚上架的新饮品。下单与试做支持直接传入 `flower` URL，或传入 `print_image_base64` / `print_image_path`（JPEG/PNG，`< 2MB`）自动上传换取 URL；其中 `print_image_path` 严格限制在允许目录内（优先 `ARMCAFE_UPLOAD_DIR` / `coffee.upload_dir`，默认仅允许专用上传子目录 `<tempdir>/armcafe_uploads` / `/tmp/armcafe_uploads`），防止路径穿越或误读 `/tmp` 下其他文件。
- **全量云端运维 (`coffee_ops`) 与操作者口令门控 (`ops_password`)**：`coffee_ops` 声明 `x-is-dangerous: true`，覆盖 `coffee.qarmbot.cn` 管理后台常用运维能力——设备启停运营/上下电/机械臂复位/故障恢复/多类清洗消毒/归零/单元门控/迎宾配置/后台试做、物料查询/余量更新/初始化/增删、订单分页查询/杯次控制/备注/退款、拉花图库管理以及只读单价覆盖查询。
  - **高危运维口令校验（fail-closed）**：涉及断电、停运、机械臂运动、强制关门、破坏性写入/删除或资金退款的动作（`operate` 中的 `poweroff`/`armreset`/`turnOff`，以及 `zero_init`、`unit_door(close)`、`material_init`、`material_save`、`material_delete`、`order_refund`、`print_image_delete`、`print_images_batch_delete`）必须传入由操作者现场提供的 `ops_password`，服务端使用恒定时间比对（`hmac.compare_digest`）校验宿主机环境变量 `ARMCAFE_OPS_PASSWORD` 或 `coffee_state` 配置中的 `ops_password`；未配置口令时上述高危操作默认全部禁用。
  - **硬件动作原子互斥**：同步硬件运维操作（`operate`、`zero_init`、`unit_door`、`pump_clean`）通过 `CoffeePlugin.acquire_hardware_op()` 在整个云端调用期间原子持有在途制作互斥锁，彻底消除 check-then-act 并发竞态，确保与 `coffee_maker.make` / `coffee_ops.try_make` 严格串行互斥。
- **ACP 异步完成与瞬时故障容忍**：`coffee_maker.make` 与 `coffee_ops.try_make` 均声明 `x-completion`（`timeout = order_timeout_s + 30`，单次调用 `order_timeout_s` 不超过驱动配置上限）。
  - `make` 轮询单杯状态时遇到瞬时网络抖动或云端 5xx 不会立即失败释放锁，而是持续重试直至状态收敛或超过 `order_timeout_s`。
  - `try_make` 必须先观测到设备进入忙碌态（`busy=true`，如 `423`）再回到空闲态（`idle=true`，`200`）才上报 `completed`（同样容忍轮询期间瞬时云端异常直至超时）；若直至超时始终未进入忙碌态，则上报 `error` 而不会提前误判完成。
  - 制作失败、超时、不可重试的云端 4xx 错误或设备异常码（如缺料 `406`、离线 `410`、未开启运营 `415` 等）快速上报 `error` 并释放互斥锁；驱动进程退出（`stop()`）时中止本地轮询并上报 `cancelled`。卡片级 `dispatch("stop")` 仅停用对应卡片，不会中断云端已提交任务的进度跟踪。

## 卡片列表（共 4 张）

| 卡片 | 类型 | 职责 |
| --- | --- | --- |
| `coffee_state` | sensor | 定期轮询 `/order/place/isBusy` 并发布在线/忙碌状态与当前订单摘要（全局账密、高危运维口令与单价覆盖配置入口） |
| `coffee_menu` | sensor | 常驻饮品菜单传感器，定期拉取 `/armbot/armCafe/makeConfig/queryList` 并发布在售饮品列表 |
| `coffee_maker` | actuator | 设备查询、菜单实时查询、单/多杯合并下单制作（支持实时菜单提示与艺术拉花上传，ACP 异步完成）与订单/单杯进度查询 |
| `coffee_ops` | actuator | 全量云端运维控制（`x-is-dangerous: true`）：设备状态/启停/清洗/门控/迎宾/试做、物料管理、订单运维与退款、拉花打印图库管理、只读单价覆盖查询（高危动作需 `ops_password`） |

## 镜像构建

`Dockerfile` 基于 `${ROS_BASE_IMAGE}` 单阶段构建，直接复用基础镜像自带的 Python 与 PyYAML 运行环境，不引入 `requirements.txt` 或额外 `pip`/`apt` 安装步骤，仅拷贝 `common/` 与咖啡机驱动文件。

## 运行单元测试与契约校验

```bash
# 本驱动单元测试
python3 -B -m pytest tests/test_elite_armcafe_driver.py -v

# 共享 ACP 辅助函数与仓库级部署契约校验
python3 -B -m pytest tests/test_snapshot_archive.py tests/test_deploy_restart_policy.py -v
python3 -B -m pytest tests/test_dockerfile_copies.py -k armcafe -v
python3 -B scripts/check_service_yml.py elite_robots/armcafe
```
