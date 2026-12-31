# Qarmbot ArmCafe 驱动（云端咖啡机）

千臂智能咖啡机（ArmCafe）云端驱动，通过千臂云端 API 与设备交互，暴露 2 张 MCP 卡片：

| 卡片 | 类型 | 职责 |
| --- | --- | --- |
| `coffee_maker` | `actuator` | 下单与查询控制卡（`make` 选可制作的普通饮品、`make_latte_art` 选可制作的印花饮品并提供自定义图片、`make_batch` 批量下单、`status`/`menu`） |
| `coffee_ops` | `actuator` | 店长及设备运营管理人员使用的运维卡，提供共享设置和设备列表查询（设备启停/复位/清洗/门控/迎宾/试做、物料管理、订单运维与退款、自定义印花图片上传、饮品单价覆盖管理 `prices_list`/`set_price`/`clear_price`） |

## 架构与约束

- **单进程单通道**：仅保留云端咖啡机通道（HTTPS API），无需本地机械臂 SDK 编译或安装，单阶段精简构建。
- **全局配置共享**：仅 `coffee_ops` 暴露 `configSchema`（`scope: shared`），填入一次账号/密码/设备 ID/运维密码后供两张卡片使用；支持环境变量注入（`ARMCAFE_ACCOUNT`、`ARMCAFE_PASSWORD`、`ARMCAFE_CORP_UUID`、`ARMCAFE_WXMINI_ADMIN_TOKEN`、`ARMCAFE_EQUIPMENT_ID`、`ARMCAFE_PRICE_OVERRIDES_JSON`、`ARMCAFE_OPS_PASSWORD`）。
- **云端地址约束**：`base_url` 仅支持通过环境变量 `ARMCAFE_API_BASE_URL` 配置（默认 `https://coffee.qarmbot.cn/api`，强制 HTTPS），禁止通过运行时配置接口覆盖，防止 SSRF 与凭据泄露。
- **运维密码保护**：每次执行运维业务动作（含只读查询）都必须向当前操作者询问密码，并通过 `ops_password` 传入。密码无默认值，标记为 `x-sensitive: true`，可在 `coffee_ops` 全局设置中填写，或通过 `ARMCAFE_OPS_PASSWORD` 提供。未配置或校验失败时拒绝动作。密码用于操作确认。画布自动调用的 `info`、`start`、`stop` 和共享设置入口 `config` 按框架协议处理。
- **价格与下单安全**：`coffee_maker` 不接受调用方传入单价，且下单下拉列表仅展示在售且可制作的饮品；运维侧 `coffee_ops.set_price` / `clear_price` 展示完整菜单下拉列表（含在售与 `[已下架]` 饮品）并受 `ops_password` 保护，也可通过启动环境变量 `ARMCAFE_PRICE_OVERRIDES_JSON` 预置。默认部署将卡面设置或清除后的覆盖保存至 `/opt/phanthy-motus/data/prices/armcafe.json`，重启和重建容器后继续生效。启动预置仅在文件不存在时使用，已保存的空对象表示清空。直接运行 Python 时可通过 `ARMCAFE_PRICES_DIR` 启用持久化。若单价覆盖与云端菜单单价均缺失则 fail-closed 拒绝下单。
- **商业收款双闸门（`motus.payable/1`）**：`coffee_maker` 声明 `x-payable` 协议并默认开启 Fail-Closed 强验票（代码与 `deploy/service.yml` 均默认 `ARMCAFE_PAYMENT_REQUIRED=1`），要求所有付费制作动作携带 Agent Core 签发的单次 Ed25519 `_payment_grant`（容器只读挂载 `commerce/public` 公钥目录）；**升级时须先部署支持收款的 Agent Core，再更新本驱动镜像**。免费/内部演示部署需显式设置 `ARMCAFE_PAYMENT_REQUIRED=0`。
- **拉花图片上传安全**：`print_image_path` 仅允许读取 `ARMCAFE_UPLOAD_DIR` 目录内的真实 JPEG/PNG 文件且小于 2MB；`print_image_base64` 同样校验魔数与 2MB 限位。
- **ACP 异步完成**：`coffee_maker.make` / `make_latte_art` / `make_batch` 与 `coffee_ops.try_make` 均采用 `common/snapshot_archive.py` 的 `CompletionGate` + `acp_notify(..., verify_ack=True, require_ca_cert=True)`。
- **DDS 隔离与日志轮转**：`deploy/service.yml` 固定 `ROS_DOMAIN_ID=42`、FastDDS loopback profile 与 `local` 10m×3 日志轮转。

## 本地验证

```bash
python3 -B -m pytest tests/test_qarmbot_armcafe_driver.py tests/test_deploy_restart_policy.py -v
python3 -B scripts/check_service_yml.py qarmbot/armcafe
```

`make_latte_art` 使用 `art_goods_name` 选品，并接受图片 URL（`flower`）、允许目录下的 JPEG/PNG 路径或 Base64 图片（小于 2 MB）。也可以先用 `coffee_ops.print_image_upload` 上传，再使用返回的 URL。

默认部署将主机的 `/opt/phanthy-motus/data/armcafe_uploads` 只读挂载到容器内的同名目录。将图片放到主机该目录，再把容器路径（如 `/opt/phanthy-motus/data/armcafe_uploads/logo.png`）填到 `print_image_path`。可通过 `ARMCAFE_UPLOAD_HOST_DIR` 指定主机源目录，通过 `ARMCAFE_UPLOAD_DIR` 指定容器挂载路径和允许目录。直接运行 Python 且未配置允许目录时，仍使用原有临时目录 `/tmp/armcafe_uploads`。

升级旧画布时，移除 `coffee_state` 和 `coffee_menu`，在 `coffee_ops` 全局设置重新填写原有配置。两张卡共用设备配置，可通过 `coffee_maker.status` 查询状态，通过 `coffee_maker.menu` 查询在售、下架或可制作饮品，通过 `coffee_ops.equipments` 管理侧查询设备列表。驱动保留已有直接 RPC 调用的可选设备与订单参数。

默认部署可用 `ARMCAFE_PRICES_HOST_DIR` 指定价格文件的宿主机目录。MCP 仅监听本机 `127.0.0.1:15752`，由同机 Agent Core 调用。

## 验证范围

用户已确认设备 12 可制作咖啡，已试用的运维动作表现正常。当前记录未列明逐项运维动作，也未单独记录印花出杯结果。

共享运行时的注册刷新由 ArmCafe 显式启用，用于在菜单选项变化后提前更新工具定义。ACP 回调显式启用挂载证书的校验，以适配容器内的 Agent Core HTTPS 地址。两项参数均为可选，其他驱动的默认行为保持不变。

任一卡片启用时后台采用自适应轮询刷新菜单：初始间隔 1 秒，菜单无变化或连续失败时按 1s → 2s → 4s → 8s → 16s → 30s 指数退避（上限 30 秒），检测到菜单变化后立即恢复 1 秒。短暂失败时保留最近一次成功的选项，实际下单仍重新检查库存与接单状态。价格文件损坏时状态和菜单仍可查询，下单暂停。恢复文件后重启，或由运维人员确认后清空全部覆盖。

部署前须将 Agent Core 的有效证书挂载到容器内，默认路径为 `/opt/phanthy-motus/data/certs/cert.pem`。驱动启动时对无效 ACP 配置输出告警，并继续启动 MCP。下单和试做在发送云端制作请求前仍要求有效的 HTTPS 地址及 CA 证书。

## 运维互锁和访问边界

- 启停、归零、门控、泵清洗及迎宾会先取得进程内互锁，再通过云端查询同一设备的接单状态。查询失败、状态未知、制作中（`423`）、离线（`410`）或配置错误（`409`）时拒绝发送命令。涉及机械臂/门/泵/迎宾运动的动作（`armreset`、`zero_init`、`unit_door`、`pump_clean`、`set_welcome`）以及下单、试做均仅允许 `200 / idle`；启停、电源、故障恢复及清洗类动作按动作表允许 `200 / idle`、`406 / out_of_materials`、`415 / not_operating`。云端查询与命令是两次请求，其他客户端仍可能在两次请求之间提交订单。
- 运维密码用于现场操作确认。具有本机 MCP 访问权限的客户端可以通过共享配置入口修改运维密码。
- 菜单变化可提前触发正常注册心跳，以缩短画布的下拉更新延迟；成功路径按最小间隔（默认 5 秒）合并连续变化并保留最后一次更新。已有心跳也会刷新工具定义。注册失败时保留 5 秒的固定重试间隔。
