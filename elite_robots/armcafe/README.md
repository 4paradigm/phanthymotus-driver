# Elite Robots ArmCafe 驱动

千臂智能咖啡机（ArmCafe 云端 REST API）与艾利特 CS 系列六轴协作臂（`elite_cs_sdk` Python SDK）双通道驱动。

## 架构与解耦

- **咖啡机通道**：通过 HTTPS 访问 `https://coffee.armaster.cn/api`，支持登录缓存 Token、MD5 签名（`/order/place/create` 按文档不带 `sign`）、菜单/设备查询、单杯与多杯合并下单以及异步轮询 `otdUUID` 至 `SUCCESS`。
- **机械臂通道**：通过 `elite_cs_sdk` 连接 Dashboard（29999）、RTSI（30004）与外部控制脚本；当 `arm.controller_ip` 留空时，咖啡机通道仍可独立正常运行。
- **共享互斥与安全门禁**：`ArmOwnership` 仲裁 `coffee_maker`、`motor_power`、`arm_control`、`teach`；咖啡机制作中或 `isBusy=423` 时阻断机械臂运动；未上电或未释放抱闸时调用 `arm_control`/`teach` 会直接报错并提示先调用 `motor_power`。

## 卡片列表（共 9 张）

| 卡片 | 类型 | 职责 |
| --- | --- | --- |
| `coffee_state` | sensor | 轮询 `/order/place/isBusy` 并发布在线/忙碌状态与当前订单摘要 |
| `coffee_maker` | actuator | 设备列表、菜单查询（已合并）、单/多杯下单制作（ACP 异步完成）、订单进度查询 |
| `model` | resource | 3D 骨架 URDF 资源，支持 10 款 CS/LS 6 轴机型，优先由 `robotType()` 自动识别，默认 `cs66` |
| `joints` | sensor | RTSI 关节骨架（弧度）与关节遥测 JSON（角度/速度/力矩/电流/温度） |
| `robot_state` | sensor | 机械臂模式、安全状态、速度缩放、TCP 位姿/速度/外力、负载与电压电流 |
| `estop` | sensor | 只读急停与保护性停止状态 |
| `motor_power` | actuator | `enable` / `power_on` / `brake_release` / `power_off` / `status` |
| `arm_control` | actuator | `move_j` / `rel_move_j` / `move_l`（ACP）、`stop_motion`、`set_speed_scaling`、`unlock_protective_stop`、`task_*` |
| `teach` | actuator | 自由拖拽录制、轨迹管理与轨迹回放（ACP） |

## `elite_cs_sdk` 依赖说明

`elite_cs_sdk` 未发布至公共 PyPI，官方 GitHub Releases 亦未附带预编译 `.whl`。`Dockerfile` 采用多阶段构建：

- **默认多阶段源码编译**：在 `sdk-builder` 阶段基于固定版本（`Elite_Robots_CS_SDK@1.4.7` + `Elite_Robots_CS_SDK_Python@1.0.0`）编译出对应架构的 `elite_cs_sdk-*.whl`，仅将 `.whl` 拷入运行镜像安装并校验 `import elite_cs_sdk`，运行镜像不保留编译工具链。
- **后续切换 COS 预编译包**：将预编译 wheel 上传至 COS 后，构建时同时传入 `--build-arg ELITE_CS_SDK_WHEEL_URL=<COS_URL> --build-arg ELITE_CS_SDK_WHEEL_SHA256=<SHA256>`（启用 URL 时强制校验 SHA-256，缺省校验和将直接终止构建）即可跳过源码编译直接安装。

## 运行单元测试

```bash
python3 -m pytest tests/test_elite_armcafe_driver.py tests/test_deploy_restart_policy.py tests/test_dockerfile_copies.py -v
```
