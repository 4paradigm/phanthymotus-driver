# CR3A 外接相机卡设计与离线原型

[完整设计](DESIGN.md) · [单文件原型](index.html) · [验收用例和实测记录表](ACCEPTANCE.md)

在画布中拖入 `ext_camera`，用齿轮选择海康 MV-DB02SNU 和一路通道。要同时采集彩色与深度，再拖入同一张卡。主卡、齿轮和查看数据流沿用 [RM75 外接相机](../../../../realman/rm75_6f_v/camera.py) 的操作。

**交付状态**　[驱动](../../EXT_CAMERA.md)已接入 CRA，并通过离线测试。本目录中的 HTML 只用于模拟。Jetson 上的 ARM64 SDK、同机双路发布与隔离 ROS 2 订阅已验证，现场画布和长时间稳定性待验。本目录不注册工具，不改变 CRA 驱动和部署行为。

![左为 RM75，右为 CR3A。两张卡均由原画布使用模拟设备渲染。](images/card.png)

## 试用原型

下载 [index.html](index.html) 并用新版 Chrome 本地打开。所有设备编号、图像、计时与故障均为模拟。页面不需要网络、ROS、机械臂 IP 或相机。配置只存于内存，刷新或重新选择示例会重置。

1. 点“从零配置”，再点卡头齿轮。选择 `Hikrobot MV-DB02SNU (SIM-001)`，通道选 `rgb`，保存。此时尚未采集。
2. 点“开启智能控制”，再点卡内“查看数据流”。右侧显示该实例的话题、格式和一路图像。关闭预览后订阅保持。
3. 停止智能控制，再拖入同一张卡。第二个实例选同一台设备和 `depth`。重新启动后，分别点两张卡的“查看数据流”切换右栏。也可直接点“双实例”。
4. 在卡外的“模拟验收”区停 A，观察 B 的帧数仍在递增。还可演练拔线、接回原设备和双路模式冲突。主卡没有新增单路启停或重试按钮。

![两张实例共用一台模拟相机，右侧正在预览深度。](images/dual.png)

## 设计索引

| 想核对的内容 | 查看位置 |
| --- | --- |
| RM75 主卡、齿轮、配置回显、单路预览 | [完整操作与原画布对照](DESIGN.md) · [齿轮截图](images/config.png) |
| 设备发现、离线保留、实例字段和 MCP 示例 | [设计第 2、3 节](DESIGN.md) |
| 共享取流、停止与恢复、驱动实现位置 | [设计第 4、6、7 节](DESIGN.md) · [冲突截图](images/conflict.png) |
| 彩色与深度编码、640 × 480 预览、补零映射 | [设计第 5 节](DESIGN.md) · [原画布解码对照](images/frames.png) |
| 离线 33 组检查、驱动回归与 Jetson 验收 | [验收表](ACCEPTANCE.md) |

画布页面按 Apache-2.0 许可适配自 [phanthymotus b17abd6a](https://github.com/4paradigm/phanthymotus/tree/b17abd6a46c30943505675982cc3479631b6ce9f/agent-core/web) 的 `index.html`、`css/style.css`、`js/canvas.js`、`js/sidebar.js` 与 `js/renderers/camera.js`。保留传感器卡、实例表单、详情与预览相关部分。页面内模拟会话替代网络请求和配置存储。参见 [LICENSE](../../../../LICENSE)。
