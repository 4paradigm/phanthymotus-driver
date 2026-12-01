# ROKAE Helios-2.1 Depth Camera

在画布上拖入 `camera_depth`，从实例设置中选择「头部」或「胸部」。每个实例发布一个机位。要同时查看两路，拖入两份并分别保存。可以用「查看数据流」核对视角，再把所需的深度端口连给下游。

| 相机 | 输出话题 | 格式 |
| --- | --- | --- |
| 头部 | `/rokae_helios/camera/depth/visual_depth` | `image/depth-zlib` |
| 胸部 | `/rokae_helios/camera/chest/depth/visual_depth` | `image/depth-zlib` |

两颗 Gemini 335Lg 均使用 640×480、30 Hz 的相机模式。驱动发布 zlib 压缩的小端 16UC1 毫米值，零值表示无有效深度。每路保留各自的光学坐标系和相机内参。SDK 取不到内参时，`info` 中对应字段为空。浏览器实际帧率取决于 Core 的推送和网络。

保存实例设置后按需采集，停止该卡会释放对应相机。一个机位同时供一个实例使用。已有的头部深度接线继续使用原话题，升级后的画布实例需要保存一次相机选择。

## 部署

构建目标为 `rokae/helios_depth`，MCP 端口为 `15755`。标准部署使用 [service.yml](deploy/service.yml) 和 ROS 2 domain 42。设置 `HELIOS_ORBBEC_DEPTH_SERIAL` 和 `HELIOS_ORBBEC_CHEST_DEPTH_SERIAL` 为已核对的头部和胸部序列号。可分别用 `HELIOS_ORBBEC_DEPTH_FRAME_ID` 和 `HELIOS_ORBBEC_CHEST_DEPTH_FRAME_ID` 指定坐标系。

### 机载主机采集

Helios 实测部署在主机读取 GMSL 深度，经两个本机 Unix socket 交给驱动容器。在主机安装 Orbbec SDK 2.9.3 和 NumPy。将下面的命令放在驱动仓库根目录，以具备相机访问权限的用户分别运行。

```bash
export LD_LIBRARY_PATH="$HELIOS_ORBBEC_SDK_HOST_DIR${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
python3 -B -m rokae.helios_depth.depth_socket \
  --sdk-dir "$HELIOS_ORBBEC_SDK_HOST_DIR" --serial "$HELIOS_ORBBEC_DEPTH_SERIAL" \
  --socket "$HELIOS_DEPTH_SOCKET_DIR/depth.sock" --group video
```

胸部使用同一命令，将序列号改为 `HELIOS_ORBBEC_CHEST_DEPTH_SERIAL`，socket 改为 `$HELIOS_DEPTH_SOCKET_DIR/chest-depth.sock`。预先创建 socket 目录，由运行用户拥有，组设为 `video`，权限可设为 `0750`。容器映射的组需要目录的执行权限（`x`）才能访问其中的 socket。程序会把 socket 权限设为 `0660`。将主机 `video` 组的 GID 赋给 `HELIOS_DEPTH_SOCKET_GID`，并把 [compose.depth-host.yml](deploy/compose.depth-host.yml) 合并到包含该驱动的 Compose 配置。主机深度源仅在驱动连接后开始采集，重启时可清理异常退出留下的 socket。

### 容器内采集

在支持容器内 GMSL 采集的部署上，使用 [compose.orbbec-gmsl.yml](deploy/compose.orbbec-gmsl.yml) 按各机位映射 SDK 目录和设备节点。SDK、udev 和 USB 枚举目录按只读挂载，V4L2 访问由映射的节点限制。Core 运行在 bridge 网络时，可合并 [compose.core-network.yml](deploy/compose.core-network.yml) 来共享 Core 的网络和本机 DDS。

## 验证

```bash
python -m pytest -q tests/test_helios_depth.py
python scripts/check_service_yml.py rokae/helios_depth
```

真机验收应使用当前 PR 的 Bot 镜像。在画布上选择两个机位，检查两路话题和动态深度图，随后停止一路并核对另一路仍出流。已有主机源可与新驱动通信，主机与容器使用同一帧协议。
