# ROKAE Helios-2.1 Depth Camera

在画布上拖入 `camera_depth`，从实例设置中选择「头部」或「胸部」。每个实例发布一个机位。要同时查看两路，拖入两份并分别保存。可以用「查看数据流」核对视角，再把所需的深度端口连给下游。

| 相机 | 输出话题 | 格式 |
| --- | --- | --- |
| 头部 | `/rokae_helios/camera/depth/visual_depth` | `image/depth-zlib` |
| 胸部 | `/rokae_helios/camera/chest/depth/visual_depth` | `image/depth-zlib` |

两颗 Gemini 335Lg 均使用 640×480、30 Hz 的相机模式。驱动发布 zlib 压缩的小端 16UC1 毫米值，零值表示无有效深度。每路保留各自的光学坐标系和相机内参。SDK 取不到内参时，`info` 中对应字段为空。浏览器实际帧率取决于 Core 的推送和网络。

保存实例设置后按需采集，停止该卡会释放对应相机。一个机位同时供一个实例使用。已有的头部深度接线继续使用原话题，升级后的画布实例需要保存一次相机选择。

## 部署

构建目标为 `rokae/helios_depth`，MCP 端口为 `15755`。标准部署使用 [service.yml](deploy/service.yml) 和 ROS 2 domain 42。容器默认通过只读挂载接收主机的两路深度流，主机负责按序列号选择相机。可分别用 `HELIOS_ORBBEC_DEPTH_FRAME_ID` 和 `HELIOS_ORBBEC_CHEST_DEPTH_FRAME_ID` 指定坐标系。

### 真机首次部署和 Try it

每台 Helios 首次部署时，在机器人主机配置一次。确认已安装 Orbbec SDK 2.9.3 和系统 Python 3 的 NumPy，用 OrbbecViewer 核对头部、胸部序列号，退出 Viewer 并释放这两颗相机的旧深度采集。将 `IMAGE` 设置为 Bot 构建结果里的完整镜像引用，`SDK_DIR` 设置为机载 SDK 目录，`CAPTURE_USER` 设置为有权限读取相机的非 root 主机用户。

```bash
sudo docker pull "$IMAGE"
setup=$(mktemp)
sudo docker run --rm --entrypoint cat "$IMAGE" /deploy/setup-host-depth.sh > "$setup"
sudo bash "$setup" "$IMAGE" "$SDK_DIR" "$HEAD_SERIAL" "$CHEST_SERIAL" "$CAPTURE_USER"
rm -f -- "$setup"
```

脚本从该镜像安装机载采集模块，创建头部、胸部两项 systemd 服务。目录 `/run/motus-helios-depth-driver` 权限为 `0750`，归采集用户和 `video` 组，容器组可进入目录并连接权限为 `0660` 的 socket。相机序列号保存在主机配置中。主机服务只在驱动连接后开始采集。

完成后直接运行 Bot 的 Try it 命令。Jetson 默认 `video` 组 GID 为 `44`。若这台机器使用其他 GID，用下面的方式传给 Compose：

```bash
curl -fsSL https://motus.phanthy.com/run-pr-image.sh |
  sudo env HELIOS_DEPTH_SOCKET_GID="$(getent group video | cut -d: -f3)" bash -s -- "$IMAGE"
```

重新运行 Try it 会继续使用主机服务，无需手工改生成的 Compose。检查采集服务可运行 `systemctl status motus-helios-depth-driver@head.service motus-helios-depth-driver@chest.service`。首次运行后在画布选择机位，已有实例也可以沿用保存的选项。

### 容器内采集

在支持容器内 GMSL 采集的部署上，使用 [compose.orbbec-gmsl.yml](deploy/compose.orbbec-gmsl.yml) 按各机位映射 SDK 目录和设备节点，并设置 `HELIOS_ORBBEC_DEPTH_SERIAL`、`HELIOS_ORBBEC_CHEST_DEPTH_SERIAL`。SDK、udev 和 USB 枚举目录按只读挂载，V4L2 访问由映射的节点限制。自备不同名称的 socket 时，可用 [compose.depth-host.yml](deploy/compose.depth-host.yml) 指定原有主机目录。Core 运行在 bridge 网络时，可合并 [compose.core-network.yml](deploy/compose.core-network.yml) 来共享 Core 的网络和本机 DDS。

## 验证

```bash
python -m pytest -q tests/test_helios_depth.py
python scripts/check_service_yml.py rokae/helios_depth
```

真机验收应使用当前 PR 的 Bot 镜像。在画布上选择两个机位，检查两路话题和动态深度图，随后停止一路并核对另一路仍出流。已有主机源可与新驱动通信，主机与容器使用同一帧协议。
