# ROKAE Helios-2.1 Depth Camera

在画布上拖入 `camera_depth`，从实例设置中选择「头部」或「胸部」。每个实例发布一个机位。要同时查看两路，拖入两份并分别保存。可以用「查看数据流」核对视角，再把所需的深度端口连给下游。

| 相机 | 输出话题 | 格式 |
| --- | --- | --- |
| 头部 | `/rokae_helios/camera/depth/visual_depth` | `image/depth-zlib` |
| 胸部 | `/rokae_helios/camera/chest/depth/visual_depth` | `image/depth-zlib` |

两颗 Gemini 335Lg 均使用 640×480、30 Hz 的相机模式。驱动发布 zlib 压缩的小端 16UC1 毫米值，零值表示无有效深度。每路保留各自的光学坐标系和相机内参。SDK 取不到内参时，`info` 中对应字段为空。浏览器实际帧率取决于 Core 的推送和网络。

保存实例设置后按需采集，停止该卡会释放对应相机。一个机位同时供一个实例使用。已有的头部深度接线继续使用原话题，升级后的画布实例需要保存一次相机选择。

## 部署

构建目标为 `rokae/helios`。Helios 主服务 `rokae-helios` 使用原 MCP 端口 `15747`、[service.yml](deploy/service.yml) 和 ROS 2 domain 42。容器从只读挂载接收两路深度，主机按序列号绑定机位。主驱动启动时登记所有卡片，采集服务只在深度卡被启动后访问相机。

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

完成后运行 Bot 的 Try it 命令。测试镜像与已安装的 Helios 主驱动使用同一服务名和容器名。若有同名容器，先通过它原先的部署方式安排切换。此前从独立测试驱动拖入的深度卡实例，需要改用主驱动下的 `camera_depth`。主驱动原有卡片继续使用原来的入口。

Jetson 默认 `video` 组 GID 为 `44`。若这台机器使用其他 GID，按以下方式传给 Compose。

```bash
curl -fsSL https://motus.phanthy.com/run-pr-image.sh |
  sudo env HELIOS_DEPTH_SOCKET_GID="$(getent group video | cut -d: -f3)" bash -s -- "$IMAGE"
```

重新运行 Try it 会继续使用主机服务，无需手工改生成的 Compose。检查采集服务可运行 `systemctl status motus-helios-depth-driver@head.service motus-helios-depth-driver@chest.service`。首次运行后在画布选择机位，已有实例也可以沿用保存的选项。

## 验证

```bash
python -m pytest -q tests/test_helios_depth.py
python scripts/check_service_yml.py rokae/helios
```

真机验收使用当前 PR 的 Bot 镜像。在同一驱动下核对已有的关节、电池、RGB 和模型能力，再选择两个机位，检查两路话题和动态深度图，随后停止一路并核对另一路仍出流。
