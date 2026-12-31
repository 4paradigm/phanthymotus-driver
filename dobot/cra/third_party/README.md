# 海康 Mv3dRgbd Linux ARM64 运行库

[Dockerfile](../Dockerfile) 默认从腾讯云镜像仓库的已验证 ARM64 镜像按摘要取出 `/opt/dobot-camera/`。新驱动从 ROS 基础镜像构建，只复制相机目录，旧驱动代码、服务配置和镜像启动命令都不会被继承。部署时 Jetson 仅拉取本次生成的完整驱动镜像。无需在 Jetson 上拉取来源镜像、挂载 SDK 或解压文件。

| 来源 | 固定值 |
| --- | --- |
| 镜像 | `bj-warehouse.tencentcloudcr.com/phanthy-motus/drivers/dobot/cra:release.261231.8a9b9a3` |
| OCI 清单摘要 | `sha256:6cb00cf90e82c5b0af9fd21d52b7eb80f11833b54c15aa30685aba81c313612c` |
| 经销商发布的 `SDK_Mv3dRgbd_Linux_V1.4.0.3_250213.zip` | SHA-256 `e9f641c31d90224350222dd3a2cf6b5a8b0d53d292334ce696b6bd5caded0bff` |
| 供镜像源使用的 `mv3drgbd-linux-aarch64-1.4.0.3.zip` | 6,114,251 字节，SHA-256 `37b17d934ad067c530406b7be69ddce0dc664a4eeb235875dc3ae2db3a31bcf9` |

[经销商资料说明](https://forum.youyeetoo.com/t/fhl-d435i-ros-library-arm64/1207) · [上游资料包](https://drive.google.com/file/d/1CULy0L3frJedtBTYsNHOD8DzctW-zUKp/view)

哈希仅用来确认文件与已测版本相同，未获得厂商签名。使用和分发 SDK 须核实厂商条款。随包的开源许可声明保留在 `/opt/dobot-camera/Mv3dRgbdSDK_OpenSourceSoftware_Licenses.txt`，不能据此推定厂商已授权分发完整 SDK。

## 构建来源和保留策略

默认构建依赖仓库保留上述摘要。标签变更不会切换内容，若清理来源镜像且构建机无缓存，构建会失败。建议将该摘要纳入保留策略，或迁至长期保存的独立运行库镜像。可用 `HIKROBOT_RUNTIME` 指定经核验且有相同目录布局的镜像摘要。已发布的成品镜像在运行时无需访问此来源。

已独立拉取 `release.261231.107fda6`，核对了 19 个常规文件和 4 个链接，内容与默认来源一致。若原摘要无法读取，构建维护者可改用 `--build-arg HIKROBOT_RUNTIME=bj-warehouse.tencentcloudcr.com/phanthy-motus/drivers/dobot/cra@sha256:e5474e18d16e14d7f91051a1e7a4c91c1c4d6b697e098cbcb71423ee1a033fb6`。这两个摘要依赖同一镜像仓库的保留策略，均无永久保存承诺。

项目 COS 尚未提供该文件的可读地址。构建机也可走 `camera-archive` 阶段。取得经授权的镜像源后，在现有 Buildx 构建参数中增加 `--build-arg HIKROBOT_RUNTIME=camera-archive --build-arg HIKROBOT_SDK_URL="$SDK_URL"`，其中 `SDK_URL` 是公开可读的 HTTPS 对象地址。不要把密钥或临时签名写入构建参数。BuildKit 先校验下载内容，[构建脚本](../deploy/build_camera_sdk.py)在断网环境复核 SHA-256 并暂存。校验失败即停止。两种来源均在最终镜像中断网检查 Python 绑定和 USB3 Vision 库能否加载。

## 运行包复核

从上游 ZIP 保留 `Libs/aarch64/`、`MVCC/Libs/aarch64/`、`Res/demo/python/Mv3dRgbdImport/` 和 `Res/license/` 中的常规文件，排除 `libMVRender.so` 和 `MvProducerGEV.cti`。19 个文件内容与原包逐一比对。按路径升序写入 Python `zipfile.ZipInfo(name)` 默认元数据，采用 `ZIP_DEFLATED` 等级 9。重新打包后务必比对上表的 ZIP 摘要。不同压缩器可能产生不同字节。

[暂存代码](../deploy/stage_ext_camera_sdk.py)只修改副本，校验 ELF 架构，创建 4 个相对库链接，将绑定路径改为 AArch64，设置 U3V `TransferWays=1`。构建过程无须导入宿主机的 Compose 脚本。原始归档、其他平台库、设备数据和安装器均不进入运行镜像。
