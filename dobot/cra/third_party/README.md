# 在 Jetson 上准备海康 RGB-D SDK

每台使用相机的 Jetson 只需由设备维护方预置一次。使用方须自行确认 SDK 的来源和使用授权。[驱动镜像](../Dockerfile)不下载、复制或分发海康运行库。只使用机械臂可以跳过本页。

## 确认原包

已测样本是 `SDK_Mv3dRgbd_Linux_V1.4.0.3_250213.zip`。来自[经销商资料](https://forum.youyeetoo.com/t/fhl-d435i-ros-library-arm64/1207)中的 Linux 包，SHA-256 为 `e9f641c31d90224350222dd3a2cf6b5a8b0d53d292334ce696b6bd5caded0bff`。摘要只用于与样本比对，无法证明授权或厂商签名。原包中的开源组件说明也不能证明整个 SDK 可再分发。请将获准使用的原包保存在仓库和构建上下文之外。

## 一次准备

把[准备脚本](../deploy/stage_ext_camera_sdk.py)和原包放到 Jetson 上同一私有目录。以下示例使用 Ubuntu 22.04 自带的 Python 3.10。在该目录执行。脚本只处理本地文件，先以普通用户生成副本，再将文件复制到由管理员控制的目录。请只让可信管理员写入此目录，容器会从中执行代码。

```bash
(
  set -euo pipefail
  archive=SDK_Mv3dRgbd_Linux_V1.4.0.3_250213.zip
  digest=e9f641c31d90224350222dd3a2cf6b5a8b0d53d292334ce696b6bd5caded0bff
  printf '%s  %s\n' "$digest" "$archive" | sha256sum -c -
  tmp=$(mktemp -d)
  trap 'rm -rf -- "$tmp"' EXIT
  python3 -IBS stage_ext_camera_sdk.py "$archive" "$tmp/runtime"
  dest=/opt/dobot-camera
  sudo -v
  existing=
  if sudo test -e "$dest"; then
    existing=$(sudo find "$dest" -mindepth 1 -maxdepth 1 -print -quit)
  fi
  if sudo test -L "$dest" || test -n "$existing"; then
    echo "目标是链接或已有文件，保留现状，请先核对 $dest" >&2
    exit 1
  fi
  sudo install -d -m 0700 -o root -g root "$dest"
  sudo cp -a --no-preserve=ownership "$tmp/runtime/." "$dest/"
  sudo test -s "$dest/python/Mv3dRgbdImport/Mv3dRgbdApi.py"
  lsusb -d 2bdf:0001
  lsusb -t
)
```

已预置且可用的目录无需再处理。若同名目录为空（例如 Compose 已创建挂载点），可直接按上例准备。升级 SDK 时先在另一个新目录验证，切换挂载源后重建服务，保留旧目录供回退。其他版本先核对绑定、目录、ABI 与相机固件。

## 首次启用相机 USB

纯机械臂部署跳过此节，默认的 `/opt/dobot-camera-usb/002` 是空目录。**从默认直接挂载真实总线的旧版升级时，已准备好 SDK 的主机仍需核对一次总线授权。** 两种方式任选其一。

- 有持久化 Compose 配置的部署可显式设置 `DOBOT_CAMERA_USB_DIR=/dev/bus/usb` 和三位数的 `DOBOT_CAMERA_USB_BUS`。严格限权时将前者指向管理员维护的、仅含目标相机节点的目录，保留三位总线子目录。
- 使用 GitHub 原命令、相机在默认总线 `002` 时，可按下例在管理员目录中只为这条总线建立链接。先确认相机所在总线、同一总线没有无关敏感设备、SDK 已预置。此授权允许容器读写该总线上的全部 USB 设备。只应在受信任的主机上执行。

```bash
(
  set -euo pipefail
  bus=002
  base=/opt/dobot-camera-usb
  source_dir="/dev/bus/usb/$bus"
  link="$base/$bus"
  lsusb -d 2bdf:0001 | grep "^Bus $bus "
  sudo test -s /opt/dobot-camera/python/Mv3dRgbdImport/Mv3dRgbdApi.py
  sudo test -d "$source_dir"
  if sudo test -L "$base"; then
    echo "管理目录不能是链接" >&2
    exit 1
  fi
  sudo install -d -m 0700 -o root -g root "$base"
  if sudo test -L "$link"; then
    test "$(sudo readlink "$link")" = "$source_dir"
  else
    # 仅移除 Compose 自动创建的空目录。存在文件时 rmdir 失败并停止。
    if sudo test -d "$link"; then sudo rmdir -- "$link"; fi
    sudo ln -sT -- "$source_dir" "$link"
  fi
  sudo readlink -e "$link"
)
```

在首次部署前配置，日常升级继续使用 GitHub 提供的一条命令。若在容器已运行时变更链接，需安排重建容器并核对实际挂载，已有挂载不会随链接切换。更换总线时须保持主机与容器中的三位总线号一致。要撤销上述链接方式的授权，先停用该相机服务，确认链接确实指向原总线后只移除该链接，再以默认空目录重建容器。不要删除设备目录或设备节点。

## 目录内容

- `Mv3dRgbdSDK/lib/aarch64` 存放主库与配置。
- `MVS/lib/aarch64` 存放 USB3 Vision 等传输库、相对链接和配置副本。脚本在副本的 `[U3V]` 段设 `TransferWays=1`，不改主机 USB 内存设置。
- `python/Mv3dRgbdImport` 存放两个 Python 绑定。脚本让绑定副本根据相机进程设置的 `MV3D_RGBD_SDK_PATH` 定位 ARM64 主库。宿主机准备时无需指定容器路径。旧版已按标准路径 `/opt/dobot-camera` 准备好的同版本目录可继续使用。
- 原包有 `Mv3dRgbdSDK_OpenSourceSoftware_Licenses.txt` 时一并保留。脚本检查 ARM64 ELF 文件头、文件类型及目录结构，不运行厂商安装器。

[标准部署](../EXT_CAMERA.md#github-标准部署)将整个目录只读挂载到 `/opt/dobot-camera`。源目录、总线与卡片操作见该页。
