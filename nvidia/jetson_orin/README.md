# NVIDIA Jetson Orin Peripherals Driver (`nvidia/jetson_orin`)

外挂 Jetson Orin 计算板伴生外设驱动，可与本体机器人驱动（如 `robotera/q5_bundle`、`ubtrobot/cruzr_y1` 等）同板共存，将直接接到 Jetson Orin 板子上的 USB 相机、USB/蓝牙麦克风与扬声器封装为标准画布卡片。

- **Driver ID**: `nvidia-jetson-orin-driver`
- **MCP 端口**: `15754`
- **默认命名空间**: `jetson_orin`（独立于主机名，避免与同板机器人本体驱动冲突）
- **DDS 域**: Agent Core `ROS_DOMAIN_ID=42`（FastDDS loopback）

---

## 卡片一览

| 卡片名 | 类型 | 多实例 | 能力与契约 |
|---|---|---|---|
| `ext_camera` | `sensor` | 是 | 支持通用 USB UVC 相机（RGB `image/jpeg`）与 Intel RealSense 深度相机（RGB `image/jpeg`、640×480 深度图 `image/depth-zlib`、左近红外 `image/jpeg`）；同台 RealSense 多实例共享单个采集子进程，后台自动检测 USB 热插拔并推送刷新。 |
| `ext_mic` | `sensor` | 是 | 支持 USB 麦克风与蓝牙耳麦/麦克风，后台自动发现 USB 声卡与附近蓝牙音频设备、选中未配对蓝牙后自动配对连接，输出标准 `audio/pcm-16k`（16kHz 单声道 S16_LE）。注：若启用 `auto_unmute` 并在运行中被 `SIGKILL` 强杀，宿主机静音状态无法自动恢复。 |
| `ext_speaker` | `actuator` | 是 | 支持 USB 扬声器与蓝牙音箱/耳机，后台自动发现 USB 声卡与附近蓝牙音箱/耳机、选中未配对蓝牙后自动配对连接，接收上游 `audio/pcm-16k` 流播放，支持按实例流级音量控制（`get_volume` / `set_volume`，0–100）。未连上游音频线时 `start` 返回 `waiting_for_input`，连线后自动开始播音。 |

### 一体设备全双工支持（同时作为麦克风 + 扬声器）

- **USB 一体设备（会议全向麦、USB 耳麦等）**：PulseAudio 天然拆分为独立的 source 与 sink，`ext_mic` 与 `ext_speaker` 分别选择对应端点即可全双工并发运行。
- **蓝牙一体设备（蓝牙耳麦、蓝牙会议音箱等）**：
  - 驱动以稳定设备标识 `bt:<MAC>` 绑定设备，并通过共享的 `AudioCoordinator` 统一管理同一张 `bluez_card` 的 Profile：
  - 当仅使用 `ext_speaker` 时优先选用高质量 `a2dp_sink`；
  - 当同一蓝牙设备同时启动 `ext_mic` 时，自动将蓝牙卡切换并锁定为双向语音 Profile（`headset_head_unit` / HFP mSBC 16kHz），并通知正在播放的 `ext_speaker` 无缝重绑到新的 HFP sink，不会踢断录音或播放；
  - 待两张卡片都停止后恢复原 Profile。

---

## JetPack 6 宿主机蓝牙音频自动准备

实机验证（Jetson Orin / JetPack 6 / L4T R36.4.3 / Ubuntu 22.04）发现出厂系统有两项默认限制：
1. `/usr/lib/systemd/system/bluetooth.service.d/nv-bluetooth-service.conf` 以 `--noplugin=audio,a2dp,avrcp` 启动 `bluetoothd`，禁用了全部蓝牙音频插件；
2. 默认未安装 `pulseaudio-module-bluetooth`。

容器默认以 `pid: host` + `privileged: true` 启动时，会在后台自动检测这两项状态：若尚未开启，自动通过 `nsenter` 在宿主机执行 [deploy/enable_bluetooth_audio.sh](deploy/enable_bluetooth_audio.sh) 完成开启并刷新设备列表（已开启则直接跳过，零副作用；可通过环境变量 `AUTO_ENABLE_BLUETOOTH_AUDIO=0` 关闭自动准备，或手动在宿主机执行 `sudo bash deploy/enable_bluetooth_audio.sh`）。

---

## 构建与单元测试

```bash
# 本地单测（无需 ROS / 硬件）
python3 -m pytest nvidia/jetson_orin/tests/ -q

# 全仓部署与镜像校验
python3 scripts/check_service_yml.py nvidia/jetson_orin
python3 -m pytest tests/test_dockerfile_copies.py tests/test_deploy_restart_policy.py -q

# 构建 ARM64 镜像
bash build.sh nvidia/jetson_orin
```
