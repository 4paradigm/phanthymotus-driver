#!/usr/bin/env bash
# enable_bluetooth_audio.sh — Enable Bluetooth A2DP/HFP/HSP audio on Jetson Orin (JetPack 6).
#
# Stock JetPack 6 ships two blockers for Bluetooth audio:
#   1. /usr/lib/systemd/system/bluetooth.service.d/nv-bluetooth-service.conf
#      starts bluetoothd with `--noplugin=audio,a2dp,avrcp`.
#   2. `pulseaudio-module-bluetooth` is not installed by default.
#
# Usage:
#   sudo bash enable_bluetooth_audio.sh [pulse_user]
#   (defaults to SUDO_USER or `nvidia`)
set -euo pipefail

if [ "$(id -u)" -ne 0 ]; then
    echo "请使用 sudo 运行此脚本：sudo bash $0" >&2
    exit 1
fi

ARG_USER="${1:-${SUDO_USER:-nvidia}}"
if [[ "${ARG_USER}" =~ ^[0-9]+$ ]]; then
    PULSE_UID="${ARG_USER}"
    PULSE_USER="$(getent passwd "${PULSE_UID}" | cut -d: -f1 || true)"
    PULSE_USER="${PULSE_USER:-nvidia}"
else
    PULSE_USER="${ARG_USER}"
    PULSE_UID="$(id -u "${PULSE_USER}")"
fi

echo "[1/4] 检查并安装 pulseaudio-module-bluetooth ..."
if ! dpkg-query -W -f='${Status}' pulseaudio-module-bluetooth 2>/dev/null | grep -qx 'install ok installed'; then
    apt-get update
    apt-get install -y --no-install-recommends pulseaudio-module-bluetooth
else
    echo "  已安装 pulseaudio-module-bluetooth"
fi

echo "[2/4] 配置 bluetooth.service 覆盖项以启用 audio/a2dp/avrcp 插件 ..."
mkdir -p /etc/systemd/system/bluetooth.service.d
# Same filename as /usr/lib/systemd/system/bluetooth.service.d/nv-bluetooth-service.conf
# completely shadows NVIDIA's --noplugin=audio,a2dp,avrcp override in systemd.
cat > /etc/systemd/system/bluetooth.service.d/nv-bluetooth-service.conf <<'EOF'
[Service]
# Override NVIDIA's /usr/lib drop-in which disables audio,a2dp,avrcp while keeping -d.
ExecStart=
ExecStart=/usr/lib/bluetooth/bluetoothd -d
EOF

systemctl daemon-reload
if ! systemctl is-active --quiet bluetooth.service; then
    echo "  bluetooth.service 未运行，正在启动 ..."
    systemctl start bluetooth.service
elif command -v bluetoothctl >/dev/null 2>&1; then
    bt_show=""
    if bt_show="$(bluetoothctl show 2>/dev/null)"; then
        if ! printf '%s\n' "${bt_show}" | grep -qiE "0000110a|0000110b"; then
            # Fail closed: only restart bluetoothd when `bluetoothctl devices Connected`
            # succeeds AND reports zero connected Bluetooth devices.
            bt_conn=""
            if bt_conn="$(bluetoothctl devices Connected 2>/dev/null)"; then
                connected_bt="$(printf '%s\n' "${bt_conn}" | grep -E '^Device ' || true)"
                if [ -z "${connected_bt}" ]; then
                    echo "  bluetooth.service 尚未暴露 A2DP 音频 UUID 且当前无已连蓝牙设备，重启使其生效 ..."
                    systemctl restart bluetooth.service
                else
                    echo "  警告：检测到当前有已连接的蓝牙设备，跳过强制重启 bluetooth.service 以免断连；配置将在下次重启或手动重启蓝牙服务后生效。"
                fi
            else
                echo "  警告：无法确认当前蓝牙连接状态，跳过重启 bluetooth.service 以免中断现有连接。"
            fi
        else
            echo "  bluetooth.service 已暴露 A2DP 音频插件，无需重启。"
        fi
    else
        echo "  警告：bluetoothctl show 查询失败，跳过重启 bluetooth.service。"
    fi
else
    echo "  警告：未找到 bluetoothctl，已写入配置但不强制重启 bluetooth.service。"
fi

echo "[3/4] 刷新用户 ${PULSE_USER} (uid=${PULSE_UID}) 的 PulseAudio 蓝牙模块 ..."
if [ -S "/run/user/${PULSE_UID}/pulse/native" ]; then
    sudo -u "${PULSE_USER}" XDG_RUNTIME_DIR="/run/user/${PULSE_UID}" \
        PULSE_SERVER="unix:/run/user/${PULSE_UID}/pulse/native" \
        bash -c '
            # Load Bluetooth modules live into the running PulseAudio server without
            # restarting pulseaudio.service or disrupting existing audio streams.
            if ! pactl list short modules | grep -q "module-bluetooth-discover"; then
                pactl load-module module-bluetooth-discover || true
            fi
            if ! pactl list short modules | grep -q "module-bluetooth-policy"; then
                pactl load-module module-bluetooth-policy || true
            fi
        '
else
    echo "  提示：未发现 /run/user/${PULSE_UID}/pulse/native，请确保桌面/用户会话 PulseAudio 已启动。"
fi

echo "[4/4] 验证状态："
echo "--- bluetoothd 命令行 ---"
ps -eo pid,args | grep "[/]usr/lib/bluetooth/bluetoothd" || true
echo "--- hci0 音频 UUID ---"
bluetoothctl show | grep -iE "Powered|Audio|Headset|Handsfree" || true
echo "--- PulseAudio 蓝牙模块 ---"
if [ -S "/run/user/${PULSE_UID}/pulse/native" ]; then
    sudo -u "${PULSE_USER}" XDG_RUNTIME_DIR="/run/user/${PULSE_UID}" \
        PULSE_SERVER="unix:/run/user/${PULSE_UID}/pulse/native" \
        pactl list short modules | grep -i bluetooth || echo "  (未检测到蓝牙模块)"
fi
echo "完成。"
