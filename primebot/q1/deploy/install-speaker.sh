#!/usr/bin/env bash
# Run as the Q1 audio user on the board, never inside the Jetson container.
set -euo pipefail
umask 077
export XDG_RUNTIME_DIR="/run/user/$(id -u)"
export PULSE_SERVER="unix:$XDG_RUNTIME_DIR/pulse/native"
unit=motus-q1-speaker.service
dir="$HOME/.config/systemd/user"
helper="$HOME/.local/lib/motus-q1-speaker"

# These functions also form the board-side watchdog. No remote commands or keys.
wired() {
    local iface
    iface=$(ip -4 -o address show | awk '$4 ~ /^10[.]1[.]1[.]100\// {print $2}')
    [[ -n $iface && -d /sys/class/net/$iface/device &&
       ! -d /sys/class/net/$iface/wireless && ! -d /sys/class/net/$iface/phy80211 ]]
}

check_listener() {
    local args=(listen=10.1.1.100 port=6001 playback=true record=false format=s16le rate=48000 channels=1)
    local sockets modules
    sockets=$(ss -H -ltn 'sport = :6001') || return 1
    modules=$(pactl list short modules) || return 1
    if awk -F '\t' -v wanted="${args[*]}" '
        $2 == "module-simple-protocol-tcp" && $3 == wanted { found=1 }
        END { exit !found }' <<<"$modules"; then
        [[ $sockets == *" 10.1.1.100:6001 "* && $sockets != *$'\n'* ]]
    elif [[ -n $sockets ]]; then
        echo "Port 6001 is already occupied. Leaving the existing service untouched." >&2
        return 1
    elif [[ $1 == start ]]; then
        pactl load-module module-simple-protocol-tcp "${args[@]}"
    else
        [[ $1 == preflight ]]
    fi
}

wired || { echo "The private Q1 Ethernet address 10.1.1.100 is not up." >&2; exit 1; }
check_listener preflight
systemctl --user is-active --quiet default.target
for path in "$dir/$unit" "$helper"; do
    if [[ -e $path ]] && ! grep -qxF '# Managed by Motus Q1 speaker' "$path"; then
        echo "Refusing to replace an unrelated file: $path" >&2
        exit 1
    fi
done

mkdir -p "$dir" "$(dirname "$helper")"
stage=$(mktemp -d)
trap 'rm -f "$stage/helper" "$stage/unit"; rmdir "$stage"' EXIT
{
    echo '# Managed by Motus Q1 speaker'
    echo 'set -euo pipefail'
    declare -f wired check_listener
    echo 'while true; do if wired; then check_listener start; fi; sleep 2; done'
} >"$stage/helper"
cat >"$stage/unit" <<'UNIT'
# Managed by Motus Q1 speaker
[Unit]
Description=Motus Q1 wired PCM playback
After=pipewire-pulse.socket pulseaudio.socket
StartLimitIntervalSec=0

[Service]
Environment=PULSE_SERVER=unix:%t/pulse/native
ExecStart=/bin/bash %h/.local/lib/motus-q1-speaker
Restart=always
RestartSec=1

[Install]
WantedBy=default.target
UNIT

# On a headless board the audio user manager must run without an SSH login.
user=$(id -un)
linger=$(loginctl show-user "$user" -p Linger --value)
if [[ $linger != yes ]]; then
    loginctl enable-linger "$user"
    [[ $(loginctl show-user "$user" -p Linger --value) == yes ]] || exit 1
    echo "Enabled login-independent startup for $user."
fi
install -m 600 "$stage/helper" "$helper"
install -m 600 "$stage/unit" "$dir/$unit"
systemctl --user daemon-reload
systemctl --user enable "$unit"
systemctl --user restart "$unit"
for attempt in {1..20}; do
    if systemctl --user is-active --quiet "$unit" && check_listener verify; then
        echo "Q1 wired PCM playback is ready at 10.1.1.100:6001."
        exit 0
    fi
    sleep 0.5
done
echo "Q1 PCM playback did not start. Check journalctl --user -u $unit." >&2
exit 1
