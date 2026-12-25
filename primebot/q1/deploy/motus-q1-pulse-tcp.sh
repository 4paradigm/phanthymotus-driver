#!/usr/bin/env bash
set -euo pipefail

# The Q1 wired link is private. Do not expose the unauthenticated Pulse
# protocol on all interfaces.
readonly ADDRESS="${Q1_ROBOT_IP:-10.1.1.100}"
readonly PORT=4713
readonly MODULE_ARGS="auth-anonymous=1 listen=${ADDRESS} port=${PORT}"
export PULSE_SERVER="${PULSE_SERVER:-unix:${XDG_RUNTIME_DIR:-/run/user/$(id -u)}/pulse/native}"

has_wired_address() {
    ip -4 -o address show | awk -v address="${ADDRESS}" '$4 ~ ("^" address "") { found=1 } END { exit !found }'
}

has_listener() {
    ss -H -ltn "sport = :${PORT}" 2>/dev/null | awk -v address="${ADDRESS}:${PORT}" '$4 == address { found=1 } END { exit !found }'
}

has_module() {
    pactl list short modules 2>/dev/null | awk -F '\t' -v wanted="${MODULE_ARGS}" '$2 == "module-native-protocol-tcp" && $3 == wanted { found=1 } END { exit !found }'
}

while true; do
    if has_wired_address && ! has_module; then
        pactl load-module module-native-protocol-tcp ${MODULE_ARGS} >/dev/null
    fi
    if has_wired_address && has_module && ! has_listener; then
        # Pulse may still be creating the socket after module load. Let the
        # next iteration verify it before reporting the service as healthy.
        sleep 1
    fi
    sleep 2
done
