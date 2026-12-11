#!/bin/bash
# Run as the controller's AudioSDK user. Deployment files are staged in cwd.
set -euo pipefail
umask 077
read -r _ _ release commit _ < /robot/software/aimrt_agent/.version
test "$release $commit" = "release-v1.2.1.18 545ff518"
export XDG_RUNTIME_DIR="/run/user/$(id -u)"
test -S "$XDG_RUNTIME_DIR/bus"
compgen -G "$XDG_RUNTIME_DIR/audiosdk/v1/hubs/*.sock" >/dev/null

exec 9>"$XDG_RUNTIME_DIR/motus-q1-tts-outcomes.lock"
flock -w 4 9
unit=motus-q1-tts-outcomes.service
program="$HOME/.local/libexec/motus-q1/tts_outcome_bridge.py"
unit_path="$HOME/.config/systemd/user/$unit"
pending="$XDG_RUNTIME_DIR/motus-q1-tts-outcomes.pending"
mkdir -p "${program%/*}" "${unit_path%/*}"
if ! cmp -s tts_outcome_bridge.py "$program"; then
    touch "$pending"
    install -m 0644 tts_outcome_bridge.py "$program.new"
    mv -f "$program.new" "$program"
fi
if ! cmp -s "$unit" "$unit_path"; then
    touch "$pending"
    install -m 0644 "$unit" "$unit_path.new"
    mv -f "$unit_path.new" "$unit_path"
fi
if [[ -f "$pending" ]]; then
    systemctl --user daemon-reload
fi
if [[ -f "$pending" ]]; then
    systemctl --user restart "$unit"
elif ! systemctl --user is-active --quiet "$unit"; then
    systemctl --user start "$unit"
fi
systemctl --user is-active --quiet "$unit"
rm -f "$pending"
