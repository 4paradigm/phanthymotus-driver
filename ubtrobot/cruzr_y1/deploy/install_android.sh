#!/usr/bin/env bash
set -euo pipefail
root_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
command -v adb >/dev/null || { echo 'Install host adb first: sudo apt-get install --no-install-recommends adb' >&2; exit 1; }
worker_dir="$HOME/.local/share/phanthy-cruzr-y1-android"
install -d -m 700 "$worker_dir/common" "$HOME/.config/systemd/user"
install -m 644 "$root_dir/android_worker.py" "$worker_dir/android_worker.py"
logsafe="$root_dir/worker/common/logsafe.py"
[[ -f "$logsafe" ]] || logsafe="$root_dir/../../common/logsafe.py"
[[ -f "$logsafe" ]] || logsafe="$root_dir/../../../common/logsafe.py"
[[ -f "$logsafe" ]] || { echo 'Missing common/logsafe.py in source bundle' >&2; exit 1; }
install -m 644 "$logsafe" "$worker_dir/common/logsafe.py"
cat > "$HOME/.config/systemd/user/cruzr-y1-android.service" <<'UNIT'
[Unit]
Description=Cruzr Y1 loopback Android interaction bridge
After=network-online.target
[Service]
Type=simple
ExecStart=/usr/bin/python3 %h/.local/share/phanthy-cruzr-y1-android/android_worker.py
Restart=on-failure
RestartSec=5
Environment=PYTHONUNBUFFERED=1
[Install]
WantedBy=default.target
UNIT
systemctl --user daemon-reload
systemctl --user enable --now cruzr-y1-android.service
