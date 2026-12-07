#!/usr/bin/env bash
set -euo pipefail
root_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
command -v adb >/dev/null || { echo 'Install host adb first: sudo apt-get install --no-install-recommends adb' >&2; exit 1; }
worker_dir="$HOME/.local/share/phanthy-cruzr-y1-android"
install -d -m 700 "$worker_dir/common" "$HOME/.config/systemd/user"
install -m 644 "$root_dir/android_worker.py" "$worker_dir/android_worker.py"
# Only ARM64 Jetson hosts need this static Android-kernel USB capture helper.
# No compiler or native binary is copied into the driver container image.
if [[ -f "$root_dir/usb_capture.c" ]]; then
  command -v cc >/dev/null || { echo 'A host C compiler is required for external USB capture' >&2; exit 1; }
  cc -O2 -static -Wall -Wextra "$root_dir/usb_capture.c" -lm -o "$worker_dir/usb_capture"
  chmod 700 "$worker_dir/usb_capture"
fi
logsafe="$root_dir/common/logsafe.py"
[[ -f "$logsafe" ]] || logsafe="$root_dir/../../common/logsafe.py"
[[ -f "$logsafe" ]] || logsafe="$root_dir/../../../common/logsafe.py"
[[ -f "$logsafe" ]] || { echo 'Missing common/logsafe.py in source bundle' >&2; exit 1; }
install -m 644 "$logsafe" "$worker_dir/common/logsafe.py"
# Keep host-side identity private and stable across upgrades. Never print it.
python3 - "$worker_dir/audio.token" <<'PYTOKEN'
import os, re, secrets, sys
from pathlib import Path
p = Path(sys.argv[1])
if not p.exists():
    fd = os.open(p, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
    with os.fdopen(fd, 'w') as f: f.write(secrets.token_hex(32)+'\n')
os.chmod(p, 0o600)
if not re.fullmatch("[a-f0-9]{64}",p.read_text().strip()):
    raise SystemExit("Invalid existing audio credential; replace deliberately before reinstall")
PYTOKEN
# The driver already mounts this data directory. Publish only to its root/user
# private credential file; do not expose a credential in compose environment.
driver_token="${CRUZR_Y1_AUDIO_TOKEN_FILE:-/opt/phanthy-motus/data/cruzr_y1/audio.token}"
if [[ -w "$(dirname "$driver_token")" ]]; then
  install -m 600 "$worker_dir/audio.token" "$driver_token"
else
  sudo install -d -m 700 "$(dirname "$driver_token")"
  sudo install -m 600 "$worker_dir/audio.token" "$driver_token"
fi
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
LoadCredential=audio-token:%h/.local/share/phanthy-cruzr-y1-android/audio.token
UMask=0077
[Install]
WantedBy=default.target
UNIT
systemctl --user daemon-reload
systemctl --user enable cruzr-y1-android.service
systemctl --user restart cruzr-y1-android.service
