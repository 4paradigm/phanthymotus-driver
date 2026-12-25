#!/bin/bash
# Install the face-file helper on the Cruzr Y1 motion board as a system service.
# Run on the motion board as the maintenance user: sudo bash install.sh
# The driver can put the helper on the board by itself, without root and
# without this script; see README.md.
set -euo pipefail
SERVICE=/etc/systemd/system/face-file-helper.service
ACCOUNT="$(getent passwd 3rbadm | cut -d: -f6 || true)"
if [ -z "$ACCOUNT" ]; then
    echo "account 3rbadm not found on this board" >&2
    exit 1
fi
TARGET="$ACCOUNT/face-helper"
install -d -o 3rbadm -g 3rbadm -m 700 "$TARGET"
install -o 3rbadm -g 3rbadm -m 700 "$(dirname "$0")/face_file_helper.py" "$TARGET/face_file_helper.py"
cat > "$SERVICE" <<UNIT
[Unit]
Description=Cruzr Y1 face-file helper (expression files for the head screen)
After=network-online.target
Wants=network-online.target

[Service]
Type=simple
User=3rbadm
ExecStart=/usr/bin/python3 $TARGET/face_file_helper.py
Restart=on-failure
RestartSec=3
NoNewPrivileges=yes
PrivateTmp=yes

[Install]
WantedBy=multi-user.target
UNIT
systemctl daemon-reload
systemctl enable face-file-helper
# Restart rather than `enable --now`: an upgrade must load the new file.
systemctl restart face-file-helper
sleep 1
systemctl --no-pager status face-file-helper | head -5 || true
echo "token file: $TARGET/token"
