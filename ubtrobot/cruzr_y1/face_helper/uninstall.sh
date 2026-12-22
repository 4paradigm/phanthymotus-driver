#!/bin/bash
# Remove the face-file helper from the Cruzr Y1 motion board.
# Expression files it installed on the head screen are left in place.
# Run on the motion board as the maintenance user: sudo bash uninstall.sh
set -euo pipefail
SERVICE=/etc/systemd/system/face-file-helper.service
ACCOUNT="$(getent passwd 3rbadm | cut -d: -f6 || true)"
if [ -z "$ACCOUNT" ]; then
    # Without the home directory the path below would be /face-helper.
    echo "account 3rbadm not found on this board; nothing to remove" >&2
    systemctl disable --now face-file-helper 2>/dev/null || true
    rm -f "$SERVICE"
    systemctl daemon-reload
    exit 0
fi
systemctl disable --now face-file-helper 2>/dev/null || true
rm -f "$SERVICE"
systemctl daemon-reload
rm -rf -- "$ACCOUNT/face-helper"
echo "face-file-helper removed"
