#!/bin/bash
# Remove the face-file helper from the Cruzr Y1 motion board.
# Expression files it installed on the head screen are left in place.
# Run on the motion board as the maintenance user: sudo bash uninstall.sh
set -euo pipefail
SERVICE=/etc/systemd/system/face-file-helper.service
systemctl disable --now face-file-helper 2>/dev/null || true
rm -f "$SERVICE"
systemctl daemon-reload
rm -rf "$(getent passwd 3rbadm | cut -d: -f6)/face-helper"
echo "face-file-helper removed"
